#include <stdint.h>
#include <stdio.h>
#include "main.h"
#include "ili9488.h"

/* Hardware sampler (TIM4 ISR): 10 ms (100 Hz), 25-slot (250 ms) O(1) sliding window */
#define SAMPLER_PERIOD_MS     10UL
#define SPEED_WINDOW_SLOTS    25U
#define SPEED_WINDOW_US       (SAMPLER_PERIOD_MS * 1000UL * SPEED_WINDOW_SLOTS)

/* Main loop easing (50 Hz) & decoupled display/UART pacing (25 Hz / 4 Hz heartbeat) */
#define LOOP_PERIOD_US        20000UL
#define DISPLAY_PERIOD_US     40000UL
#define USB_PERIOD_US         40000UL
#define USB_HEARTBEAT_US      250000UL

/* Global telemetry for debugger Live Expressions */
volatile float   g_speed_m_min  = 0.0f;
volatile float   g_distance_m   = 0.0f;
volatile int32_t g_total_counts = 0;
volatile int32_t g_pulse_count  = 0;

/* Shared ISR encoder state (updated at exact 100 Hz by TIM4_IRQHandler) */
static volatile int32_t s_isr_total_counts = 0;
static volatile int32_t s_isr_window_sum   = 0;
static int32_t  s_slots[SPEED_WINDOW_SLOTS] = {0};
static uint32_t s_slot_idx = 0U;
static uint16_t s_last_cnt = 0U;

/* Peripheral register pointers */
static volatile RCC_AHB1ENR_T *const pRCC_AHB1ENR = (volatile RCC_AHB1ENR_T *)(RCC_BASE_ADDR + 0x30UL);
static volatile RCC_APB1ENR_T *const pRCC_APB1ENR = (volatile RCC_APB1ENR_T *)(RCC_BASE_ADDR + 0x40UL);
static volatile uint32_t      *const pRCC_APB2ENR = (volatile uint32_t *)(RCC_BASE_ADDR + 0x44UL);
static volatile GPIOx_MODE_T  *const pGPIOA_MODER = (volatile GPIOx_MODE_T *)(GPIOA_BASE_ADDR + 0x00UL);
static volatile GPIOx_PUPDR_T *const pGPIOA_PUPDR = (volatile GPIOx_PUPDR_T *)(GPIOA_BASE_ADDR + 0x0CUL);
static volatile ODR_T         *const pGPIOA_ODR   = (volatile ODR_T *)(GPIOA_BASE_ADDR + 0x14UL);
static volatile GPIOx_AFRL_T  *const pGPIOA_AFRL  = (volatile GPIOx_AFRL_T *)(GPIOA_BASE_ADDR + 0x20UL);
static volatile GPIOx_AFRH_T  *const pGPIOA_AFRH  = (volatile GPIOx_AFRH_T *)(GPIOA_BASE_ADDR + 0x24UL);
static TIMx_T                 *const pTIM2        = (TIMx_T *)TIM2_BASE_ADDR;
static TIMx_T                 *const pTIM3        = (TIMx_T *)TIM3_BASE_ADDR;
static TIMx_T                 *const pTIM4        = (TIMx_T *)TIM4_BASE_ADDR;
static USARTx_T               *const pUSART1      = (USARTx_T *)USART1_BASE_ADDR;
static USARTx_T               *const pUSART2      = (USARTx_T *)USART2_BASE_ADDR;

/**
 * @brief Enable Cortex-M4 FPU (CP10 and CP11) when compiling with hard-float ABI.
 */
static void fpu_enable(void)
{
	volatile uint32_t *const pSCB_CPACR = (volatile uint32_t *)SCB_CPACR_ADDR;
	*pSCB_CPACR |= (0xFU << 20);
}

/**
 * @brief Configure PLL from 16 MHz HSI to 168 MHz SYSCLK (APB1=42 MHz, APB2=84 MHz).
 */
static void system_clock_168mhz_init(void)
{
	volatile uint32_t *const pFLASH_ACR   = (volatile uint32_t *)(FLASH_BASE_ADDR + 0x00UL);
	volatile uint32_t *const pRCC_CR      = (volatile uint32_t *)(RCC_BASE_ADDR + 0x00UL);
	volatile uint32_t *const pRCC_PLLCFGR = (volatile uint32_t *)(RCC_BASE_ADDR + 0x04UL);
	volatile uint32_t *const pRCC_CFGR    = (volatile uint32_t *)(RCC_BASE_ADDR + 0x08UL);

	/* Ensure HSI is on and ready */
	*pRCC_CR |= (1UL << 0);
	while ((*pRCC_CR & (1UL << 1)) == 0U)
	{
	}

	/* Flash: 5 wait states + prefetch + instruction/data cache for 168 MHz */
	*pFLASH_ACR = (1UL << 10) | (1UL << 9) | (1UL << 8) | 5UL;
	while ((*pFLASH_ACR & 0x0FUL) != 5UL)
	{
	}

	/* PLL: HSI (16 MHz) / PLLM(8) = 2 MHz -> * PLLN(168) = 336 MHz / PLLP(2) = 168 MHz */
	*pRCC_PLLCFGR = (2UL << 28) | (7UL << 24) | (0UL << 16) | (168UL << 6) | 8UL;

	/* Enable PLL and wait for lock */
	*pRCC_CR |= (1UL << 24);
	while ((*pRCC_CR & (1UL << 25)) == 0U)
	{
	}

	/* AHB = /1 (168 MHz), APB1 = /4 (42 MHz), APB2 = /2 (84 MHz), SW = PLL (2) */
	*pRCC_CFGR = (4UL << 13) | (5UL << 10) | 2UL;
	while ((*pRCC_CFGR & (3UL << 2)) != (2UL << 2))
	{
	}
}

/**
 * @brief Configure onboard user LED LD2 (PA5) as digital output.
 */
static void led_init(void)
{
	pRCC_AHB1ENR->gpioa_en = 1U;
	pGPIOA_MODER->pin_5 = 1U;
	pGPIOA_ODR->pin_5 = 0U;
}

/**
 * @brief Initialize USART1 (PA9/PA10 = Nucleo D8/D2 for external TTL) and
 *        USART2 (PA2/PA3 = Nucleo ST-LINK VCP) at 115200 baud 8N1.
 */
static void usart_init(void)
{
	pRCC_AHB1ENR->gpioa_en = 1U;
	pRCC_APB1ENR->usart2_en = 1U;
	*pRCC_APB2ENR |= (1UL << 4U); /* USART1EN */
	(void)*pRCC_APB1ENR;
	(void)*pRCC_APB2ENR;

	/* USART2: PA2 (TX), PA3 (RX), AF7 */
	pGPIOA_MODER->pin_2 = 2U;
	pGPIOA_MODER->pin_3 = 2U;
	pGPIOA_PUPDR->pin_2 = 1U;
	pGPIOA_PUPDR->pin_3 = 1U;
	pGPIOA_AFRL->pin_2  = 7U;
	pGPIOA_AFRL->pin_3  = 7U;

	pUSART2->CR1 = 0U;
	pUSART2->BRR = (APB1_HZ + (115200UL / 2UL)) / 115200UL;
	pUSART2->CR1 = (1U << 13) | (1U << 3);

	/* USART1: PA9 (TX / D8), PA10 (RX / D2), AF7 */
	pGPIOA_MODER->pin_9  = 2U;
	pGPIOA_MODER->pin_10 = 2U;
	pGPIOA_PUPDR->pin_9  = 1U;
	pGPIOA_PUPDR->pin_10 = 1U;
	pGPIOA_AFRH->pin_9   = 7U;
	pGPIOA_AFRH->pin_10  = 7U;

	pUSART1->CR1 = 0U;
	pUSART1->BRR = (APB2_HZ + (115200UL / 2UL)) / 115200UL;
	pUSART1->CR1 = (1U << 13) | (1U << 3);
}

static void usart_send_char(uint8_t ch)
{
	while (((pUSART1->SR & (1U << 7)) == 0U) ||
	       ((pUSART2->SR & (1U << 7)) == 0U))
	{
	}
	pUSART1->DR = ch;
	pUSART2->DR = ch;
}

int __io_putchar(int ch)
{
	if (ch == '\n')
	{
		usart_send_char('\r');
	}
	usart_send_char((uint8_t)ch);
	return ch;
}

/**
 * @brief Initialize TIM2 as a free-running 32-bit 1 MHz (1 us) hardware clock.
 */
static void timer2_us_init(void)
{
	pRCC_APB1ENR->tim2_en = 1U;
	(void)*pRCC_APB1ENR;

	pTIM2->CR1 = 0U;
	pTIM2->PSC = (APB1_TIM_HZ / 1000000UL) - 1U; /* 84 MHz / 84 = 1 MHz (1 us/tick) */
	pTIM2->ARR = 0xFFFFFFFFUL;
	pTIM2->EGR = 1U;
	pTIM2->SR  = 0U;
	pTIM2->CNT = 0U;
	pTIM2->CR1 = 1U;
}

/**
 * @brief Initialize TIM3 in 4x hardware quadrature mode on PA6 (A) and PA7 (B)
 *        for GHW38 1000 PPR push-pull encoder (5V-tolerant FT pins, no internal pulls).
 */
static void encoder_tim3_init(void)
{
	pRCC_AHB1ENR->gpioa_en = 1U;
	pRCC_APB1ENR->tim3_en = 1U;

	pGPIOA_MODER->pin_6 = 2U;
	pGPIOA_MODER->pin_7 = 2U;
	pGPIOA_PUPDR->pin_6 = 0U; /* Floating: push-pull driver & 5V-tolerant FT safe */
	pGPIOA_PUPDR->pin_7 = 0U;

	pGPIOA_AFRL->pin_6 = 2U;
	pGPIOA_AFRL->pin_7 = 2U;

	for (volatile uint32_t i = 0; i < 1000U; i++)
	{
	}

	/* CKD=0 (fDTS=84 MHz), IC1F=IC2F=0x5 (fSAMPLING=fDTS/2, N=8 -> ~190 ns glitch filter) */
	pTIM3->CR1 = 0U;
	pTIM3->PSC = 0U;
	pTIM3->ARR = 0xFFFFU;
	pTIM3->CCMR1 = (0x5U << 12) | (0x1U << 8) | (0x5U << 4) | (0x1U << 0);
	pTIM3->CCER = (1U << 0) | (1U << 4);
	pTIM3->SMCR = 0x0003U;

	pTIM3->CNT = 0U;
	pTIM3->CR1 |= (1U << 0);
	s_last_cnt = (uint16_t)pTIM3->CNT;
}

/**
 * @brief Initialize TIM4 to fire TIM4_IRQHandler at exact 100 Hz (10 ms) intervals,
 *        decoupling encoder counting and speed windowing from SPI display rendering.
 */
static void sampler_tim4_init(void)
{
	volatile uint32_t *const pNVIC_ISER0 = (volatile uint32_t *)NVIC_ISER0_ADDR;

	pRCC_APB1ENR->tim4_en = 1U;

	pTIM4->CR1 = 0U;
	pTIM4->PSC = (APB1_TIM_HZ / 10000UL) - 1U;         /* 84 MHz / 8400 = 10 kHz */
	pTIM4->ARR = (SAMPLER_PERIOD_MS * 10UL) - 1U;      /* 10 kHz / 100 = 100 Hz (10 ms) */
	pTIM4->EGR = 1U;
	pTIM4->SR  = 0U;
	pTIM4->CNT = 0U;
	pTIM4->DIER = 1U;                                  /* Enable UIE */

	*pNVIC_ISER0 = (1UL << 30U);                       /* Enable TIM4_IRQn (IRQ #30) */
	pTIM4->CR1 = 1U;
}

void TIM4_IRQHandler(void)
{
	static uint8_t led_div = 0U;

	if ((pTIM4->SR & 1U) == 0U)
	{
		return;
	}
	pTIM4->SR = 0U;

	uint16_t curr_cnt = (uint16_t)pTIM3->CNT;
	int16_t delta = (int16_t)(curr_cnt - s_last_cnt);
	s_last_cnt = curr_cnt;

	s_isr_total_counts += (int32_t)delta;

	if (delta != 0)
	{
		if (((delta > 0) && (s_isr_window_sum < -4)) ||
		    ((delta < 0) && (s_isr_window_sum >  4)))
		{
			for (uint32_t i = 0U; i < SPEED_WINDOW_SLOTS; i++)
			{
				s_slots[i] = 0;
			}
			s_isr_window_sum = 0;
		}

		led_div++;
		if (led_div >= 5U)
		{
			pGPIOA_ODR->pin_5 ^= 1U;
			led_div = 0U;
		}
	}
	else if (s_isr_window_sum == 0)
	{
		pGPIOA_ODR->pin_5 = 0U;
		led_div = 0U;
	}

	s_isr_window_sum -= s_slots[s_slot_idx];
	s_slots[s_slot_idx] = (int32_t)delta;
	s_isr_window_sum += (int32_t)delta;
	s_slot_idx = (s_slot_idx + 1U) % SPEED_WINDOW_SLOTS;
}

/**
 * @brief Send signed speed (m/min), distance (m), and pulse count via USB VCP (USART2).
 */
static void print_telemetry(float speed_m_min, float distance_m, int32_t pulse_count)
{
	int32_t spd_t = (speed_m_min >= 0.0f) ? (int32_t)(speed_m_min * 10.0f + 0.5f)
	                                      : (int32_t)(speed_m_min * 10.0f - 0.5f);
	int32_t dst_c = (distance_m >= 0.0f)  ? (int32_t)(distance_m * 100.0f + 0.5f)
	                                      : (int32_t)(distance_m * 100.0f - 0.5f);

	uint32_t abs_s = (spd_t < 0) ? (uint32_t)(-spd_t) : (uint32_t)spd_t;
	uint32_t abs_d = (dst_c < 0) ? (uint32_t)(-dst_c) : (uint32_t)dst_c;

#if USB_OUTPUT_CSV
	printf("%s%lu.%lu,%s%lu.%02lu,%ld\n",
	       (spd_t < 0) ? "-" : "",
	       (unsigned long)(abs_s / 10U), (unsigned long)(abs_s % 10U),
	       (dst_c < 0) ? "-" : "",
	       (unsigned long)(abs_d / 100U), (unsigned long)(abs_d % 100U),
	       (long)pulse_count);
#else
	printf("Speed: %s%lu.%lu m/min | Dist: %s%lu.%02lu m | Pulses: %ld\n",
	       (spd_t < 0) ? "-" : "",
	       (unsigned long)(abs_s / 10U), (unsigned long)(abs_s % 10U),
	       (dst_c < 0) ? "-" : "",
	       (unsigned long)(abs_d / 100U), (unsigned long)(abs_d % 100U),
	       (long)pulse_count);
#endif
}

int main(void)
{
	uint32_t last_loop_us    = 0U;
	uint32_t last_display_us = 0U;
	uint32_t last_usb_us     = 0U;
	float target_speed  = 0.0f;
	float display_speed = 0.0f;
	int32_t last_printed_tenths = 0;
	int32_t last_printed_cm     = 0;
	int32_t last_printed_pulses = 0;

	const float meters_per_count = WHEEL_CIRCUMFERENCE_M / (float)ENCODER_COUNTS_PER_REV;

	fpu_enable();
	system_clock_168mhz_init();
	led_init();
	usart_init();
	setvbuf(stdout, NULL, _IONBF, 0);

#if USB_OUTPUT_CSV
	printf("speed_m_min,distance_m,pulses\n");
#else
	printf("Wheel Speedometer Ready (1 in wheel, GHW38 %u PPR / %u counts/rev). Scale: 0-%u m/min\n",
	       (unsigned)ENCODER_PPR, (unsigned)ENCODER_COUNTS_PER_REV, (unsigned)SPEED_MAX_M_MIN);
#endif

	timer2_us_init();
	encoder_tim3_init();
	ili9488_init();
	ili9488_draw_static_ui();
	sampler_tim4_init();

	last_loop_us    = pTIM2->CNT;
	last_display_us = last_loop_us;
	last_usb_us     = last_loop_us;

	print_telemetry(0.0f, 0.0f, 0);

	while (1)
	{
		uint32_t now_us = pTIM2->CNT;
		if ((now_us - last_loop_us) < LOOP_PERIOD_US)
		{
			continue;
		}
		last_loop_us += LOOP_PERIOD_US;
		if ((now_us - last_loop_us) >= LOOP_PERIOD_US)
		{
			last_loop_us = now_us;
		}

		/* Atomic snapshot of TIM4 ISR encoder counters */
		__asm volatile ("cpsid i" ::: "memory");
		int32_t total_counts  = s_isr_total_counts;
		int32_t window_counts = s_isr_window_sum;
		__asm volatile ("cpsie i" ::: "memory");

		float raw_speed = 0.0f;
		if (window_counts != 0)
		{
			raw_speed = ((float)window_counts * meters_per_count) *
			            (60000000.0f / (float)SPEED_WINDOW_US);
		}

		if (((raw_speed > 0.1f) && (target_speed < -0.1f)) ||
		    ((raw_speed < -0.1f) && (target_speed >  0.1f)))
		{
			target_speed = 0.0f;
		}

		/* Smooth target & display easing at 50 Hz */
		target_speed = (target_speed * 0.60f) + (raw_speed * 0.40f);
		if ((window_counts == 0) && (target_speed > -0.05f) && (target_speed < 0.05f))
		{
			target_speed = 0.0f;
		}

		display_speed += (target_speed - display_speed) * 0.45f;
		if ((target_speed == 0.0f) && (display_speed > -0.04f) && (display_speed < 0.04f))
		{
			display_speed = 0.0f;
		}

		float distance_m = (float)total_counts * meters_per_count;
		int32_t pulse_count = total_counts / (int32_t)ENCODER_QUADRATURE_X;

		g_total_counts = total_counts;
		g_pulse_count  = pulse_count;
		g_speed_m_min  = display_speed;
		g_distance_m   = distance_m;

		/* Rate-limited differential display update (max 25 Hz) */
		uint32_t disp_now = pTIM2->CNT;
		if ((disp_now - last_display_us) >= DISPLAY_PERIOD_US)
		{
			last_display_us = disp_now;
			ili9488_update_speed_ui(display_speed, distance_m, pulse_count);
		}

		/* Rate-limited UART telemetry on change + periodic 250 ms heartbeat */
		uint32_t usb_now = pTIM2->CNT;
		uint32_t usb_dt  = usb_now - last_usb_us;
		if (usb_dt >= USB_PERIOD_US)
		{
			int32_t cur_tenths = (display_speed >= 0.0f) ? (int32_t)(display_speed * 10.0f + 0.5f)
			                                             : (int32_t)(display_speed * 10.0f - 0.5f);
			int32_t cur_cm = (distance_m >= 0.0f) ? (int32_t)(distance_m * 100.0f + 0.5f)
			                                      : (int32_t)(distance_m * 100.0f - 0.5f);
			if ((cur_tenths != last_printed_tenths) ||
			    (cur_cm != last_printed_cm) ||
			    (pulse_count != last_printed_pulses) ||
			    (usb_dt >= USB_HEARTBEAT_US))
			{
				last_usb_us = usb_now;
				print_telemetry(display_speed, distance_m, pulse_count);
				last_printed_tenths = cur_tenths;
				last_printed_cm     = cur_cm;
				last_printed_pulses = pulse_count;
			}
		}
	}
}
