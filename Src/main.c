#include <stdint.h>
#include <stdio.h>
#include "main.h"
#include "ili9488.h"

/* Speed sampling configuration: 20 slots x 20 ms (50 Hz) = 400 ms sliding window */
#define SAMPLE_PERIOD_US      20000UL
#define SPEED_WINDOW_SLOTS    20U

/* Global telemetry for debugger Live Expressions */
volatile float   g_speed_m_min = 0.0f;
volatile float   g_distance_m  = 0.0f;
volatile int32_t g_total_counts = 0;

/* Peripheral register pointers */
static volatile RCC_AHB1ENR_T *const pRCC_AHB1ENR = (volatile RCC_AHB1ENR_T *)(RCC_BASE_ADDR + 0x30UL);
static volatile RCC_APB1ENR_T *const pRCC_APB1ENR = (volatile RCC_APB1ENR_T *)(RCC_BASE_ADDR + 0x40UL);
static volatile GPIOx_MODE_T  *const pGPIOA_MODER = (volatile GPIOx_MODE_T *)(GPIOA_BASE_ADDR + 0x00UL);
static volatile GPIOx_PUPDR_T *const pGPIOA_PUPDR = (volatile GPIOx_PUPDR_T *)(GPIOA_BASE_ADDR + 0x0CUL);
static volatile ODR_T         *const pGPIOA_ODR   = (volatile ODR_T *)(GPIOA_BASE_ADDR + 0x14UL);
static volatile GPIOx_AFRL_T  *const pGPIOA_AFRL  = (volatile GPIOx_AFRL_T *)(GPIOA_BASE_ADDR + 0x20UL);
static TIMx_T                 *const pTIM2        = (TIMx_T *)TIM2_BASE_ADDR;
static TIMx_T                 *const pTIM3        = (TIMx_T *)TIM3_BASE_ADDR;
static USARTx_T               *const pUSART2      = (USARTx_T *)USART2_BASE_ADDR;

typedef struct
{
	int32_t  counts;
	uint32_t dt_us;
} speed_slot_t;

/**
 * @brief Enable Cortex-M4 FPU (CP10 and CP11) when compiling with hard-float ABI.
 */
static void fpu_enable(void)
{
	volatile uint32_t *const pSCB_CPACR = (volatile uint32_t *)SCB_CPACR_ADDR;
	*pSCB_CPACR |= (0xFU << 20);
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
 * @brief Toggle onboard user LED LD2 (PA5).
 */
static void led_toggle(void)
{
	pGPIOA_ODR->pin_5 ^= 1U;
}

/**
 * @brief Initialize USART2 on PA2 (TX) and PA3 (RX) at 115200 baud (16 MHz HSI).
 */
static void usart2_init(void)
{
	pRCC_AHB1ENR->gpioa_en = 1U;
	pRCC_APB1ENR->usart2_en = 1U;

	pGPIOA_MODER->pin_2 = 2U;
	pGPIOA_MODER->pin_3 = 2U;
	pGPIOA_PUPDR->pin_2 = 1U;
	pGPIOA_PUPDR->pin_3 = 1U;

	pGPIOA_AFRL->pin_2 = 7U;
	pGPIOA_AFRL->pin_3 = 7U;

	pUSART2->CR1 = 0U;
	pUSART2->BRR = 0x008BU;
	pUSART2->CR1 = (1U << 13) | (1U << 3);
}

static void usart2_send_char(uint8_t ch)
{
	while ((pUSART2->SR & (1U << 7)) == 0U)
	{
	}
	pUSART2->DR = ch;
}

int __io_putchar(int ch)
{
	if (ch == '\n')
	{
		usart2_send_char('\r');
	}
	usart2_send_char((uint8_t)ch);
	return ch;
}

/**
 * @brief Initialize TIM2 as a free-running 32-bit 1 MHz (1 us) hardware clock.
 */
static void timer2_us_init(void)
{
	pRCC_APB1ENR->tim2_en = 1U;

	pTIM2->CR1 = 0U;
	pTIM2->PSC = 16U - 1U; /* 16 MHz / 16 = 1 MHz (1 us per tick) */
	pTIM2->ARR = 0xFFFFFFFFUL;
	pTIM2->EGR = 1U;       /* Latch prescaler into shadow register immediately */
	pTIM2->SR  = 0U;
	pTIM2->CNT = 0U;
	pTIM2->CR1 = 1U;       /* CEN = 1 */
}

/**
 * @brief Initialize TIM3 in hardware quadrature encoder mode on PA6 (S1) and PA7 (S2).
 */
static void encoder_tim3_init(void)
{
	pRCC_AHB1ENR->gpioa_en = 1U;
	pRCC_APB1ENR->tim3_en = 1U;

	pGPIOA_MODER->pin_6 = 2U;
	pGPIOA_MODER->pin_7 = 2U;
	pGPIOA_PUPDR->pin_6 = 1U;
	pGPIOA_PUPDR->pin_7 = 1U;

	pGPIOA_AFRL->pin_6 = 2U;
	pGPIOA_AFRL->pin_7 = 2U;

	for (volatile uint32_t i = 0; i < 1000U; i++)
	{
	}

	pTIM3->CR1 = (2U << 8);
	pTIM3->PSC = 0U;
	pTIM3->ARR = 0xFFFFU;
	pTIM3->CCMR1 = (0xFU << 12) | (0x1U << 8) | (0xFU << 4) | (0x1U << 0);
	pTIM3->CCER = (1U << 0) | (1U << 4);
	pTIM3->SMCR = 0x0003U;

	pTIM3->CNT = 0U;
	pTIM3->CR1 |= (1U << 0);
}

/**
 * @brief Send signed speed (m/min) and distance (m) via USB VCP (USART2) and SWV.
 */
static void print_telemetry(float speed_m_min, float distance_m)
{
	int32_t spd_t = (speed_m_min >= 0.0f) ? (int32_t)(speed_m_min * 10.0f + 0.5f)
	                                      : (int32_t)(speed_m_min * 10.0f - 0.5f);
	int32_t dst_c = (distance_m >= 0.0f)  ? (int32_t)(distance_m * 100.0f + 0.5f)
	                                      : (int32_t)(distance_m * 100.0f - 0.5f);

	uint32_t abs_s = (spd_t < 0) ? (uint32_t)(-spd_t) : (uint32_t)spd_t;
	uint32_t abs_d = (dst_c < 0) ? (uint32_t)(-dst_c) : (uint32_t)dst_c;

#if USB_OUTPUT_CSV
	printf("%s%lu.%lu,%s%lu.%02lu\n",
	       (spd_t < 0) ? "-" : "",
	       (unsigned long)(abs_s / 10U), (unsigned long)(abs_s % 10U),
	       (dst_c < 0) ? "-" : "",
	       (unsigned long)(abs_d / 100U), (unsigned long)(abs_d % 100U));
#else
	printf("Speed: %s%lu.%lu m/min | Dist: %s%lu.%02lu m\n",
	       (spd_t < 0) ? "-" : "",
	       (unsigned long)(abs_s / 10U), (unsigned long)(abs_s % 10U),
	       (dst_c < 0) ? "-" : "",
	       (unsigned long)(abs_d / 100U), (unsigned long)(abs_d % 100U));
#endif
}

int main(void)
{
	speed_slot_t slots[SPEED_WINDOW_SLOTS] = {0};
	uint32_t slot_idx = 0U;
	uint16_t last_cnt = 0U;
	uint32_t last_us = 0U;
	float target_speed = 0.0f;
	float display_speed = 0.0f;
	int32_t last_printed_tenths = 0;
	int32_t last_printed_cm = 0;

	const float meters_per_count = WHEEL_CIRCUMFERENCE_M / (float)ENCODER_COUNTS_PER_REV;

	fpu_enable();
	led_init();
	usart2_init();
	timer2_us_init();
	encoder_tim3_init();
	ili9488_init();
	ili9488_draw_static_ui();

	setvbuf(stdout, NULL, _IONBF, 0);

	last_cnt = (uint16_t)pTIM3->CNT;
	last_us  = pTIM2->CNT;

#if USB_OUTPUT_CSV
	printf("speed_m_min,distance_m\n");
#else
	printf("Wheel Speedometer Ready (1 in wheel, %u counts/rev). Scale: 0-%u m/min\n",
	       (unsigned)ENCODER_COUNTS_PER_REV, (unsigned)SPEED_MAX_M_MIN);
#endif
	print_telemetry(0.0f, 0.0f);

	while (1)
	{
		uint32_t now_us = pTIM2->CNT;
		uint32_t dt_us = now_us - last_us;

		if (dt_us < SAMPLE_PERIOD_US)
		{
			continue;
		}
		last_us = now_us;

		uint16_t curr_cnt = (uint16_t)pTIM3->CNT;
		int16_t delta = (int16_t)(curr_cnt - last_cnt);
		last_cnt = curr_cnt;

		if (delta != 0)
		{
			g_total_counts += (int32_t)delta;
			led_toggle();

			/* Flush opposite-direction history on spin reversal for snappy response */
			if (((delta > 0) && (target_speed < -0.1f)) ||
			    ((delta < 0) && (target_speed >  0.1f)))
			{
				for (uint32_t i = 0U; i < SPEED_WINDOW_SLOTS; i++)
				{
					slots[i].counts = 0;
					slots[i].dt_us  = 0U;
				}
				target_speed = 0.0f;
			}
		}

		slots[slot_idx].counts = (int32_t)delta;
		slots[slot_idx].dt_us  = dt_us;
		slot_idx = (slot_idx + 1U) % SPEED_WINDOW_SLOTS;

		int32_t sum_counts = 0;
		uint32_t sum_us = 0U;
		for (uint32_t i = 0U; i < SPEED_WINDOW_SLOTS; i++)
		{
			sum_counts += slots[i].counts;
			sum_us     += slots[i].dt_us;
		}

		float raw_speed = 0.0f;
		if ((sum_counts != 0) && (sum_us > 0U))
		{
			raw_speed = ((float)sum_counts * meters_per_count) * (60000000.0f / (float)sum_us);
		}

		/* Smooth target & display easing at 50 Hz so the ring glides without jumps */
		target_speed = (target_speed * 0.72f) + (raw_speed * 0.28f);
		if ((sum_counts == 0) && (target_speed > -0.04f) && (target_speed < 0.04f))
		{
			target_speed = 0.0f;
		}

		display_speed += (target_speed - display_speed) * 0.35f;
		if ((target_speed == 0.0f) && (display_speed > -0.03f) && (display_speed < 0.03f))
		{
			display_speed = 0.0f;
		}

		float distance_m = (float)g_total_counts * meters_per_count;
		g_speed_m_min = display_speed;
		g_distance_m  = distance_m;

		ili9488_update_speed_ui(display_speed, distance_m);

		int32_t cur_tenths = (display_speed >= 0.0f) ? (int32_t)(display_speed * 10.0f + 0.5f)
		                                             : (int32_t)(display_speed * 10.0f - 0.5f);
		int32_t cur_cm = (distance_m >= 0.0f) ? (int32_t)(distance_m * 100.0f + 0.5f)
		                                      : (int32_t)(distance_m * 100.0f - 0.5f);
		if ((cur_tenths != last_printed_tenths) || (cur_cm != last_printed_cm))
		{
			print_telemetry(display_speed, distance_m);
			last_printed_tenths = cur_tenths;
			last_printed_cm = cur_cm;
		}
	}
}
