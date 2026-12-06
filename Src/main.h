/*
 * main.h
 *
 *  Created on: 30 Nov 2026
 *      Author: ANISUR
 */

#ifndef MAIN_H_
#define MAIN_H_

#include <stdint.h>

/* Wheel & rotary encoder physical configuration */
#define WHEEL_DIAMETER_MM         25.4f       /* 1 inch wheel diameter */
#define WHEEL_CIRCUMFERENCE_M     (3.14159265f * (WHEEL_DIAMETER_MM / 1000.0f))
#define ENCODER_DETENTS_PER_REV   20U         /* Standard KY-040: 20 detents/rev */
#define ENCODER_COUNTS_PER_REV    (ENCODER_DETENTS_PER_REV * 4U) /* 80 quadrature counts/rev */
#define SPEED_MAX_M_MIN           10.0f       /* Full-scale circular gauge speed (m/min) */

/* USB Virtual COM Port (USART2 PA2/PA3, 115200 baud) output format:
 *   1 = CSV ("speed,distance\n", e.g. "3.5,1.24\n")
 *   0 = Human-readable ("Speed: 3.5 m/min | Dist: 1.24 m\n") */
#define USB_OUTPUT_CSV            1

/* Peripheral base addresses (STM32F446RE) */
#define RCC_BASE_ADDR             0x40023800UL
#define GPIOA_BASE_ADDR           0x40020000UL
#define GPIOB_BASE_ADDR           0x40020400UL
#define TIM2_BASE_ADDR            0x40000000UL
#define TIM3_BASE_ADDR            0x40000400UL
#define SPI2_BASE_ADDR            0x40003800UL
#define USART2_BASE_ADDR          0x40004400UL
#define SCB_CPACR_ADDR            0xE000ED88UL
#define SYST_CSR_ADDR             0xE000E010UL
#define SYST_RVR_ADDR             0xE000E014UL
#define SYST_CVR_ADDR             0xE000E018UL

/* RCC AHB1 peripheral clock enable register (offset 0x30) */
typedef struct
{
	uint32_t gpioa_en			:1;
	uint32_t gpiob_en			:1;
	uint32_t gpioc_en			:1;
	uint32_t gpiod_en			:1;
	uint32_t gpioe_en			:1;
	uint32_t gpiof_en			:1;
	uint32_t gpiog_en			:1;
	uint32_t gpioh_en			:1;
	uint32_t reserved1			:4;
	uint32_t crc_en				:1;
	uint32_t reserved2			:5;
	uint32_t bkp_sram_en		:1;
	uint32_t reserved3			:2;
	uint32_t dma1_en			:1;
	uint32_t dma2_en			:1;
	uint32_t reserved4			:6;
	uint32_t otghs_en			:1;
	uint32_t otghs_ulpi_en		:1;
	uint32_t reserved5			:1;
} RCC_AHB1ENR_T;

/* RCC APB1 peripheral clock enable register (offset 0x40) */
typedef struct
{
	uint32_t tim2_en			:1;
	uint32_t tim3_en			:1;
	uint32_t tim4_en			:1;
	uint32_t tim5_en			:1;
	uint32_t tim6_en			:1;
	uint32_t tim7_en			:1;
	uint32_t tim12_en			:1;
	uint32_t tim13_en			:1;
	uint32_t tim14_en			:1;
	uint32_t reserved1			:2;
	uint32_t wwdg_en			:1;
	uint32_t reserved2			:2;
	uint32_t spi2_en			:1;
	uint32_t spi3_en			:1;
	uint32_t spdifrx_en			:1;
	uint32_t usart2_en			:1;
	uint32_t usart3_en			:1;
	uint32_t uart4_en			:1;
	uint32_t uart5_en			:1;
	uint32_t i2c1_en			:1;
	uint32_t i2c2_en			:1;
	uint32_t i2c3_en			:1;
	uint32_t fmpi2c1_en			:1;
	uint32_t can1_en			:1;
	uint32_t can2_en			:1;
	uint32_t cec_en				:1;
	uint32_t pwr_en				:1;
	uint32_t dac_en				:1;
	uint32_t reserved3			:2;
} RCC_APB1ENR_T;

/* GPIO mode register (offset 0x00) */
typedef struct
{
	uint32_t pin_0				:2;
	uint32_t pin_1				:2;
	uint32_t pin_2				:2;
	uint32_t pin_3				:2;
	uint32_t pin_4				:2;
	uint32_t pin_5				:2;
	uint32_t pin_6				:2;
	uint32_t pin_7				:2;
	uint32_t pin_8				:2;
	uint32_t pin_9				:2;
	uint32_t pin_10				:2;
	uint32_t pin_11				:2;
	uint32_t pin_12				:2;
	uint32_t pin_13				:2;
	uint32_t pin_14				:2;
	uint32_t pin_15				:2;
} GPIOx_MODE_T;

/* GPIO pull-up/pull-down register (offset 0x0C) */
typedef struct
{
	uint32_t pin_0				:2;
	uint32_t pin_1				:2;
	uint32_t pin_2				:2;
	uint32_t pin_3				:2;
	uint32_t pin_4				:2;
	uint32_t pin_5				:2;
	uint32_t pin_6				:2;
	uint32_t pin_7				:2;
	uint32_t pin_8				:2;
	uint32_t pin_9				:2;
	uint32_t pin_10				:2;
	uint32_t pin_11				:2;
	uint32_t pin_12				:2;
	uint32_t pin_13				:2;
	uint32_t pin_14				:2;
	uint32_t pin_15				:2;
} GPIOx_PUPDR_T;

/* GPIO output data register (offset 0x14) */
typedef struct
{
	uint32_t pin_0				:1;
	uint32_t pin_1				:1;
	uint32_t pin_2				:1;
	uint32_t pin_3				:1;
	uint32_t pin_4				:1;
	uint32_t pin_5				:1;
	uint32_t pin_6				:1;
	uint32_t pin_7				:1;
	uint32_t pin_8				:1;
	uint32_t pin_9				:1;
	uint32_t pin_10				:1;
	uint32_t pin_11				:1;
	uint32_t pin_12				:1;
	uint32_t pin_13				:1;
	uint32_t pin_14				:1;
	uint32_t pin_15				:1;
	uint32_t reserved			:16;
} ODR_T;

/* GPIO alternate function low register (offset 0x20, pins 0..7) */
typedef struct
{
	uint32_t pin_0				:4;
	uint32_t pin_1				:4;
	uint32_t pin_2				:4;
	uint32_t pin_3				:4;
	uint32_t pin_4				:4;
	uint32_t pin_5				:4;
	uint32_t pin_6				:4;
	uint32_t pin_7				:4;
} GPIOx_AFRL_T;

/* GPIO alternate function high register (offset 0x24, pins 8..15) */
typedef struct
{
	uint32_t pin_8				:4;
	uint32_t pin_9				:4;
	uint32_t pin_10				:4;
	uint32_t pin_11				:4;
	uint32_t pin_12				:4;
	uint32_t pin_13				:4;
	uint32_t pin_14				:4;
	uint32_t pin_15				:4;
} GPIOx_AFRH_T;

/* SPI register map */
typedef struct
{
	volatile uint32_t CR1;		/* 0x00: Control register 1 */
	volatile uint32_t CR2;		/* 0x04: Control register 2 */
	volatile uint32_t SR;		/* 0x08: Status register */
	volatile uint32_t DR;		/* 0x0C: Data register */
	volatile uint32_t CRCPR;	/* 0x10: CRC polynomial register */
	volatile uint32_t RXCRCR;	/* 0x14: RX CRC register */
	volatile uint32_t TXCRCR;	/* 0x18: TX CRC register */
	volatile uint32_t I2SCFGR;	/* 0x1C: I2S configuration register */
	volatile uint32_t I2SPR;	/* 0x20: I2S prescaler register */
} SPIx_T;

/* General-purpose timer register map (TIM2..TIM5) */
typedef struct
{
	volatile uint32_t CR1;		/* 0x00: Control register 1 */
	volatile uint32_t CR2;		/* 0x04: Control register 2 */
	volatile uint32_t SMCR;		/* 0x08: Slave mode control register */
	volatile uint32_t DIER;		/* 0x0C: DMA/Interrupt enable register */
	volatile uint32_t SR;		/* 0x10: Status register */
	volatile uint32_t EGR;		/* 0x14: Event generation register */
	volatile uint32_t CCMR1;	/* 0x18: Capture/compare mode register 1 */
	volatile uint32_t CCMR2;	/* 0x1C: Capture/compare mode register 2 */
	volatile uint32_t CCER;		/* 0x20: Capture/compare enable register */
	volatile uint32_t CNT;		/* 0x24: Counter */
	volatile uint32_t PSC;		/* 0x28: Prescaler */
	volatile uint32_t ARR;		/* 0x2C: Auto-reload register */
} TIMx_T;

/* USART register map */
typedef struct
{
	volatile uint32_t SR;		/* 0x00: Status register */
	volatile uint32_t DR;		/* 0x04: Data register */
	volatile uint32_t BRR;		/* 0x08: Baud rate register */
	volatile uint32_t CR1;		/* 0x0C: Control register 1 */
	volatile uint32_t CR2;		/* 0x10: Control register 2 */
	volatile uint32_t CR3;		/* 0x14: Control register 3 */
	volatile uint32_t GTPR;		/* 0x18: Guard time and prescaler register */
} USARTx_T;

#endif /* MAIN_H_ */
