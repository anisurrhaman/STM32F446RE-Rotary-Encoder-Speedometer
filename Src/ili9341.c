/*
 * ili9341.c
 *
 * Bare-metal SPI2 driver and anti-aliased circular speedometer UI (m/min)
 * for 2.4" 240x320 ILI9341 TFT.
 *
 * Wiring (NUCLEO-F446RE):
 *   PB13 -> SCK  (SPI2_SCK, AF5)
 *   PB15 -> MOSI (SPI2_MOSI, AF5)
 *   PB12 -> CS   (GPIO output)
 *   PB1  -> DC   (GPIO output)
 *   PB2  -> RST  (GPIO output)
 */

#include "ili9341.h"
#include "ili9341_fonts.h"
#include "main.h"

/* RGB565 UI colors */
#define COLOR_BG          0x0000U  /* True black for high contrast on TN panel */
#define COLOR_TRACK       0x2125U  /* Subtle dark slate empty ring */
#define COLOR_INNER_RING  0x18E3U  /* Subtle inner accent circle */
#define COLOR_TICK_MAJOR  0x8430U  /* Major dial ticks (0, 25, 50, 75) */
#define COLOR_TICK_MINOR  0x39E7U  /* Minor dial ticks (every 5%) */
#define COLOR_WHITE       0xFFFFU  /* Pure white value text */
#define COLOR_TEXT_HEAD   0xDEDBU  /* Crisp silver-white header */
#define COLOR_MUTED       0x8C71U  /* Muted silver subtitle */

/* Circular progress ring geometry */
#define RING_CX           120
#define RING_CY           166
#define RING_R_IN         72
#define RING_R_OUT        94
#define RING_R_IN_SQ      (RING_R_IN * RING_R_IN)
#define RING_R_OUT_SQ     (RING_R_OUT * RING_R_OUT)

/* Center speed bounding box (fits up to "-99.9" inside R=65 inner circle) */
#define VALUE_BOX_X0      62
#define VALUE_BOX_X1      177
#define VALUE_BOX_Y       143

/* Bottom distance footer clearing band */
#define FOOTER_BOX_X0     20
#define FOOTER_BOX_X1     219
#define FOOTER_BOX_Y      288

/* GPIOB & SPI2 register pointers */
static volatile RCC_AHB1ENR_T  *const pRCC_AHB1ENR  = (volatile RCC_AHB1ENR_T *)(RCC_BASE_ADDR + 0x30UL);
static volatile RCC_APB1ENR_T  *const pRCC_APB1ENR  = (volatile RCC_APB1ENR_T *)(RCC_BASE_ADDR + 0x40UL);
static volatile GPIOx_MODE_T   *const pGPIOB_MODER  = (volatile GPIOx_MODE_T *)(GPIOB_BASE_ADDR + 0x00UL);
static volatile GPIOx_MODE_T   *const pGPIOB_OSPEED = (volatile GPIOx_MODE_T *)(GPIOB_BASE_ADDR + 0x08UL);
static volatile uint32_t       *const pGPIOB_BSRR   = (volatile uint32_t *)(GPIOB_BASE_ADDR + 0x18UL);
static volatile GPIOx_AFRH_T   *const pGPIOB_AFRH   = (volatile GPIOx_AFRH_T *)(GPIOB_BASE_ADDR + 0x24UL);
static SPIx_T                  *const pSPI2         = (SPIx_T *)SPI2_BASE_ADDR;

/* Pin bit helpers on GPIOB */
#define PIN_DC   1U
#define PIN_RST  2U
#define PIN_CS   12U

static inline void pin_high(uint32_t pin) { *pGPIOB_BSRR = (1UL << pin); }
static inline void pin_low(uint32_t pin)  { *pGPIOB_BSRR = (1UL << (pin + 16U)); }

/* Quarter-wave sine table in Q14 (0..90 degrees, 1-degree resolution) */
typedef struct
{
	int16_t x;
	int16_t y;
} vec2_q14_t;

static const int16_t k_sin_q14[91] = {
	0, 286, 572, 857, 1143, 1428, 1713, 1997, 2280, 2563,
	2845, 3126, 3406, 3686, 3964, 4240, 4516, 4790, 5063, 5334,
	5604, 5872, 6138, 6402, 6664, 6924, 7182, 7438, 7692, 7943,
	8192, 8438, 8682, 8923, 9162, 9397, 9630, 9860, 10087, 10311,
	10531, 10749, 10963, 11174, 11381, 11585, 11786, 11982, 12176, 12365,
	12551, 12733, 12911, 13085, 13255, 13421, 13583, 13741, 13894, 14044,
	14189, 14330, 14466, 14598, 14726, 14849, 14968, 15082, 15191, 15296,
	15396, 15491, 15582, 15668, 15749, 15826, 15897, 15964, 16026, 16083,
	16135, 16182, 16225, 16262, 16294, 16322, 16344, 16362, 16374, 16382,
	16384
};

/**
 * @brief Unit vector in Q14 for angle deg (0..359) starting at 12 o'clock, clockwise.
 */
static vec2_q14_t vec_from_deg(int32_t deg)
{
	deg %= 360;
	if (deg < 0)
	{
		deg += 360;
	}

	vec2_q14_t v;
	if (deg < 90)
	{
		v.x =  k_sin_q14[deg];
		v.y = -k_sin_q14[90 - deg];
	}
	else if (deg < 180)
	{
		int32_t a = deg - 90;
		v.x =  k_sin_q14[90 - a];
		v.y =  k_sin_q14[a];
	}
	else if (deg < 270)
	{
		int32_t a = deg - 180;
		v.x = -k_sin_q14[a];
		v.y =  k_sin_q14[90 - a];
	}
	else
	{
		int32_t a = deg - 270;
		v.x = -k_sin_q14[90 - a];
		v.y = -k_sin_q14[a];
	}
	return v;
}

/**
 * @brief Exact millisecond delay using Cortex-M4 SysTick on 16 MHz HSI.
 */
static void delay_ms(uint32_t ms)
{
	volatile uint32_t *const pSYST_CSR = (volatile uint32_t *)SYST_CSR_ADDR;
	volatile uint32_t *const pSYST_RVR = (volatile uint32_t *)SYST_RVR_ADDR;
	volatile uint32_t *const pSYST_CVR = (volatile uint32_t *)SYST_CVR_ADDR;

	*pSYST_RVR = 16000U - 1U;
	*pSYST_CVR = 0U;
	*pSYST_CSR = (1U << 2) | (1U << 0);

	for (uint32_t i = 0U; i < ms; i++)
	{
		while ((*pSYST_CSR & (1U << 16)) == 0U)
		{
		}
	}
	*pSYST_CSR = 0U;
}

static inline void spi2_write_byte(uint8_t byte)
{
	while ((pSPI2->SR & (1U << 1)) == 0U)
	{
	}
	pSPI2->DR = byte;
}

static inline void spi2_wait_idle(void)
{
	while ((pSPI2->SR & (1U << 7)) != 0U)
	{
	}
}

static void ili9341_write_cmd(uint8_t cmd)
{
	pin_low(PIN_DC);
	pin_low(PIN_CS);
	spi2_write_byte(cmd);
	spi2_wait_idle();
	pin_high(PIN_CS);
}

static void ili9341_write_cmd_data(uint8_t cmd, const uint8_t *data, uint32_t len)
{
	pin_low(PIN_DC);
	pin_low(PIN_CS);
	spi2_write_byte(cmd);
	spi2_wait_idle();

	if (len > 0U)
	{
		pin_high(PIN_DC);
		for (uint32_t i = 0U; i < len; i++)
		{
			spi2_write_byte(data[i]);
		}
		spi2_wait_idle();
	}
	pin_high(PIN_CS);
}

static void ili9341_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
	pin_low(PIN_CS);

	pin_low(PIN_DC);
	spi2_write_byte(0x2AU);
	spi2_wait_idle();
	pin_high(PIN_DC);
	spi2_write_byte((uint8_t)(x0 >> 8));
	spi2_write_byte((uint8_t)(x0 & 0xFFU));
	spi2_write_byte((uint8_t)(x1 >> 8));
	spi2_write_byte((uint8_t)(x1 & 0xFFU));
	spi2_wait_idle();

	pin_low(PIN_DC);
	spi2_write_byte(0x2BU);
	spi2_wait_idle();
	pin_high(PIN_DC);
	spi2_write_byte((uint8_t)(y0 >> 8));
	spi2_write_byte((uint8_t)(y0 & 0xFFU));
	spi2_write_byte((uint8_t)(y1 >> 8));
	spi2_write_byte((uint8_t)(y1 & 0xFFU));
	spi2_wait_idle();

	pin_low(PIN_DC);
	spi2_write_byte(0x2CU);
	spi2_wait_idle();
	pin_high(PIN_DC);
}

static void ili9341_fill_rect(int32_t x, int32_t y, int32_t w, int32_t h, uint16_t color)
{
	if ((w <= 0) || (h <= 0))
	{
		return;
	}
	if ((x >= (int32_t)ILI9341_WIDTH) || (y >= (int32_t)ILI9341_HEIGHT))
	{
		return;
	}
	if (x < 0) { w += x; x = 0; }
	if (y < 0) { h += y; y = 0; }
	if ((x + w) > (int32_t)ILI9341_WIDTH)  { w = (int32_t)ILI9341_WIDTH - x; }
	if ((y + h) > (int32_t)ILI9341_HEIGHT) { h = (int32_t)ILI9341_HEIGHT - y; }
	if ((w <= 0) || (h <= 0))
	{
		return;
	}

	uint8_t hi = (uint8_t)(color >> 8);
	uint8_t lo = (uint8_t)(color & 0xFFU);
	uint32_t total = (uint32_t)w * (uint32_t)h;

	ili9341_set_window((uint16_t)x, (uint16_t)y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));
	for (uint32_t i = 0U; i < total; i++)
	{
		spi2_write_byte(hi);
		spi2_write_byte(lo);
	}
	spi2_wait_idle();
	pin_high(PIN_CS);
}

static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b)
{
	return (uint16_t)(((uint16_t)(r >> 3) << 11) |
	                  ((uint16_t)(g >> 2) << 5) |
	                  ((uint16_t)(b >> 3)));
}

static inline uint16_t blend_rgb565(uint16_t bg, uint16_t fg, uint8_t alpha)
{
	if (alpha == 0U)   { return bg; }
	if (alpha == 255U) { return fg; }

	uint32_t inv = 255U - (uint32_t)alpha;
	uint32_t r = (((fg >> 11) & 0x1FU) * alpha + ((bg >> 11) & 0x1FU) * inv + 127U) / 255U;
	uint32_t g = (((fg >> 5)  & 0x3FU) * alpha + ((bg >> 5)  & 0x3FU) * inv + 127U) / 255U;
	uint32_t b = ((fg & 0x1FU) * alpha + (bg & 0x1FU) * inv + 127U) / 255U;

	return (uint16_t)((r << 11) | (g << 5) | b);
}

/**
 * @brief Forward (clockwise) gradient across 0..359 deg: cyan -> emerald -> amber -> coral.
 */
static uint16_t arc_step_color_fwd(int32_t mag_deg)
{
	uint8_t r = 0U;
	uint8_t g = 0U;
	uint8_t b = 0U;

	if (mag_deg < 180)
	{
		uint32_t t = (uint32_t)mag_deg;
		r = 0U;
		g = (uint8_t)(224U + (31U * t) / 179U);
		b = (uint8_t)(255U - (127U * t) / 179U);
	}
	else if (mag_deg < 288)
	{
		uint32_t t = (uint32_t)(mag_deg - 180);
		r = (uint8_t)((255U * t) / 107U);
		g = (uint8_t)(255U - (71U * t) / 107U);
		b = (uint8_t)(128U - (128U * t) / 107U);
	}
	else
	{
		uint32_t t = (uint32_t)(mag_deg - 288);
		r = 255U;
		g = (uint8_t)(184U - (128U * t) / 71U);
		b = (uint8_t)((88U * t) / 71U);
	}

	return rgb565(r, g, b);
}

/**
 * @brief Reverse (counter-clockwise) gradient across 0..359 deg: sky-blue -> violet -> magenta.
 */
static uint16_t arc_step_color_rev(int32_t mag_deg)
{
	uint32_t t = (uint32_t)mag_deg;
	uint8_t r = (uint8_t)(64U + (191U * t) / 359U);
	uint8_t g = (uint8_t)(160U - (100U * t) / 359U);
	uint8_t b = (uint8_t)(255U - (75U * t) / 359U);
	return rgb565(r, g, b);
}

static void draw_aa_bitmap(int32_t x, int32_t y, int32_t w, int32_t h,
                           const uint8_t *packed_4bit, uint16_t fg, uint16_t bg)
{
	ili9341_set_window((uint16_t)x, (uint16_t)y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));

	int32_t total_bytes = (w * h) / 2;
	for (int32_t i = 0; i < total_bytes; i++)
	{
		uint8_t byte = packed_4bit[i];
		uint8_t a0 = (uint8_t)((byte >> 4) * 17U);
		uint8_t a1 = (uint8_t)((byte & 0x0FU) * 17U);

		uint16_t c0 = blend_rgb565(bg, fg, a0);
		uint16_t c1 = blend_rgb565(bg, fg, a1);

		spi2_write_byte((uint8_t)(c0 >> 8));
		spi2_write_byte((uint8_t)(c0 & 0xFFU));
		spi2_write_byte((uint8_t)(c1 >> 8));
		spi2_write_byte((uint8_t)(c1 & 0xFFU));
	}

	spi2_wait_idle();
	pin_high(PIN_CS);
}

static const aa_big_glyph_t *find_big_glyph(char ch)
{
	uint32_t count = sizeof(k_big_font) / sizeof(k_big_font[0]);
	for (uint32_t i = 0U; i < count; i++)
	{
		if (k_big_font[i].ch == ch)
		{
			return &k_big_font[i];
		}
	}
	return &k_big_font[0];
}

static const aa_glyph_t *find_sm_glyph(char ch)
{
	uint32_t count = sizeof(k_sm_font) / sizeof(k_sm_font[0]);
	for (uint32_t i = 0U; i < count; i++)
	{
		if (k_sm_font[i].ch == ch)
		{
			return &k_sm_font[i];
		}
	}
	return &k_sm_font[0];
}

static void draw_sm_text_centered_band(int32_t band_x0, int32_t band_x1, int32_t y,
                                       const char *str, uint16_t fg, uint16_t bg)
{
	int32_t total_w = 0;
	for (const char *p = str; *p != '\0'; p++)
	{
		total_w += (int32_t)find_sm_glyph(*p)->advance;
	}
	if (total_w <= 0)
	{
		return;
	}

	int32_t band_w = (band_x1 - band_x0) + 1;
	int32_t x_start = band_x0 + (band_w - total_w) / 2;
	if (x_start < band_x0)
	{
		x_start = band_x0;
	}

	if (x_start > band_x0)
	{
		ili9341_fill_rect(band_x0, y, x_start - band_x0, SM_FONT_H, bg);
	}

	int32_t x = x_start;
	for (const char *p = str; *p != '\0'; p++)
	{
		const aa_glyph_t *g = find_sm_glyph(*p);
		if (*p == ' ')
		{
			ili9341_fill_rect(x, y, (int32_t)g->advance, SM_FONT_H, bg);
		}
		else
		{
			draw_aa_bitmap(x, y, SM_FONT_W, SM_FONT_H, g->data, fg, bg);
		}
		x += (int32_t)g->advance;
	}

	/* Note: last glyph draws SM_FONT_W pixels, so clear remaining band after max x */
	int32_t drawn_end = x - (int32_t)find_sm_glyph(str[0])->advance;
	drawn_end = x + (SM_FONT_W - (int32_t)find_sm_glyph(*(str))->advance);
	(void)drawn_end;

	int32_t clear_x = x_start + total_w;
	if (clear_x <= band_x1)
	{
		ili9341_fill_rect(clear_x, y, (band_x1 + 1) - clear_x, SM_FONT_H, bg);
	}
}

static inline uint8_t ring_coverage(int32_t dx, int32_t dy)
{
	int32_t r2 = dx * dx + dy * dy;

	int32_t d_in = ((r2 - RING_R_IN_SQ) * 256) / (2 * RING_R_IN);
	if (d_in <= 0)
	{
		return 0U;
	}

	int32_t d_out = ((RING_R_OUT_SQ - r2) * 256) / (2 * RING_R_OUT);
	if (d_out <= 0)
	{
		return 0U;
	}

	int32_t a = (d_in < d_out) ? d_in : d_out;
	if (a > 255)
	{
		a = 255;
	}
	return (uint8_t)a;
}

static int32_t min4(int32_t a, int32_t b, int32_t c, int32_t d)
{
	int32_t m = (a < b) ? a : b;
	if (c < m) { m = c; }
	if (d < m) { m = d; }
	return m;
}

static int32_t max4(int32_t a, int32_t b, int32_t c, int32_t d)
{
	int32_t m = (a > b) ? a : b;
	if (c > m) { m = c; }
	if (d > m) { m = d; }
	return m;
}

static void draw_inner_accent_circle(int32_t radius, uint16_t color)
{
	int32_t r_sq = radius * radius;
	int32_t bound = radius + 1;

	for (int32_t dy = -bound; dy <= bound; dy++)
	{
		for (int32_t dx = -bound; dx <= bound; dx++)
		{
			int32_t dist_q8 = ((dx * dx + dy * dy) - r_sq) * 256 / (2 * radius);
			if (dist_q8 < 0) { dist_q8 = -dist_q8; }
			if (dist_q8 < 256)
			{
				uint8_t alpha = (uint8_t)(255 - dist_q8);
				uint16_t c = blend_rgb565(COLOR_BG, color, alpha);
				ili9341_set_window((uint16_t)(RING_CX + dx), (uint16_t)(RING_CY + dy),
				                   (uint16_t)(RING_CX + dx), (uint16_t)(RING_CY + dy));
				spi2_write_byte((uint8_t)(c >> 8));
				spi2_write_byte((uint8_t)(c & 0xFFU));
				spi2_wait_idle();
				pin_high(PIN_CS);
			}
		}
	}
}

static void draw_outer_ticks(void)
{
	for (int32_t deg = 0; deg < 360; deg += 18)
	{
		vec2_q14_t v = vec_from_deg(deg);
		uint8_t is_major = ((deg % 90) == 0) ? 1U : 0U;
		uint16_t col = is_major ? COLOR_TICK_MAJOR : COLOR_TICK_MINOR;
		int32_t r_start = RING_R_OUT + 4;
		int32_t r_end   = RING_R_OUT + (is_major ? 10 : 7);

		for (int32_t r = r_start; r <= r_end; r++)
		{
			int32_t px = RING_CX + (r * (int32_t)v.x + 8192 * ((v.x >= 0) ? 1 : -1)) / 16384;
			int32_t py = RING_CY + (r * (int32_t)v.y + 8192 * ((v.y >= 0) ? 1 : -1)) / 16384;
			ili9341_fill_rect(px, py, is_major ? 2 : 1, is_major ? 2 : 1, col);
		}
	}
}

static void draw_full_ring_track(uint16_t color)
{
	int32_t bound = RING_R_OUT + 1;

	for (int32_t dy = -bound; dy <= bound; dy++)
	{
		int32_t dx = -bound;
		while (dx <= bound)
		{
			while ((dx <= bound) && (ring_coverage(dx, dy) == 0U))
			{
				dx++;
			}
			if (dx > bound)
			{
				break;
			}

			int32_t run_start = dx;
			while ((dx <= bound) && (ring_coverage(dx, dy) > 0U))
			{
				dx++;
			}
			int32_t run_end = dx - 1;

			ili9341_set_window((uint16_t)(RING_CX + run_start), (uint16_t)(RING_CY + dy),
			                   (uint16_t)(RING_CX + run_end), (uint16_t)(RING_CY + dy));
			for (int32_t rx = run_start; rx <= run_end; rx++)
			{
				uint8_t a = ring_coverage(rx, dy);
				uint16_t c = blend_rgb565(COLOR_BG, color, a);
				spi2_write_byte((uint8_t)(c >> 8));
				spi2_write_byte((uint8_t)(c & 0xFFU));
			}
			spi2_wait_idle();
			pin_high(PIN_CS);
		}
	}
}

/**
 * @brief Draw a single 1-degree anti-aliased slice of the circular loading ring.
 */
static void draw_ring_deg(int32_t deg, uint16_t color)
{
	if ((deg < 0) || (deg >= 360))
	{
		return;
	}

	vec2_q14_t v1 = vec_from_deg(deg);
	vec2_q14_t v2 = vec_from_deg(deg + 1);

	int32_t x1 = (RING_R_IN  * (int32_t)v1.x) / 16384;
	int32_t y1 = (RING_R_IN  * (int32_t)v1.y) / 16384;
	int32_t x2 = (RING_R_OUT * (int32_t)v1.x) / 16384;
	int32_t y2 = (RING_R_OUT * (int32_t)v1.y) / 16384;
	int32_t x3 = (RING_R_IN  * (int32_t)v2.x) / 16384;
	int32_t y3 = (RING_R_IN  * (int32_t)v2.y) / 16384;
	int32_t x4 = (RING_R_OUT * (int32_t)v2.x) / 16384;
	int32_t y4 = (RING_R_OUT * (int32_t)v2.y) / 16384;

	int32_t dx_min = min4(x1, x2, x3, x4) - 2;
	int32_t dx_max = max4(x1, x2, x3, x4) + 2;
	int32_t dy_min = min4(y1, y2, y3, y4) - 2;
	int32_t dy_max = max4(y1, y2, y3, y4) + 2;

	int32_t bound = RING_R_OUT + 1;
	if (dx_min < -bound) { dx_min = -bound; }
	if (dx_max >  bound) { dx_max =  bound; }
	if (dy_min < -bound) { dy_min = -bound; }
	if (dy_max >  bound) { dy_max =  bound; }

	uint8_t row_alpha[48];
	int32_t row_w = (dx_max - dx_min) + 1;
	if (row_w > (int32_t)sizeof(row_alpha))
	{
		return;
	}

	for (int32_t dy = dy_min; dy <= dy_max; dy++)
	{
		int32_t first = 0;
		int32_t last = 0;
		uint8_t has_pixels = 0U;

		for (int32_t dx = dx_min; dx <= dx_max; dx++)
		{
			uint8_t a = ring_coverage(dx, dy);
			if (a > 0U)
			{
				int32_t c1 = (int32_t)v1.x * dy - (int32_t)v1.y * dx;
				int32_t c2 = dx * (int32_t)v2.y - dy * (int32_t)v2.x;
				if ((c1 >= 0) && (c2 > 0))
				{
					row_alpha[dx - dx_min] = a;
					if (has_pixels == 0U)
					{
						first = dx;
						has_pixels = 1U;
					}
					last = dx;
					continue;
				}
			}
			row_alpha[dx - dx_min] = 0U;
		}

		if (has_pixels != 0U)
		{
			ili9341_set_window((uint16_t)(RING_CX + first), (uint16_t)(RING_CY + dy),
			                   (uint16_t)(RING_CX + last), (uint16_t)(RING_CY + dy));
			for (int32_t rx = first; rx <= last; rx++)
			{
				uint8_t a = row_alpha[rx - dx_min];
				uint16_t px_col = blend_rgb565(COLOR_BG, color, a);
				spi2_write_byte((uint8_t)(px_col >> 8));
				spi2_write_byte((uint8_t)(px_col & 0xFFU));
			}
			spi2_wait_idle();
			pin_high(PIN_CS);
		}
	}
}

/**
 * @brief Draw signed speed in tenths (e.g. "0.0", "12.4", "-5.8") inside center box.
 */
static void draw_center_speed(int32_t speed_tenths)
{
	char buf[8];
	int32_t idx = 0;

	if (speed_tenths < 0)
	{
		buf[idx++] = '-';
	}

	uint32_t abs_t = (speed_tenths < 0) ? (uint32_t)(-speed_tenths) : (uint32_t)speed_tenths;
	if (abs_t < 1000U)
	{
		uint32_t whole = abs_t / 10U;
		uint32_t frac  = abs_t % 10U;
		if (whole >= 10U)
		{
			buf[idx++] = (char)('0' + (whole / 10U));
		}
		buf[idx++] = (char)('0' + (whole % 10U));
		buf[idx++] = '.';
		buf[idx++] = (char)('0' + frac);
	}
	else
	{
		uint32_t whole = (abs_t + 5U) / 10U;
		if (whole > 999U)
		{
			whole = 999U;
		}
		buf[idx++] = (char)('0' + (whole / 100U));
		buf[idx++] = (char)('0' + ((whole / 10U) % 10U));
		buf[idx++] = (char)('0' + (whole % 10U));
	}
	buf[idx] = '\0';

	int32_t total_w = 0;
	for (int32_t i = 0; i < idx; i++)
	{
		total_w += (int32_t)find_big_glyph(buf[i])->advance;
	}

	int32_t x_start = RING_CX - (total_w / 2);
	if (x_start < VALUE_BOX_X0)
	{
		x_start = VALUE_BOX_X0;
	}

	if (x_start > VALUE_BOX_X0)
	{
		ili9341_fill_rect(VALUE_BOX_X0, VALUE_BOX_Y, x_start - VALUE_BOX_X0, BIG_FONT_H, COLOR_BG);
	}

	int32_t x = x_start;
	for (int32_t i = 0; i < idx; i++)
	{
		const aa_big_glyph_t *g = find_big_glyph(buf[i]);
		draw_aa_bitmap(x, VALUE_BOX_Y, (int32_t)g->width, BIG_FONT_H, g->data, COLOR_WHITE, COLOR_BG);
		x += (int32_t)g->advance;
	}

	if (x <= VALUE_BOX_X1)
	{
		ili9341_fill_rect(x, VALUE_BOX_Y, (VALUE_BOX_X1 + 1) - x, BIG_FONT_H, COLOR_BG);
	}
}

/**
 * @brief Draw signed distance in centimeters (e.g. "DIST: 1.24 M") in footer band.
 */
static void draw_footer_distance(int32_t dist_cm)
{
	char buf[20];
	int32_t idx = 0;

	buf[idx++] = 'D';
	buf[idx++] = 'I';
	buf[idx++] = 'S';
	buf[idx++] = 'T';
	buf[idx++] = ':';
	buf[idx++] = ' ';

	if (dist_cm < 0)
	{
		buf[idx++] = '-';
	}

	uint32_t abs_cm = (dist_cm < 0) ? (uint32_t)(-dist_cm) : (uint32_t)dist_cm;
	uint32_t meters = abs_cm / 100U;
	uint32_t cm     = abs_cm % 100U;

	if (meters >= 100U)
	{
		meters = 99U;
		cm = 99U;
	}
	if (meters >= 10U)
	{
		buf[idx++] = (char)('0' + (meters / 10U));
	}
	buf[idx++] = (char)('0' + (meters % 10U));
	buf[idx++] = '.';
	buf[idx++] = (char)('0' + (cm / 10U));
	buf[idx++] = (char)('0' + (cm % 10U));
	buf[idx++] = ' ';
	buf[idx++] = 'M';
	buf[idx] = '\0';

	draw_sm_text_centered_band(FOOTER_BOX_X0, FOOTER_BOX_X1, FOOTER_BOX_Y, buf, COLOR_MUTED, COLOR_BG);
}

static int32_t round_float_to_int(float v)
{
	return (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
}

void ili9341_init(void)
{
	pRCC_AHB1ENR->gpiob_en = 1U;
	pRCC_APB1ENR->spi2_en = 1U;

	pGPIOB_MODER->pin_1 = 1U;
	pGPIOB_MODER->pin_2 = 1U;
	pGPIOB_MODER->pin_12 = 1U;
	pGPIOB_OSPEED->pin_1 = 3U;
	pGPIOB_OSPEED->pin_2 = 3U;
	pGPIOB_OSPEED->pin_12 = 3U;

	pin_high(PIN_CS);
	pin_high(PIN_DC);
	pin_high(PIN_RST);

	pGPIOB_MODER->pin_13 = 2U;
	pGPIOB_MODER->pin_15 = 2U;
	pGPIOB_OSPEED->pin_13 = 3U;
	pGPIOB_OSPEED->pin_15 = 3U;
	pGPIOB_AFRH->pin_13 = 5U;
	pGPIOB_AFRH->pin_15 = 5U;

	pSPI2->CR1 = 0U;
	pSPI2->CR2 = 0U;
	pSPI2->CR1 = (1U << 9) | (1U << 8) | (1U << 6) | (1U << 2);

	pin_high(PIN_RST);
	delay_ms(5U);
	pin_low(PIN_RST);
	delay_ms(20U);
	pin_high(PIN_RST);
	delay_ms(150U);

	ili9341_write_cmd(0x01U);
	delay_ms(120U);

	static const uint8_t d_cf[] = {0x00U, 0xC1U, 0x30U};
	static const uint8_t d_ed[] = {0x64U, 0x03U, 0x12U, 0x81U};
	static const uint8_t d_e8[] = {0x85U, 0x00U, 0x78U};
	static const uint8_t d_cb[] = {0x39U, 0x2CU, 0x00U, 0x34U, 0x02U};
	static const uint8_t d_f7[] = {0x20U};
	static const uint8_t d_ea[] = {0x00U, 0x00U};
	static const uint8_t d_c0[] = {0x23U};
	static const uint8_t d_c1[] = {0x10U};
	static const uint8_t d_c5[] = {0x3EU, 0x28U};
	static const uint8_t d_c7[] = {0x86U};
	static const uint8_t d_36[] = {0x48U};
	static const uint8_t d_3a[] = {0x55U};
	static const uint8_t d_b1[] = {0x00U, 0x18U};
	static const uint8_t d_b6[] = {0x08U, 0x82U, 0x27U};
	static const uint8_t d_f2[] = {0x00U};
	static const uint8_t d_26[] = {0x01U};
	static const uint8_t d_e0[] = {0x0FU, 0x31U, 0x2BU, 0x0CU, 0x0EU, 0x08U, 0x4EU, 0xF1U,
	                               0x37U, 0x07U, 0x10U, 0x03U, 0x0EU, 0x09U, 0x00U};
	static const uint8_t d_e1[] = {0x00U, 0x0EU, 0x14U, 0x03U, 0x11U, 0x07U, 0x31U, 0xC1U,
	                               0x48U, 0x08U, 0x0FU, 0x0CU, 0x31U, 0x36U, 0x0FU};

	ili9341_write_cmd_data(0xCFU, d_cf, sizeof(d_cf));
	ili9341_write_cmd_data(0xEDU, d_ed, sizeof(d_ed));
	ili9341_write_cmd_data(0xE8U, d_e8, sizeof(d_e8));
	ili9341_write_cmd_data(0xCBU, d_cb, sizeof(d_cb));
	ili9341_write_cmd_data(0xF7U, d_f7, sizeof(d_f7));
	ili9341_write_cmd_data(0xEAU, d_ea, sizeof(d_ea));
	ili9341_write_cmd_data(0xC0U, d_c0, sizeof(d_c0));
	ili9341_write_cmd_data(0xC1U, d_c1, sizeof(d_c1));
	ili9341_write_cmd_data(0xC5U, d_c5, sizeof(d_c5));
	ili9341_write_cmd_data(0xC7U, d_c7, sizeof(d_c7));
	ili9341_write_cmd_data(0x36U, d_36, sizeof(d_36));
	ili9341_write_cmd_data(0x3AU, d_3a, sizeof(d_3a));
	ili9341_write_cmd_data(0xB1U, d_b1, sizeof(d_b1));
	ili9341_write_cmd_data(0xB6U, d_b6, sizeof(d_b6));
	ili9341_write_cmd_data(0xF2U, d_f2, sizeof(d_f2));
	ili9341_write_cmd_data(0x26U, d_26, sizeof(d_26));
	ili9341_write_cmd_data(0xE0U, d_e0, sizeof(d_e0));
	ili9341_write_cmd_data(0xE1U, d_e1, sizeof(d_e1));

	ili9341_write_cmd(0x11U);
	delay_ms(120U);
	ili9341_write_cmd(0x29U);
	delay_ms(20U);
}

static void draw_signed_ring_range(int32_t from_deg, int32_t to_deg, uint8_t erase)
{
	/* Both endpoints must share the same sign (0 allowed on either end) */
	if ((from_deg >= 0) && (to_deg >= 0))
	{
		int32_t lo = (from_deg < to_deg) ? from_deg : to_deg;
		int32_t hi = (from_deg > to_deg) ? from_deg : to_deg;
		for (int32_t d = lo; d < hi; d++)
		{
			draw_ring_deg(d, erase ? COLOR_TRACK : arc_step_color_fwd(d));
		}
	}
	else if ((from_deg <= 0) && (to_deg <= 0))
	{
		int32_t mag_a = -from_deg;
		int32_t mag_b = -to_deg;
		int32_t lo = (mag_a < mag_b) ? mag_a : mag_b;
		int32_t hi = (mag_a > mag_b) ? mag_a : mag_b;
		for (int32_t m = lo; m < hi; m++)
		{
			int32_t deg = 359 - m;
			draw_ring_deg(deg, erase ? COLOR_TRACK : arc_step_color_rev(m));
		}
	}
}

void ili9341_draw_static_ui(void)
{
	ili9341_fill_rect(0, 0, (int32_t)ILI9341_WIDTH, (int32_t)ILI9341_HEIGHT, COLOR_BG);

	draw_sm_text_centered_band(10, 229, 18, "WHEEL SPEED", COLOR_TEXT_HEAD, COLOR_BG);
	ili9341_fill_rect(32, 38, 176, 1, COLOR_TRACK);

	draw_outer_ticks();
	draw_inner_accent_circle(65, COLOR_INNER_RING);
	draw_full_ring_track(COLOR_TRACK);

	draw_center_speed(0);
	draw_sm_text_centered_band(70, 169, 188, "M/MIN", COLOR_MUTED, COLOR_BG);
	draw_footer_distance(0);
}

void ili9341_update_speed_ui(float speed_m_min, float distance_m)
{
	static int32_t s_prev_ring_deg = 0;
	static int32_t s_prev_speed_tenths = 0;
	static int32_t s_prev_dist_cm = 0;

	float ratio = speed_m_min / SPEED_MAX_M_MIN;
	if (ratio >  1.0f) { ratio =  1.0f; }
	if (ratio < -1.0f) { ratio = -1.0f; }
	int32_t new_deg = round_float_to_int(ratio * 360.0f);

	if (new_deg != s_prev_ring_deg)
	{
		if ((s_prev_ring_deg > 0) && (new_deg < 0))
		{
			draw_signed_ring_range(0, s_prev_ring_deg, 1U);
			draw_signed_ring_range(0, new_deg, 0U);
		}
		else if ((s_prev_ring_deg < 0) && (new_deg > 0))
		{
			draw_signed_ring_range(s_prev_ring_deg, 0, 1U);
			draw_signed_ring_range(0, new_deg, 0U);
		}
		else if ((new_deg >= 0) && (s_prev_ring_deg >= 0))
		{
			uint8_t erase = (new_deg < s_prev_ring_deg) ? 1U : 0U;
			draw_signed_ring_range(s_prev_ring_deg, new_deg, erase);
		}
		else
		{
			uint8_t erase = (new_deg > s_prev_ring_deg) ? 1U : 0U;
			draw_signed_ring_range(s_prev_ring_deg, new_deg, erase);
		}
		s_prev_ring_deg = new_deg;
	}

	int32_t speed_tenths = round_float_to_int(speed_m_min * 10.0f);
	if (speed_tenths != s_prev_speed_tenths)
	{
		draw_center_speed(speed_tenths);
		s_prev_speed_tenths = speed_tenths;
	}

	int32_t dist_cm = round_float_to_int(distance_m * 100.0f);
	if (dist_cm != s_prev_dist_cm)
	{
		draw_footer_distance(dist_cm);
		s_prev_dist_cm = dist_cm;
	}
}
