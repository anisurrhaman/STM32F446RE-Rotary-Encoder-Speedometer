/*
 * ili9488.c
 *
 * Bare-metal SPI2 driver (18-bit RGB666) and anti-aliased circular speedometer UI (m/min)
 * for 3.5" 320x480 ILI9488 TFT.
 *
 * Wiring (NUCLEO-F446RE):
 *   PB13 -> SCK  (SPI2_SCK, AF5)
 *   PB15 -> MOSI (SPI2_MOSI, AF5)
 *   PB12 -> CS   (GPIO output)
 *   PB1  -> DC   (GPIO output)
 *   PB2  -> RST  (GPIO output)
 */

#include "ili9488.h"
#include "ili9488_fonts.h"
#include "main.h"

/* 24-bit RGB colors (transmitted as 18-bit RGB666 for 4-wire SPI ILI9488) */
#define COLOR_BG          0x000000UL  /* True black for high contrast */
#define COLOR_TRACK       0x20242CUL  /* Subtle dark slate empty ring */
#define COLOR_INNER_RING  0x181C22UL  /* Subtle inner accent circle */
#define COLOR_TICK_MAJOR  0x848A94UL  /* Major dial ticks (0, 25, 50, 75) */
#define COLOR_TICK_MINOR  0x383E46UL  /* Minor dial ticks (every 5%) */
#define COLOR_WHITE       0xFFFFFFUL  /* Pure white value text */
#define COLOR_TEXT_HEAD   0xDCE0E8UL  /* Crisp silver-white header */
#define COLOR_MUTED       0x88909CUL  /* Muted silver subtitle */

#define COLOR_CYAN        0x38E4FFUL  /* Crisp cyan for pulse count readout */

/* Circular progress ring geometry for 320x480 */
#define RING_CX           160
#define RING_CY           212
#define RING_R_IN         94
#define RING_R_OUT        122
#define RING_R_IN_SQ      (RING_R_IN * RING_R_IN)
#define RING_R_OUT_SQ     (RING_R_OUT * RING_R_OUT)
#define INNER_CIRCLE_R    86

/* Center speed bounding box (fits up to "-50.0" inside R=86 inner circle) */
#define VALUE_BOX_X0      76
#define VALUE_BOX_X1      243
#define VALUE_BOX_Y       182

/* Bottom parameter rows (Pulses + Distance) */
#define PULSE_BOX_X0      132
#define PULSE_BOX_X1      296
#define PULSE_BOX_Y       382

#define DIST_BOX_X0       100
#define DIST_BOX_X1       296
#define DIST_BOX_Y        426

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
 * @brief Exact millisecond delay using Cortex-M4 SysTick on SYSCLK_HZ.
 */
static void delay_ms(uint32_t ms)
{
	volatile uint32_t *const pSYST_CSR = (volatile uint32_t *)SYST_CSR_ADDR;
	volatile uint32_t *const pSYST_RVR = (volatile uint32_t *)SYST_RVR_ADDR;
	volatile uint32_t *const pSYST_CVR = (volatile uint32_t *)SYST_CVR_ADDR;

	*pSYST_RVR = (SYSCLK_HZ / 1000U) - 1U;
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

static inline void spi2_write_rgb666(uint32_t rgb)
{
	spi2_write_byte((uint8_t)((rgb >> 16) & 0xFCU));
	spi2_write_byte((uint8_t)((rgb >> 8)  & 0xFCU));
	spi2_write_byte((uint8_t)(rgb         & 0xFCU));
}

static void ili9488_write_cmd(uint8_t cmd)
{
	pin_low(PIN_DC);
	pin_low(PIN_CS);
	spi2_write_byte(cmd);
	spi2_wait_idle();
	pin_high(PIN_CS);
}

static void ili9488_write_cmd_data(uint8_t cmd, const uint8_t *data, uint32_t len)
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

static void ili9488_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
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

static void ili9488_fill_rect(int32_t x, int32_t y, int32_t w, int32_t h, uint32_t rgb)
{
	if ((w <= 0) || (h <= 0))
	{
		return;
	}
	if ((x >= (int32_t)ILI9488_WIDTH) || (y >= (int32_t)ILI9488_HEIGHT))
	{
		return;
	}
	if (x < 0) { w += x; x = 0; }
	if (y < 0) { h += y; y = 0; }
	if ((x + w) > (int32_t)ILI9488_WIDTH)  { w = (int32_t)ILI9488_WIDTH - x; }
	if ((y + h) > (int32_t)ILI9488_HEIGHT) { h = (int32_t)ILI9488_HEIGHT - y; }
	if ((w <= 0) || (h <= 0))
	{
		return;
	}

	uint8_t r = (uint8_t)((rgb >> 16) & 0xFCU);
	uint8_t g = (uint8_t)((rgb >> 8)  & 0xFCU);
	uint8_t b = (uint8_t)(rgb         & 0xFCU);
	uint32_t total = (uint32_t)w * (uint32_t)h;

	ili9488_set_window((uint16_t)x, (uint16_t)y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));
	for (uint32_t i = 0U; i < total; i++)
	{
		spi2_write_byte(r);
		spi2_write_byte(g);
		spi2_write_byte(b);
	}
	spi2_wait_idle();
	pin_high(PIN_CS);
}

static inline uint32_t rgb888(uint8_t r, uint8_t g, uint8_t b)
{
	return ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
}

static inline uint32_t blend_rgb(uint32_t bg, uint32_t fg, uint8_t alpha)
{
	if (alpha == 0U)   { return bg; }
	if (alpha == 255U) { return fg; }

	uint32_t inv = 255U - (uint32_t)alpha;
	uint32_t sr = ((fg >> 16) & 0xFFU) * alpha + ((bg >> 16) & 0xFFU) * inv + 127U;
	uint32_t sg = ((fg >> 8)  & 0xFFU) * alpha + ((bg >> 8)  & 0xFFU) * inv + 127U;
	uint32_t sb = (fg & 0xFFU) * alpha + (bg & 0xFFU) * inv + 127U;

	uint32_t r = (sr + 1U + ((sr + 1U) >> 8)) >> 8;
	uint32_t g = (sg + 1U + ((sg + 1U) >> 8)) >> 8;
	uint32_t b = (sb + 1U + ((sb + 1U) >> 8)) >> 8;

	return (r << 16) | (g << 8) | b;
}

static uint32_t arc_step_color_fwd(int32_t mag_deg)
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

	return rgb888(r, g, b);
}

static uint32_t arc_step_color_rev(int32_t mag_deg)
{
	uint32_t t = (uint32_t)mag_deg;
	uint8_t r = (uint8_t)(64U + (191U * t) / 359U);
	uint8_t g = (uint8_t)(160U - (100U * t) / 359U);
	uint8_t b = (uint8_t)(255U - (75U * t) / 359U);
	return rgb888(r, g, b);
}

typedef struct
{
	uint8_t r[16];
	uint8_t g[16];
	uint8_t b[16];
	uint32_t fg;
	uint32_t bg;
	uint8_t valid;
} aa_lut_cache_t;

static aa_lut_cache_t s_aa_lut = {0};

static const aa_lut_cache_t *get_aa_lut(uint32_t fg, uint32_t bg)
{
	if ((s_aa_lut.valid == 0U) || (s_aa_lut.fg != fg) || (s_aa_lut.bg != bg))
	{
		for (uint32_t i = 0U; i < 16U; i++)
		{
			uint32_t c = blend_rgb(bg, fg, (uint8_t)(i * 17U));
			s_aa_lut.r[i] = (uint8_t)((c >> 16) & 0xFCU);
			s_aa_lut.g[i] = (uint8_t)((c >> 8)  & 0xFCU);
			s_aa_lut.b[i] = (uint8_t)(c         & 0xFCU);
		}
		s_aa_lut.fg = fg;
		s_aa_lut.bg = bg;
		s_aa_lut.valid = 1U;
	}
	return &s_aa_lut;
}

static void draw_aa_bitmap(int32_t x, int32_t y, int32_t w, int32_t h,
                           const uint8_t *packed_4bit, uint32_t fg, uint32_t bg)
{
	const aa_lut_cache_t *lut = get_aa_lut(fg, bg);
	ili9488_set_window((uint16_t)x, (uint16_t)y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));

	int32_t total_bytes = (w * h) / 2;
	for (int32_t i = 0; i < total_bytes; i++)
	{
		uint8_t byte = packed_4bit[i];
		uint8_t i0 = (uint8_t)(byte >> 4);
		uint8_t i1 = (uint8_t)(byte & 0x0FU);

		spi2_write_byte(lut->r[i0]);
		spi2_write_byte(lut->g[i0]);
		spi2_write_byte(lut->b[i0]);
		spi2_write_byte(lut->r[i1]);
		spi2_write_byte(lut->g[i1]);
		spi2_write_byte(lut->b[i1]);
	}

	spi2_wait_idle();
	pin_high(PIN_CS);
}

static void draw_aa_sm_glyph(int32_t x, int32_t y, const aa_glyph_t *g, uint32_t fg, uint32_t bg)
{
	int32_t adv = (int32_t)g->advance;
	if (adv <= 0)
	{
		return;
	}
	if (adv > SM_FONT_W)
	{
		adv = SM_FONT_W;
	}

	const aa_lut_cache_t *lut = get_aa_lut(fg, bg);
	ili9488_set_window((uint16_t)x, (uint16_t)y, (uint16_t)(x + adv - 1), (uint16_t)(y + SM_FONT_H - 1));

	const int32_t row_bytes = SM_FONT_W / 2;
	for (int32_t row = 0; row < SM_FONT_H; row++)
	{
		const uint8_t *row_ptr = &g->data[row * row_bytes];
		for (int32_t col = 0; col < adv; col++)
		{
			uint8_t byte = row_ptr[col >> 1];
			uint8_t idx = ((col & 1) == 0) ? (uint8_t)(byte >> 4) : (uint8_t)(byte & 0x0FU);
			spi2_write_byte(lut->r[idx]);
			spi2_write_byte(lut->g[idx]);
			spi2_write_byte(lut->b[idx]);
		}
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
                                       const char *str, uint32_t fg, uint32_t bg)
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
		ili9488_fill_rect(band_x0, y, x_start - band_x0, SM_FONT_H, bg);
	}

	int32_t x = x_start;
	for (const char *p = str; *p != '\0'; p++)
	{
		const aa_glyph_t *g = find_sm_glyph(*p);
		if (*p == ' ')
		{
			ili9488_fill_rect(x, y, (int32_t)g->advance, SM_FONT_H, bg);
		}
		else
		{
			draw_aa_sm_glyph(x, y, g, fg, bg);
		}
		x += (int32_t)g->advance;
	}

	int32_t clear_x = x_start + total_w;
	if (clear_x <= band_x1)
	{
		ili9488_fill_rect(clear_x, y, (band_x1 + 1) - clear_x, SM_FONT_H, bg);
	}
}

static void draw_sm_text_left(int32_t x_start, int32_t y, const char *str, uint32_t fg, uint32_t bg)
{
	int32_t x = x_start;
	for (const char *p = str; *p != '\0'; p++)
	{
		const aa_glyph_t *g = find_sm_glyph(*p);
		if (*p == ' ')
		{
			ili9488_fill_rect(x, y, (int32_t)g->advance, SM_FONT_H, bg);
		}
		else
		{
			draw_aa_sm_glyph(x, y, g, fg, bg);
		}
		x += (int32_t)g->advance;
	}
}

typedef struct
{
	char    str[16];
	int16_t x_pos[16];
	int32_t len;
	int32_t min_x;
	uint8_t valid;
} sm_text_cache_t;

static void draw_sm_text_right_diff(int32_t band_x0, int32_t band_x1, int32_t y,
                                    const char *str, uint32_t fg, uint32_t bg,
                                    sm_text_cache_t *cache)
{
	int32_t len = 0;
	int32_t total_w = 0;
	while ((str[len] != '\0') && (len < 15))
	{
		total_w += (int32_t)find_sm_glyph(str[len])->advance;
		len++;
	}
	if (len <= 0)
	{
		return;
	}

	int32_t x_start = (band_x1 + 1) - total_w;
	if (x_start < band_x0)
	{
		x_start = band_x0;
	}

	int16_t new_x[16];
	int32_t x = x_start;
	for (int32_t i = 0; i < len; i++)
	{
		new_x[i] = (int16_t)x;
		x += (int32_t)find_sm_glyph(str[i])->advance;
	}

	if (cache->valid == 0U)
	{
		if (x_start > band_x0)
		{
			ili9488_fill_rect(band_x0, y, x_start - band_x0, SM_FONT_H, bg);
		}
	}
	else if (x_start > cache->min_x)
	{
		ili9488_fill_rect(cache->min_x, y, x_start - cache->min_x, SM_FONT_H, bg);
	}

	for (int32_t i = 0; i < len; i++)
	{
		uint8_t unchanged = 0U;
		if (cache->valid != 0U)
		{
			for (int32_t j = 0; j < cache->len; j++)
			{
				if ((cache->x_pos[j] == new_x[i]) && (cache->str[j] == str[i]))
				{
					unchanged = 1U;
					break;
				}
			}
		}

		if (unchanged == 0U)
		{
			const aa_glyph_t *g = find_sm_glyph(str[i]);
			if (str[i] == ' ')
			{
				ili9488_fill_rect((int32_t)new_x[i], y, (int32_t)g->advance, SM_FONT_H, bg);
			}
			else
			{
				draw_aa_sm_glyph((int32_t)new_x[i], y, g, fg, bg);
			}
		}
	}

	for (int32_t i = 0; i < len; i++)
	{
		cache->str[i]   = str[i];
		cache->x_pos[i] = new_x[i];
	}
	cache->str[len] = '\0';
	cache->len      = len;
	cache->min_x    = x_start;
	cache->valid    = 1U;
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

static void draw_inner_accent_circle(int32_t radius, uint32_t color)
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
				uint32_t c = blend_rgb(COLOR_BG, color, alpha);
				ili9488_set_window((uint16_t)(RING_CX + dx), (uint16_t)(RING_CY + dy),
				                   (uint16_t)(RING_CX + dx), (uint16_t)(RING_CY + dy));
				spi2_write_rgb666(c);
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
		uint32_t col = is_major ? COLOR_TICK_MAJOR : COLOR_TICK_MINOR;
		int32_t r_start = RING_R_OUT + 6;
		int32_t r_end   = RING_R_OUT + (is_major ? 15 : 10);

		for (int32_t r = r_start; r <= r_end; r++)
		{
			int32_t px = RING_CX + (r * (int32_t)v.x + 8192 * ((v.x >= 0) ? 1 : -1)) / 16384;
			int32_t py = RING_CY + (r * (int32_t)v.y + 8192 * ((v.y >= 0) ? 1 : -1)) / 16384;
			ili9488_fill_rect(px, py, is_major ? 2 : 1, is_major ? 2 : 1, col);
		}
	}
}

static void draw_full_ring_track(uint32_t color)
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

			ili9488_set_window((uint16_t)(RING_CX + run_start), (uint16_t)(RING_CY + dy),
			                   (uint16_t)(RING_CX + run_end), (uint16_t)(RING_CY + dy));
			for (int32_t rx = run_start; rx <= run_end; rx++)
			{
				uint8_t a = ring_coverage(rx, dy);
				spi2_write_rgb666(blend_rgb(COLOR_BG, color, a));
			}
			spi2_wait_idle();
			pin_high(PIN_CS);
		}
	}
}

static void draw_ring_deg(int32_t deg, uint32_t color)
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

	uint8_t row_alpha[64];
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
			ili9488_set_window((uint16_t)(RING_CX + first), (uint16_t)(RING_CY + dy),
			                   (uint16_t)(RING_CX + last), (uint16_t)(RING_CY + dy));
			for (int32_t rx = first; rx <= last; rx++)
			{
				uint8_t a = row_alpha[rx - dx_min];
				spi2_write_rgb666(blend_rgb(COLOR_BG, color, a));
			}
			spi2_wait_idle();
			pin_high(PIN_CS);
		}
	}
}

static sm_text_cache_t s_pulse_cache = {0};
static sm_text_cache_t s_dist_cache  = {0};

typedef struct
{
	char    str[8];
	int16_t x_pos[8];
	int32_t len;
	int32_t x0;
	int32_t x1;
	uint8_t valid;
} big_text_cache_t;

static big_text_cache_t s_speed_cache = {0};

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

	int16_t new_x[8];
	int32_t x = x_start;
	for (int32_t i = 0; i < idx; i++)
	{
		new_x[i] = (int16_t)x;
		x += (int32_t)find_big_glyph(buf[i])->advance;
	}
	int32_t x_end = x - 1;

	if (s_speed_cache.valid == 0U)
	{
		if (x_start > VALUE_BOX_X0)
		{
			ili9488_fill_rect(VALUE_BOX_X0, VALUE_BOX_Y, x_start - VALUE_BOX_X0, BIG_FONT_H, COLOR_BG);
		}
		if (x <= VALUE_BOX_X1)
		{
			ili9488_fill_rect(x, VALUE_BOX_Y, (VALUE_BOX_X1 + 1) - x, BIG_FONT_H, COLOR_BG);
		}
	}
	else
	{
		if (x_start > s_speed_cache.x0)
		{
			ili9488_fill_rect(s_speed_cache.x0, VALUE_BOX_Y, x_start - s_speed_cache.x0, BIG_FONT_H, COLOR_BG);
		}
		if (x_end < s_speed_cache.x1)
		{
			ili9488_fill_rect(x_end + 1, VALUE_BOX_Y, s_speed_cache.x1 - x_end, BIG_FONT_H, COLOR_BG);
		}
	}

	for (int32_t i = 0; i < idx; i++)
	{
		const aa_big_glyph_t *g = find_big_glyph(buf[i]);
		uint8_t unchanged = 0U;
		if (s_speed_cache.valid != 0U)
		{
			for (int32_t j = 0; j < s_speed_cache.len; j++)
			{
				if ((s_speed_cache.x_pos[j] == new_x[i]) && (s_speed_cache.str[j] == buf[i]))
				{
					unchanged = 1U;
					break;
				}
			}
		}
		if (unchanged == 0U)
		{
			draw_aa_bitmap((int32_t)new_x[i], VALUE_BOX_Y, (int32_t)g->width, BIG_FONT_H, g->data,
			               COLOR_WHITE, COLOR_BG);
		}
	}

	for (int32_t i = 0; i < idx; i++)
	{
		s_speed_cache.str[i]   = buf[i];
		s_speed_cache.x_pos[i] = new_x[i];
	}
	s_speed_cache.str[idx] = '\0';
	s_speed_cache.len      = idx;
	s_speed_cache.x0       = x_start;
	s_speed_cache.x1       = x_end;
	s_speed_cache.valid    = 1U;
}

static void draw_pulse_count(int32_t pulse_count)
{
	char buf[16];
	char rev[12];
	int32_t idx = 0;

	if (pulse_count < 0)
	{
		buf[idx++] = '-';
	}

	uint32_t abs_p = (pulse_count < 0) ? (uint32_t)(-(int64_t)pulse_count) : (uint32_t)pulse_count;
	if (abs_p > 999999999UL)
	{
		abs_p = 999999999UL;
	}

	int32_t rlen = 0;
	do
	{
		rev[rlen++] = (char)('0' + (abs_p % 10U));
		abs_p /= 10U;
	} while (abs_p > 0U);

	while (rlen > 0)
	{
		buf[idx++] = rev[--rlen];
	}
	buf[idx] = '\0';

	draw_sm_text_right_diff(PULSE_BOX_X0, PULSE_BOX_X1, PULSE_BOX_Y, buf,
	                        COLOR_CYAN, COLOR_BG, &s_pulse_cache);
}

static void draw_footer_distance(int32_t dist_cm)
{
	char buf[16];
	char rev[8];
	int32_t idx = 0;

	if (dist_cm < 0)
	{
		buf[idx++] = '-';
	}

	uint32_t abs_cm = (dist_cm < 0) ? (uint32_t)(-(int64_t)dist_cm) : (uint32_t)dist_cm;
	uint32_t meters = abs_cm / 100U;
	uint32_t cm     = abs_cm % 100U;

	if (meters >= 100000U)
	{
		meters = 99999U;
		cm = 99U;
	}

	int32_t rlen = 0;
	do
	{
		rev[rlen++] = (char)('0' + (meters % 10U));
		meters /= 10U;
	} while (meters > 0U);

	while (rlen > 0)
	{
		buf[idx++] = rev[--rlen];
	}

	buf[idx++] = '.';
	buf[idx++] = (char)('0' + (cm / 10U));
	buf[idx++] = (char)('0' + (cm % 10U));
	buf[idx++] = ' ';
	buf[idx++] = 'M';
	buf[idx] = '\0';

	draw_sm_text_right_diff(DIST_BOX_X0, DIST_BOX_X1, DIST_BOX_Y, buf,
	                        COLOR_WHITE, COLOR_BG, &s_dist_cache);
}

static int32_t round_float_to_int(float v)
{
	return (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
}

void ili9488_init(void)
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

	/* SPI2: Master, 8-bit, Mode 0, SSM=1, SSI=1, BR=SPI2_BR_PRESCALER (21 MHz @ 42 MHz APB1) */
	pSPI2->CR1 = 0U;
	pSPI2->CR2 = 0U;
	pSPI2->CR1 = (1U << 9) | (1U << 8) | (1U << 6) | ((uint32_t)SPI2_BR_PRESCALER << 3) | (1U << 2);

	/* Hardware reset */
	pin_high(PIN_RST);
	delay_ms(5U);
	pin_low(PIN_RST);
	delay_ms(20U);
	pin_high(PIN_RST);
	delay_ms(150U);

	/* Software reset */
	ili9488_write_cmd(0x01U);
	delay_ms(120U);

	/* Standard ILI9488 4-wire SPI initialization sequence (18-bit RGB666) */
	static const uint8_t d_e0[] = {0x00U, 0x03U, 0x09U, 0x08U, 0x16U, 0x0AU, 0x3FU, 0x78U,
	                               0x4CU, 0x09U, 0x0AU, 0x08U, 0x16U, 0x1AU, 0x0FU};
	static const uint8_t d_e1[] = {0x00U, 0x16U, 0x19U, 0x03U, 0x0FU, 0x05U, 0x32U, 0x45U,
	                               0x46U, 0x04U, 0x0EU, 0x0DU, 0x35U, 0x37U, 0x0FU};
	static const uint8_t d_c0[] = {0x17U, 0x15U};
	static const uint8_t d_c1[] = {0x41U};
	static const uint8_t d_c5[] = {0x00U, 0x12U, 0x80U};
	static const uint8_t d_36[] = {0x48U}; /* Portrait 320x480, MX=1, BGR=1 */
	static const uint8_t d_3a[] = {0x66U}; /* 18-bit RGB666 (required for 4-wire SPI) */
	static const uint8_t d_b0[] = {0x00U};
	static const uint8_t d_b1[] = {0xA0U};
	static const uint8_t d_b4[] = {0x02U};
	static const uint8_t d_b6[] = {0x02U, 0x02U, 0x3BU};
	static const uint8_t d_b7[] = {0xC6U};
	static const uint8_t d_f7[] = {0xA9U, 0x51U, 0x2CU, 0x82U};

	ili9488_write_cmd_data(0xE0U, d_e0, sizeof(d_e0));
	ili9488_write_cmd_data(0xE1U, d_e1, sizeof(d_e1));
	ili9488_write_cmd_data(0xC0U, d_c0, sizeof(d_c0));
	ili9488_write_cmd_data(0xC1U, d_c1, sizeof(d_c1));
	ili9488_write_cmd_data(0xC5U, d_c5, sizeof(d_c5));
	ili9488_write_cmd_data(0x36U, d_36, sizeof(d_36));
	ili9488_write_cmd_data(0x3AU, d_3a, sizeof(d_3a));
	ili9488_write_cmd_data(0xB0U, d_b0, sizeof(d_b0));
	ili9488_write_cmd_data(0xB1U, d_b1, sizeof(d_b1));
	ili9488_write_cmd_data(0xB4U, d_b4, sizeof(d_b4));
	ili9488_write_cmd_data(0xB6U, d_b6, sizeof(d_b6));
	ili9488_write_cmd_data(0xB7U, d_b7, sizeof(d_b7));
	ili9488_write_cmd_data(0xF7U, d_f7, sizeof(d_f7));

	/* Sleep Out + Display ON */
	ili9488_write_cmd(0x11U);
	delay_ms(120U);
	ili9488_write_cmd(0x29U);
	delay_ms(20U);
}

static void draw_signed_ring_range(int32_t from_deg, int32_t to_deg, uint8_t erase)
{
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

static int32_t s_prev_ring_deg = 0;
static int32_t s_prev_speed_tenths = 0;
static int32_t s_prev_dist_cm = 0;
static int32_t s_prev_pulses = 0;

void ili9488_draw_static_ui(void)
{
	s_prev_ring_deg     = 0;
	s_prev_speed_tenths = 0;
	s_prev_dist_cm      = 0;
	s_prev_pulses       = 0;
	s_speed_cache.valid = 0U;
	s_pulse_cache.valid = 0U;
	s_dist_cache.valid  = 0U;

	ili9488_fill_rect(0, 0, (int32_t)ILI9488_WIDTH, (int32_t)ILI9488_HEIGHT, COLOR_BG);

	draw_sm_text_centered_band(10, 309, 18, "WHEEL SPEED", COLOR_TEXT_HEAD, COLOR_BG);
	ili9488_fill_rect(24, 46, 272, 2, COLOR_TRACK);

	draw_outer_ticks();
	draw_inner_accent_circle(INNER_CIRCLE_R, COLOR_INNER_RING);
	draw_full_ring_track(COLOR_TRACK);

	draw_center_speed(0);
	draw_sm_text_centered_band(90, 229, 242, "M/MIN", COLOR_MUTED, COLOR_BG);

	ili9488_fill_rect(24, 364, 272, 2, COLOR_TRACK);
	draw_sm_text_left(24, PULSE_BOX_Y, "PULSES:", COLOR_MUTED, COLOR_BG);
	draw_pulse_count(0);

	ili9488_fill_rect(24, 414, 272, 1, COLOR_INNER_RING);
	draw_sm_text_left(24, DIST_BOX_Y, "DIST:", COLOR_MUTED, COLOR_BG);
	draw_footer_distance(0);
}

void ili9488_update_speed_ui(float speed_m_min, float distance_m, int32_t pulse_count)
{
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

	if (pulse_count != s_prev_pulses)
	{
		draw_pulse_count(pulse_count);
		s_prev_pulses = pulse_count;
	}

	int32_t dist_cm = round_float_to_int(distance_m * 100.0f);
	if (dist_cm != s_prev_dist_cm)
	{
		draw_footer_distance(dist_cm);
		s_prev_dist_cm = dist_cm;
	}
}
