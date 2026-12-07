/*
 * ili9488.h
 *
 * Bare-metal SPI2 driver (18-bit RGB666) and circular speedometer UI
 * for 3.5" 320x480 ILI9488 TFT.
 */

#ifndef ILI9488_H_
#define ILI9488_H_

#include <stdint.h>

#define ILI9488_WIDTH   320U
#define ILI9488_HEIGHT  480U

void ili9488_init(void);
void ili9488_draw_static_ui(void);
void ili9488_update_speed_ui(float speed_m_min, float distance_m, int32_t pulse_count);

#endif /* ILI9488_H_ */
