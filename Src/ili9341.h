/*
 * ili9341.h
 *
 * Bare-metal SPI2 driver and circular speedometer UI for 2.4" 240x320 ILI9341 TFT.
 */

#ifndef ILI9341_H_
#define ILI9341_H_

#include <stdint.h>

#define ILI9341_WIDTH   240U
#define ILI9341_HEIGHT  320U

void ili9341_init(void);
void ili9341_draw_static_ui(void);
void ili9341_update_speed_ui(float speed_m_min, float distance_m);

#endif /* ILI9341_H_ */
