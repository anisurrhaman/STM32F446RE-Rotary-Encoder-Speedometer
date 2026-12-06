# STM32F446RE Bare-Metal Rotary Encoder & Wheel Speedometer

Bare-metal C firmware (no HAL/CMSIS dependencies) for the **NUCLEO-F446RE** (`STM32F446RETx`) that reads a 5-pin quadrature rotary encoder attached to a 1-inch diameter wheel, computes signed speed in **meters/minute (`m/min`)** and cumulative distance in **meters (`m`)**, renders a smooth 360° anti-aliased circular gauge on a **3.5" 320×480 SPI ILI9488 TFT** display, and streams speed and distance over the Nucleo's **USB Virtual COM Port**.

## Features
- **100% Bare-Metal Register-Level C**: Direct peripheral register structures defined in `Src/main.h` (`RCC`, `GPIOA`, `GPIOB`, `TIM2`, `TIM3`, `SPI2`, `USART2`, `SysTick`).
- **Hardware Quadrature Decoding (`TIM3`)**: Encoder Mode 3 (`SMS = 011`) on `PA6`/`PA7` with internal pull-ups and digital input capture filtering (`IC1F = 0xF`, `IC2F = 0xF`).
- **Accurate Microsecond Timebase (`TIM2`)**: 32-bit `1 MHz` (`1 µs`) timer with a 50 Hz (`20 ms`) / 20-slot (`400 ms`) sliding window and smooth exponential easing.
- **Anti-Aliased Circular Speedometer (`ILI9488` over `SPI2`, 18-bit RGB666)**:
  - 360° (`1°` resolution) anti-aliased ring (`R_in = 98`, `R_out = 128`) with directional gradient (clockwise cyan→emerald→amber→coral for forward; counter-clockwise blue→violet→magenta for reverse).
  - Native 4-bit anti-aliased Segoe UI Bold center speed (`m/min`) and footer distance (`m`) readouts with flicker-free updates.
- **USB Virtual COM Port Streaming (`USART2`, 115200 8N1)**:
  - Streams CSV `speed,distance` lines (e.g. `3.5,1.24`) over the onboard ST-Link USB port, with a toggleable human-readable mode (`USB_OUTPUT_CSV` in `Src/main.h`).

## Hardware Wiring (NUCLEO-F446RE)

### Rotary Encoder (1-inch wheel, 20 detents/rev)
| Encoder Pin | NUCLEO-F446RE Pin | Peripheral |
| :--- | :--- | :--- |
| `VCC` (+) | `3.3V` | Power |
| `GND` | `GND` | Ground |
| `S1` (Channel A) | `PA6` (`D12`) | `TIM3_CH1` (`AF2`) |
| `S2` (Channel B) | `PA7` (`D11`) | `TIM3_CH2` (`AF2`) |
| `KEY` | Not connected | Unused |

### 3.5" 320×480 ILI9488 4-Wire SPI TFT
| Display Pin | NUCLEO-F446RE Pin | Peripheral |
| :--- | :--- | :--- |
| `VCC` | `3.3V` | Power |
| `GND` | `GND` | Ground |
| `LED` / `BL` | `3.3V` | Backlight |
| `SCK` | `PB13` | `SPI2_SCK` (`AF5`) |
| `SDI (MOSI)` | `PB15` | `SPI2_MOSI` (`AF5`) |
| `CS` | `PB12` | GPIO Output |
| `DC` / `RS` | `PB1` | GPIO Output |
| `RESET` / `RST` | `PB2` | GPIO Output |

## Configuration
Edit `Src/main.h` to adjust wheel, encoder, or USB format settings:
- `WHEEL_DIAMETER_MM` (`25.4f` for 1-inch wheel)
- `ENCODER_DETENTS_PER_REV` (`20U`)
- `SPEED_MAX_M_MIN` (`10.0f` full-scale gauge)
- `USB_OUTPUT_CSV` (`1` for CSV `speed,distance`, `0` for human-readable text)

## Build
Open the project in **STM32CubeIDE** and run **Project → Clean / Build**, then flash to the NUCLEO-F446RE.
