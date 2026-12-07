# STM32F446RE Bare-Metal Rotary Encoder & Wheel Speedometer

Bare-metal C firmware (no HAL/CMSIS dependencies) for the **NUCLEO-F446RE** (`STM32F446RETx`) that monitors a **GHW38 1000 PPR push-pull quadrature rotary encoder** attached to a 1-inch diameter wheel, computes signed speed (**0–50 m/min**), **pulse count** (`1000` pulses/rev), and cumulative **distance (`m`)**, renders a smooth 360° anti-aliased circular gauge on a **3.5" 320×480 SPI ILI9488 TFT** display, and streams telemetry over the Nucleo's **USB Virtual COM Port**.

## Features
- **100% Bare-Metal Register-Level C**: Direct peripheral register structures defined in [main.h](file:///f:/Anisur%20Rahman/Docs/STM32/Project/STM32F446RE-Rotary-Encoder-Speedometer-ILI9488_3.5inch/STM32F446RE-Rotary-Encoder-Speedometer-ILI9488_3.5inch/Src/main.h) (`RCC`, `GPIOA`, `GPIOB`, `TIM2`, `TIM3`, `TIM4`, `SPI2`, `USART1`, `USART2`, `SysTick`).
- **168 MHz System Clock & 21 MHz SPI2**: Internal 16 MHz HSI multiplied via PLL to **168 MHz** (`APB1 = 42 MHz`, `SPI2 = 21 MHz`), accelerating pixel blending and TFT transfers.
- **Hardware Quadrature Decoding (`TIM3`)**: Encoder Mode 3 (`SMS = 011`, `4000` counts/rev) on `PA6`/`PA7` with floating 5V-tolerant inputs and a ~190 ns digital input filter (`IC1F = 0x5`, `IC2F = 0x5`) tuned for high-speed push-pull signals (~42 kHz quadrature at `50 m/min`).
- **Decoupled 100 Hz Hardware Sampler (`TIM4` ISR) + `TIM2` 1 µs Timebase**: `TIM4_IRQHandler` samples `TIM3->CNT` every exact `10 ms` into an O(1) `250 ms` sliding window, ensuring zero missed pulses or timing drift even during SPI display updates.
- **Smart Differential Display (`ILI9488` over `SPI2`, 18-bit RGB666)**:
  - Rate-limited to `25 Hz` (`40 ms`) with per-character differential redrawing (only changed digits and changed ring degrees are sent over SPI) and a cached 16-entry RGB666 color lookup table.
  - 360° anti-aliased ring (`0–50 m/min`), large center speed readout (`m/min`), plus dedicated **PULSES** and **DIST (`m`)** rows.
- **Dual UART Streaming (`USART1` + `USART2`, 115200 8N1)**:
  - Streams CSV `speed,distance,pulses` lines (e.g. `12.5,3.42,17142`) on change (up to `25 Hz`) with a `250 ms` periodic heartbeat even while stationary, simultaneously over **both**:
    - `USART2` (`PA2` TX / `PA3` RX): Onboard ST-LINK USB Virtual COM Port (`SB13`/`SB14` closed by default on NUCLEO-F446RE; `D1`/`D0` header pins are disconnected by open `SB63`/`SB62`).
    - `USART1` (`PA9` TX = Arduino **`D8`** / `PA10` RX = Arduino `D2`): Connect external **CP2102** USB-to-TTL `RXD` to **`D8` (`PA9`)** and `GND` to `GND`.
  - Toggleable human-readable mode via `USB_OUTPUT_CSV` in [main.h](file:///f:/Anisur%20Rahman/Docs/STM32/Project/STM32F446RE-Rotary-Encoder-Speedometer-ILI9488_3.5inch/STM32F446RE-Rotary-Encoder-Speedometer-ILI9488_3.5inch/Src/main.h).

## Hardware Wiring (NUCLEO-F446RE)

### GHW38 1000 PPR Push-Pull Rotary Encoder (1-inch wheel)
| Encoder Signal | NUCLEO-F446RE Pin | Peripheral | Notes |
| :--- | :--- | :--- | :--- |
| `VCC` (+) | `5V` (or `3.3V` if rated) | Power | Check GHW38 label (`5–24V` vs `5V`). |
| `GND` | `GND` | Ground | Common ground with Nucleo |
| `A` (Out A) | `PA6` (`D12`) | `TIM3_CH1` (`AF2`) | `5V`-tolerant `FT` pin, no internal pull |
| `B` (Out B) | `PA7` (`D11`) | `TIM3_CH2` (`AF2`) | `5V`-tolerant `FT` pin, no internal pull |
| `Z` (Index) | Not connected | Unused | Optional |

> **Voltage Warning**: If powering the GHW38 push-pull encoder above `5V` (e.g. `12V` or `24V`), you **must** step down the `A` and `B` push-pull outputs to `3.3V–5V` (e.g. resistor divider or level shifter) before connecting to `PA6`/`PA7`. At `5V` supply, `PA6`/`PA7` are natively `5V`-tolerant (`FT`) with internal pulls disabled.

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
Edit [main.h](file:///f:/Anisur%20Rahman/Docs/STM32/Project/STM32F446RE-Rotary-Encoder-Speedometer-ILI9488_3.5inch/STM32F446RE-Rotary-Encoder-Speedometer-ILI9488_3.5inch/Src/main.h) to adjust wheel, encoder, SPI speed, or USB format settings:
- `WHEEL_DIAMETER_MM` (`25.4f` for 1-inch wheel)
- `ENCODER_PPR` (`1000U` for GHW38 1000 PPR; `ENCODER_COUNTS_PER_REV = 4000U` in 4x quadrature)
- `SPEED_MAX_M_MIN` (`50.0f` full-scale `0–50 m/min` gauge)
- `SPI2_BR_PRESCALER` (`0U` for `21 MHz` SPI2; set `1U` for `10.5 MHz` if using long jumper wires)
- `USB_OUTPUT_CSV` (`1` for CSV `speed,distance,pulses`, `0` for human-readable text)

## Build
Open the project in **STM32CubeIDE** and run **Project → Clean / Build**, then flash to the NUCLEO-F446RE.
