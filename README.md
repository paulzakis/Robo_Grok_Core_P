# Robo_Grok_Core

## Trees

| Path | What it is |
|---|---|
| `firmware/` | Live dual F407 + H743 tree (same snapshot as the freeze) |
| `407_743 Code branch/` | **Frozen** copy of the dual-MCU work. Do not edit. Protects F407. |
| `H743/` | **H743-only** project going forward. Build with `H743/firmware/build.bat`. Host GUI: `H743/host/RoboSharpControl`. |

Bare-metal VisualGDB template for **STM32F407VGT6** and **STM32H743VGT6**.
No STM32 HAL, no Standard Peripheral Library. CMSIS device headers plus
register-level clock/GPIO only.

This is the first slice of a port from `ROBO25`. Application files match the
set every project should have; peripherals are added a section at a time.

## Open and build

1. Open `Robo_Grok_Core.sln` in Visual Studio with VisualGDB.
2. Pick a configuration:
   - `F407` / `F407_Release` — Cortex-M4, 168 MHz, `STM32F407VGT6`
   - `H743` / `H743_Release` — Cortex-M7, 400 MHz, `STM32H743VGT6`
3. Build. Debug uses ST-Link v2 via OpenOCD (`stm32f4x.cfg` or `stm32h7x.cfg`).

## Layout

```
Robo_Grok_Core.sln
README.md
firmware/
  Main.c / Main.h              entry, SysTick slice dispatcher
  Taskmanager.c / .h           1/10/100/1000 Hz tables (ROBO25 sizes)
  PinOut.c / .h                packed pin descriptors, register GPIO
  adc.c / .h                   ADC2 + circular DMA
  adc_table.c / .h             ROBO25 channel map + RTD table
  Serial.c / .h                Com[] rings, Harvest_Parse, command queue
  parser.c                     AsciiToFloat enqueue
  gcode.c / .h                 ROBO25 G_Code_G* dispatch (stubs)
  mcode.c / .h                 ROBO25 M_Code_M* dispatch (stubs)
  motorDrivers.c / .h          Motors[6], motionQ (no step output yet)
  usb_otg_cdc.c / .h           Com[0] TinyUSB DWC2 CDC
  tinyusb/                     vendored TinyUSB 0.17 (CDC + DWC2)
  display.c / .h               UpdateScreen + ssdDiagLCDLines / sendDiagLines
  displayList.c / .h           LcdVariableInfo pages
  RevisionHistory.h            version / HB_STRING
  sysmem.c                     newlib _sbrk
  stm32f407.props / .xml       VisualGDB F407 profile
  stm32h743.props / .xml       VisualGDB H743 profile
  bsp/cmsis/Include            ARM CMSIS core (not HAL)
  bsp/stm32f407                startup, SystemInit, linker, device headers
  bsp/stm32h743                same for H7
```

## Clock and crystal

Both `SystemInit` files assume an **8 MHz HSE**, same as ROBO25.

| MCU | Code (512 KB) | Settings / R-W data (512 KB) | SYSCLK |
|-----|---------------|------------------------------|--------|
| F407VGT6 | `0x08000000` (lower half of the 1 MB bank) | `0x08080000` | 168 MHz |
| H743VGT6 | `0x08000000` bank 1 (faster) | `0x08100000` bank 2 (slower) | 400 MHz |

Code, vectors, and `.data` load addresses stay in the first 512 KB on both parts. The second 512 KB is a `NOLOAD` `FLASH_DATA` region (`FLASH_DATA_BASE` / `FLASH_DATA_SIZE` in `Main.h`) for settings and other runtime flash storage. The linker fails if the program image grows past the code bank.

If HSE does not start, the chip stays on HSI and `SystemCoreClock` is left at
the HSI rate.

## What runs today

- Vector table / `.data` / `.bss` (VisualGDB startup)
- Clock tree
- PC13 heartbeat LED (same pin as ROBO25 `HEARTBEAT`)
- 8000 Hz binary slice dispatcher (`func_SystickCallback` style: `SliceCnt` bit masks). Tables are 8 deep. Unported work is `Spare`.
- SPI3 ST7789 240x320 (`PC10` SCK, `PC12` MOSI, `PC11` RS, `PA9` RST, `PE2` CS). Screen shows `RGC_001`, heartbeat count, and `SysClk`.
- ADC2 circular DMA scan of `PA2` (current sense 1), `PA3` (current sense 2), `PA4` (RTD). Input map is ROBO25 `AdcChannelTable` / `adcStruct`. Current sense `convAvg` is volts; RTD uses the 1K lookup table (°C). F407 uses IN2/IN3/IN4; H743 uses INP14/INP15/INP18.
- COMM `Com[0]` USB CDC (TinyUSB DWC2, `PA11`/`PA12`), `Com[1]` USART1 `PB6`/`PA10` 115200 CH340, `Com[2]` USART2 `PD5`/`PD6` 115200 SC01, `Com[3]` USART3 `PB10`/`PB11` 19200 laser PSU. Harvest_Parse in leftover; `ReadyForAtof` on LF; 1 kHz `AsciiToFloat` enqueues; `ProcessCommandQueue` calls `ProcessGcode` / `ProcessMcode`.
- Com[2] also drives the remote SSD: `sendDiagLines()` MEG407 `L10*` packets, values at column 12, unused rows a space. `0x0B` on Com[2] toggles `UpdateDiagLcdFlag`. `0x0F`/`0x10` change `DisplayIndex` on USB, UART1, UART2, and UART3.
- `Motors[6]` and `motionQ` exist (`InitializeMotorParameters`). No step pulses yet. Confirmed pin map: `docs/Pin function map.txt`. Axis 6 TIM9/TIM15 count-up only.
- LCD RST stays `PA9` (not USB VBUS). Do not change SysTick 8000 Hz or TIM6 leftover.

## How to move the next ROBO25 section

Keep the control flow in `Main.c` (`pinInitAll` → init blocks → `SysTick_Config`
→ `while (1) UpdateScreen`). Add a module, then put one call in `main()` and/or
one slot in the `F1000HZ` / `F100HZ` / `F10HZ` / `F1HZ` tables.

Suggested order:

1. Confirm CH340 on USART1. Home pin overlaps are cleared.
2. TIM1 master TRGO + two slave axes Mode A step/dir (TIM4 PD12/PD13 and TIM5 PA0/PA1).
3. Fill `G_Code_G0` / `G_Code_G1` using `motionQ`. Home sequence later.
4. CAN / FDCAN
5. SPI2 aux. UART4/5/6 stay unused.

Do not bring `cmsis_lib` (`stm32f4xx_gpio.c` and friends) or any
`stm32*_hal_*.c`. GPIO, RCC, and later USART/TIM should stay register writes
behind the existing pin macros.

## New project from this template

Copy this repo, change `RevisionHeader` / `HB_STRING` in `RevisionHistory.h`,
and add board pins in `PinOut.h`. Keep the four VisualGDB configurations.

## License notes

`bsp/cmsis` and `bsp/stm32f407|h743/Include` are ST / ARM CMSIS files and keep
their original copyright. `firmware/tinyusb` is TinyUSB (MIT). Application
sources in `firmware/*.c` are the project template.
