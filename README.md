# Robo_Grok_Core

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
  display.c / .h               foreground UpdateScreen (LCD stub)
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
- 8000 Hz SysTick slice dispatcher (`NUM_1000HZ=8`, tens = 10)
- SPI3 ST7789 240x320 (`PC10` SCK, `PC12` MOSI, `PC11` RS, `PA9` RST, `PE2` CS). Screen shows `RGC_001`, heartbeat count, and `SysClk`.

## How to move the next ROBO25 section

Keep the control flow in `Main.c` (`pinInitAll` → init blocks → `SysTick_Config`
→ `while (1) UpdateScreen`). Add a module, then put one call in `main()` and/or
one slot in the `F1000HZ` / `F100HZ` / `F10HZ` / `F1HZ` tables.

Suggested order:

1. Paste pin `#define`s into `PinOut.h` and `pinInit(...)` lines into `pinInitAll()`.
2. UART (`HardwareInit` + `Serial`) — register USART, no HAL.
3. USB CDC (ROBO25 `usb_lib`, F4 OTG FS; H7 needs its own register port).
4. CAN / FDCAN
5. LCD SPI + ST7789 + the rest of `display.c`
6. ADC, timers, motion

Do not bring `cmsis_lib` (`stm32f4xx_gpio.c` and friends) or any
`stm32*_hal_*.c`. GPIO, RCC, and later USART/TIM should stay register writes
behind the existing pin macros.

## New project from this template

Copy this repo, change `RevisionHeader` / `HB_STRING` in `RevisionHistory.h`,
and add board pins in `PinOut.h`. Keep the four VisualGDB configurations.

## License notes

`bsp/cmsis` and `bsp/stm32f407|h743/Include` are ST / ARM CMSIS files and keep
their original copyright. Application sources in `firmware/*.c` are the
project template.
