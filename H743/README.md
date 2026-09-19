# Robo_Grok_Core — Control (H743) + Monitor (F407)

Two boards, two ST-Links, one `build.bat` / `flash.bat`.

| Board | MCU | Role | Identify | ELF |
|---|---|---|---|---|
| Control | STM32H743VGT6 | MOTION_ROLE_CONTROL | SWD DPIDR `0x6ba02477` Cortex-M7 | `_buildcheck/H743.elf` |
| Monitor | STM32F407VGT6 | MOTION_ROLE_MONITOR | SWD DPIDR `0x2ba01477` Cortex-M4 | `_buildcheck/F407.elf` |

Both ST-Link V2 dongles currently report the same USB serial (`E1007200D0D2139393740544`), so `flash.bat` holds one adapter, reads the core, programs the other, then programs the first.

Bare-metal, no HAL. Monitor counts STEP/DIR on TIM1/2/3/4/5/8 (X uses TIM1 PE9/PE11).

## Build and flash

From `firmware/`:

```
build.bat
flash.bat
```

`build.bat` makes both images. `flash.bat` programs H743 then F407.

Host teach pendant: `H743/host/RoboSharpControl/RoboSharpControl.sln` (Connect to Robot743 Com).
Compact SC01-sized copy: `H743/host/RoboSc01/RoboSc01.sln`.

## Motion (as frozen into this tree)

- TIM1: PSC = speed, ARR = 1, TRGO=update. **M209 S0** master (default), **M209 S1** slave
- Master: PE11 TIM1_CH2 drives the net. Slave: PE11 GPIO Hi-Z, PE7 TIM1_ETR in, reset-mode TRGO 1:1
- XYZABC = axes 1..6: TIM15 PE5/PE6, TIM8 PC6/PC7, TIM3 PB4/PB5, TIM2 PA5/PB3, TIM5 PA0/PA1, TIM4 PB6/PB7
- Axes ITR0 from TIM1: TIM15, TIM8, TIM3, TIM2, TIM5, TIM4
- LPTIM1 **HARD_ShadowCounter**: PD12 IN1 + PE1 IN2. Jumper the axis to monitor (TBD). LCD LP1cnt
- USART1 **PA9/PA10**. LCD RST **PA15**. USART3 TX **PD8**, RX PB11
- LPTIM2 **Major_Shadow_Counter**: PB10 IN1 shorted to PE11 TIM1_CH2. PE7 is ETR input only
- LCD LP2cnt = LPTIM2->CNT, T1slv = Tim1IsSlave
