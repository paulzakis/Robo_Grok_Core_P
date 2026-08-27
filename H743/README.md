# Robo_Grok_Core — STM32H743 only

H743-exclusive tree. F407 sources and VisualGDB F407 configs are not here.

The dual F407+H743 freeze is `../407_743 Code branch/`.

MCU: **STM32H743VGT6**, 400 MHz, 8 MHz HSE.
ST-Link serial `4`. Bare-metal, no HAL.

## Build and flash

From `firmware/`:

```
build.bat
flash.bat
```

Produces `firmware/_buildcheck/H743.elf`.

## Motion (as frozen into this tree)

- TIM1: PSC = speed, ARR = 1, TRGO=update. **M209 S0** master (default), **M209 S1** slave
- Master: PE11 TIM1_CH2 drives the net. Slave: PE11 GPIO Hi-Z, PE7 TIM1_ETR in, reset-mode TRGO 1:1
- Axes ITR0 from TIM1: TIM4 PB6/PB7, TIM5, TIM2, TIM3, TIM8, TIM15
- LPTIM1 Axis 1 shadow: PD12 IN1 + PE1 IN2 (jumper PB6->PD12, PB7->PE1). LCD LP1cnt
- USART1 **PA9/PA10**. LCD RST **PA15**. USART3 TX **PD8**, RX PB11. **PB10 = LPTIM2_IN1**
- One jumper net: **PE11 — PE7 — PB10**. PE7 is ETR input only (never a driver)
- LPTIM2 MajorAxisShadowCounter; LCD LP2cnt = LPTIM2->CNT, T1slv = Tim1IsSlave
