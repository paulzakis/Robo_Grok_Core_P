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

- TIM1 master: PSC = speed, ARR = 1
- Axis 1 TIM4 PD12/PD13, Axis 2 TIM8 PC6/PC7, Axis 3 TIM2, Axis 4 TIM3,
  Axis 5 TIM15 PE5/PE6 count-up only
- TIM5 = 32-bit MajorAxisShadowCounter, ITR0 = TIM1, load `majorPulses * 2`
- TIM5 update IRQ stops TIM1 (no chained moves yet)
