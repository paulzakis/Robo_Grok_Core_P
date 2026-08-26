# Frozen dual-MCU snapshot (F407 + H743)

This folder is a **read-only freeze** of Robo_Grok_Core at the dual
STM32F407 + STM32H743 stage. It protects the F407 work.

Do not develop here. New motion work is **H743-only** in `../H743/`.

Snapshot contents:
- `firmware/` — both MCU BSPs, VisualGDB F407 and H743 configs
- `docs/` — pin map, timers, comm, G-code/motion notes
- TIM5 MajorAxisShadowCounter, Axis 1 TIM4 / Axis 2 TIM8 pin map
- TIM1 ITR0 slaves on H743; F407 TIM5 ITR0 is TIM2 (not TIM1)

Date frozen: 2026-08-26
