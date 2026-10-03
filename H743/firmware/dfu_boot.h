#pragma once

/* M997: software reset into the ST USB DFU ROM bootloader.
   DfuCheckAndJump runs at the start of Reset_Handler, before BSS and
   SystemInit, so clocks and USB are still in the reset state. */

void DfuCheckAndJump(void);
void DfuRequestReset(void);
