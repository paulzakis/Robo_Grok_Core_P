#pragma once
#ifndef usb_otg_cdc_HEADER
#define usb_otg_cdc_HEADER

#include "Serial.h"

extern uint32_t UsbCdcConfigured;
extern uint32_t UsbGsnpsid;
extern uint32_t UsbGccfg;
extern uint32_t UsbIrqCount;

void InitUsbCdc(void);
void UsbCdc_Service(void);
void PingUsb(void);
void UsbCdc_TryTx(COMPORT *com);

#endif
