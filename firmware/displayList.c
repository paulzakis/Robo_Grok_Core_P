////////////////////////////////////////////////////////////////////////////////
//
// File:    displayList.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Pages of LcdVariableInfo. Analog is the last screen.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"
#include "LcdDefinitions.h"
#include "usb_otg_cdc.h"

LcdVariableInfo LcdVarsTable[] = {
	{ (uint32_t)1,          HB_STRING, FUNC_TITLE, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&HeartBeat, "HeartBt", FUNC_INT32, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&SystemCoreClock, "SysClk", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&milliseconds, "msec", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&DisplayIndex, "DspPage", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};

LcdVariableInfo AdcValueTable[] = {
	{ (uint32_t)1, "ANALOG", FUNC_TITLE, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&RawADCDataBuffer[0], "CH01_PA2", FUNC_INT16, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&ADC_Channel[0].adcAvg, "I1 avg", FUNC_INT16, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&ADC_Channel[0].convAvg, "I1 V", FUNC_FLOAT, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&RawADCDataBuffer[1], "CH02_PA3", FUNC_INT16, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&ADC_Channel[1].adcAvg, "I2 avg", FUNC_INT16, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&ADC_Channel[1].convAvg, "I2 V", FUNC_FLOAT, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&RawADCDataBuffer[2], "CH03_PA4", FUNC_INT16, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&ADC_Channel[2].adcAvg, "RTD avg", FUNC_INT16, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&ADC_Channel[2].convAvg, "RTD C", FUNC_FLOAT, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};

LcdVariableInfo ComUsbTable[] = {
	{ (uint32_t)1, "USB COM0", FUNC_TITLE, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&UsbCdcConfigured, "UsbCfg", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&UsbGsnpsid, "UsbSnps", FUNC_HEX32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&UsbGccfg, "UsbGccfg", FUNC_HEX32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&UsbIrqCount, "UsbIrq", FUNC_INT32, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&Com[COM_USB].NumberOfCharactersReceived, "UsbRx", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Com[COM_USB].NumberOfCharactersSent, "UsbTx", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Com[COM_USB].RxBuffer.Head, "RxHead", FUNC_INT16, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Com[COM_USB].RxBuffer.Tail, "RxTail", FUNC_INT16, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Com[COM_USB].CommandBuffer.Head, "CmdHead", FUNC_INT16, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&Com[COM_USB].CommandBuffer.Tail, "CmdTail", FUNC_INT16, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&Com[COM_USB].CommandBuffer.CommandWaiting, "CmdWait", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Com[COM_USB].AcksWaiting, "Acks", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};

LcdVariableInfo ComUartTable[] = {
	{ (uint32_t)1, "UART DMA", FUNC_TITLE, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Com[COM_UART2].HwKind, "U2Kind", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Com[COM_UART2].NumberOfCharactersReceived, "U2Rx", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Com[COM_UART2].NumberOfCharactersSent, "U2Tx", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Com[COM_UART2].RxBuffer.Head, "U2Head", FUNC_INT16, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Com[COM_UART2].RxBuffer.Tail, "U2Tail", FUNC_INT16, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Com[COM_UART6].HwKind, "U6Kind", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Com[COM_UART6].NumberOfCharactersReceived, "U6Rx", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Com[COM_UART6].NumberOfCharactersSent, "U6Tx", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Com[COM_UART6].RxBuffer.Head, "U6Head", FUNC_INT16, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Com[COM_UART6].RxBuffer.Tail, "U6Tail", FUNC_INT16, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Com[COM_UART2].CommandBuffer.CommandWaiting, "U2Wait", FUNC_INT32, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&Com[COM_UART6].CommandBuffer.CommandWaiting, "U6Wait", FUNC_INT32, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};
