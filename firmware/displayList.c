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
	{ (uint32_t)&milliseconds, "msec", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&DisplayIndex, "DspPage", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&ParseLineCount, "Lines", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&ParseCharCount, "PrsCh", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&ParseLastByte, "LastCh", FUNC_HEX32, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)LastRxLine, "RxLine", FUNC_ASCII, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&ParseReadyForAtof, "RdyAtof", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&ParseAtofCount, "AtofCnt", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Com[COM_USB].ReadyForAtof, "LiveAtof", FUNC_INT16, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&Com[COM_USB].CommandBuffer.CommandWaiting, "CmdWait", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&CommandQueueHead, "CmdQHd", FUNC_INT16, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)ParseArgG, "G", FUNC_ASCII, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)ParseArgX, "X", FUNC_ASCII, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)ParseArgY, "Y", FUNC_ASCII, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)ParseArgZ, "Z", FUNC_ASCII, COLOR_WHITE, COLOR_LIME, 0 },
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
	{ (uint32_t)1, "PARSE", FUNC_TITLE, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&ParseLineCount, "Lines", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&ParseLastByte, "LastCh", FUNC_HEX32, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)LastRxLine, "RxLine", FUNC_ASCII, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&ParseReadyForAtof, "RdyAtof", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&ParseAtofCount, "AtofCnt", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Com[COM_USB].ReadyForAtof, "LiveAtof", FUNC_INT16, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&Com[COM_USB].CommandBuffer.CommandWaiting, "CmdWait", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&CommandQueueHead, "CmdQHd", FUNC_INT16, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)ParseArgG, "G", FUNC_ASCII, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&ParseValG, "Gval", FUNC_FLOAT, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)ParseArgX, "X", FUNC_ASCII, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&ParseValX, "Xval", FUNC_FLOAT, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)ParseArgY, "Y", FUNC_ASCII, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&ParseValY, "Yval", FUNC_FLOAT, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)ParseArgZ, "Z", FUNC_ASCII, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&ParseValZ, "Zval", FUNC_FLOAT, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)ParseArgM, "M", FUNC_ASCII, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)ParseArgS, "S", FUNC_ASCII, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};
