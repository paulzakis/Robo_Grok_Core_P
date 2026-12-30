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
#include "kinematics.h"

MotorStatusStruct MotorXStatus = { (uint32_t)&Motors[M_X].POSITION, PIN_AXIS1_HOME1_PD15, PIN_AXIS1_HOME2_PD14 };
MotorStatusStruct MotorYStatus = { (uint32_t)&Motors[M_Y].POSITION, PIN_AXIS2_HOME1_PC8,  PIN_AXIS2_HOME2_PD2 };
MotorStatusStruct MotorZStatus = { (uint32_t)&Motors[M_Z].POSITION, PIN_AXIS3_HOME1_PE3,  PIN_AXIS3_HOME2_PC9 };
MotorStatusStruct MotorAStatus = { (uint32_t)&Motors[M_A].POSITION, PIN_AXIS4_HOME1_PD9,  PIN_AXIS4_HOME2_PD10 };
MotorStatusStruct MotorBStatus = { (uint32_t)&Motors[M_B].POSITION, PIN_AXIS5_HOME1_PC5,  PIN_AXIS5_HOME2_PB2 };
MotorStatusStruct MotorCStatus = { (uint32_t)&Motors[M_C].POSITION, PIN_AXIS6_HOME1_PD13, PIN_AXIS6_HOME2_PD11 };

LcdVariableInfo LcdVarsTable[] = {
	{ (uint32_t)LcdTitleString, HB_STRING, FUNC_TITLE, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)HeartBeatString, "CANSOAP", FUNC_TITLE, COLOR_WHITE, COLOR_CYAN, 0 },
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
	{ (uint32_t)ParseArgC, "C", FUNC_ASCII, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&ParseValC, "Cval", FUNC_FLOAT, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)ParseArgF, "F", FUNC_ASCII, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&ParseValF, "Fval", FUNC_FLOAT, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)ParseArgM, "M", FUNC_ASCII, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)ParseArgS, "S", FUNC_ASCII, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};

/* Page 4: G0/G1 plan after PrepareMoveFromDeltas + CalculateMoveTiming (no motion). */
LcdVariableInfo MotionPlanTable[] = {
	{ (uint32_t)1, "MOTION", FUNC_TITLE, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)LastRxLine, "RxLine", FUNC_ASCII, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Motors[M_X].POSITION, "Xpos", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Motors[M_Y].POSITION, "Ypos", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Motors[M_Z].POSITION, "Zpos", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Motors[M_A].POSITION, "Apos", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Motors[M_B].POSITION, "Bpos", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Motors[M_C].POSITION, "Cpos", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Motors[M_X].PULSES_TO_GO, "Xleft", FUNC_INT32, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&Lptim1Cnt, "LP1cnt", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&MovePlan.pulsesLeft, "LP2cnt", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Tim1IsSlave, "T1slv", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&MovePlan.majorAxis, "Major", FUNC_INT32, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&MovePlan.majorPulses, "MajPls", FUNC_INT32, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&MovePlan.pathD, "PathD", FUNC_FLOAT, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&MovePlan.pathV, "PathV", FUNC_FLOAT, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&MovePlan.pscStart, "Psc0", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&MovePlan.pscCruise, "PscN", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&_TargetFeedRateInUPS, "Feed", FUNC_FLOAT, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&MovePlan.pathAccel, "Accel", FUNC_FLOAT, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};

/* Page 5: one row per MotorStructure axis. Offset = motor index. */
LcdVariableInfo MotionAxisTable[] = {
	{ (uint32_t)1, "AXES", FUNC_TITLE, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&MotorXStatus, "X", FUNC_MOTOR_STATUS, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&MotorYStatus, "Y", FUNC_MOTOR_STATUS, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&MotorZStatus, "Z", FUNC_MOTOR_STATUS, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&MotorAStatus, "A", FUNC_MOTOR_STATUS, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&MotorBStatus, "B", FUNC_MOTOR_STATUS, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&MotorCStatus, "C", FUNC_MOTOR_STATUS, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Motors[M_C].POSITION, "Cpos", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Motors[M_C].PULSES_IN_MOVE, "Cpls", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Motors[M_C].DIRECTION, "Cdir", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Motors[M_C].MasterTicksPerStep, "Ctck", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Motors[M_C].MasterTicksPerStepPlus1, "Ctck1", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Motors[M_C].Plus1StepCount, "C+1n", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Motors[M_C].Dominant2AxisPulseRatio, "Cratio", FUNC_FLOAT, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Motors[M_C].unitVector, "Cuvec", FUNC_FLOAT, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&MovePlan.deltaUnits[M_C], "Cdelt", FUNC_FLOAT, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};

/* Page 6 (boot): Axis LOC / destination Target / PulsesToGo Delta. */
LcdVariableInfo MotionPulseTable[] = {
	{ (uint32_t)1, "AXIS", FUNC_TITLE, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)1, "Ax", FUNC_COL_HDR, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Motors[0], "X", FUNC_AXIS_LIVE, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Motors[1], "Y", FUNC_AXIS_LIVE, COLOR_WHITE, COLOR_LIME, 1 },
	{ (uint32_t)&Motors[2], "Z", FUNC_AXIS_LIVE, COLOR_WHITE, COLOR_LIME, 2 },
	{ (uint32_t)&Motors[3], "A", FUNC_AXIS_LIVE, COLOR_WHITE, COLOR_YELLOW, 3 },
	{ (uint32_t)&Motors[4], "B", FUNC_AXIS_LIVE, COLOR_WHITE, COLOR_YELLOW, 4 },
	{ (uint32_t)&Motors[5], "C", FUNC_AXIS_LIVE, COLOR_WHITE, COLOR_CYAN, 5 },
	{ (uint32_t)&Lptim1Cnt, "LP1_Shdw_X", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Lptim2Cnt, "LP2_CNT", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Lptim2Maj, "LP2_Maj", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Motors[M_Y].POSITION, "Y_TIM2", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Tim2Raw, "TIM2_CNT", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Pa5Pin, "A_PA5", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Tim2Smcr, "T2SMCR", FUNC_HEX32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Motors[M_X].MODE, "Xmode", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Motors[M_Y].MODE, "Ymode", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Motors[M_Z].MODE, "Zmode", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Motors[M_X].DIRECTION, "Xdir", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Axis1DirPin, "X_PE6", FUNC_INT32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};

/* Page 7 (boot). 743: X_1 degrees, 407 pulses. 407: X_1 pulses, units. Then [H1] [H2] */
LcdVariableInfo HomeSenseTable[] = {
	{ (uint32_t)LcdTitleString, HB_STRING, FUNC_TITLE, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)1, "Ax_T", FUNC_MON_HDR, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Motors[0], "X", FUNC_MON_COUNT, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Motors[1], "Y", FUNC_MON_COUNT, COLOR_WHITE, COLOR_LIME, 1 },
	{ (uint32_t)&Motors[2], "Z", FUNC_MON_COUNT, COLOR_WHITE, COLOR_LIME, 2 },
	{ (uint32_t)&Motors[3], "A", FUNC_MON_COUNT, COLOR_WHITE, COLOR_YELLOW, 3 },
	{ (uint32_t)&Motors[4], "B", FUNC_MON_COUNT, COLOR_WHITE, COLOR_YELLOW, 4 },
	{ (uint32_t)&Motors[5], "C", FUNC_MON_COUNT, COLOR_WHITE, COLOR_CYAN, 5 },
	{ (uint32_t)&Tim2Smcr, "A_T2SM", FUNC_HEX32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Tim15Smcr, "B_T15SM", FUNC_HEX32, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Tim4Smcr, "C_T4SM", FUNC_HEX32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)&Pa5Pin, "PA5", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Pe5Pin, "PE5", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Pb6Pin, "PB6", FUNC_INT32, COLOR_WHITE, COLOR_LIME, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};

/* Page 8: same axis rows as the motor page; rotary (M214) value is degrees
   (POSITION * M92 inverse). After G28 that is the M216 home angle. */
LcdVariableInfo JointDegTable[] = {
	{ (uint32_t)LcdTitleString, HB_STRING, FUNC_TITLE, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)1, "Ax_T", FUNC_JOINT_HDR, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Motors[0], "X", FUNC_JOINT_LIVE, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Motors[1], "Y", FUNC_JOINT_LIVE, COLOR_WHITE, COLOR_LIME, 1 },
	{ (uint32_t)&Motors[2], "Z", FUNC_JOINT_LIVE, COLOR_WHITE, COLOR_LIME, 2 },
	{ (uint32_t)&Motors[3], "A", FUNC_JOINT_LIVE, COLOR_WHITE, COLOR_YELLOW, 3 },
	{ (uint32_t)&Motors[4], "B", FUNC_JOINT_LIVE, COLOR_WHITE, COLOR_YELLOW, 4 },
	{ (uint32_t)&Motors[5], "C", FUNC_JOINT_LIVE, COLOR_WHITE, COLOR_CYAN, 5 },
	{ (uint32_t)&CartMode, "CART", FUNC_INT32, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&CartTcpX, "TcpX", FUNC_FLOAT, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&CartTcpY, "TcpY", FUNC_FLOAT, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&CartTcpZ, "TcpZ", FUNC_FLOAT, COLOR_WHITE, COLOR_LIME, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};

LcdVariableInfo MonitorCountTable[] = {
	{ (uint32_t)LcdTitleString, HB_STRING, FUNC_TITLE, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)1, "Ax_T", FUNC_MON_HDR, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Motors[0], "X", FUNC_MON_COUNT, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Motors[1], "Y", FUNC_MON_COUNT, COLOR_WHITE, COLOR_LIME, 1 },
	{ (uint32_t)&Motors[2], "Z", FUNC_MON_COUNT, COLOR_WHITE, COLOR_LIME, 2 },
	{ (uint32_t)&Motors[3], "A", FUNC_MON_COUNT, COLOR_WHITE, COLOR_YELLOW, 3 },
	{ (uint32_t)&Motors[4], "B", FUNC_MON_COUNT, COLOR_WHITE, COLOR_YELLOW, 4 },
	{ (uint32_t)&Motors[5], "C", FUNC_MON_COUNT, COLOR_WHITE, COLOR_CYAN, 5 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};

#if defined(STM32F407xx)
static const char PinNoteB[] = "B TIM1 PE9/PE11 designed";
static const char PinNotePe56[] = "PE5 PE6 floating inputs";
#else
static const char PinNoteB[] = "B TIM15 PE5/PE6 drive";
static const char PinNotePe56[] = "TIM1 PE11 master PWM";
#endif

/* Page 9: live STEP/DIR pins from MotorTimerMap (review). */
LcdVariableInfo PinMapTable[] = {
	{ (uint32_t)1, "PINS", FUNC_TITLE, COLOR_WHITE, COLOR_CYAN, 0 },
	{ (uint32_t)MotionRoleName, "Role", FUNC_ASCII, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)1, "Ax", FUNC_PIN_HDR, COLOR_WHITE, COLOR_YELLOW, 0 },
	{ (uint32_t)&Motors[0], "X", FUNC_PIN_ROW, COLOR_WHITE, COLOR_LIME, 0 },
	{ (uint32_t)&Motors[1], "Y", FUNC_PIN_ROW, COLOR_WHITE, COLOR_LIME, 1 },
	{ (uint32_t)&Motors[2], "Z", FUNC_PIN_ROW, COLOR_WHITE, COLOR_LIME, 2 },
	{ (uint32_t)&Motors[3], "A", FUNC_PIN_ROW, COLOR_WHITE, COLOR_YELLOW, 3 },
	{ (uint32_t)&Motors[4], "B", FUNC_PIN_ROW, COLOR_WHITE, COLOR_YELLOW, 4 },
	{ (uint32_t)&Motors[5], "C", FUNC_PIN_ROW, COLOR_WHITE, COLOR_CYAN, 5 },
	{ (uint32_t)PinNoteB, "NoteB", FUNC_ASCII, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)PinNotePe56, "Note56", FUNC_ASCII, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};
