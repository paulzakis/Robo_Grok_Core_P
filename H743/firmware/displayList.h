#pragma once
#ifndef displayList_HEADER
#define displayList_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    displayList.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Variable tables the display formatter walks. Same LcdVariableInfo
//          layout as ROBO25. Multiple pages; analog is the last screen.
//
////////////////////////////////////////////////////////////////////////////////

#include <stdint.h>
#include "PinOut.h"

#define NUMBER_OF_DISPLAY_LISTS 10

typedef enum {
	FUNC_INT,
	FUNC_INT16,
	FUNC_INT32,
	FUNC_FLOAT,
	FUNC_HEX8,
	FUNC_HEX16,
	FUNC_HEX32,
	FUNC_TITLE,
	FUNC_ASCII,
	FUNC_BOOLEAN,
	FUNC_MOTOR_STATUS,
	FUNC_BUFFER_STATUS,
	FUNC_MAJOR_DIAG,
	FUNC_SHAD_X,
	FUNC_AXIS_LIVE,
	FUNC_COL_HDR,
	FUNC_HOME_HDR,
	FUNC_MON_HDR,
	FUNC_MON_COUNT,
	FUNC_JOINT_HDR,
	FUNC_JOINT_LIVE,
	FUNC_PIN_HDR,
	FUNC_PIN_ROW
} DISPLAYFUNCTYPE;

typedef struct {
	uint32_t        VariablePointer;
	char            Label[16];
	DISPLAYFUNCTYPE FuncType;
	uint8_t         Color_1;
	uint8_t         Color_2;
	uint32_t        Offset;
} LcdVariableInfo;

/* Same idea as ROBO25 MotorStatusStruct: one row reads a small status object. */
typedef struct {
	int *head;
	int *tail;
	int *available;
} BufferStatusStruct;

/* ROBO25: one LCD/SSD row per axis. Pins are sampled in UpdateScreen. */
typedef struct {
	uint32_t MotorPosition; /* (uint32_t)&Motors[n].POSITION */
	pinType GrossHomePin;   /* coarse H1 */
	pinType FineHome;       /* fine H2 */
} MotorStatusStruct;

extern MotorStatusStruct MotorXStatus;
extern MotorStatusStruct MotorYStatus;
extern MotorStatusStruct MotorZStatus;
extern MotorStatusStruct MotorAStatus;
extern MotorStatusStruct MotorBStatus;
extern MotorStatusStruct MotorCStatus;

extern LcdVariableInfo LcdVarsTable[];
extern LcdVariableInfo AdcValueTable[];
extern LcdVariableInfo ComUsbTable[];
extern LcdVariableInfo ComUartTable[];
extern LcdVariableInfo MotionPlanTable[];
extern LcdVariableInfo MotionAxisTable[];
extern LcdVariableInfo MotionPulseTable[];
extern LcdVariableInfo HomeSenseTable[];
extern LcdVariableInfo MonitorCountTable[];
extern LcdVariableInfo JointDegTable[];
extern LcdVariableInfo PinMapTable[];

#endif
