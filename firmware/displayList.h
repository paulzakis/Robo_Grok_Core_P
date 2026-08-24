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
//          layout as ROBO25 so existing tables can be pasted in.
//
////////////////////////////////////////////////////////////////////////////////

#include <stdint.h>

#define NUMBER_OF_DISPLAY_LISTS 1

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
	FUNC_BOOLEAN
} DISPLAYFUNCTYPE;

typedef struct {
	uint32_t        VariablePointer;
	char            Label[9];
	DISPLAYFUNCTYPE FuncType;
	uint8_t         Color_1;
	uint8_t         Color_2;
	uint32_t        Offset;
} LcdVariableInfo;

extern LcdVariableInfo LcdVarsTable[];

#endif
