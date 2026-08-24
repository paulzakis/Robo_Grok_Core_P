////////////////////////////////////////////////////////////////////////////////
//
// File:    displayList.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Pages of LcdVariableInfo. Start with heartbeat; paste ROBO25
//          DisplayList.c tables here a page at a time.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"
#include "LcdDefinitions.h"

LcdVariableInfo LcdVarsTable[] = {
	{ (uint32_t)1,          HB_STRING, FUNC_TITLE, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&HeartBeat, "HeartBt", FUNC_INT32, COLOR_WHITE, COLOR_MAGENTA, 0 },
	{ (uint32_t)&SystemCoreClock, "SysClk", FUNC_INT32, COLOR_WHITE, COLOR_CYAN, 0 },
	{ 0, "", FUNC_INT, 0, 0, 0 }
};
