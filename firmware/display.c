////////////////////////////////////////////////////////////////////////////////
//
// File:    display.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Foreground UpdateScreen. SPI ST7789 init lives here so Main.c
//          stays the same call: Init_Display() then UpdateScreen(table).
//
////////////////////////////////////////////////////////////////////////////////

#include <stdio.h>
#include "Main.h"
#include "lcdspi.h"
#include "st7789.h"
#include "gui.h"
#include "colortables.h"
#include "LcdDefinitions.h"

int DisplayIndex = 0; /* home page now includes parse G/X/Y/Z */

static void WriteGuiBuffer(int row)
{
	FillRGBRect(row, LCD_LINESIZE, &GUI_BUF[0][0]);
}

static void Format_Int32(void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	char strTempVal[40];
	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	sprintf(strTempVal, "%d ", (int)(*((uint32_t *)varInfo->VariablePointer)));
	DrawString(VALUE_POS, PADDING, strTempVal, colorTable[varInfo->Color_2]);
}

static void Format_Hex32(void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	char strTempVal[40];
	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	sprintf(strTempVal, "%08X ", (unsigned)(*((uint32_t *)varInfo->VariablePointer)));
	DrawString(VALUE_POS, PADDING, strTempVal, colorTable[varInfo->Color_2]);
}

static void Format_Ascii(void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	const char *s = (char *)varInfo->VariablePointer;
	char strTempVal[40];

	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	if ((s == 0) || (s[0] == 0))
		s = "-";
	snprintf(strTempVal, sizeof(strTempVal), "%-16s", s);
	DrawString(VALUE_POS, PADDING, strTempVal, colorTable[varInfo->Color_2]);
}

static void Format_Int16(void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	char strTempVal[40];
	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	sprintf(strTempVal, "%d ", (int)(*((uint16_t *)varInfo->VariablePointer)));
	DrawString(VALUE_POS, PADDING, strTempVal, colorTable[varInfo->Color_2]);
}

static void Format_Float3_3(void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	char strTempVal[40];
	float v = *((float *)varInfo->VariablePointer);
	int ip;
	int frac;
	int neg = 0;

	if (v < 0.0f)
	{
		neg = 1;
		v = -v;
	}
	ip = (int)v;
	frac = (int)((v - (float)ip) * 1000.0f + 0.5f);
	if (frac >= 1000)
	{
		ip++;
		frac = 0;
	}
	if (neg)
		sprintf(strTempVal, "-%d.%03d ", ip, frac);
	else
		sprintf(strTempVal, "%d.%03d ", ip, frac);
	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	DrawString(VALUE_POS, PADDING, strTempVal, colorTable[varInfo->Color_2]);
}

static void Format_Title(void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	DrawString(30, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	DrawHLine(0, 20, LCD_LINESIZE / 2, colorTable[varInfo->Color_2]);
	DrawHLine((uint16_t)(LCD_WIDTH - 20), LCD_WIDTH - 1, LCD_LINESIZE / 2, colorTable[varInfo->Color_2]);
}

/* Same pattern as ROBO25 Format_MotorStatus: label plus a packed status object. */
static void Format_BufferStatus(void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	BufferStatusStruct *buf = (BufferStatusStruct *)varInfo->VariablePointer;
	char strTempVal[40];
	int head = 0;
	int tail = 0;
	int avail = 0;

	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	if (buf != 0)
	{
		if (buf->head != 0)
			head = *buf->head;
		if (buf->tail != 0)
			tail = *buf->tail;
		if (buf->available != 0)
			avail = *buf->available;
	}
	sprintf(strTempVal, "H:%d T:%d A:%d", head, tail, avail);
	DrawString(VALUE_POS, PADDING, strTempVal, colorTable[varInfo->Color_2]);
}

void UpdateScreen(SPI_LCD_HandleTypeDef *LcdHandler, LcdVariableInfo *table)
{
	uint16_t row = 0;
	uint8_t isValid = 1;
	uint16_t *colorTable;
	uint16_t i;

	if (LcdHandler == 0 || LcdHandler->InitState == 0)
		return;

	colorTable = LcdHandler->ColorTable;
	if (colorTable == 0)
		return;
	for (i = 0; i <= LCD_HEIGHT; i = (uint16_t)(i + LCD_LINESIZE))
	{
		ResetGuiBuffer(colorTable[COLOR_BLACK]);
		if (isValid && (table[row].VariablePointer > 0) &&
			(table[row].Color_1 < COLOR_INDEX_SIZE) &&
			(table[row].Color_2 < COLOR_INDEX_SIZE))
		{
			switch (table[row].FuncType)
			{
			case FUNC_TITLE:
				Format_Title(&table[row], colorTable);
				break;
			case FUNC_INT32:
				Format_Int32(&table[row], colorTable);
				break;
			case FUNC_HEX32:
				Format_Hex32(&table[row], colorTable);
				break;
			case FUNC_ASCII:
				Format_Ascii(&table[row], colorTable);
				break;
			case FUNC_INT16:
				Format_Int16(&table[row], colorTable);
				break;
			case FUNC_FLOAT:
				Format_Float3_3(&table[row], colorTable);
				break;
			case FUNC_BUFFER_STATUS:
				Format_BufferStatus(&table[row], colorTable);
				break;
			default:
				break;
			}
		}
		else
			isValid = 0;
		WriteGuiBuffer(row);
		row++;
	}
}

void DisplayIndexIncrement(void)
{
	DisplayIndex++;
	if (DisplayIndex >= NUMBER_OF_DISPLAY_LISTS)
		DisplayIndex = 0;
}

void DisplayIndexDecrement(void)
{
	if (--DisplayIndex < 0)
		DisplayIndex = NUMBER_OF_DISPLAY_LISTS - 1;
}
