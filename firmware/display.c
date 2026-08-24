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

int DisplayIndex = 0;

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

static void Format_Title(void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	DrawString(30, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	DrawHLine(0, 20, LCD_LINESIZE / 2, colorTable[varInfo->Color_2]);
	DrawHLine((uint16_t)(LCD_WIDTH - 20), LCD_WIDTH - 1, LCD_LINESIZE / 2, colorTable[varInfo->Color_2]);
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
	for (i = 0; i <= LCD_HEIGHT; i = (uint16_t)(i + LCD_LINESIZE))
	{
		ResetGuiBuffer(colorTable[COLOR_BLACK]);
		if (isValid && table[row].VariablePointer > 0)
		{
			switch (table[row].FuncType)
			{
			case FUNC_TITLE:
				Format_Title(&table[row], colorTable);
				break;
			case FUNC_INT32:
				Format_Int32(&table[row], colorTable);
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
	if (++DisplayIndex >= NUMBER_OF_DISPLAY_LISTS)
		DisplayIndex = 0;
}

void DisplayIndexDecrement(void)
{
	if (--DisplayIndex < 0)
		DisplayIndex = NUMBER_OF_DISPLAY_LISTS - 1;
}
