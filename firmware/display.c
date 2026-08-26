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
#include <string.h>
#include "Main.h"
#include "lcdspi.h"
#include "st7789.h"
#include "gui.h"
#include "colortables.h"
#include "LcdDefinitions.h"

int DisplayIndex = 0; /* home page now includes parse G/X/Y/Z */
uint32_t XmitDiagDisplay = 1u;
uint32_t UpdateDiagLcdFlag = 1u; /* Com[2] 0x0B toggles remote LCD TX */
char ssdDiagLCDLines[LCD_LINE_MAX_NUMBER][LCD_LINE_TEXT_LEN];
int DiagLcdLineIndex;
static char sendSSDLCDLineTempBuffer[256];

static void WriteGuiBuffer(int row)
{
	FillRGBRect(row, LCD_LINESIZE, &GUI_BUF[0][0]);
}

static void StoreDiagLine(uint8_t row, const char *label, const char *val)
{
	uint16_t n = 0;

	if ((row >= LCD_LINE_MAX_NUMBER) || (XmitDiagDisplay == 0u))
		return;
	if (label == 0)
		label = "";
	if (val == 0)
		val = "";
	while ((*label != 0) && (n < (uint16_t)SSD_VALUE_COL) &&
		(n < (uint16_t)(LCD_LINE_TEXT_LEN - 1u)))
		ssdDiagLCDLines[row][n++] = *label++;
	while (n < (uint16_t)SSD_VALUE_COL)
	{
		if (n >= (uint16_t)(LCD_LINE_TEXT_LEN - 1u))
			break;
		ssdDiagLCDLines[row][n++] = ' ';
	}
	while ((*val != 0) && (n < (uint16_t)(LCD_LINE_TEXT_LEN - 1u)))
		ssdDiagLCDLines[row][n++] = *val++;
	ssdDiagLCDLines[row][n] = 0;
}

static void Format_Int32(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	char strTempVal[40];
	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	sprintf(strTempVal, "%d ", (int)(*((uint32_t *)varInfo->VariablePointer)));
	DrawString(VALUE_POS, PADDING, strTempVal, colorTable[varInfo->Color_2]);
	StoreDiagLine(row, varInfo->Label, strTempVal);
}

static void Format_Hex32(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	char strTempVal[40];
	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	sprintf(strTempVal, "%08X ", (unsigned)(*((uint32_t *)varInfo->VariablePointer)));
	DrawString(VALUE_POS, PADDING, strTempVal, colorTable[varInfo->Color_2]);
	StoreDiagLine(row, varInfo->Label, strTempVal);
}

static void Format_Ascii(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	const char *s = (char *)varInfo->VariablePointer;
	char strTempVal[40];

	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	if ((s == 0) || (s[0] == 0))
		s = "-";
	snprintf(strTempVal, sizeof(strTempVal), "%-16s", s);
	DrawString(VALUE_POS, PADDING, strTempVal, colorTable[varInfo->Color_2]);
	StoreDiagLine(row, varInfo->Label, strTempVal);
}

static void Format_Int16(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	char strTempVal[40];
	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	sprintf(strTempVal, "%d ", (int)(*((uint16_t *)varInfo->VariablePointer)));
	DrawString(VALUE_POS, PADDING, strTempVal, colorTable[varInfo->Color_2]);
	StoreDiagLine(row, varInfo->Label, strTempVal);
}

static void Format_Float3_3(uint8_t row, void *info, uint16_t *colorTable)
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
	StoreDiagLine(row, varInfo->Label, strTempVal);
}

static void Format_MotorStatus(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	MotorStructure *M;
	char strTempVal[40];
	uint32_t ax;

	ax = varInfo->Offset;
	if (ax >= (uint32_t)MAX_NUMBER_OF_MOTORS)
		ax = 0;
	M = &Motors[ax];
	snprintf(strTempVal, sizeof(strTempVal), "p%ld d%ld t%lu r%lu",
		(long)M->PULSES_IN_MOVE, (long)M->DIRECTION,
		(unsigned long)M->MasterTicksPerStep,
		(unsigned long)M->Plus1StepCount);
	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	DrawString(VALUE_POS - 20, PADDING, strTempVal, colorTable[varInfo->Color_2]);
	StoreDiagLine(row, varInfo->Label, strTempVal);
}

static void Format_Title(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	DrawString(30, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	DrawHLine(0, 20, LCD_LINESIZE / 2, colorTable[varInfo->Color_2]);
	DrawHLine((uint16_t)(LCD_WIDTH - 20), LCD_WIDTH - 1, LCD_LINESIZE / 2, colorTable[varInfo->Color_2]);
	if ((row < LCD_LINE_MAX_NUMBER) && XmitDiagDisplay)
		snprintf(ssdDiagLCDLines[row], LCD_LINE_TEXT_LEN, "----   %s ------", varInfo->Label);
}

/* Same pattern as ROBO25 Format_MotorStatus: label plus a packed status object. */
static void Format_BufferStatus(uint8_t row, void *info, uint16_t *colorTable)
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
	StoreDiagLine(row, varInfo->Label, strTempVal);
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
				Format_Title((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_INT32:
				Format_Int32((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_HEX32:
				Format_Hex32((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_ASCII:
				Format_Ascii((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_INT16:
				Format_Int16((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_FLOAT:
				Format_Float3_3((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_BUFFER_STATUS:
				Format_BufferStatus((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_MOTOR_STATUS:
				Format_MotorStatus((uint8_t)row, &table[row], colorTable);
				break;
			default:
				break;
			}
		}
		else
		{
			isValid = 0;
			if (row < LCD_LINE_MAX_NUMBER)
				ssdDiagLCDLines[row][0] = 0;
		}
		WriteGuiBuffer(row);
		row++;
	}
	while (row < LCD_LINE_MAX_NUMBER)
	{
		ssdDiagLCDLines[row][0] = 0;
		row++;
	}
	sendDiagLines();
}

void sendDiagLines(void)
{
	uint8_t i;
	uint8_t line;

	if (XmitDiagDisplay == 0u)
		return;
	if (UpdateDiagLcdFlag == 0u)
		return;
	if (Com[COM_UART2].HwKind != COM_HW_UART)
		return;
	if (Com[COM_UART2].UartHandler == 0)
		return;
	if (DiagLcdLineIndex >= LCD_LINE_MAX_NUMBER)
		DiagLcdLineIndex = 0;

	sprintf(sendSSDLCDLineTempBuffer, "L%d*", DiagLcdLineIndex + 10);
	for (i = 0; i < (uint8_t)LCD_LINE_SEND_LINES_AT_ONE_TIME; i++)
	{
		line = (uint8_t)(DiagLcdLineIndex + i);
		if (line >= LCD_LINE_MAX_NUMBER)
			break;
		if (i != 0u)
			strcat(sendSSDLCDLineTempBuffer, ",");
		if (ssdDiagLCDLines[line][0] != 0)
			strcat(sendSSDLCDLineTempBuffer, ssdDiagLCDLines[line]);
		else
			strcat(sendSSDLCDLineTempBuffer, " ");
	}
	strcat(sendSSDLCDLineTempBuffer, "\n");
	if (AddSerialStringToBuffer(&Com[COM_UART2].TxBuffer, sendSSDLCDLineTempBuffer) == 0)
		return;
	DiagLcdLineIndex += LCD_LINE_SEND_LINES_AT_ONE_TIME;
	if (DiagLcdLineIndex >= LCD_LINE_MAX_NUMBER)
		DiagLcdLineIndex = 0;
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
