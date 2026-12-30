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

int DisplayIndex = 7; /* boot on live axis counters */
uint32_t XmitDiagDisplay = 1u;
uint32_t UpdateDiagLcdFlag = 1u; /* Com[2] 0x0B toggles remote LCD TX */
char ssdDiagLCDLines[LCD_LINE_MAX_NUMBER][LCD_LINE_TEXT_LEN];
int DiagLcdLineIndex;
static char sendSSDLCDLineTempBuffer[256];
static int32_t monLcdSnap[MAX_NUMBER_OF_MOTORS];
static uint32_t monLcdSnapValid;

void DisplayNoteMonZero(int axis)
{
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	monLcdSnap[axis] = 0;
}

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
	sprintf(strTempVal, "%d ", (int)(*((int32_t *)varInfo->VariablePointer)));
	{
		uint16_t vx = VALUE_POS;
		if (varInfo->Label[8] != 0)
			vx = 148;
		DrawString(vx, PADDING, strTempVal, colorTable[varInfo->Color_2]);
	}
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

#define HOME_BOX_Y1     2u
#define HOME_BOX_Y2     16u
#define HOME_BOX_W      20u
#define HOME_BOX_H1_X   188u
#define HOME_BOX_H2_X   214u
#define HOME_BOX_BRD    2u
#define COL_ID          4u
#define COL_PULSE       48u
#define COL_UNITS       120u
#define COL_UNITCH      176u

static void fmt_f3(char *buf, size_t n, float v)
{
	int ip;
	int frac;
	int neg;

	if ((buf == 0) || (n < 4u))
		return;
	neg = 0;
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
	snprintf(buf, n, "%s%d.%03d", neg ? "-" : "", ip, frac);
}

static void fmt_units3(char *buf, size_t n, int32_t pulses, float upu)
{
	float v;
	int ip;
	int frac;
	int neg;

	if ((buf == 0) || (n < 4u))
		return;
	if (upu <= 0.0f)
		upu = 0.01f;
	v = (float)pulses * upu;
	neg = 0;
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
		snprintf(buf, n, "-%04d.%03d", ip, frac);
	else
		snprintf(buf, n, "%04d.%03d", ip, frac);
}

static void draw_home_sensor_box(uint16_t x, uint16_t *colorTable,
	boolean enabled, sensorState_t state)
{
	uint16_t x2;
	uint16_t border;
	uint16_t fill;

	x2 = (uint16_t)(x + HOME_BOX_W);
	if (enabled == FALSE)
	{
		border = colorTable[COLOR_GRAY];
		fill = colorTable[COLOR_BLACK];
	}
	else if (state == SENSOR_TRIPPED)
	{
		border = colorTable[COLOR_LIME];
		fill = colorTable[COLOR_LIME];
	}
	else
	{
		border = colorTable[COLOR_RED];
		fill = colorTable[COLOR_RED];
	}
	FillRect(x, HOME_BOX_Y1, x2, HOME_BOX_Y2, border);
	FillRect((uint16_t)(x + HOME_BOX_BRD), (uint16_t)(HOME_BOX_Y1 + HOME_BOX_BRD),
		(uint16_t)(x2 - HOME_BOX_BRD), (uint16_t)(HOME_BOX_Y2 - HOME_BOX_BRD), fill);
}

static MotorStructure *motor_from_position_ptr(uint32_t p)
{
	int i;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if ((uint32_t)&Motors[i].POSITION == p)
			return &Motors[i];
	}
	return 0;
}

static sensorState_t home_pin_state(pinType pin, const sensorStruct *s)
{
	uint32_t high;

	high = pinRead(pin);
	if ((s != 0) && (s->Polarity == ACTIVE_LOW))
		return high ? SENSOR_OPEN : SENSOR_TRIPPED;
	return high ? SENSOR_TRIPPED : SENSOR_OPEN;
}

static void Format_MotorStatus(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	MotorStatusStruct *ms;
	MotorStructure *M;
	char SSD_string[48];
	char posStr[16];
	char uStr[16];
	int32_t pos;
	sensorState_t h1st;
	sensorState_t h2st;
	boolean h1en;
	boolean h2en;
	char h1ch;
	char h2ch;

	ms = (MotorStatusStruct *)varInfo->VariablePointer;
	M = 0;
	pos = 0;
	h1en = FALSE;
	h2en = FALSE;
	h1st = SENSOR_OPEN;
	h2st = SENSOR_OPEN;
	if (ms != 0)
	{
		if (ms->MotorPosition != 0u)
			pos = *(int32_t *)ms->MotorPosition;
		M = motor_from_position_ptr(ms->MotorPosition);
		if (M != 0)
		{
			h1en = M->HomeSense.Enabled;
			h2en = M->FineHomeSense.Enabled;
			h1st = home_pin_state(ms->GrossHomePin, &M->HomeSense);
			h2st = home_pin_state(ms->FineHome, &M->FineHomeSense);
		}
		else
		{
			h1st = home_pin_state(ms->GrossHomePin, 0);
			h2st = home_pin_state(ms->FineHome, 0);
		}
	}
	h1ch = ((h1en != FALSE) && (h1st == SENSOR_TRIPPED)) ? '#' : '-';
	h2ch = ((h2en != FALSE) && (h2st == SENSOR_TRIPPED)) ? '#' : '-';
	snprintf(posStr, sizeof(posStr), "%ld", (long)pos);
	if (M != 0)
		fmt_f3(uStr, sizeof(uStr), AxisWorkUnits((int)(M - Motors)));
	else
		snprintf(uStr, sizeof(uStr), "0.000");
	snprintf(SSD_string, sizeof(SSD_string), "%ld %s %c %c",
		(long)pos, uStr, h1ch, h2ch);
	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	DrawString(COL_PULSE, PADDING, posStr, colorTable[varInfo->Color_2]);
	DrawString(COL_UNITS, PADDING, uStr, colorTable[varInfo->Color_2]);
	draw_home_sensor_box(HOME_BOX_H1_X, colorTable, h1en, h1st);
	draw_home_sensor_box(HOME_BOX_H2_X, colorTable, h2en, h2st);
	StoreDiagLine(row, varInfo->Label, SSD_string);
}

static void Format_MajorDiag(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	char strTempVal[40];
	char ax = 'X';
	int i = MovePlan.majorAxis;

	if ((i >= 0) && (i < (int)MAX_NUMBER_OF_MOTORS))
		ax = getAxisLabel(i);
	snprintf(strTempVal, sizeof(strTempVal), "%c  M_PTG %lu",
		ax, (unsigned long)DiagMptg);
	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	DrawString(VALUE_POS - 20, PADDING, strTempVal, colorTable[varInfo->Color_2]);
	StoreDiagLine(row, varInfo->Label, strTempVal);
}

static void Format_ShadX(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	char strTempVal[40];

	snprintf(strTempVal, sizeof(strTempVal), "L1 %lu  T4 %lu",
		(unsigned long)Lptim1Cnt, (unsigned long)Tim4Cnt);
	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	DrawString(VALUE_POS - 20, PADDING, strTempVal, colorTable[varInfo->Color_2]);
	StoreDiagLine(row, varInfo->Label, strTempVal);
}

#define COL_LOC  36
#define COL_TGT  110
#define COL_DLT  178

static void Format_ColHdr(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;

	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	DrawString(COL_LOC, PADDING, "PULSE", colorTable[varInfo->Color_2]);
	DrawString(COL_TGT, PADDING, "UNITS", colorTable[varInfo->Color_2]);
	DrawString(COL_DLT, PADDING, "DLT", colorTable[varInfo->Color_2]);
	StoreDiagLine(row, "Ax", "PULSE UNITS DLT");
}

static void Format_AxisLive(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	MotorStructure *M;
	char sLoc[16];
	char sTgt[16];
	char sDlt[16];
	char strTempVal[52];
	uint32_t ax;
	int32_t loc;
	int32_t dlt;

	ax = varInfo->Offset;
	if (ax >= (uint32_t)MAX_NUMBER_OF_MOTORS)
		ax = 0;
	M = &Motors[ax];
	loc = (MotionIsMonitor() && monLcdSnapValid) ? monLcdSnap[ax] : M->POSITION;
	dlt = M->PULSES_TO_GO;
	snprintf(sLoc, sizeof(sLoc), "%ld", (long)loc);
	fmt_f3(sTgt, sizeof(sTgt), AxisWorkUnits((int)ax));
	snprintf(sDlt, sizeof(sDlt), "%ld", (long)dlt);
	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	DrawString(COL_LOC, PADDING, sLoc, colorTable[varInfo->Color_2]);
	DrawString(COL_TGT, PADDING, sTgt, colorTable[varInfo->Color_2]);
	DrawString(COL_DLT, PADDING, sDlt, colorTable[varInfo->Color_2]);
	snprintf(strTempVal, sizeof(strTempVal), "%s %s %s", sLoc, sTgt, sDlt);
	StoreDiagLine(row, varInfo->Label, strTempVal);
}

static void Format_HomeHdr(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;

	DrawString(LEFT_PADDING, PADDING, varInfo->Label, colorTable[varInfo->Color_1]);
	DrawString(COL_PULSE, PADDING, "PULSE", colorTable[varInfo->Color_2]);
	DrawString(COL_UNITS, PADDING, "UNITS", colorTable[varInfo->Color_2]);
	DrawString(HOME_BOX_H1_X, PADDING, "H1", colorTable[varInfo->Color_2]);
	DrawString(HOME_BOX_H2_X, PADDING, "H2", colorTable[varInfo->Color_2]);
	StoreDiagLine(row, "AXIS", "PULSE UNITS H1 H2");
}

static void Format_MonHdr(uint8_t row, void *info, uint16_t *colorTable)
{
	(void)info;
	DrawString(COL_ID, PADDING, "Ax_T", colorTable[COLOR_YELLOW]);
	if (MotionIsMonitor())
	{
		DrawString(COL_PULSE, PADDING, "CNT", colorTable[COLOR_YELLOW]);
		StoreDiagLine(row, "Ax_T", "CNT");
	}
	else
	{
		DrawString(COL_PULSE, PADDING, "743 DEG", colorTable[COLOR_YELLOW]);
		DrawString(COL_UNITS, PADDING, "407 PLS", colorTable[COLOR_YELLOW]);
		StoreDiagLine(row, "Ax_T", "743 DEG 407 PLS");
	}
	DrawString(HOME_BOX_H1_X, PADDING, "H1", colorTable[COLOR_YELLOW]);
	DrawString(HOME_BOX_H2_X, PADDING, "H2", colorTable[COLOR_YELLOW]);
}

/* Joint angle, two decimals, right aligned to the 8-character pulse column.
   Same number as >PO: (pulses/PPU + M216 + fixture). Linear axes are mm: 'm'. */
static void fmt_work_units(char *buf, size_t n, int axis)
{
	char num[16];
	float v = AxisWorkUnits(axis);
	long hundredths;
	int neg = 0;

	if (v < 0.0f)
	{
		neg = 1;
		v = -v;
	}
	hundredths = (long)(v * 100.0f + 0.5f);
	if (hundredths == 0)
		neg = 0; /* no "-0.00" */
	snprintf(num, sizeof(num), "%s%ld.%02ld%s", neg ? "-" : "",
		hundredths / 100, hundredths % 100,
		(Motors[axis].AxisType == ROTARY) ? "" : "m");
	snprintf(buf, n, "%8s", num);
}

static void Format_MonCount(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	MotorStructure *M;
	char id[8];
	char sCnt[16];
	char sUnits[16];
	char ssd[48];
	uint32_t ax;
	int timn;
	int32_t cnt;

	ax = varInfo->Offset;
	if (ax >= (uint32_t)MAX_NUMBER_OF_MOTORS)
		ax = 0;
	M = &Motors[ax];
	timn = MonitorTimerNumber((int)ax);
	if (MotionIsMonitor() && monLcdSnapValid)
		cnt = monLcdSnap[ax];
	else if (MotionIsMonitor())
		cnt = MonitorReadCount((int)ax);
	else
		cnt = M->POSITION;
	if (cnt < 0)
		snprintf(sCnt, sizeof(sCnt), "-%07ld", (long)(-cnt));
	else
		snprintf(sCnt, sizeof(sCnt), "%08ld", (long)cnt);
	if (MotionIsMonitor())
		fmt_units3(sUnits, sizeof(sUnits), cnt, M->UnitsPerPulse);
	else
	{
		int32_t c407 = CanMonCount((int)ax);
		fmt_work_units(sCnt, sizeof(sCnt), (int)ax); /* 743 column in degrees, 407 in pulses */
		if (c407 < 0)
			snprintf(sUnits, sizeof(sUnits), "-%07ld", (long)(-c407));
		else
			snprintf(sUnits, sizeof(sUnits), "%08ld", (long)c407);
	}
	snprintf(id, sizeof(id), "%c_%d", M->AxisLabel, timn);
	DrawString(COL_ID, PADDING, id, colorTable[varInfo->Color_1]);
	DrawString(COL_PULSE, PADDING, sCnt, colorTable[varInfo->Color_2]);
	DrawString(COL_UNITS, PADDING, sUnits, colorTable[varInfo->Color_2]);
	{
		sensorState_t h1st;
		sensorState_t h2st;
		char h1;
		char h2;

		h1st = home_pin_state(M->Timer.Home1, &M->HomeSense);
		h2st = home_pin_state(M->Timer.Home2, &M->FineHomeSense);
		draw_home_sensor_box(HOME_BOX_H1_X, colorTable, M->HomeSense.Enabled, h1st);
		draw_home_sensor_box(HOME_BOX_H2_X, colorTable, M->FineHomeSense.Enabled, h2st);
		h1 = (M->HomeSense.Enabled == FALSE) ? '.' :
			((h1st == SENSOR_TRIPPED) ? '#' : '-');
		h2 = (M->FineHomeSense.Enabled == FALSE) ? '.' :
			((h2st == SENSOR_TRIPPED) ? '#' : '-');
		snprintf(ssd, sizeof(ssd), "%s %s %s %c %c", id, sCnt, sUnits, h1, h2);
	}
	StoreDiagLine(row, id, ssd);
}

static void Format_JointHdr(uint8_t row, void *info, uint16_t *colorTable)
{
	(void)info;
	DrawString(COL_ID, PADDING, "Ax_T", colorTable[COLOR_YELLOW]);
	DrawString(COL_PULSE, PADDING, "PULSE", colorTable[COLOR_YELLOW]);
	DrawString(COL_UNITS, PADDING, "DEG/mm", colorTable[COLOR_YELLOW]);
	DrawString(HOME_BOX_H1_X, PADDING, "H1", colorTable[COLOR_YELLOW]);
	DrawString(HOME_BOX_H2_X, PADDING, "H2", colorTable[COLOR_YELLOW]);
	StoreDiagLine(row, "Ax_T", "PULSE DEG/mm H1 H2");
}

static void pin_port_name(pinType pin, char *out, int n)
{
	static const char letters[] = "ABCDEFGH";
	uint32_t port;
	uint32_t bit;

	if ((out == 0) || (n < 4))
		return;
	if (pin == PIN_UNDEFINED)
	{
		snprintf(out, (size_t)n, "--");
		return;
	}
	port = pinExtractPortNum(pin);
	bit = pinExtractPinNum(pin);
	if (port >= 8u)
	{
		snprintf(out, (size_t)n, "??");
		return;
	}
	snprintf(out, (size_t)n, "P%c%lu", letters[port], (unsigned long)bit);
}

static void Format_PinHdr(uint8_t row, void *info, uint16_t *colorTable)
{
	(void)info;
	DrawString(LEFT_PADDING, PADDING, "Ax Tmr STEP DIR", colorTable[COLOR_YELLOW]);
	StoreDiagLine(row, "Ax", "Tmr STEP DIR");
}

static void Format_PinRow(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	MotorStructure *M;
	char line[40];
	char step[8];
	char dir[8];
	uint32_t ax;
	int timn;

	ax = varInfo->Offset;
	if (ax >= (uint32_t)MAX_NUMBER_OF_MOTORS)
		ax = 0;
	M = &Motors[ax];
	timn = MonitorTimerNumber((int)ax);
	pin_port_name(M->Timer.Ch1, step, (int)sizeof(step));
	pin_port_name(M->Timer.Ch2, dir, (int)sizeof(dir));
	snprintf(line, sizeof(line), "%c TIM%d %s %s", M->AxisLabel, timn, step, dir);
	DrawString(LEFT_PADDING, PADDING, line, colorTable[varInfo->Color_2]);
	StoreDiagLine(row, varInfo->Label, line);
}

/* Rotary M214: POSITION * UnitsPerPulse is degrees (G28 copies M216).
   Linear: same math is millimetres. */
static void Format_JointLive(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	MotorStructure *M;
	char id[8];
	char sCnt[16];
	char sVal[16];
	char ssd[48];
	uint32_t ax;
	int timn;
	int32_t cnt;
	sensorState_t h1st;
	sensorState_t h2st;
	char h1;
	char h2;
	char unitCh;

	ax = varInfo->Offset;
	if (ax >= (uint32_t)MAX_NUMBER_OF_MOTORS)
		ax = 0;
	M = &Motors[ax];
	timn = MonitorTimerNumber((int)ax);
	cnt = (MotionIsMonitor() && monLcdSnapValid) ? monLcdSnap[ax] : M->POSITION;
	if (cnt < 0)
		snprintf(sCnt, sizeof(sCnt), "-%07ld", (long)(-cnt));
	else
		snprintf(sCnt, sizeof(sCnt), "%08ld", (long)cnt);
	fmt_units3(sVal, sizeof(sVal), cnt, M->UnitsPerPulse);
	if (M->AxisType == ROTARY) unitCh = 'd'; /* degrees */
	else unitCh = 'm'; /* millimetres */
	snprintf(id, sizeof(id), "%c_%d", M->AxisLabel, timn);
	DrawString(COL_ID, PADDING, id, colorTable[varInfo->Color_1]);
	DrawString(COL_PULSE, PADDING, sCnt, colorTable[varInfo->Color_2]);
	DrawString(COL_UNITS, PADDING, sVal, colorTable[varInfo->Color_2]);
	{
		char unitStr[2];

		unitStr[0] = unitCh;
		unitStr[1] = 0;
		DrawString(COL_UNITCH, PADDING, unitStr, colorTable[COLOR_YELLOW]);
	}
	h1st = home_pin_state(M->Timer.Home1, &M->HomeSense);
	h2st = home_pin_state(M->Timer.Home2, &M->FineHomeSense);
	draw_home_sensor_box(HOME_BOX_H1_X, colorTable, M->HomeSense.Enabled, h1st);
	draw_home_sensor_box(HOME_BOX_H2_X, colorTable, M->FineHomeSense.Enabled, h2st);
	h1 = (M->HomeSense.Enabled == FALSE) ? '.' :
		((h1st == SENSOR_TRIPPED) ? '#' : '-');
	h2 = (M->FineHomeSense.Enabled == FALSE) ? '.' :
		((h2st == SENSOR_TRIPPED) ? '#' : '-');
	snprintf(ssd, sizeof(ssd), "%s %s %s%c %c %c", id, sCnt, sVal, unitCh, h1, h2);
	StoreDiagLine(row, id, ssd);
}

static void Format_Title(uint8_t row, void *info, uint16_t *colorTable)
{
	LcdVariableInfo *varInfo = (LcdVariableInfo *)info;
	char *title;

	title = varInfo->Label;
	if (varInfo->VariablePointer > 1u)
		title = (char *)varInfo->VariablePointer;
	DrawString(4, PADDING, title, colorTable[varInfo->Color_1]);
	if ((row < LCD_LINE_MAX_NUMBER) && XmitDiagDisplay)
		snprintf(ssdDiagLCDLines[row], LCD_LINE_TEXT_LEN, "----   %s ------", title);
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
	int ax;
	uint32_t primask;

	if (LcdHandler == 0 || LcdHandler->InitState == 0)
		return;

	colorTable = LcdHandler->ColorTable;
	if (colorTable == 0)
		return;

	/* One CNT read per axis per frame. SPI paint takes tens of ms. */
	if (MotionIsMonitor())
	{
		primask = __get_PRIMASK();
		__disable_irq();
		for (ax = 0; ax < (int)MAX_NUMBER_OF_MOTORS; ax++)
			monLcdSnap[ax] = Motors[ax].POSITION;
		__set_PRIMASK(primask);
		monLcdSnapValid = 1u;
	}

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
			case FUNC_MAJOR_DIAG:
				Format_MajorDiag((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_SHAD_X:
				Format_ShadX((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_AXIS_LIVE:
				Format_AxisLive((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_COL_HDR:
				Format_ColHdr((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_HOME_HDR:
				Format_HomeHdr((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_MON_HDR:
				Format_MonHdr((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_MON_COUNT:
				Format_MonCount((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_JOINT_HDR:
				Format_JointHdr((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_JOINT_LIVE:
				Format_JointLive((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_PIN_HDR:
				Format_PinHdr((uint8_t)row, &table[row], colorTable);
				break;
			case FUNC_PIN_ROW:
				Format_PinRow((uint8_t)row, &table[row], colorTable);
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
