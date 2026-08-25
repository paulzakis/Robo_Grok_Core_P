////////////////////////////////////////////////////////////////////////////////
//
// File:    gui.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Line-buffer drawing into GUI_BUF, then SPI via FillRGBRect.
//
////////////////////////////////////////////////////////////////////////////////

#include "gui.h"
#include "font16.h"

uint16_t GUI_BUF[LCD_LINESIZE][MAX_LCD_SIZE];

#ifndef MIN
#define MIN(a, b)  (((a) < (b)) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b)  (((a) > (b)) ? (a) : (b))
#endif
#ifndef ABS
#define ABS(a)     ((a) > 0 ? (a) : -(a))
#endif

void ResetGuiBuffer(uint16_t color)
{
	uint16_t i, j;
	for (i = 0; i < LCD_LINESIZE; i++)
	{
		for (j = 0; j < LCD_WIDTH; j++)
			GUI_BUF[i][j] = color;
	}
}

void DrawPixel(uint16_t X, uint16_t Y, uint16_t color)
{
	if (Y < LCD_LINESIZE && X < LCD_WIDTH)
		GUI_BUF[Y][X] = color;
}

void DrawHLine(uint16_t X1, uint16_t X2, uint16_t Y, uint16_t color)
{
	uint16_t i;
	if (Y >= LCD_LINESIZE)
		return;
	for (i = X1; i <= X2; i++)
	{
		if (i < LCD_WIDTH)
			GUI_BUF[Y][i] = color;
	}
}

void DrawVLine(uint16_t X, uint16_t Y1, uint16_t Y2, uint16_t color)
{
	uint16_t i;
	if (X >= LCD_WIDTH)
		return;
	for (i = Y1; i <= Y2; i++)
	{
		if (i < LCD_LINESIZE)
			GUI_BUF[i][X] = color;
	}
}

void DrawLine(int16_t X1, int16_t Y1, int16_t X2, int16_t Y2, uint16_t color)
{
	float m;
	uint32_t xstart, xend, i;
	uint16_t y;

	if ((X2 - X1 == 0) && (Y2 - Y1 == 0))
	{
		DrawPixel((uint16_t)X2, (uint16_t)Y2, color);
		return;
	}
	if (X2 - X1 == 0)
	{
		DrawVLine((uint16_t)X1, (uint16_t)MIN(Y1, Y2), (uint16_t)MAX(Y1, Y2), color);
		return;
	}
	if (Y2 - Y1 == 0)
	{
		DrawHLine((uint16_t)MIN(X1, X2), (uint16_t)MAX(X1, X2), (uint16_t)Y1, color);
		return;
	}
	m = (float)(Y2 - Y1) / (float)(X2 - X1);
	xstart = (uint32_t)MIN(X1, X2);
	xend = (uint32_t)MAX(X1, X2);
	for (i = xstart; i < xend; i++)
	{
		if (i >= LCD_WIDTH)
			break;
		y = (uint16_t)(m * (float)((int32_t)i - X1) + (float)Y1);
		if (y < LCD_LINESIZE)
			GUI_BUF[y][i] = color;
	}
}

void FillRect(uint16_t X1, uint16_t Y1, uint16_t X2, uint16_t Y2, uint16_t color)
{
	uint16_t i, j;
	for (i = Y1; i < Y2 && i < LCD_LINESIZE; i++)
	{
		for (j = X1; j < X2 && j < LCD_WIDTH; j++)
			GUI_BUF[i][j] = color;
	}
}

void DrawChar(uint16_t X, uint16_t Y, uint8_t chr, uint16_t color)
{
	uint8_t temp, t1, t;
	uint16_t y0 = Y;
	uint16_t x0 = X;
	uint32_t h = LCD_LINESIZE;
	uint32_t w = LCD_WIDTH;
	uint16_t count = 0;

	chr = (uint8_t)(chr - ' ');
	for (t = 0; t < GUI_FONT_SIZE; t++)
	{
		temp = asc2_1608[chr][t];
		for (t1 = 0; t1 < 8; t1++)
		{
			if (temp & 0x80)
			{
				uint16_t yindex = (uint16_t)(y0 + count);
				uint16_t xindex = (uint16_t)(x0 + t / 2);
				if ((yindex < LCD_LINESIZE) && (xindex < MAX_LCD_SIZE))
					GUI_BUF[yindex][xindex] = color;
			}
			count++;
			if (count >= GUI_FONT_SIZE)
				count = 0;
			temp <<= 1;
			Y++;
			if (Y >= h)
				return;
			if ((Y - y0) == GUI_FONT_SIZE)
			{
				Y = y0;
				X++;
				if (X >= w)
					return;
				break;
			}
		}
	}
}

void DrawString(uint16_t X, uint16_t Y, char *str, uint16_t color)
{
	uint16_t x0 = X;
	uint16_t n;
	char ch;

	if (str == 0)
		return;
	for (n = 0; n < LCD_WIDTH; n++)
	{
		ch = str[n];
		if ((ch < ' ') || (ch > '~'))
			break;
		if (X >= LCD_WIDTH)
		{
			X = x0;
			Y = (uint16_t)(Y + GUI_FONT_SIZE);
		}
		if (Y >= LCD_LINESIZE)
			break;
		DrawChar(X, Y, (uint8_t)ch, color);
		X = (uint16_t)(X + GUI_FONT_SIZE / 2);
	}
}
