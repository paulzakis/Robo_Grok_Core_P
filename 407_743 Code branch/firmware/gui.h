#pragma once
#include <stdint.h>
#include "LcdDefinitions.h"

extern uint16_t GUI_BUF[LCD_LINESIZE][MAX_LCD_SIZE];

void ResetGuiBuffer(uint16_t color);
void DrawPixel(uint16_t X, uint16_t Y, uint16_t color);
void DrawHLine(uint16_t X1, uint16_t X2, uint16_t Y, uint16_t color);
void DrawVLine(uint16_t X, uint16_t Y1, uint16_t Y2, uint16_t color);
void DrawLine(int16_t X1, int16_t Y1, int16_t X2, int16_t Y2, uint16_t color);
void FillRect(uint16_t X1, uint16_t Y1, uint16_t X2, uint16_t Y2, uint16_t color);
void DrawChar(uint16_t X, uint16_t Y, uint8_t chr, uint16_t color);
void DrawString(uint16_t X, uint16_t Y, char *str, uint16_t color);
