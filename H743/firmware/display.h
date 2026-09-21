#pragma once
#ifndef display_HEADER
#define display_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    display.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Display surface used by the foreground UpdateScreen loop.
//          SPI3 ST7789 240x320.
//
////////////////////////////////////////////////////////////////////////////////

#include <stdint.h>
#include "displayList.h"
#include "LcdDefinitions.h"
#include "lcdspi.h"

extern int DisplayIndex;
extern uint32_t XmitDiagDisplay;
extern uint32_t UpdateDiagLcdFlag; /* 1 = send ssdDiagLCDLines on Com[2] */
extern int DiagLcdLineIndex;
extern char ssdDiagLCDLines[LCD_LINE_MAX_NUMBER][LCD_LINE_TEXT_LEN];

void Init_Display(SPI_LCD_HandleTypeDef *LcdHandler, uint8_t SpiIndex, color_mode_t colorMode);
void UpdateScreen(SPI_LCD_HandleTypeDef *LcdHandler, LcdVariableInfo *table);
void sendDiagLines(void);
void DisplayIndexIncrement(void);
void DisplayIndexDecrement(void);
void DisplayNoteMonZero(int axis); /* 407 LCD snap = 0 after CAN zero */

#endif
