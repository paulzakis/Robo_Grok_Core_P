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
#include "lcdspi.h"

extern int DisplayIndex;

void Init_Display(SPI_LCD_HandleTypeDef *LcdHandler, uint8_t SpiIndex, color_mode_t colorMode);
void UpdateScreen(SPI_LCD_HandleTypeDef *LcdHandler, LcdVariableInfo *table);
void DisplayIndexIncrement(void);
void DisplayIndexDecrement(void);

#endif
