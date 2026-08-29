////////////////////////////////////////////////////////////////////////////////
//
// File:    st7789.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: ST7789 240x320 init and scanline writes. Register-level via lcdspi.
//
////////////////////////////////////////////////////////////////////////////////

#include "st7789.h"
#include "colortables.h"

void ST7789_WriteCommand(uint8_t lcd_command)
{
	LCD_CS_CLR;
	LCD_RS_CLR;
	LCD_SPI_Senddata(&lcd_command, 1, 1000);
	LCD_CS_SET;
}

void ST7789_WriteData_8bit(uint8_t lcd_data)
{
	LCD_CS_CLR;
	LCD_RS_SET;
	LCD_SPI_Senddata(&lcd_data, 1, 1000);
	LCD_CS_SET;
}

void ST7789_WriteData_16bit(uint16_t lcd_data)
{
	uint8_t lcd_data_buff[2];
	LCD_CS_CLR;
	LCD_RS_SET;
	lcd_data_buff[0] = (uint8_t)(lcd_data >> 8);
	lcd_data_buff[1] = (uint8_t)lcd_data;
	LCD_SPI_Senddata(lcd_data_buff, 2, 1000);
	LCD_CS_SET;
}

void ST7789_WriteBuff(uint16_t *DataBuff, uint16_t DataSize)
{
	LCD_CS_CLR;
	LCD_RS_SET;
	LCD_SPI_Senddata((uint8_t *)DataBuff, (uint32_t)DataSize * 2u, 1000);
	LCD_CS_SET;
}

void ST7789_WriteReg(uint8_t Command, uint8_t *Parameters, uint8_t NbParameters)
{
	uint8_t i;
	ST7789_WriteCommand(Command);
	for (i = 0; i < NbParameters; i++)
		ST7789_WriteData_8bit(Parameters[i]);
}

void ST7789_SetDirection(uint8_t direction)
{
	if (direction == LANDSCAPE)
	{
		ST7789_WriteCommand(0x36);
		ST7789_WriteData_8bit(0x70);
		LCDHandler->xOffset = MYLCD_YOFFSET;
		LCDHandler->yOffset = MYLCD_XOFFSET;
		LCDHandler->width = MYLCD_HEIGHT;
		LCDHandler->height = MYLCD_WIDTH;
	}
	else if (direction == PORTRAIT)
	{
		ST7789_WriteCommand(0x36);
		ST7789_WriteData_8bit(0x00);
		LCDHandler->xOffset = MYLCD_XOFFSET;
		LCDHandler->yOffset = MYLCD_YOFFSET;
		LCDHandler->width = MYLCD_WIDTH;
		LCDHandler->height = MYLCD_HEIGHT;
	}
	else if (direction == LANDSCAPE_ROT180)
	{
		ST7789_WriteCommand(0x36);
		ST7789_WriteData_8bit(0xA0);
		LCDHandler->xOffset = MYLCD_XOFFSET;
		LCDHandler->yOffset = MYLCD_YOFFSET;
		LCDHandler->width = MYLCD_HEIGHT;
		LCDHandler->height = MYLCD_WIDTH;
	}
	else if (direction == PORTRAIT_ROT180)
	{
		ST7789_WriteCommand(0x36);
		ST7789_WriteData_8bit(0xC0);
		LCDHandler->xOffset = MYLCD_XOFFSET;
		LCDHandler->yOffset = MYLCD_YOFFSET;
		LCDHandler->width = MYLCD_WIDTH;
		LCDHandler->height = MYLCD_HEIGHT;
	}
}

void ST7789_DisplayOn(void)
{
	ST7789_WriteReg(ST7789_DISPLAY_ON, 0, 0);
	ST7789_WriteReg(ST7789_SLEEP_OUT, 0, 0);
}

void ST7789_SetAddress(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
	ST7789_WriteCommand(0x2a);
	ST7789_WriteData_16bit(x1 + LCDHandler->xOffset);
	ST7789_WriteData_16bit(x2 + LCDHandler->xOffset);
	ST7789_WriteCommand(0x2b);
	ST7789_WriteData_16bit(y1 + LCDHandler->yOffset);
	ST7789_WriteData_16bit(y2 + LCDHandler->yOffset);
	ST7789_WriteCommand(0x2c);
}

static void ST7789_Init(color_mode_t colorMode)
{
	uint8_t parameter[14];

	ST7789_WriteReg(ST7789_SLEEP_IN, 0, 0);
	delayMsec(10);
	ST7789_WriteReg(0x01, 0, 0);
	delayMsec(200);
	ST7789_WriteReg(ST7789_SLEEP_OUT, 0, 0);
	delayMsec(120);

	parameter[0] = 0x00;
	ST7789_WriteReg(ST7789_NORMAL_DISPLAY, parameter, 1);
	parameter[0] = 0x05;
	ST7789_WriteReg(ST7789_COLOR_MODE, parameter, 1);
	ST7789_WriteReg(ST7789_DISPLAY_INVERSION, 0, 0);

	parameter[0] = 0x00;
	parameter[1] = 0x00;
	parameter[2] = 0x00;
	parameter[3] = 0xEF;
	ST7789_WriteReg(ST7789_CASET, parameter, 4);
	ST7789_WriteReg(ST7789_RASET, parameter, 4);

	parameter[0] = 0x0C;
	parameter[1] = 0x0C;
	parameter[2] = 0x00;
	parameter[3] = 0x33;
	parameter[4] = 0x33;
	ST7789_WriteReg(ST7789_PORCH_CTRL, parameter, 5);
	parameter[0] = 0x35;
	ST7789_WriteReg(ST7789_GATE_CTRL, parameter, 1);
	parameter[0] = 0x1F;
	ST7789_WriteReg(ST7789_VCOM_SET, parameter, 1);
	parameter[0] = 0x2C;
	ST7789_WriteReg(ST7789_LCM_CTRL, parameter, 1);
	parameter[0] = 0x01;
	parameter[1] = 0xC3;
	ST7789_WriteReg(ST7789_VDV_VRH_EN, parameter, 2);
	parameter[0] = 0x20;
	ST7789_WriteReg(ST7789_VDV_SET, parameter, 1);
	parameter[0] = 0x0F;
	ST7789_WriteReg(ST7789_FR_CTRL, parameter, 1);
	parameter[0] = 0xA4;
	parameter[1] = 0xA1;
	ST7789_WriteReg(ST7789_POWER_CTRL, parameter, 2);

	parameter[0] = 0xD0;
	parameter[1] = 0x08;
	parameter[2] = 0x11;
	parameter[3] = 0x08;
	parameter[4] = 0x0C;
	parameter[5] = 0x15;
	parameter[6] = 0x39;
	parameter[7] = 0x33;
	parameter[8] = 0x50;
	parameter[9] = 0x36;
	parameter[10] = 0x13;
	parameter[11] = 0x14;
	parameter[12] = 0x29;
	parameter[13] = 0x2D;
	ST7789_WriteReg(ST7789_PV_GAMMA_CTRL, parameter, 14);

	parameter[0] = 0xD0;
	parameter[1] = 0x08;
	parameter[2] = 0x10;
	parameter[3] = 0x08;
	parameter[4] = 0x06;
	parameter[5] = 0x06;
	parameter[6] = 0x39;
	parameter[7] = 0x44;
	parameter[8] = 0x51;
	parameter[9] = 0x0B;
	parameter[10] = 0x16;
	parameter[11] = 0x14;
	parameter[12] = 0x2F;
	parameter[13] = 0x31;
	ST7789_WriteReg(ST7789_NV_GAMMA_CTRL, parameter, 14);

	ST7789_DisplayOn();
	parameter[0] = 0x00;
	ST7789_WriteReg(ST7789_TEARING_EFFECT, parameter, 1);
	ST7789_WriteCommand(colorMode == COLOR_MODE_INVERT ? ST7789_COLOR_INVERT_ON : ST7789_COLOR_INVERT_OFF);
}

void FillRGBRect(int16_t row, int16_t linesize, uint16_t *buf)
{
	uint16_t *pData = buf;
	uint16_t ypos = (uint16_t)(row * linesize);
	uint16_t i;
	for (i = 0; i < (uint16_t)linesize; i++)
	{
		if (ypos + i > LCD_HEIGHT)
			break;
		ST7789_SetAddress(0, ypos + i, LCD_WIDTH, 1);
		ST7789_WriteBuff(pData, LCD_WIDTH);
		pData += MAX_LCD_SIZE;
	}
}

void Init_Display(SPI_LCD_HandleTypeDef *LcdHandler, uint8_t SpiIndex, color_mode_t colorMode)
{
	SetupMyLCD(LcdHandler, SpiIndex);
	LcdHandler->controller = MYLCD_CONTROLLER;
	LcdHandler->xOffset = MYLCD_XOFFSET;
	LcdHandler->yOffset = MYLCD_YOFFSET;
	LcdHandler->width = MYLCD_WIDTH;
	LcdHandler->height = MYLCD_HEIGHT;
	LcdHandler->orientation = MYLCD_ORIENTATION;
	LcdHandler->ColorTable = ColorNormalTable;
	ST7789_Init(colorMode);
	LcdHandler->InitState = 1;
	ST7789_SetDirection(MYLCD_ORIENTATION);
}
