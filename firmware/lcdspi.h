#pragma once
#include <stdint.h>
#include "PinOut.h"
#include "LcdDefinitions.h"

typedef struct
{
	SPI_TypeDef *SpiHandle;
	uint32_t PinType_RST;
	uint32_t PinType_CS;
	uint32_t PinType_RS;
	uint32_t PinType_SCK;
	uint32_t PinType_MOSI;
	uint16_t RST_Pin;
	GPIO_TypeDef *RST_Port;
	uint16_t CS_Pin;
	GPIO_TypeDef *CS_Port;
	uint16_t RS_Pin;
	GPIO_TypeDef *RS_Port;
	uint16_t xOffset;
	uint16_t yOffset;
	uint16_t width;
	uint16_t height;
	uint16_t orientation;
	uint16_t controller;
	uint16_t InitState;
	uint16_t *ColorTable;
} SPI_LCD_HandleTypeDef;

extern SPI_LCD_HandleTypeDef *LCDHandler;
extern SPI_LCD_HandleTypeDef LCDSpi1;

#define LCD_RS_SET   LCDHandler->RS_Port->BSRR = LCDHandler->RS_Pin
#define LCD_RS_CLR   LCDHandler->RS_Port->BSRR = ((uint32_t)LCDHandler->RS_Pin << 16)
#define LCD_CS_CLR   LCDHandler->CS_Port->BSRR = ((uint32_t)LCDHandler->CS_Pin << 16)
#define LCD_CS_SET   LCDHandler->CS_Port->BSRR = LCDHandler->CS_Pin
#define LCD_RST_CLR  LCDHandler->RST_Port->BSRR = ((uint32_t)LCDHandler->RST_Pin << 16)
#define LCD_RST_SET  LCDHandler->RST_Port->BSRR = LCDHandler->RST_Pin

void delayMsec(uint32_t ms);
void SetupMyLCD(SPI_LCD_HandleTypeDef *LcdHandler, int SPIIndex);
int32_t LCD_SPI_Senddata(uint8_t *pdata, uint32_t length, uint32_t timeout);
