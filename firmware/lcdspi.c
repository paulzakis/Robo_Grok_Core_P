////////////////////////////////////////////////////////////////////////////////
//
// File:    lcdspi.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: SPI3 bit-bang-free LCD bus. F407 uses classic SPI; H743 uses the
//          STM32H7 SPI block. No HAL.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"
#include "lcdspi.h"

SPI_LCD_HandleTypeDef *LCDHandler;

void delayMsec(uint32_t ms)
{
	uint32_t start = _gs._milliseconds;
	while ((_gs._milliseconds - start) < ms)
		;
}

static void spi3_clock_enable(void)
{
#if defined(STM32H743xx)
	/* SPI123 kernel clock = per_ck (HSI). Default pll1_q is easy to leave
	   ungated; HSI is already running so SCK will actually toggle. */
	RCC->D2CCIP1R = (RCC->D2CCIP1R & ~RCC_D2CCIP1R_SPI123SEL_Msk)
		| (4u << RCC_D2CCIP1R_SPI123SEL_Pos);
	RCC->APB1LENR |= RCC_APB1LENR_SPI3EN;
	(void)RCC->APB1LENR;
#else
	RCC->APB1ENR |= RCC_APB1ENR_SPI3EN;
	(void)RCC->APB1ENR;
#endif
}

static void spi3_init_hw(SPI_TypeDef *spi)
{
	spi3_clock_enable();

#if defined(STM32H743xx)
	/* AFCNTR must stay 0. If set, SPI3 also claims NSS (PA15 / JTDI) and
	   a low NSS fires MODF, which clears SPE and MASTER — no SCK. */
	spi->CR1 &= (uint32_t)~SPI_CR1_SPE;
	while (spi->CR1 & SPI_CR1_SPE)
		;
	(void)spi->SR;
	spi->IFCR = 0xFFFFFFFFu;
	spi->I2SCFGR = 0;
	spi->CFG1 = (7u << SPI_CFG1_DSIZE_Pos) | (3u << SPI_CFG1_MBR_Pos);
	spi->CFG2 = SPI_CFG2_MASTER | SPI_CFG2_SSM | SPI_CFG2_CPOL | SPI_CFG2_CPHA;
	spi->CR1 = SPI_CR1_SSI | SPI_CR1_SPE;
#else
	spi->CR1 = 0;
	spi->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI
		| SPI_CR1_BIDIMODE | SPI_CR1_BIDIOE
		| SPI_CR1_CPOL | SPI_CR1_CPHA
		| SPI_CR1_SPE;
#endif
}

void SetupMyLCD(SPI_LCD_HandleTypeDef *LcdHandler, int SPIIndex)
{
	LCDHandler = LcdHandler;
	LcdHandler->InitState = 0;

	if (SPIIndex != 3)
		return;

	LcdHandler->SpiHandle = SPI3;
	LcdHandler->PinType_RST = SPI3_LCD_RST;
	LcdHandler->PinType_CS = SPI3_LCD_CS;
	LcdHandler->PinType_RS = SPI3_LCD_RS;
	LcdHandler->PinType_SCK = SPI3_LCD_SCK;
	LcdHandler->PinType_MOSI = SPI3_LCD_MOSI;

	LcdHandler->RST_Pin = (uint16_t)pinExtractPinMask(LcdHandler->PinType_RST);
	LcdHandler->RST_Port = pinExtractPortPtr(LcdHandler->PinType_RST);
	LcdHandler->CS_Pin = (uint16_t)pinExtractPinMask(LcdHandler->PinType_CS);
	LcdHandler->CS_Port = pinExtractPortPtr(LcdHandler->PinType_CS);
	LcdHandler->RS_Pin = (uint16_t)pinExtractPinMask(LcdHandler->PinType_RS);
	LcdHandler->RS_Port = pinExtractPortPtr(LcdHandler->PinType_RS);

	pinInit(LcdHandler->PinType_RS);
	pinInit(LcdHandler->PinType_CS);
	pinInit(LcdHandler->PinType_RST);
	pinInit(LcdHandler->PinType_SCK);
	pinInit(LcdHandler->PinType_MOSI);

	LCD_RST_CLR;
	spi3_init_hw(LcdHandler->SpiHandle);
	LCD_RST_SET;
}

int32_t LCD_SPI_Senddata(uint8_t *pdata, uint32_t length, uint32_t timeout)
{
	SPI_TypeDef *spi = LCDHandler->SpiHandle;
	uint32_t i = 0;
	uint32_t start = _gs._milliseconds;

	(void)timeout;

#if defined(STM32H743xx)
	if (length == 0)
		return 0;
	if (length > 0xFFFFu)
		length = 0xFFFFu;
	if ((spi->CFG2 & SPI_CFG2_MASTER) == 0)
	{
		spi->CR1 &= (uint32_t)~SPI_CR1_SPE;
		while (spi->CR1 & SPI_CR1_SPE)
			;
		(void)spi->SR;
		spi->IFCR = 0xFFFFFFFFu;
		spi->CFG2 = SPI_CFG2_MASTER | SPI_CFG2_SSM | SPI_CFG2_CPOL | SPI_CFG2_CPHA;
		spi->CR1 = SPI_CR1_SSI | SPI_CR1_SPE;
	}
	spi->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC;
	spi->CR2 = length;
	spi->CR1 |= SPI_CR1_CSTART;
	while (i < length)
	{
		if (spi->SR & SPI_SR_TXP)
		{
			*((__IO uint8_t *)&spi->TXDR) = pdata[i];
			i++;
		}
		else if ((_gs._milliseconds - start) >= timeout)
			break;
	}
	while ((spi->SR & SPI_SR_EOT) == 0)
	{
		if ((_gs._milliseconds - start) >= timeout)
			break;
	}
	spi->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC;
#else
	while (i < length)
	{
		if (spi->SR & SPI_SR_TXE)
		{
			*((__IO uint8_t *)&spi->DR) = pdata[i];
			i++;
		}
		else if ((_gs._milliseconds - start) >= timeout)
			break;
	}
	while (spi->SR & SPI_SR_BSY)
	{
		if ((_gs._milliseconds - start) >= timeout)
			break;
	}
#endif
	return 0;
}
