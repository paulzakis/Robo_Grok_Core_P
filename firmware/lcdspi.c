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
	WaitMsec(ms);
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
	{
		uint32_t n;
		for (n = 0; n < 100000u; n++)
		{
			if ((spi->CR1 & SPI_CR1_SPE) == 0u)
				break;
		}
	}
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

#if defined(STM32H743xx)
/* SPE=0 after EOT so the next TSIZE write is legal. CSUSP only if SPE is
   stuck — using it on a live transfer aborts MOSI and randomizes GRAM. */
static void spi_h7_spe_off(SPI_TypeDef *spi)
{
	uint32_t n;
	uint32_t spinmax = SystemCoreClock / 200u;

	if (spinmax == 0u)
		spinmax = 1u;

	if (spi->SR & SPI_SR_EOT)
		spi->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC;

	spi->CR1 &= (uint32_t)~SPI_CR1_SPE;
	for (n = 0; n < spinmax; n++)
	{
		if ((spi->CR1 & SPI_CR1_SPE) == 0u)
			break;
	}

	if (spi->CR1 & SPI_CR1_SPE)
	{
		spi->CR1 |= SPI_CR1_CSUSP;
		for (n = 0; n < spinmax; n++)
		{
			if ((spi->CR1 & SPI_CR1_SPE) == 0u)
				break;
		}
		spi->CR1 &= (uint32_t)~SPI_CR1_SPE;
	}
	(void)spi->SR;
	spi->IFCR = 0xFFFFFFFFu;
}
#endif

int32_t LCD_SPI_Senddata(uint8_t *pdata, uint32_t length, uint32_t timeout)
{
	SPI_TypeDef *spi = LCDHandler->SpiHandle;
	uint32_t i = 0;

	(void)timeout;

#if defined(STM32H743xx)
	uint32_t n;
	uint32_t pollMax = 1000000u;

	if (length == 0)
		return 0;
	if (length > 0xFFFFu)
		length = 0xFFFFu;

	/* IRQs stay on so SysTick / heartbeat keep running. H7 master pauses
	   SCK when the TX FIFO is empty — it does not UDR like a slave. */
	spi_h7_spe_off(spi);
	if ((spi->CFG2 & SPI_CFG2_MASTER) == 0)
		spi->CFG2 = SPI_CFG2_MASTER | SPI_CFG2_SSM | SPI_CFG2_CPOL | SPI_CFG2_CPHA;

	spi->CR2 = length;
	spi->CR1 = SPI_CR1_SSI | SPI_CR1_SPE;
	for (i = 0; i < length; i++)
	{
		if ((spi->SR & SPI_SR_TXP) == 0u)
			break;
		*((__IO uint8_t *)&spi->TXDR) = pdata[i];
	}
	spi->CR1 |= SPI_CR1_CSTART;

	for (; i < length; i++)
	{
		for (n = 0; n < pollMax; n++)
		{
			if (spi->SR & SPI_SR_TXP)
				break;
		}
		if ((spi->SR & SPI_SR_TXP) == 0u)
			break;
		*((__IO uint8_t *)&spi->TXDR) = pdata[i];
	}
	for (n = 0; n < pollMax; n++)
	{
		if (spi->SR & SPI_SR_EOT)
			break;
	}
	spi->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC;
	spi_h7_spe_off(spi);
#else
	{
		uint32_t n;
		uint32_t pollMax = 1000000u;

		for (; i < length; i++)
		{
			for (n = 0; n < pollMax; n++)
			{
				if (spi->SR & SPI_SR_TXE)
					break;
			}
			if ((spi->SR & SPI_SR_TXE) == 0u)
				break;
			*((__IO uint8_t *)&spi->DR) = pdata[i];
		}
		for (n = 0; n < pollMax; n++)
		{
			if ((spi->SR & SPI_SR_BSY) == 0u)
				break;
		}
	}
#endif
	return 0;
}
