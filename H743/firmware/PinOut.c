////////////////////////////////////////////////////////////////////////////////
//
// File:    PinOut.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: GPIO clock enable, packed-pin init, and BSRR accessors.
//          Register-level; F407 uses AHB1, H743 uses AHB4.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"

GPIO_TypeDef PGIOZ_fake;
GPIO_TypeDef *GPIOZ = &PGIOZ_fake;

static void rccEnableGpioPort(GPIO_TypeDef *port)
{
	if (port == 0 || port == GPIOZ)
		return;

#if defined(STM32H743xx)
	if (port == GPIOA) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN; }
	else if (port == GPIOB) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN; }
	else if (port == GPIOC) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN; }
	else if (port == GPIOD) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN; }
	else if (port == GPIOE) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIOEEN; }
	else if (port == GPIOF) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIOFEN; }
	else if (port == GPIOG) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIOGEN; }
	else if (port == GPIOH) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIOHEN; }
	else if (port == GPIOI) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIOIEN; }
	(void)RCC->AHB4ENR;
#else
	if (port == GPIOA) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; }
	else if (port == GPIOB) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; }
	else if (port == GPIOC) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; }
	else if (port == GPIOD) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN; }
	else if (port == GPIOE) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN; }
	else if (port == GPIOF) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOFEN; }
	else if (port == GPIOG) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOGEN; }
	else if (port == GPIOH) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOHEN; }
	else if (port == GPIOI) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOIEN; }
	(void)RCC->AHB1ENR;
#endif
}

GPIO_TypeDef *pinExtractPortPtr(pinType pin)
{
	if (pin == PIN_UNDEFINED)
		return 0;

	switch (pinExtractPortNum(pin))
	{
	case 0: return GPIOA;
	case 1: return GPIOB;
	case 2: return GPIOC;
	case 3: return GPIOD;
	case 4: return GPIOE;
	case 5: return GPIOF;
	case 6: return GPIOG;
	case 7: return GPIOH;
	case 8: return GPIOI;
	default: return GPIOZ;
	}
}

void pinInit(pinType pin)
{
	GPIO_TypeDef *port;
	uint32_t pinNum;
	uint32_t shift;
	uint32_t afrIndex;
	uint32_t afrShift;

	if (pin == PIN_UNDEFINED)
		return;

	port = pinExtractPortPtr(pin);
	if (port == 0 || port == GPIOZ)
		return;

	rccEnableGpioPort(port);

	pinNum = pinExtractPinNum(pin);
	shift = pinNum * 2u;

	afrIndex = pinNum >> 3;
	afrShift = (pinNum & 7u) * 4u;
	port->AFR[afrIndex] = (port->AFR[afrIndex] & ~(0xFu << afrShift))
		| ((pinExtractAF(pin) & 0xFu) << afrShift);

	port->MODER = (port->MODER & ~(3u << shift)) | (pinExtractMode(pin) << shift);
	port->OTYPER = (port->OTYPER & ~(1u << pinNum)) | (pinExtractOType(pin) << pinNum);
	port->OSPEEDR = (port->OSPEEDR & ~(3u << shift)) | (pinExtractSpeed(pin) << shift);
	port->PUPDR = (port->PUPDR & ~(3u << shift)) | (pinExtractPupd(pin) << shift);

	if (pinExtractInitEn(pin))
		pinWrite(pin, pinExtractInitVal(pin));
}

void pinInitAll(void)
{
	HEARTBEAT_PIN = HEARTBEAT;
	pinInit(HEARTBEAT_PIN);
	pinInit(SPI3_LCD_RS);
	pinInit(SPI3_LCD_CS);
	pinInit(SPI3_LCD_RST);
	pinInit(SPI3_LCD_SCK);
	pinInit(SPI3_LCD_MOSI);
	pinInit(PIN_CAN_ADDR0_PE0);
	pinInit(PIN_CAN_ADDR1_PA8);
	pinInit(PIN_CAN_ADDR2_PE4);
	/* PE3 is Z Home1 on this PCB — not CAN address bit 3. */
	pinInit(PIN_SAFETY_IN_PE15);
#if defined(STM32F407xx)
	/* Axis 5 monitor is TIM1 PE9 STEP / PE11 DIR. Leave PE5/PE6 as inputs. */
	pinInit(PIN_AXIS5_STEP_PE5);
	pinInit(PIN_AXIS5_DIR_PE6);
#endif
	/* Homes pinInit'd with timers. X Home PD15/PD14. LCD RST: 743 PA15, 407 PA9. */
}

void pinClear(pinType pin)
{
	if (pin == PIN_UNDEFINED)
		return;
	pinExtractPortPtr(pin)->BSRR = pinExtractPinMask(pin) << 16;
}

void pinSet(pinType pin)
{
	if (pin == PIN_UNDEFINED)
		return;
	pinExtractPortPtr(pin)->BSRR = pinExtractPinMask(pin);
}

void pinWrite(pinType pin, uint32_t value)
{
	if (pin == PIN_UNDEFINED)
		return;
	if (value == 0)
		pinClear(pin);
	else
		pinSet(pin);
}

uint32_t pinRead(pinType pin)
{
	if (pin == PIN_UNDEFINED)
		return 0;
	return (pinExtractPortPtr(pin)->IDR >> pinExtractPinNum(pin)) & 1u;
}

uint32_t pinReadOutput(pinType pin)
{
	if (pin == PIN_UNDEFINED)
		return 0;
	return (pinExtractPortPtr(pin)->ODR >> pinExtractPinNum(pin)) & 1u;
}

void pinToggleOutput(pinType pin)
{
	if (pin == PIN_UNDEFINED)
		return;
	pinWrite(pin, (~pinReadOutput(pin)) & 1u);
}
