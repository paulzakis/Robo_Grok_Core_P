////////////////////////////////////////////////////////////////////////////////
//
// File:    Main.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Bring-up, SysTick slice dispatcher, and foreground display loop.
//          Move ROBO25 main() sections here one block at a time (COMM, CAN,
//          motors, ...) after their modules compile.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"

uint32_t SliceCnt;
uint32_t tickCount;
uint32_t SliceOffset;
uint16_t TaskTime[32];
volatile uint32_t milliseconds;
uint8_t  heartbeatState;
uint8_t  heartbeatCount;
uint32_t HeartBeat = 0;
uint32_t MY_CAN_ADDRESS = 0;
char HeartBeatString[40] = HB_STRING;
int _heartbeatRateControl = HEARTBEAT_MODE_NORMAL;
pinType HEARTBEAT_PIN = PIN_UNDEFINED;
SPI_LCD_HandleTypeDef LCDSpi1;

void processEverySlice(void)
{
}

static void Init_TIM6(void)
{
	uint32_t timclk;

#if defined(STM32H743xx)
	timclk = 200000000u;
	RCC->APB1LENR |= RCC_APB1LENR_TIM6EN;
	(void)RCC->APB1LENR;
#else
	timclk = 84000000u;
	RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
	(void)RCC->APB1ENR;
#endif

	TIM6->CR1 = 0;
	TIM6->PSC = (timclk / 1000000u) - 1u;
	TIM6->ARR = 0xFFFFu;
	TIM6->EGR = TIM_EGR_UG;
	TIM6->CNT = 0;
	TIM6->CR1 = TIM_CR1_CEN;
}

void SysTick_Handler(void)
{
	processEverySlice();
	TIM6->CNT = 0;

	SliceCnt++;
	tickCount++;
	if ((SliceCnt & 7u) == 0u)
		milliseconds++;

	SliceOffset = SliceCnt & 0x0007u;
	if (SliceOffset)
		F1000HZ[SliceOffset]();
	else if (SliceCnt & 0x0038u)
	{
		SliceOffset = (SliceCnt >> 3) & 0x0007u;
		F100HZ[SliceOffset]();
		SliceOffset += 8u;
	}
	else if (SliceCnt & 0x01C0u)
	{
		SliceOffset = (SliceCnt >> 6) & 0x0007u;
		F10HZ[SliceOffset]();
		SliceOffset += 16u;
	}
	else
	{
		SliceOffset = (SliceCnt >> 9) & 0x0007u;
		F1HZ[SliceOffset]();
		SliceOffset += 24u;
	}

	if (TIM6->CNT > TaskTime[SliceOffset])
		TaskTime[SliceOffset] = (uint16_t)TIM6->CNT;

	ProcessSliceLeftover();
}

void Crash_Handler(char *source)
{
	(void)source;
	__disable_irq();
	NVIC_SystemReset();
}

void HardFault_Handler(void)
{
	Crash_Handler("HardFault");
}

static void spin_delay(uint32_t loops)
{
	volatile uint32_t i;
	for (i = 0; i < loops; i++)
		;
}

int main(void)
{
	uint32_t i;

	NVIC_SetPriorityGrouping(3u);
	pinInitAll();
	ReadMyCanAddress();

	/* Eight fast edges so a dead SysTick is still obvious: GPIO works. */
	for (i = 0; i < 8u; i++)
	{
		pinToggleOutput(HEARTBEAT_PIN);
		spin_delay(SystemCoreClock / 80u);
	}

	_heartbeatRateControl = HEARTBEAT_MODE_NORMAL;

	Init_ADC();
	Start_ADC();
	InitSerialBuffers();
	InitializeMotorParameters();
	Init_TIM6();

	SysTick_Config(SystemCoreClock / SYSTICKS_PER_SECOND);
	NVIC_SetPriority(SysTick_IRQn, (1u << __NVIC_PRIO_BITS) - 1u);

	InitComHardware();
	Init_Display(&LCDSpi1, LCD_SPI_PORT, COLOR_MODE_INVERT);

	while (1)
	{
		switch (DisplayIndex)
		{
		case 0:
			UpdateScreen(&LCDSpi1, LcdVarsTable);
			break;
		case 1:
			UpdateScreen(&LCDSpi1, AdcValueTable);
			break;
		case 2:
			UpdateScreen(&LCDSpi1, ComUsbTable);
			break;
		case 3:
			UpdateScreen(&LCDSpi1, ComUartTable);
			break;
		case 4:
			UpdateScreen(&LCDSpi1, MotionPlanTable);
			break;
		case 5:
			UpdateScreen(&LCDSpi1, MotionAxisTable);
			break;
		case 6:
			UpdateScreen(&LCDSpi1, MotionPulseTable);
			break;
		default:
			UpdateScreen(&LCDSpi1, LcdVarsTable);
			break;
		}
	}
}
