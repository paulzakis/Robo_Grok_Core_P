////////////////////////////////////////////////////////////////////////////////
//
// File:    Main.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Bring-up, SysTick slice dispatcher, and foreground display loop.
//          Move ROBO25 main() sections here one block at a time (UART, CAN,
//          USB, motors, ...) after their modules compile.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"

globalStruct _gs;
uint32_t HeartBeat = 0;
int _heartbeatRateControl = HEARTBEAT_MODE_NORMAL;
pinType HEARTBEAT_PIN = PIN_UNDEFINED;
SPI_LCD_HandleTypeDef LCDSpi1;

void processEverySlice(void)
{
	_gs._sliceCnt++;
}

void SysTick_Handler(void)
{
	processEverySlice();
	if (++_gs._ctrlIndex[HZ_1000] == NUM_1000HZ)
	{
		_gs._ctrlIndex[HZ_1000] = 0;
		if (++_gs._ctrlIndex[HZ_100] == NUM_100HZ)
		{
			_gs._ctrlIndex[HZ_100] = 0;
			if (++_gs._ctrlIndex[HZ_10] == NUM_10HZ)
			{
				_gs._ctrlIndex[HZ_10] = 0;
				if (++_gs._ctrlIndex[HZ_1] == NUM_1HZ)
				{
					_gs._ctrlIndex[HZ_1] = 0;
				}
				_gs._sliceNum = _gs._ctrlIndex[HZ_1] * 1000u;
				F1HZ[_gs._ctrlIndex[HZ_1]]();
			}
			else
			{
				_gs._sliceNum = _gs._ctrlIndex[HZ_10] * 100u;
				F10HZ[_gs._ctrlIndex[HZ_10]]();
			}
		}
		else
		{
			_gs._sliceNum = _gs._ctrlIndex[HZ_100] * 10u;
			F100HZ[_gs._ctrlIndex[HZ_100]]();
		}
	}
	else
	{
		_gs._sliceNum = _gs._ctrlIndex[HZ_1000];
		F1000HZ[_gs._ctrlIndex[HZ_1000]]();
	}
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

	/* Eight fast edges so a dead SysTick is still obvious: GPIO works. */
	for (i = 0; i < 8u; i++)
	{
		pinToggleOutput(HEARTBEAT_PIN);
		spin_delay(SystemCoreClock / 80u);
	}

	_heartbeatRateControl = HEARTBEAT_MODE_NORMAL;
	SysTick_Config(SystemCoreClock / SYSTICKS_PER_SECOND);
	NVIC_SetPriority(SysTick_IRQn, (1u << __NVIC_PRIO_BITS) - 1u);

	Init_Display(&LCDSpi1, LCD_SPI_PORT, COLOR_MODE_INVERT);

	while (1)
	{
		switch (DisplayIndex)
		{
		default:
			UpdateScreen(&LCDSpi1, LcdVarsTable);
			break;
		}
	}
}
