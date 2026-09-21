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
#include "usb_otg_cdc.h"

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
char LcdTitleString[24] = HB_STRING;
int _heartbeatRateControl = HEARTBEAT_MODE_NORMAL;
volatile uint32_t HeartbeatWatchKick = 0;
pinType HEARTBEAT_PIN = PIN_UNDEFINED;
SPI_LCD_HandleTypeDef LCDSpi1;

void processEverySlice(void)
{
	if (MotionIsMonitor())
		MonitorApplyDir();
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
	STOP_ALL_TIMERS();
	__disable_irq();
	NVIC_SystemReset();
}

/* TIM7 @ 10 Hz, NVIC prio 0: if BlinkHeartBeat (SysTick) is dead for 1 s,
   stop axis timers then hard reset. IWDG1 (~1.25 s) is the hardware backup. */
static uint32_t watchdogLastKick;
static uint32_t watchdogStallTicks;

#if defined(STM32H743xx)
#define IWDG_HW  IWDG1
#else
#define IWDG_HW  IWDG
#endif

static void iwdg_kick(void)
{
	IWDG_HW->KR = 0xAAAAu;
}

static void Init_IWDG_1s(void)
{
	uint32_t n;

#if defined(DBGMCU_APB4FZ1_DBG_IWDG1)
	DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;
#endif
	IWDG_HW->KR = 0x5555u;
	for (n = 0; n < 100000u; n++)
	{
		if ((IWDG_HW->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) == 0)
			break;
	}
	IWDG_HW->PR = 4u;    /* LSI/64 */
	IWDG_HW->RLR = 624u; /* ~1.25 s at 32 kHz LSI */
	for (n = 0; n < 100000u; n++)
	{
		if ((IWDG_HW->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) == 0)
			break;
	}
	IWDG_HW->KR = 0xCCCCu;
	iwdg_kick();
}

static void Init_TIM7_watchdog(void)
{
	uint32_t timclk;

#if defined(STM32H743xx)
	timclk = 200000000u;
	RCC->APB1LENR |= RCC_APB1LENR_TIM7EN;
	(void)RCC->APB1LENR;
#if defined(DBGMCU_APB1LFZ1_DBG_TIM7)
	DBGMCU->APB1LFZ1 |= DBGMCU_APB1LFZ1_DBG_TIM7;
#endif
#else
	timclk = 84000000u;
	RCC->APB1ENR |= RCC_APB1ENR_TIM7EN;
	(void)RCC->APB1ENR;
#endif
	TIM7->CR1 = 0;
	TIM7->DIER = 0;
	TIM7->PSC = (timclk / 10000u) - 1u; /* 10 kHz */
	TIM7->ARR = 999u;                   /* 10 Hz */
	TIM7->EGR = TIM_EGR_UG;
	TIM7->SR = 0;
	TIM7->DIER = TIM_DIER_UIE;
	NVIC_SetPriority(TIM7_IRQn, 0u);
	NVIC_EnableIRQ(TIM7_IRQn);
	TIM7->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

void TIM7_IRQHandler(void)
{
	if ((TIM7->SR & TIM_SR_UIF) == 0)
		return;
	TIM7->SR = (uint16_t)~TIM_SR_UIF;

	if (HeartbeatWatchKick != watchdogLastKick)
	{
		watchdogLastKick = HeartbeatWatchKick;
		watchdogStallTicks = 0;
		iwdg_kick();
		return;
	}
	watchdogStallTicks++;
	if (watchdogStallTicks >= 10u) /* 10 x 100 ms = 1 s */
	{
		STOP_ALL_TIMERS();
		NVIC_SystemReset();
	}
}

void InitHeartbeatWatchdog(void)
{
	watchdogLastKick = HeartbeatWatchKick;
	watchdogStallTicks = 0;
	Init_TIM7_watchdog();
	Init_IWDG_1s();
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
	CanInit();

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
	/* USB is 5. Slices must preempt LPTIM2 ARR overflow (lowest, 15). */
	NVIC_SetPriority(SysTick_IRQn, 6u);

	InitComHardware();
	Init_Display(&LCDSpi1, LCD_SPI_PORT, COLOR_MODE_INVERT);
	InitHeartbeatWatchdog();
	SoapInit();
	InitFromSoapStrings();

	while (1)
	{
		if (ExecuteSoapStringInitialization)
			SoapInjectNextInitLine();
		SoapForeground();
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
		case 7:
			UpdateScreen(&LCDSpi1, HomeSenseTable);
			break;
		case 8:
			UpdateScreen(&LCDSpi1, JointDegTable);
			break;
		case 9:
			UpdateScreen(&LCDSpi1, PinMapTable);
			break;
		default:
			UpdateScreen(&LCDSpi1, LcdVarsTable);
			break;
		}
	}
}
