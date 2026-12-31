////////////////////////////////////////////////////////////////////////////////
//
// File:    motorDrivers.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: ROBO25 motor table, motionQ, and API. InitializeMotorParameters
//          sets X/Y/Z/A/B/C. Step generation is stubbed until timers/CAN.
// Naming: no single-letter locals without a comment on the declaration.
//          Prefer PulsesForPopoff over float p;
// If:     if (cond) action; /* comment */  — braces only for multi-statement.
//
////////////////////////////////////////////////////////////////////////////////

#include <string.h>
#include <stdio.h>
#include "Main.h"
#include "motorDrivers.h"
#include "gcode.h"
#include "kinematics.h"

MotorStructure Motors[MAX_NUMBER_OF_MOTORS];
motionQStruct motionQ;
int Tim1IsSlave = TIM1_SYNC_MASTER;
int32_t Lptim1Cnt = 0;
uint32_t Lptim2Cnt = 0; /* LPTIM2->CNT, 16-bit hardware */
uint32_t Lptim2Maj = 0; /* unwrapped TIM1 edges / K = major steps */
static int32_t monitorHi[MAX_NUMBER_OF_MOTORS]; /* 16-bit timer overflow extension */
static uint8_t monitorPwmOn[MAX_NUMBER_OF_MOTORS]; /* 407: DIR pin is input-capture */
static uint16_t monitorPwmHold[MAX_NUMBER_OF_MOTORS]; /* last high time in range */
static uint8_t monitorPwmMiss[MAX_NUMBER_OF_MOTORS];
static uint16_t monitorPwmLastRise[MAX_NUMBER_OF_MOTORS];
static uint16_t monitorPwmRawHigh[MAX_NUMBER_OF_MOTORS];
static uint16_t monitorPwmRawPeriod[MAX_NUMBER_OF_MOTORS];
static uint32_t pulseCntLast[MAX_NUMBER_OF_MOTORS];
static int8_t monDirDownLast[MAX_NUMBER_OF_MOTORS]; /* -1 = not latched */
uint32_t Axis1DirPin = 0;
uint32_t Tim2Raw = 0;
uint32_t Tim2Smcr = 0;
uint32_t Tim15Smcr = 0;
uint32_t Tim4Smcr = 0;
uint32_t Pa5Pin = 0;
uint32_t Pe5Pin = 0;
uint32_t Pb6Pin = 0;
uint32_t Tim4Cnt = 0;
uint32_t DiagMptg = 0;
int32_t MoveTargetPos[MAX_NUMBER_OF_MOTORS];
static int32_t MoveStartPos[MAX_NUMBER_OF_MOTORS];
static float MoveTickScale[MAX_NUMBER_OF_MOTORS]; /* STEPs per LPTIM2 tick */
int LivePositionTracking = 0;
int PositionReportForceAll = 1; /* reset and M780 S1: next 1 Hz tick sends every axis */

boolean _IncrementalMove  = FALSE;
boolean _IncrementalEMove = FALSE;
float _TargetFeedRateInUPS = 100.0f; /* G-code F, units/s */
float _CurrentRequestedFeedrateInMmPerSec = 100.0f;
float _ActualVectorRateInMmPerSec = 0.0f;
float _LastExtrusionRate = INVALID_ARG_VALUE;

MachineLimitsStruct _MachineLimits;
DominantStruct _Dominant;
jogZStruct _jogZ;
joggingStruct _jogging;
ABjoggingStruct _ABjogging;

MotorStructure *DominantAxisPtr;
int FirstAxisMotor;
int LastAxisMotor;
MotorStructure *FirstAxisMotorPtr;
MotorStructure *LastAxisMotorPtr;
MotorStructure *_movingAxesPtrs[MAX_NUMBER_OF_MOTORS];
int _numMovingAxes;
MovePlan_t MovePlan;

char getAxisLabel(int axisIndex)
{
	switch (axisIndex)
	{
	case 0: return 'X';
	case 1: return 'Y';
	case 2: return 'Z';
	case 3: return 'A';
	case 4: return 'B';
	case 5: return 'C';
	default: return '?';
	}
}

static float fFitWithinRange(float v, float lo, float hi)
{
	if (v < lo)
		return lo;
	if (v > hi)
		return hi;
	return v;
}

float ClampToAxisLimitsInUPS(MotorStructure *M, float RateInUPS)
{
	if (M == 0)
		return RateInUPS;
	return fFitWithinRange(RateInUPS, M->RatesInUPS[AXIS_MIN], M->RatesInUPS[AXIS_MAX]);
}

float ClampToMachineLimitsInPulsesPerSec(float rate)
{
	return rate;
}

void UpdateAxisLimitAndRates(MotorStructure *M)
{
	if (M == 0)
		return;
	if (M->PulsesPerUnit > 0.0f)
		M->UnitsPerPulse = 1.0f / M->PulsesPerUnit;
	M->MaximumTravelInPulses = (int)(M->MaximumTravelInUnits * M->PulsesPerUnit);
}

void UpdateAxisTravelLimits(MotorStructure *M)
{
	UpdateAxisLimitAndRates(M);
}

/* Hydra23X10 SumOfAllMotorOffsets: G92 + G54 fixture + head [+ tool on Z].
   Home offset (M216) is included so with pulses=0, units = M216 + G54 + …
   work units = pulses/PPU + Sum; G90 pulses = (word − Sum) * PPU. */
static int currentFixtureIndex = 1; /* G54 */
static int currentHeadIndex;
static int currentToolIndex;
static float toolLength;

float SumOfAllMotorOffsets(MotorStructure *M)
{
	float sum;

	if (M == 0)
		return 0.0f;
	sum = M->G92Offset
		+ M->FixtureOffsets[currentFixtureIndex]
		+ M->HeadOffsets[currentHeadIndex]
		+ M->HomeDestinationInUnits;
	if (M->Axis == M_Z)
		sum += toolLength;
	(void)currentToolIndex;
	return sum;
}

float AxisWorkShift(int axis)
{
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0.0f;
	return SumOfAllMotorOffsets(&Motors[axis]);
}

float AxisWorkUnits(int axis)
{
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0.0f;
	if (Motors[axis].UnitsPerPulse <= 0.0f)
		return AxisWorkShift(axis);
	return (float)Motors[axis].POSITION * Motors[axis].UnitsPerPulse
		+ AxisWorkShift(axis);
}

void AxisSelectWorkSys(int g54to59)
{
	int idx;

	if (g54to59 >= 53)
		idx = g54to59 - 53; /* G53=0, G54=1 … G59=6 */
	else
		idx = g54to59;
	if (idx < 0)
		idx = 0;
	if (idx >= NUM_FIXTURE_OFFSETS)
		idx = NUM_FIXTURE_OFFSETS - 1;
	currentFixtureIndex = idx;
}

int AxisFixtureIndex(void)
{
	return currentFixtureIndex;
}

float AxisClampTargetUnits(int axis, float target)
{
	float travel;
	float lo;
	float hi;

	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return target;
	if (Motors[axis].SoftMaxWorkUnits > Motors[axis].SoftMinWorkUnits)
	{
		/* M247/M248 work-angle limits replace 0..M91 from the switch, so a
		   joint may run below its home angle (G28 reads M216, e.g. 0). */
		lo = Motors[axis].SoftMinWorkUnits - AxisWorkShift(axis);
		hi = Motors[axis].SoftMaxWorkUnits - AxisWorkShift(axis);
		if (target < lo)
			target = lo;
		if (target > hi)
			target = hi;
		return target;
	}
	travel = Motors[axis].MaximumTravelInUnits;
	if (travel < 1.0f)
		return target;
	if (Motors[axis].HomingDirection == HOME_AWAY_FROM_ZERO)
	{
		lo = -travel;
		hi = 0.0f;
	}
	else
	{
		lo = 0.0f;
		hi = travel;
	}
	if (target < lo)
		target = lo;
	if (target > hi)
		target = hi;
	return target;
}

void EnableAllMotionMotors(void) { }
void DisableAllMotionMotors(void) { }
void cleanupAfterAbortFinishes(void) { }
void motionQ_pauseMotionWhenSafe(void) { }
void motionQ_abortMotionWhenSafe(flushAction_t a) { (void)a; }

boolean NoAxisIsMoving(void)
{
	int i;

	for (i = FirstAxisMotor; i <= LastAxisMotor; i++)
	{
		if (Motors[i].PULSES_TO_GO)
			return FALSE;
	}
	return TRUE;
}

boolean AnyPotentialMotion(void)
{
	return (boolean)(motionQ.validEntries != 0);
}

void ClearAllMotorG92Offset(void)
{
	int i;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		Motors[i].G92Offset = 0.0f;
}

void ClearMotorFixtureOffsets(MotorStructure *M)
{
	int i;

	if (M == 0)
		return;
	for (i = 0; i < NUM_FIXTURE_OFFSETS; i++)
		M->FixtureOffsets[i] = 0.0f;
}

void ClearAllMotorFixtureOffsets(void)
{
	int i;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		ClearMotorFixtureOffsets(&Motors[i]);
}

void ClearMotorHeadOffsets(MotorStructure *M)
{
	int i;

	if (M == 0)
		return;
	for (i = 0; i < NUM_HEAD_OFFSETS; i++)
		M->HeadOffsets[i] = 0.0f;
}

void ClearAllMotorHeadOffsets(void)
{
	int i;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		ClearMotorHeadOffsets(&Motors[i]);
}



void ResetAllMotionOffsetIndices(void) { }
void DisableMotionTimers(void)
{
	int i;
	TIM_TypeDef *t;

	if (MotionIsMonitor())
		return; /* encoder counters stay running */
	TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN;
	TIM1->CNT = 0;
#if defined(STM32H743xx)
	LPTIM1->CR = 0;
	LPTIM2->IER = 0;
	LPTIM2->CR = 0;
#endif
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		t = Motors[i].Timer.TIMx;
		if (t == 0)
			continue;
		t->CR1 &= (uint16_t)~TIM_CR1_CEN;
		t->CNT = 0;
	}
	Lptim1Cnt = 0;
	Lptim2Cnt = 0;
	Lptim2Maj = 0;
}
void loadDominantTimer(void) { }
#define AXIS1_TIM  TIM5 /* X STEP PA0 */
#if defined(STM32H743xx)
#define AXIS5_TIM  TIM15 /* B count-up only */
#else
#define AXIS5_TIM  TIM1 /* control map unused on 407 */
#endif

#if MOTION_ROLE == MOTION_ROLE_MONITOR
const char MotionRoleName[] = "MONITOR";
#else
const char MotionRoleName[] = "CONTROL";
#endif

int MotionIsMonitor(void)
{
	return (MOTION_ROLE == MOTION_ROLE_MONITOR) ? 1 : 0;
}

static int timer_is_32bit(TIM_TypeDef *t)
{
	return ((t == TIM2) || (t == TIM5)) ? 1 : 0;
}

/* TIM1/2/3/4/5/8 have CR1 DIR. TIM15 count up only. */
static int timer_has_dir_bit(TIM_TypeDef *t)
{
	if (t == 0)
		return 0;
#if defined(STM32H743xx)
	if (t == TIM15)
		return 0;
#endif
	return 1;
}

int MonitorTimerNumber(int axis)
{
	TIM_TypeDef *t;

	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0;
	t = Motors[axis].Timer.TIMx;
	if (t == TIM1) return 1;
	if (t == TIM2) return 2;
	if (t == TIM3) return 3;
	if (t == TIM4) return 4;
	if (t == TIM5) return 5;
	if (t == TIM8) return 8;
#if defined(STM32H743xx)
	if (t == TIM15) return 15;
#endif
	return 0;
}

int32_t MonitorReadCount(int axis)
{
	TIM_TypeDef *t;
	uint16_t cnt;
	int32_t hi;

	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0;
	t = Motors[axis].Timer.TIMx;
	if (t == 0)
		return Motors[axis].POSITION;
	if (timer_is_32bit(t))
		return (int32_t)t->CNT;
	do
	{
		hi = monitorHi[axis];
		cnt = (uint16_t)t->CNT;
	} while (hi != monitorHi[axis]);
	return (hi * 65536) + (int32_t)cnt;
}

int MonitorPwmActive(int axis)
{
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0;
	return monitorPwmOn[axis] ? 1 : 0;
}

static void monitor_pwm_clear(int axis)
{
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	monitorPwmHold[axis] = 0;
	monitorPwmMiss[axis] = 0;
}

/* DIR high time in microseconds. The 10 Hz read is not one PWM period, so
   the rise-to-rise delta is not a gate. A sample in 400..3000 µs is the
   pulse. Anything else (low time, wrap) is kept only as the raw number.
   The host value stays on the last good pulse until the wire goes quiet. */
int32_t MonitorReadPwmUs(int axis)
{
	TIM_TypeDef *timer;
	uint32_t highUs;
	uint32_t periodUs;

	if (!MonitorPwmActive(axis))
		return 0;
	timer = Motors[axis].Timer.TIMx;
	if (timer == 0)
		return 0;
	if (((timer->SR & TIM_SR_CC1IF) != 0u) && ((timer->SR & TIM_SR_CC2IF) != 0u))
	{
		uint32_t riseUs;
		uint32_t fallUs;

		/* Free-running 1 µs counter, counting up. CCR2 is the rising edge,
		   CCR1 the falling edge. High time is their difference. */
		fallUs = timer->CCR1;
		riseUs = timer->CCR2;
		timer->SR = (uint16_t)~(TIM_SR_CC1IF | TIM_SR_CC2IF);
		highUs = (fallUs - riseUs) & 0xFFFFu;
		periodUs = (riseUs - (uint32_t)monitorPwmLastRise[axis]) & 0xFFFFu;
		monitorPwmLastRise[axis] = (uint16_t)riseUs;
		monitorPwmRawHigh[axis] = (uint16_t)highUs;
		monitorPwmRawPeriod[axis] = (uint16_t)periodUs;
		if ((highUs >= 400u) && (highUs <= 3000u))
		{
			monitorPwmHold[axis] = (uint16_t)highUs;
			monitorPwmMiss[axis] = 0;
		}
		else if (monitorPwmMiss[axis] < 255u)
			monitorPwmMiss[axis]++;
	}
	else if (monitorPwmMiss[axis] < 255u)
		monitorPwmMiss[axis]++;
	if (monitorPwmMiss[axis] >= 20u)
	{
		monitorPwmHold[axis] = 0; /* about 2 s with no servo pulse */
		return 0;
	}
	return (int32_t)monitorPwmHold[axis];
}

uint16_t MonitorPwmRawHigh(int axis)
{
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0;
	return monitorPwmRawHigh[axis];
}

uint16_t MonitorPwmRawPeriod(int axis)
{
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0;
	return monitorPwmRawPeriod[axis];
}

void MonitorZeroCount(int axis)
{
	TIM_TypeDef *t;

	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	t = Motors[axis].Timer.TIMx;
	__disable_irq();
	monitorHi[axis] = 0;
	pulseCntLast[axis] = 0;
	monDirDownLast[axis] = -1;
	if (t != 0)
	{
		t->CNT = 0;
		t->SR = 0;
	}
	if (MotionIsMonitor())
	{
		Motors[axis].POSITION = 0;
		DisplayNoteMonZero(axis);
	}
	__enable_irq();
}

static int axis_from_timer(TIM_TypeDef *t)
{
	int i;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if (Motors[i].Timer.TIMx == t)
			return i;
	}
	return -1;
}

static void monitor_tim_up_isr(TIM_TypeDef *t)
{
	int axis;

	if ((t->SR & TIM_SR_UIF) == 0)
		return;
	t->SR = (uint16_t)~TIM_SR_UIF;
	axis = axis_from_timer(t);
	if (axis < 0)
		return;
	if (timer_has_dir_bit(t) && ((t->CR1 & TIM_CR1_DIR) != 0u))
		monitorHi[axis]--;
	else
		monitorHi[axis]++;
}

#if MOTION_ROLE == MOTION_ROLE_MONITOR
#if defined(STM32F407xx)
void TIM1_UP_TIM10_IRQHandler(void)
{
	monitor_tim_up_isr(TIM1);
}
#else
void TIM1_UP_IRQHandler(void)
{
	monitor_tim_up_isr(TIM1);
}
#endif

void TIM3_IRQHandler(void)
{
	monitor_tim_up_isr(TIM3);
}

void TIM4_IRQHandler(void)
{
	monitor_tim_up_isr(TIM4);
}

void TIM8_UP_TIM13_IRQHandler(void)
{
	monitor_tim_up_isr(TIM8);
}
#endif

static void monitor_enable_overflow_irq(int i, TIM_TypeDef *t)
{
	IRQn_Type irqn;

	if (timer_is_32bit(t))
		return;
	t->SR = (uint16_t)~TIM_SR_UIF;
	t->DIER |= TIM_DIER_UIE;
	if (t == TIM1)
#if defined(STM32F407xx)
		irqn = TIM1_UP_TIM10_IRQn;
#else
		irqn = TIM1_UP_IRQn;
#endif
	else if (t == TIM3)
		irqn = TIM3_IRQn;
	else if (t == TIM4)
		irqn = TIM4_IRQn;
	else if (t == TIM8)
		irqn = TIM8_UP_TIM13_IRQn;
	else
		return;
	NVIC_SetPriority(irqn, 2u);
	NVIC_EnableIRQ(irqn);
	(void)i;
}

typedef struct {
	TIM_TypeDef *tim;
	pinType ch1;
	pinType ch2;
	pinType home1;
	pinType home2;
	boolean countUpOnly;
	axisMode_t mode;
} MotorTimerMapEntry;

/* CONTROL 743: TIM1 PE11 master. X TIM5, Y TIM8, Z TIM3, A TIM2,
   B TIM15 PE5/PE6, C TIM4.
   MONITOR 407: same 1:1 except B = TIM1 PE9/PE11 (PCB jumpers already
   from 743 PE5/PE6). 407 PE5/PE6 are inputs. */
static const MotorTimerMapEntry MotorTimerMapControl[MAX_NUMBER_OF_MOTORS] = {
	{ TIM5,  PIN_AXIS1_STEP_PA0, PIN_AXIS1_DIR_PA1, PIN_AXIS1_HOME1_PD15, PIN_AXIS1_HOME2_PD14, 0, MtrDriver }, /* X axis 1 */
	{ TIM8,  PIN_AXIS2_STEP_PC6, PIN_AXIS2_DIR_PC7, PIN_AXIS2_HOME1_PC8,  PIN_AXIS2_HOME2_PD2,  0, MtrDriver }, /* Y axis 2 */
	{ TIM3,  PIN_AXIS3_STEP_PB4, PIN_AXIS3_DIR_PB5, PIN_AXIS3_HOME1_PE3,  PIN_AXIS3_HOME2_PC9,  0, MtrDriver }, /* Z axis 3 */
	{ TIM2,  PIN_AXIS4_STEP_PA5, PIN_AXIS4_DIR_PB3, PIN_AXIS4_HOME1_PD9,  PIN_AXIS4_HOME2_PD10, 0, MtrDriver }, /* A axis 4 */
	{ AXIS5_TIM, PIN_AXIS5_STEP_PE5, PIN_AXIS5_DIR_PE6, PIN_AXIS5_HOME1_PC5,  PIN_AXIS5_HOME2_PB2,  1, MtrDriver }, /* B TIM15 */
	{ TIM4,  PIN_AXIS6_STEP_PB6, PIN_AXIS6_DIR_PB7, PIN_AXIS6_HOME1_PD13, PIN_AXIS6_HOME2_PD11, 0, MtrDriver }, /* C */
};

static const MotorTimerMapEntry MotorTimerMapMonitor[MAX_NUMBER_OF_MOTORS] = {
	{ TIM5, PIN_AXIS1_STEP_PA0, PIN_AXIS1_DIR_IN_PA1, PIN_AXIS1_HOME1_PD15, PIN_AXIS1_HOME2_PD14, 0, PulseCounter }, /* X */
	{ TIM8, PIN_AXIS2_STEP_PC6, PIN_AXIS2_DIR_IN_PC7, PIN_AXIS2_HOME1_PC8,  PIN_AXIS2_HOME2_PD2,  0, PulseCounter }, /* Y TIM8 CH1/CH2 = PC6/PC7 */
	{ TIM3, PIN_AXIS3_STEP_PB4, PIN_AXIS3_DIR_IN_PB5, PIN_AXIS3_HOME1_PE3,  PIN_AXIS3_HOME2_PC9,  0, PulseCounter }, /* Z */
	{ TIM2, PIN_AXIS4_STEP_PA5, PIN_AXIS4_DIR_IN_PB3, PIN_AXIS4_HOME1_PD9,  PIN_AXIS4_HOME2_PD10, 0, PulseCounter }, /* A TIM2 CH1/CH2 = PA5/PB3 */
	{ TIM1, PIN_MON_B_STEP,     PIN_MON_B_DIR,       PIN_AXIS5_HOME1_PC5,  PIN_AXIS5_HOME2_PB2,  0, PulseCounter }, /* B TIM1 PE9/PE11 */
	{ TIM4, PIN_AXIS6_STEP_PB6, PIN_AXIS6_DIR_IN_PB7, PIN_AXIS6_HOME1_PD13, PIN_AXIS6_HOME2_PD11, 0, PulseCounter }, /* C */
};

static void BindOneMotorTimer(MotorStructure *M, const MotorTimerMapEntry *map)
{
	M->MODE = map->mode;
	M->Timer.Role = (map->mode == PulseCounter) ? AXIS_TIMER_MONITOR : AXIS_TIMER_DRIVE;
	M->Timer.CountUpOnly = map->countUpOnly;
	M->Timer.TIMx = map->tim;
	M->Timer.Ch1 = map->ch1;
	M->Timer.Ch2 = map->ch2;
	M->Timer.Home1 = map->home1;
	M->Timer.Home2 = map->home2;
	M->TimerBase = map->tim;
	M->Step.gpioPort = pinExtractPortPtr(map->ch1);
	M->Step.gpioMask = pinExtractPinMask(map->ch1);
	M->Step.Bit = pinExtractPinNum(map->ch1);
	M->Direction.gpioPort = pinExtractPortPtr(map->ch2);
	M->Direction.gpioMask = pinExtractPinMask(map->ch2);
	M->Direction.Bit = pinExtractPinNum(map->ch2);
	M->HomeSense.gpioPort = pinExtractPortPtr(map->home1);
	M->HomeSense.gpioMask = pinExtractPinMask(map->home1);
	M->HomeSense.Bit = pinExtractPinNum(map->home1);
	M->HomeSense.Enabled = FALSE;
	M->HomeSense.Polarity = ACTIVE_HIGH;
	M->HomeSense.State = SENSOR_OPEN;
	M->FineHomeSense.gpioPort = pinExtractPortPtr(map->home2);
	M->FineHomeSense.gpioMask = pinExtractPinMask(map->home2);
	M->FineHomeSense.Bit = pinExtractPinNum(map->home2);
	M->FineHomeSense.Enabled = FALSE;
	M->FineHomeSense.Polarity = ACTIVE_HIGH;
	M->FineHomeSense.State = SENSOR_OPEN;
}

void BindMotorTimers(void)
{
	int i;
	const MotorTimerMapEntry *map;

	map = MotionIsMonitor() ? MotorTimerMapMonitor : MotorTimerMapControl;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		BindOneMotorTimer(&Motors[i], &map[i]);
}

static int axis_can_be_major(int i);

void SetAxisTimerRole(MotorStructure *M, axisTimerRole_t role)
{
	if (M == 0)
		return;
	M->Timer.Role = role;
	M->MODE = (role == AXIS_TIMER_MONITOR) ? PulseCounter : MtrDriver;
}

int32_t ReadAxisMonitorCount(MotorStructure *M)
{
	if ((M == 0) || (M->Timer.TIMx == 0))
		return 0;
	if (M->MODE != PulseCounter)
		return 0;
	return (int32_t)M->Timer.TIMx->CNT;
}

static int32_t pulses_from_delta(float deltaUnits, float pulsesPerUnit)
{
	float pulsesSigned;

	pulsesSigned = deltaUnits * pulsesPerUnit;
	if (pulsesSigned >= 0.0f)
		return (int32_t)(pulsesSigned + 0.5f);
	return (int32_t)(pulsesSigned - 0.5f);
}

static uint32_t pulses_abs_u32(int32_t pulsesSigned)
{
	if (pulsesSigned < 0)
		return (uint32_t)(-pulsesSigned);
	return (uint32_t)pulsesSigned;
}

static float fsqrt(float x)
{
	union { float f; uint32_t u; } v;
	int i;

	if (x <= 0.0f)
		return 0.0f;
	v.f = x;
	v.u = (v.u >> 1) + 0x1fc00000u;
	for (i = 0; i < 6; i++)
		v.f = 0.5f * (v.f + x / v.f);
	return v.f;
}

/* TIM1 ARR=1, TRGO every update. Major slave ARR = K-1 so K TRGOs per STEP. */
static uint32_t ticks_per_major_pulse(int major)
{
	(void)major;
	return TIM1_TICKS_PER_MAJOR;
}

/*
 * Coordinated move (PrepareMoveFromDeltas + CalculateMoveTiming + 1 kHz service)
 * -------------------------------------------------------------------------
 * Major axis
 *   Longest move in STEPs (|delta|*PPU). Scan Motors[0..5] (X,Y,Z,A,B,C).
 *   Tie: first in that array wins (strict pAbs > maxPulses).
 *
 * Oversample k (not the major-axis PSC)
 *   TIM1 runs k PWM pulses per one major STEP so velocity can be ramped in
 *   small pieces. Typical k 10..200 (design intent ~100x). The major slave
 *   is ITR0-clocked: PSC=0, ARR=k-1. TIM1->PSC is the velocity knob, not
 *   the axis PSC.
 *
 * Velocity / acceleration (TIM1 PSC)
 *   Path speed V is clamped to AXIS_MAX. vmin = AXIS_MIN.
 *   psc_from_v() maps a path speed to TIM1->PSC (larger PSC = slower TIM1).
 *   velLutPsc[512]: index 0 = pscStart (vmin), last = pscCruise (Vpath).
 *   LUT is built so v is linear in index => constant acceleration.
 *   1 kHz: lutIdx += step on ACCEL, -= step on DECEL, then TIM1->PSC =
 *   velLutPsc[lutIdx]. step ~ (511 * accel * 1ms) / (Vcruise-vmin).
 *
 * When DECEL starts
 *   done   = major STEPs already issued
 *   remain = major STEPs still to go
 *   ACCEL: if remain <= done, the move is too short to cruise (triangle)
 *          → DECEL now. Else walk the LUT until cruise; then
 *          decelStartCount = done (pulses spent accelerating).
 *   CRUISE: when remain <= decelStartCount, the same length is left for
 *          braking → DECEL (symmetric accel/decel).
 *   DECEL: lutIdx walks back to 0 (vmin) until the move ends.
 *
 * Non-major axes: T or T+1 TIM1 pulses per STEP, dithered at 1 kHz.
 *
 * Slow-axis period (planning PPU up to 10000)
 *   T = (majorPulses * k) / minorPulses TIM1 pulses per that STEP.
 *   Major: always PSC=0, ARR=k-1 (oversample stays 1-tick fine).
 *   TIM2/TIM5: 32-bit ARR, PSC=0, T up to 2^32-1.
 *   16-bit slaves: if T<=65535, PSC=0, ARR=T-1; else
 *   T = (PSC+1)*(ARR+1) with ARR as large as possible.
 *   If even 65536*65536 is not enough, a later 1 kHz/ISR software STEP
 *   can force the rare pulse (NeedSoftwareStep). Integer STEPs still
 *   cannot do a fraction of a pulse — raise PPU for that.
 */
static uint32_t lptim1_cnt(void);
static uint32_t lptim2_total(void);

static int tim_has_32bit_arr(TIM_TypeDef *t)
{
	if (t == 0)
		return 0;
	return (t == TIM2) || (t == TIM5);
}

/* Map TIM1 pulses-per-STEP into slave PSC and ARR. Major always uses T=k. */
static void split_slave_t1_period(MotorStructure *M, uint32_t t1Pulses)
{
	uint64_t t64;
	uint32_t pscp;
	uint32_t arrp;

	if (M == 0)
		return;
	if (t1Pulses < 1u)
		t1Pulses = 1u;
	t64 = t1Pulses;
	M->PulsePending = FALSE;

	if (tim_has_32bit_arr(M->Timer.TIMx) || (t1Pulses <= 65535u))
	{
		M->TimerPSC = 0;
		M->TimerARR = t1Pulses - 1u;
		return;
	}

	/* 16-bit CNT: (PSC+1)*(ARR+1) = t1Pulses, keep ARR large for dither. */
	pscp = (uint32_t)((t64 + 65535u) / 65536u);
	if (pscp < 1u)
		pscp = 1u;
	if (pscp > 65536u)
	{
		pscp = 65536u;
		arrp = 65536u;
		M->PulsePending = TRUE; /* beyond hardware; software STEP later */
	}
	else
	{
		arrp = (uint32_t)(t64 / (uint64_t)pscp);
		if (arrp < 1u)
			arrp = 1u;
		if (arrp > 65536u)
			arrp = 65536u;
	}
	M->TimerPSC = pscp - 1u;
	M->TimerARR = arrp - 1u;
}

static void apply_slave_t1_period(MotorStructure *M, uint32_t t1Pulses)
{
	TIM_TypeDef *t;

	split_slave_t1_period(M, t1Pulses);
	t = M->Timer.TIMx;
	if (t == 0)
		return;
	t->PSC = M->TimerPSC;
	t->ARR = M->TimerARR;
	t->CCR1 = (M->TimerARR > 1u) ? (M->TimerARR / 2u) : 1u;
}

static void assign_nonmajor_t1(MotorStructure *M, uint64_t totalTicks, uint32_t pAbs)
{
	uint64_t t64;
	uint32_t t;

	if ((M == 0) || (pAbs == 0u))
		return;
	t64 = totalTicks / (uint64_t)pAbs;
	if (t64 < 1u)
		t64 = 1u;
	if (t64 > 0xFFFFFFFFu)
		t64 = 0xFFFFFFFFu;
	t = (uint32_t)t64;
	M->MasterTicksPerStep = t;
	M->MasterTicksPerStepPlus1 = (t < 0xFFFFFFFFu) ? (t + 1u) : t;
	M->Plus1StepCount = (int32_t)(totalTicks % (uint64_t)pAbs);
	M->CurrentMasterTicks = t;
	M->DitherAcc = 0;
	split_slave_t1_period(M, t);
}

/* M212 servo: DIR pin is CH2 PWM. Step timers must not be reprogrammed. */
static uint8_t servoPwmOn[MAX_NUMBER_OF_MOTORS];

static int axis_is_servo(const MotorStructure *motor)
{
	if (motor == 0)
		return 0;
	if (MotionIsMonitor())
		return 0;
	if (motor->MODE != MtrDriver)
		return 0;
	if (motor->DriveMode == 0)
		return 0;
	return 1;
}

static void servo_set_machine(int axis, float machineUnits);

passFail_t PrepareMoveFromDeltas(const float deltaUnits[MAX_NUMBER_OF_MOTORS])
{
	int i;
	int major;
	uint32_t maxPulses;
	uint32_t kMajor;
	uint32_t totalTicks;
	uint32_t pAbs;
	int32_t pulses;

	if (deltaUnits == 0)
		return FAIL;

	memset(&MovePlan, 0, sizeof(MovePlan));
	_numMovingAxes = 0;
	major = -1;
	maxPulses = 0;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		Motors[i].PULSES_IN_MOVE = 0;
		Motors[i].PULSES_TO_GO = 0;
		Motors[i].MasterTicksPerStep = 0;
		Motors[i].MasterTicksPerStepPlus1 = 0;
		Motors[i].Plus1StepCount = 0;
		Motors[i].CurrentMasterTicks = 0;
		Motors[i].DitherAcc = 0;
		Motors[i].Dominant2AxisPulseRatio = 0.0f;
		Motors[i].unitVector = 0.0f;
		Motors[i].PulsePending = FALSE;
		_movingAxesPtrs[i] = 0;
		MovePlan.deltaUnits[i] = deltaUnits[i];

		if (!Motors[i].MotorInstalled)
			continue;
		if (Motors[i].MODE != MtrDriver)
			continue;
		if (Motors[i].Timer.TIMx == 0)
			continue;
		if (axis_is_servo(&Motors[i]))
		{
			/* Slider angle is applied as PWM. This axis contributes no STEPs. */
			servo_set_machine(i, AppendQueueEndUnits(i) + deltaUnits[i]);
			Motors[i].DIRECTION = 0;
			continue;
		}

		pulses = pulses_from_delta(deltaUnits[i], Motors[i].PulsesPerUnit);
		if (pulses > 0)
			Motors[i].DIRECTION = 1;
		else if (pulses < 0)
			Motors[i].DIRECTION = -1;
		else
			Motors[i].DIRECTION = 0;

		pAbs = pulses_abs_u32(pulses);
		Motors[i].PULSES_IN_MOVE = (int32_t)pAbs;
		Motors[i].PULSES_TO_GO = (int32_t)pAbs;
		if (pAbs == 0u)
			continue;

		MovePlan.movingMask |= (1u << i);
		_movingAxesPtrs[_numMovingAxes] = &Motors[i];
		_numMovingAxes++;

		/* Longest STEP count; '>' so a tie keeps the earlier Motors[] axis. */
		if (axis_can_be_major(i) && (pAbs > maxPulses))
		{
			maxPulses = pAbs;
			major = i;
		}
	}

	if ((major < 0) || (maxPulses == 0u))
		return FAIL;

	kMajor = ticks_per_major_pulse(major);
	MovePlan.majorAxis = major;
	MovePlan.majorPulses = maxPulses;
	MovePlan.ticksPerMajorPulse = kMajor;
	{
		uint64_t total64 = (uint64_t)maxPulses * (uint64_t)kMajor;
		totalTicks = (total64 > 0xFFFFFFFFu) ? 0xFFFFFFFFu : (uint32_t)total64;
		MovePlan.totalMasterTicks = totalTicks;
	}
	MovePlan.decelStartCount = 0;
	DominantAxisPtr = &Motors[major];

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		pAbs = (uint32_t)Motors[i].PULSES_IN_MOVE;
		if (pAbs == 0u)
			continue;

		Motors[i].Dominant2AxisPulseRatio = (float)pAbs / (float)maxPulses;

		if (i == major)
		{
			/* k TIM1 pulses per STEP → ARR=k-1. PSC stays 0 (ITR0). */
			Motors[i].MasterTicksPerStep = kMajor;
			Motors[i].MasterTicksPerStepPlus1 = kMajor;
			Motors[i].Plus1StepCount = 0;
			Motors[i].CurrentMasterTicks = kMajor;
			Motors[i].DitherAcc = 0;
			split_slave_t1_period(&Motors[i], kMajor);
			continue;
		}

		assign_nonmajor_t1(&Motors[i], (uint64_t)maxPulses * (uint64_t)kMajor, pAbs);
	}

	return PASS;
}

static void load_move_tick_scales(void)
{
	int i;
	uint32_t k;
	uint32_t pAbs;
	float den;

	k = MovePlan.ticksPerMajorPulse;
	if (k == 0u)
		k = TIM1_TICKS_PER_MAJOR;
	den = (float)MovePlan.majorPulses * (float)k;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		pAbs = (uint32_t)Motors[i].PULSES_IN_MOVE;
		if ((pAbs == 0u) || (den <= 0.0f))
			MoveTickScale[i] = 0.0f;
		else
			MoveTickScale[i] = (float)pAbs / den;
	}
}

static void apply_lptim2_actual_positions(uint32_t ticks)
{
	int i;
	MotorStructure *M;
	int32_t pAbs;
	int32_t done;
	float done_f;

	if (ticks == 0u)
		return;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		M = &Motors[i];
		pAbs = M->PULSES_IN_MOVE;
		if (pAbs <= 0)
			continue;
		done_f = (float)ticks * MoveTickScale[i];
		if (done_f < 0.0f)
			done_f = 0.0f;
		if (done_f > (float)pAbs)
			done_f = (float)pAbs;
		done = (int32_t)(done_f + 0.5f);
		if (done > pAbs)
			done = pAbs;
		M->POSITION = MoveStartPos[i] + M->DIRECTION * done;
	}
}

static void rebuild_axis_tick_periods(uint32_t k)
{
	int i;
	int major;
	uint32_t maxPulses;
	uint32_t totalTicks;
	uint32_t pAbs;

	major = MovePlan.majorAxis;
	maxPulses = MovePlan.majorPulses;
	if ((major < 0) || (maxPulses == 0u) || (k == 0u))
		return;
	MovePlan.ticksPerMajorPulse = k;
	{
		uint64_t total64 = (uint64_t)maxPulses * (uint64_t)k;
		totalTicks = (total64 > 0xFFFFFFFFu) ? 0xFFFFFFFFu : (uint32_t)total64;
		MovePlan.totalMasterTicks = totalTicks;
	}

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		pAbs = (uint32_t)Motors[i].PULSES_IN_MOVE;
		if (pAbs == 0u)
			continue;
		if (i == major)
		{
			Motors[i].MasterTicksPerStep = k;
			Motors[i].MasterTicksPerStepPlus1 = k;
			Motors[i].Plus1StepCount = 0;
			Motors[i].CurrentMasterTicks = k;
			Motors[i].DitherAcc = 0;
			split_slave_t1_period(&Motors[i], k);
			continue;
		}
		assign_nonmajor_t1(&Motors[i], (uint64_t)maxPulses * (uint64_t)k, pAbs);
	}
}

static uint32_t ditherLastMajor;
static uint32_t axisTickAcc[MAX_NUMBER_OF_MOTORS];
static uint32_t axisPulsesIssued[MAX_NUMBER_OF_MOTORS];
static uint32_t lptim1_last;
static int32_t lptim1_pos_at_start;
static uint32_t coordMajorFinished;
static volatile uint32_t coordSpliceDue; /* LPTIM2 chord done; keep TIM1 paused for splice */
static uint32_t coordSlavesBusy;

#if MOTION_ROLE != MOTION_ROLE_MONITOR
static void coordinated_try_finish(void);
static void axis_ch1_mode(TIM_TypeDef *t, uint32_t oc1m, int preload);

static void slave_step_dither_isr(TIM_TypeDef *t)
{
	int axis;
	MotorStructure *M;
	uint32_t pAbs;
	uint32_t rem;
	uint32_t acc;
	uint32_t ticks;
	uint32_t arr;

	if ((t == 0) || ((t->SR & TIM_SR_UIF) == 0))
		return;
	t->SR = (uint16_t)~TIM_SR_UIF;
	axis = axis_from_timer(t);
	if ((axis < 0) || (axis == MovePlan.majorAxis))
		return;
	M = &Motors[axis];
	if (M->MODE != MtrDriver)
		return;
	pAbs = (uint32_t)M->PULSES_IN_MOVE;
	if (pAbs == 0u)
		return;
	axisPulsesIssued[axis]++;
	if (axisPulsesIssued[axis] >= pAbs)
	{
		t->CR1 &= (uint16_t)~TIM_CR1_CEN;
		axis_ch1_mode(t, 4u, 0);
		if (coordSlavesBusy > 0u)
			coordSlavesBusy--;
		coordinated_try_finish();
		return;
	}
	rem = (uint32_t)M->Plus1StepCount;
	acc = (uint32_t)M->DitherAcc + rem;
	if (acc >= pAbs)
	{
		acc -= pAbs;
		ticks = M->MasterTicksPerStepPlus1;
	}
	else
		ticks = M->MasterTicksPerStep;
	M->DitherAcc = (int32_t)acc;
	if (ticks < 1u)
		ticks = 1u;
	arr = ticks - 1u;
	t->ARR = arr;
	t->CCR1 = (arr > 1u) ? (arr / 2u) : 1u;
}

void TIM2_IRQHandler(void)
{
	slave_step_dither_isr(TIM2);
}

void TIM3_IRQHandler(void)
{
	slave_step_dither_isr(TIM3);
}

void TIM4_IRQHandler(void)
{
	slave_step_dither_isr(TIM4);
}

void TIM5_IRQHandler(void)
{
	slave_step_dither_isr(TIM5);
}

void TIM8_UP_TIM13_IRQHandler(void)
{
	slave_step_dither_isr(TIM8);
}

void TIM15_IRQHandler(void)
{
	slave_step_dither_isr(TIM15);
}

static void nvic_enable_slave_dither(void)
{
	NVIC_SetPriority(TIM2_IRQn, 3u);
	NVIC_SetPriority(TIM3_IRQn, 3u);
	NVIC_SetPriority(TIM4_IRQn, 3u);
	NVIC_SetPriority(TIM5_IRQn, 3u);
	NVIC_SetPriority(TIM8_UP_TIM13_IRQn, 3u);
	NVIC_SetPriority(TIM15_IRQn, 3u);
	NVIC_EnableIRQ(TIM2_IRQn);
	NVIC_EnableIRQ(TIM3_IRQn);
	NVIC_EnableIRQ(TIM4_IRQn);
	NVIC_EnableIRQ(TIM5_IRQn);
	NVIC_EnableIRQ(TIM8_UP_TIM13_IRQn);
	NVIC_EnableIRQ(TIM15_IRQn);
}
#endif

/* Period T/T+1 is applied in the slave update ISR (one ARR per STEP). */
void ApplyMovePeriodDither(void)
{
}

#define VEL_LUT_N     512u
#define TIM1_ARR_VAL  1u  /* ARR=0 blocks the counter; period = (PSC+1)*(ARR+1) */

typedef enum {
	MOVE_IDLE = 0,
	MOVE_ACCEL,
	MOVE_CRUISE,
	MOVE_DECEL
} movePhase_t;

static uint16_t velLutPsc[VEL_LUT_N];
static uint32_t lutIdx;
static movePhase_t movePhase;
static int lineSegActive; /* 1: this coordinated run is a >>Line G0 (Q word) */
static uint32_t tim1ClkHz;
static uint32_t trgoTickResid;
static uint32_t pulseTickResid[MAX_NUMBER_OF_MOTORS];
static float moveVStart;
static float moveVCruise;
static float moveAccel;
static int motionStopKeepPos;
static int abortDecelActive;
#if defined(STM32H743xx)
static uint32_t lptim2StallLastTotal; /* last seen LPTIM2 unwrapped count */
static uint32_t lptim2StallLastMs;    /* milliseconds at last CNT change */
#define LPTIM2_STALL_MS  2000u        /* abort if no LPTIM2 pulses this long */
#endif

/* Per-axis G28 machine (spec 0..10). HOME speed (M205) hunts and pops;
   REHOME (M223) + M206 hysteresis is the repeatable pass.
   X and Y with both sensors (M235 1, and M98 0 or 1) then go on:
   H1 is ignored and the axis turns back to the first H2 mark on the side it
   came from, pops off past it and re-homes onto it in the homing direction.
   So home is never beyond H1, and the next G28 meets H1 after a short way.
   H2 marks repeat along the travel; only that last trip is the home angle. */
#define HOME_ST_IDLE         0
#define HOME_ST_APPLY        1
#define HOME_ST_REHOME_WAIT  2
#define HOME_ST_REHOME_START 3
#define HOME_ST_POP2_WAIT    4
#define HOME_ST_POP2_START   5
#define HOME_ST_POP1_WAIT    6
#define HOME_ST_POP1_START   7
#define HOME_ST_FINE_START   8
#define HOME_ST_SEEK_WAIT    9
#define HOME_ST_CHECK        10
#define HOME_ST_FINE_OUT     11
#define HOME_ST_BACK_START   12
#define HOME_ST_BACK_WAIT    13

/* H1 no longer stops the axis while H2 is hunted, so a dead H2 must not
   let it run the whole M91 travel. */
#define HOME_FINE_MAX_UNITS  15.0f

/* X and Y: a hunt that starts beyond H1 would wind the cables right round.
   After a finished G28 the axis knows where it is: it first moves back if it is
   beyond home, and hunts only a little further than H1 should be. Before that
   (power-up, aborted home) the hunt is cut off here. */
#define HOME_BLIND_MAX_UNITS 150.0f
#define HOME_KNOWN_MARGIN    10.0f

static int homeState[MAX_NUMBER_OF_MOTORS];
static uint32_t homeFine;     /* coarse is done: H2 is the sensor, H1 is ignored */
static uint32_t homeOut;      /* fine hunt: moving away from H1 */
static uint32_t homeKnown;    /* POSITION counts from a finished G28 */
static float homeBackUnits[MAX_NUMBER_OF_MOTORS]; /* move back this far before the hunt */
static float homeSeekMax[MAX_NUMBER_OF_MOTORS];   /* longest H1 hunt, 0 = M91 */
static uint32_t homeAxes;     /* G28 selected, bit cleared when that axis finishes */
static int homeHoldGcode;     /* 1 from G28 start until last axis idle */
static uint32_t homeDeceling;
static uint32_t homeDecelFrom[MAX_NUMBER_OF_MOTORS];
static uint32_t homeDecelIdx[MAX_NUMBER_OF_MOTORS];
static uint32_t homeHysteresisOn; /* re-home H1 seen, finishing M206 pulses */
static uint32_t homeSawTrip;      /* seek H1 seen — pop even if overrun opened it */
static uint32_t homeRehomeSawOpen; /* re-home must see H1 open before the trip counts */
static uint32_t homeSettleOn;      /* waiting after pop before sampling H1 */
static uint32_t homeSettleUntil[MAX_NUMBER_OF_MOTORS];
#define HOME_POP_SETTLE_MS  20u
static int homeMoveArmed[MAX_NUMBER_OF_MOTORS];
static int homeAxis;
static uint32_t homeReq;
static uint32_t lptim2AccountOrigin;
static uint32_t homeAxisTickOrigin[MAX_NUMBER_OF_MOTORS];
static uint32_t homeZeroMask;   /* axes that finished G28, waiting idle then CAN zero */
static uint32_t homeZeroAtMs;
static int homeZeroPhase; /* 0 none, 1 wait 100ms idle, 2 wait 2s, then compare */

/* H743: TIM2/3/4/5/8/15 ITR0 = TIM1_TRGO. */
static const uint8_t axisUsesItr0[MAX_NUMBER_OF_MOTORS] = { 1, 1, 1, 1, 1, 1 };

static int axis_can_be_major(int i)
{
	if ((i < 0) || (i >= (int)MAX_NUMBER_OF_MOTORS))
		return 0;
	if (Motors[i].Timer.TIMx == 0)
		return 0;
	if (Motors[i].MODE != MtrDriver)
		return 0;
	if (axis_is_servo(&Motors[i]))
		return 0;
	return (axisUsesItr0[i] != 0);
}

static void motion_stop(void);
static float home_seek_delta(int axis);
static float home_pop_delta(int axis);
static int home_group_move(uint32_t mask, int isPopOff, rate_t rate);

static int home_any_busy(void)
{
	return (homeAxes != 0u);
}

boolean HomingIsBusy(void)
{
	return (boolean)(homeHoldGcode || home_any_busy());
}

boolean MotionDriveIsBusy(void)
{
	return (boolean)((movePhase != MOVE_IDLE) || home_any_busy());
}

boolean MotionIsBusy(void)
{
	return (boolean)((movePhase != MOVE_IDLE) || home_any_busy() ||
		CartInterpIsBusy());
}

void MotionAbortRapidDecel(void)
{
	int wasHome;
	int i;

	wasHome = home_any_busy();
	DwellAbort(); /* 0x08 also ends G4 P/S wait */
	motionStopKeepPos = 1;
	if (wasHome)
	{
		for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		{
			if (homeAxes & (1u << i))
				Motors[i].SearchingForHomeSensor = FALSE;
			homeState[i] = HOME_ST_IDLE;
			homeMoveArmed[i] = 0;
		}
	}
	homeAxes = 0;
	homeHoldGcode = 0;
	homeDeceling = 0;
	homeHysteresisOn = 0;
	homeSawTrip = 0;
	homeRehomeSawOpen = 0;
	homeFine = 0;
	homeOut = 0;
	homeSettleOn = 0;
	homeAxis = -1;
	homeReq = 0;
	CartAbort();
	AppendQueueFlush();
	if (movePhase == MOVE_IDLE)
		return;
	if (wasHome)
	{
		motion_stop();
		return;
	}
	abortDecelActive = 1;
	movePhase = MOVE_DECEL;
}

static uint32_t axis_timer_clk(const MotorStructure *M)
{
#if defined(STM32H743xx)
	(void)M;
	return 200000000u;
#else
	TIM_TypeDef *t = M->Timer.TIMx;
	if ((t == TIM1) || (t == TIM8) || (t == TIM9) || (t == TIM10) || (t == TIM11))
		return 168000000u;
	return 84000000u;
#endif
}

/* Enable and pulse reset on the same APB the timer lives on.
   H743: TIM2/3/4/5 = APB1L (not APB1H, not AHB). TIM1/8/15 = APB2. */
static void rcc_release_tim(volatile uint32_t *enr, volatile uint32_t *rstr, uint32_t mask)
{
	*enr |= mask;
	(void)*enr;
	*rstr |= mask;
	(void)*rstr;
	*rstr &= ~mask;
	(void)*rstr;
	*enr |= mask;
	(void)*enr;
}

static void rcc_enable_tim(TIM_TypeDef *t)
{
#if defined(STM32H743xx)
	if (t == TIM1)
		rcc_release_tim(&RCC->APB2ENR, &RCC->APB2RSTR, RCC_APB2ENR_TIM1EN);
	else if (t == TIM8)
		rcc_release_tim(&RCC->APB2ENR, &RCC->APB2RSTR, RCC_APB2ENR_TIM8EN);
	else if (t == TIM15)
		rcc_release_tim(&RCC->APB2ENR, &RCC->APB2RSTR, RCC_APB2ENR_TIM15EN);
	else if (t == TIM2)
		rcc_release_tim(&RCC->APB1LENR, &RCC->APB1LRSTR, RCC_APB1LENR_TIM2EN);
	else if (t == TIM3)
		rcc_release_tim(&RCC->APB1LENR, &RCC->APB1LRSTR, RCC_APB1LENR_TIM3EN);
	else if (t == TIM4)
		rcc_release_tim(&RCC->APB1LENR, &RCC->APB1LRSTR, RCC_APB1LENR_TIM4EN);
	else if (t == TIM5)
		rcc_release_tim(&RCC->APB1LENR, &RCC->APB1LRSTR, RCC_APB1LENR_TIM5EN);
#else
	if (t == TIM1)
		rcc_release_tim(&RCC->APB2ENR, &RCC->APB2RSTR, RCC_APB2ENR_TIM1EN);
	else if (t == TIM8)
		rcc_release_tim(&RCC->APB2ENR, &RCC->APB2RSTR, RCC_APB2ENR_TIM8EN);
	else if (t == TIM9)
		rcc_release_tim(&RCC->APB2ENR, &RCC->APB2RSTR, RCC_APB2ENR_TIM9EN);
	else if (t == TIM2)
		rcc_release_tim(&RCC->APB1ENR, &RCC->APB1RSTR, RCC_APB1ENR_TIM2EN);
	else if (t == TIM3)
		rcc_release_tim(&RCC->APB1ENR, &RCC->APB1RSTR, RCC_APB1ENR_TIM3EN);
	else if (t == TIM4)
		rcc_release_tim(&RCC->APB1ENR, &RCC->APB1RSTR, RCC_APB1ENR_TIM4EN);
	else if (t == TIM5)
		rcc_release_tim(&RCC->APB1ENR, &RCC->APB1RSTR, RCC_APB1ENR_TIM5EN);
#endif
}

static int tim_needs_moe(TIM_TypeDef *t)
{
	if ((t == TIM1) || (t == TIM8))
		return 1;
#if defined(STM32H743xx)
	if (t == TIM15)
		return 1;
#endif
	return 0;
}

/* CH1 OC1M. 4 = forced inactive (STEP idle low), 6 = PWM mode 1. */
static void axis_ch1_mode(TIM_TypeDef *t, uint32_t oc1m, int preload)
{
	uint32_t ccmr;

	if (t == 0)
		return;
	ccmr = t->CCMR1;
	ccmr &= ~((7u << 4) | TIM_CCMR1_OC1PE);
	ccmr |= (oc1m << 4);
	if (preload)
		ccmr |= TIM_CCMR1_OC1PE;
	t->CCMR1 = ccmr;
}

/* DIR is GPIO, never TIM CHx. Re-assert output so leftover AF cannot hold the pin. */
static void set_dir_gpio(MotorStructure *M)
{
	GPIO_TypeDef *port;
	uint32_t n;
	uint32_t shift;
	uint32_t afrI;
	uint32_t afrS;

	if ((M == 0) || (M->MODE != MtrDriver) || (M->Timer.Ch2 == PIN_UNDEFINED))
		return;
	if (axis_is_servo(M))
		return; /* DIR pin is the servo pulse, not a step direction */

	port = pinExtractPortPtr(M->Timer.Ch2);
	if (port == 0)
		return;
	n = pinExtractPinNum(M->Timer.Ch2);
	shift = n * 2u;
	afrI = n >> 3;
	afrS = (n & 7u) * 4u;

	port->AFR[afrI] &= ~(0xFu << afrS);
	port->MODER = (port->MODER & ~(3u << shift)) | (1u << shift);
	port->OTYPER &= ~(1u << n);
	port->OSPEEDR = (port->OSPEEDR & ~(3u << shift)) | (2u << shift);

	if (M->Timer.TIMx != 0)
		M->Timer.TIMx->CCER &= ~TIM_CCER_CC2E;

	{
		int high;

		high = (M->DIRECTION < 0) ? 0 : 1;
		if (M->Direction.InvertDefault == YES)
			high = high ? 0 : 1;
		if (high)
			port->BSRR = (1u << n);
		else
			port->BSRR = (1u << n) << 16;
	}
}

static void gpio_clock_port(GPIO_TypeDef *port)
{
	if (port == 0)
		return;
#if defined(STM32H743xx)
	if (port == GPIOA) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN; (void)RCC->AHB4ENR; }
	else if (port == GPIOB) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN; (void)RCC->AHB4ENR; }
	else if (port == GPIOC) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN; (void)RCC->AHB4ENR; }
	else if (port == GPIOD) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN; (void)RCC->AHB4ENR; }
	else if (port == GPIOE) { RCC->AHB4ENR |= RCC_AHB4ENR_GPIOEEN; (void)RCC->AHB4ENR; }
#else
	if (port == GPIOA) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; (void)RCC->AHB1ENR; }
	else if (port == GPIOB) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; (void)RCC->AHB1ENR; }
	else if (port == GPIOC) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; (void)RCC->AHB1ENR; }
	else if (port == GPIOD) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN; (void)RCC->AHB1ENR; }
	else if (port == GPIOE) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN; (void)RCC->AHB1ENR; }
#endif
}

/* Open H7 analog mux on PA0/PA1/PC2/PC3 so the digital pad reaches GPIO/TIM. */
static void gpio_open_analog_switch(pinType pin)
{
	GPIO_TypeDef *port;
	uint32_t n;

	port = pinExtractPortPtr(pin);
	n = pinExtractPinNum(pin);
#if defined(STM32H743xx)
	RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
	(void)RCC->APB4ENR;
	SYSCFG->PMCR |= SYSCFG_PMCR_BOOSTEN;
	if ((port == GPIOA) && (n == 0u))
		SYSCFG->PMCR |= SYSCFG_PMCR_PA0SO;
	if ((port == GPIOA) && (n == 1u))
		SYSCFG->PMCR |= SYSCFG_PMCR_PA1SO;
	if ((port == GPIOC) && (n == 2u))
		SYSCFG->PMCR |= SYSCFG_PMCR_PC2SO;
	if ((port == GPIOC) && (n == 3u))
		SYSCFG->PMCR |= SYSCFG_PMCR_PC3SO;
#else
	(void)port;
	(void)n;
#endif
}

/* CLK = TIM CHx AF, floating input (driver on the jumper drives the pad). */
static void gpio_cfg_tim_clk_in(pinType pin)
{
	GPIO_TypeDef *port;
	uint32_t n;
	uint32_t shift;
	uint32_t afrI;
	uint32_t afrS;
	uint32_t af;

	if (pin == PIN_UNDEFINED)
		return;
	port = pinExtractPortPtr(pin);
	if (port == 0)
		return;
	gpio_clock_port(port);
	gpio_open_analog_switch(pin);
	n = pinExtractPinNum(pin);
	shift = n * 2u;
	afrI = n >> 3;
	afrS = (n & 7u) * 4u;
	af = pinExtractAF(pin);
	port->AFR[afrI] = (port->AFR[afrI] & ~(0xFu << afrS)) | ((af & 0xFu) << afrS);
	port->MODER = (port->MODER & ~(3u << shift)) | (2u << shift); /* AF */
	port->OTYPER &= ~(1u << n);
	port->OSPEEDR = (port->OSPEEDR & ~(3u << shift)) | (2u << shift);
	port->PUPDR &= ~(3u << shift); /* floating — STEP driver on the net */
}

/* DIR = GPIO input floating. Never AF/output (would fight the drive axis). */
static void gpio_cfg_dir_in(pinType pin)
{
	GPIO_TypeDef *port;
	uint32_t n;
	uint32_t shift;
	uint32_t afrI;
	uint32_t afrS;

	if (pin == PIN_UNDEFINED)
		return;
	port = pinExtractPortPtr(pin);
	if (port == 0)
		return;
	gpio_clock_port(port);
	gpio_open_analog_switch(pin);
	n = pinExtractPinNum(pin);
	shift = n * 2u;
	afrI = n >> 3;
	afrS = (n & 7u) * 4u;
	port->AFR[afrI] &= ~(0xFu << afrS);
	port->MODER &= ~(3u << shift); /* 00 = input */
	port->OTYPER &= ~(1u << n);
	port->PUPDR &= ~(3u << shift);
}

static void init_pulse_counter_axis(int i)
{
	MotorStructure *M = &Motors[i];
	TIM_TypeDef *t = M->Timer.TIMx;

	if (t == 0)
		return;
	rcc_enable_tim(t);
	gpio_cfg_tim_clk_in(M->Timer.Ch1);
	gpio_cfg_dir_in(M->Timer.Ch2);

	t->CR1 = 0;
	t->CR2 = 0;
	t->DIER = 0; /* no IRQs — CNT is the hardware pulse count */
	t->CCER = 0;
	t->CCMR1 = 0;
#if defined(STM32H743xx)
	t->TISEL = 0;
#endif
	t->PSC = 0;
	t->ARR = ((t == TIM2) || (t == TIM5)) ? 0xFFFFFFFFu : 0xFFFFu;
	t->CNT = 0;
	/* CH1 = TI1 input. Ext clk mode 1, TS=TI1FP1 (0x57). SMS=000 + CEN = 200 MHz. */
	t->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0;
	/* Oneshot: idle low, pulse high. Count falling (return to idle). */
	t->CCER = TIM_CCER_CC1E | TIM_CCER_CC1P;
	t->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1 | TIM_SMCR_SMS_2 |
		TIM_SMCR_TS_0 | TIM_SMCR_TS_2;
	t->EGR = TIM_EGR_UG;
	t->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1 | TIM_SMCR_SMS_2 |
		TIM_SMCR_TS_0 | TIM_SMCR_TS_2;
	t->SR = 0;
	t->CNT = 0;
	t->CR1 = 0;
	pulseCntLast[i] = 0;
}

/* STEP/DIR: extclk-1 on CH1 (one falling edge per pulse). CH2 is GPIO DIR.
   Timer CNT counts up only. 1 kHz applies +/− from the DIR pin.
   Encoder mode 1 nets 0 or extra-counts on this STEP waveform. */
static void init_step_dir_encoder_axis(int i)
{
	MotorStructure *M = &Motors[i];
	TIM_TypeDef *t = M->Timer.TIMx;
	uint32_t arr;

	if (t == 0)
		return;
	rcc_enable_tim(t);
	gpio_cfg_tim_clk_in(M->Timer.Ch1);
	gpio_cfg_dir_in(M->Timer.Ch2);

	t->CR1 = 0;
	t->CR2 = 0;
	t->SMCR = 0;
	t->DIER = 0;
	t->CCER = 0;
	t->CCMR1 = 0;
#if defined(STM32H743xx)
	t->TISEL = 0;
#endif
	t->PSC = 0;
	arr = ((t == TIM2) || (t == TIM5)) ? 0xFFFFFFFFu : 0xFFFFu;
	t->ARR = arr;
	t->CNT = 0;
	t->CCMR1 = TIM_CCMR1_CC1S_0 | (3u << 4); /* TI1, IC1F N=8 */
	t->CCER = TIM_CCER_CC1E | TIM_CCER_CC1P; /* falling STEP, CH2 not captured */
	t->SMCR = (7u) | (5u << 4); /* SMS=111 extclk1, TS=TI1FP1 */
	if (tim_needs_moe(t))
		t->BDTR = TIM_BDTR_MOE | TIM_BDTR_AOE;
	t->CNT = 0;
	t->SR = 0;
	monitorHi[i] = 0;
	pulseCntLast[i] = 0;
	monDirDownLast[i] = -1;
	monitorPwmOn[i] = 0;
	monitor_pwm_clear(i);
	t->CR1 = TIM_CR1_CEN;
	monitor_enable_overflow_irq(i, t);
}

/* DIR wire is timer CH2. Both channels capture TI2. 1 µs free-running tick. */
static void monitor_arm_pwm(int axis)
{
	MotorStructure *motor;
	TIM_TypeDef *timer;
	uint32_t timerClk;
	uint32_t prescale;

	if (!MotionIsMonitor())
		return;
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	motor = &Motors[axis];
	timer = motor->Timer.TIMx;
	if (timer == 0)
		return;
	rcc_enable_tim(timer);
	gpio_cfg_dir_in(motor->Timer.Ch1); /* STEP stays an input; do not drive it */
	gpio_cfg_tim_clk_in(motor->Timer.Ch2); /* DIR is the capture pin */
	timer->CR1 = 0;
	timer->CR2 = 0;
	timer->SMCR = 0;
	timer->DIER = 0; /* step overflow IRQ must not run on the 1 µs timebase */
	timer->CCER = 0;
	timer->CCMR1 = 0;
#if defined(STM32H743xx)
	timer->TISEL = 0;
#endif
	timerClk = axis_timer_clk(motor);
	prescale = timerClk / 1000000u;
	if (prescale < 1u)
		prescale = 1u;
	timer->PSC = prescale - 1u;
	timer->ARR = 0xFFFFu;
	timer->CNT = 0;
	/* CH1 and CH2 both look at TI2. CH2 rising, CH1 falling. No slave reset. */
	timer->CCMR1 = (2u << 0) | (3u << 4) | (1u << 8) | (3u << 12);
	timer->CCER = TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC2E;
	timer->SMCR = 0;
	if (tim_needs_moe(timer))
		timer->BDTR = TIM_BDTR_MOE | TIM_BDTR_AOE;
	timer->EGR = TIM_EGR_UG;
	timer->SR = 0;
	timer->CR1 = TIM_CR1_CEN; /* count up. DIR must not follow the PWM pin. */
	monitor_pwm_clear(axis);
	monitorPwmOn[axis] = 1;
}

void MonitorApplyDriveMask(uint8_t mask)
{
	int axis;
	int wantServo;

	if (!MotionIsMonitor())
		return;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		wantServo = (mask & (uint8_t)(1u << axis)) ? 1 : 0;
		if (wantServo && !monitorPwmOn[axis])
			monitor_arm_pwm(axis);
		else if (!wantServo && monitorPwmOn[axis])
			init_step_dir_encoder_axis(axis); /* clears monitorPwmOn */
	}
}

/* DIR pin high = count up, except A (TIM2): 407 counted down when 743
   POSITION went up. */
static int monitor_dir_down(const MotorStructure *M)
{
	uint32_t high;
	int down;

	if ((M == 0) || (M->Timer.Ch2 == PIN_UNDEFINED))
		return 0;
	high = pinRead(M->Timer.Ch2);
	down = (high == 0u) ? 1 : 0;
	if (M->Timer.TIMx == TIM2)
		down = down ? 0 : 1; /* A axis 4 */
	return down;
}

/* Extclk-1 counts one STEP edge. CR1 DIR follows the DIR GPIO (not TI2).
   Only write CR1 when DIR actually changes — a DIR write can extra-count. */
static void pulse_counter_apply_dir(void)
{
	int i;
	MotorStructure *M;
	TIM_TypeDef *t;
	uint32_t cr1;
	int wantDown;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		M = &Motors[i];
		t = M->Timer.TIMx;
		if ((M->MODE != PulseCounter) || (t == 0) || !timer_has_dir_bit(t))
			continue;
		wantDown = monitor_dir_down(M);
		cr1 = t->CR1;
		if (wantDown)
		{
			if ((cr1 & TIM_CR1_DIR) == 0u)
				t->CR1 = cr1 | TIM_CR1_DIR;
		}
		else
		{
			if ((cr1 & TIM_CR1_DIR) != 0u)
				t->CR1 = cr1 & ~(uint32_t)TIM_CR1_DIR;
		}
		if ((t->CR1 & TIM_CR1_CEN) == 0u)
			t->CR1 |= TIM_CR1_CEN; /* keep 407 counters running */
	}
}

/* All six 407 axes: hardware CNT up/down via CR1 DIR from DIR GPIO. */
static int monitor_uses_hw_dir(TIM_TypeDef *t)
{
	return timer_has_dir_bit(t);
}

static void apply_hw_dir_one(MotorStructure *M)
{
	TIM_TypeDef *t;
	uint32_t cr1;
	int wantDown;

	t = M->Timer.TIMx;
	if ((t == 0) || !timer_has_dir_bit(t))
		return;
	wantDown = monitor_dir_down(M);
	cr1 = t->CR1;
	if (wantDown)
	{
		if ((cr1 & TIM_CR1_DIR) == 0u)
			t->CR1 = cr1 | TIM_CR1_DIR;
	}
	else
	{
		if ((cr1 & TIM_CR1_DIR) != 0u)
			t->CR1 = cr1 & ~(uint32_t)TIM_CR1_DIR;
	}
}

void MonitorApplyDir(void)
{
	int i;
	MotorStructure *M;
	TIM_TypeDef *t;

	if (!MotionIsMonitor())
		return;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		M = &Motors[i];
		t = M->Timer.TIMx;
		if ((M->MODE != PulseCounter) || (t == 0) || !monitor_uses_hw_dir(t))
			continue;
		if (monitorPwmOn[i])
		{
			/* Capture timebase. The DIR pin is the 50 Hz pulse, so following
			   it would run the counter backward for most of each cycle. */
			if ((t->CR1 & TIM_CR1_DIR) != 0u) t->CR1 = t->CR1 & ~(uint32_t)TIM_CR1_DIR; /* keep count-up */
			continue;
		}
		apply_hw_dir_one(M);
	}
}

static void pulse_counter_hw_zero(int i)
{
	MotorStructure *M = &Motors[i];
	TIM_TypeDef *t;

	if ((i < 0) || (i >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	M = &Motors[i];
	t = M->Timer.TIMx;
	if ((M->MODE != PulseCounter) || (t == 0))
		return;
	if (MotionIsMonitor())
	{
		t->CNT = 0;
		monitorHi[i] = 0;
		pulseCntLast[i] = 0;
		monDirDownLast[i] = -1;
		Motors[i].POSITION = 0;
		return;
	}
	t->CR1 = 0;
	t->CNT = 0;
	t->EGR = TIM_EGR_UG;
	t->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1 | TIM_SMCR_SMS_2 |
		TIM_SMCR_TS_0 | TIM_SMCR_TS_2;
	t->CNT = 0;
	t->SR = 0;
	t->CR1 = 0;
	pulseCntLast[i] = 0;
}

static void init_drive_axis(int i)
{
	MotorStructure *M = &Motors[i];
	TIM_TypeDef *t = M->Timer.TIMx;

	servoPwmOn[i] = 0; /* back to STEP/DIR; CEN stays off until a move */
	rcc_enable_tim(t);
	gpio_open_analog_switch(M->Timer.Ch1);
	gpio_open_analog_switch(M->Timer.Ch2);
	pinInit(M->Timer.Ch1);
	pinInit(M->Timer.Ch2);
	set_dir_gpio(M);

	t->CR1 = 0;
	t->CR2 = 0;
	t->SMCR = 0;
	t->DIER = 0;
	t->CCER = 0;
	t->PSC = 0;
	t->ARR = 31u;
	t->CCR1 = 16u;
	t->CCMR1 = 0;
	axis_ch1_mode(t, 4u, 0); /* STEP idle low until a move */
	t->CCER = TIM_CCER_CC1E;
	if (tim_needs_moe(t))
		t->BDTR = TIM_BDTR_MOE | TIM_BDTR_AOE;
	if (axisUsesItr0[i])
		t->SMCR = 7u; /* SMS=111 extclk1, TS=ITR0 = TIM1_TRGO (TIM2/3/4/5/8/15). */
#if defined(STM32H743xx)
	t->TISEL = 0;
#endif
	t->EGR = TIM_EGR_UG;
	t->SR = 0;
}

static void init_one_axis_timer(int i)
{
	MotorStructure *M = &Motors[i];

	if (M->Timer.TIMx == 0)
		return;
	if (MotionIsMonitor())
		init_step_dir_encoder_axis(i);
	else if (M->MODE == PulseCounter)
		init_pulse_counter_axis(i);
	else
		init_drive_axis(i);
	if (M->Timer.Home1 != PIN_UNDEFINED)
		pinInit(M->Timer.Home1);
	if (M->Timer.Home2 != PIN_UNDEFINED)
		pinInit(M->Timer.Home2);
}

/* STEP held low. DIR becomes timer CH2 so the servo sees the pulse there. */
static void pin_drive_gpio(pinType pin, int levelHigh)
{
	GPIO_TypeDef *port;
	uint32_t pinNum;
	uint32_t shift;
	uint32_t afrIndex;
	uint32_t afrShift;

	if (pin == PIN_UNDEFINED)
		return;
	port = pinExtractPortPtr(pin);
	if (port == 0)
		return;
	pinNum = pinExtractPinNum(pin);
	shift = pinNum * 2u;
	afrIndex = pinNum >> 3;
	afrShift = (pinNum & 7u) * 4u;
	port->AFR[afrIndex] &= ~(0xFu << afrShift);
	port->MODER = (port->MODER & ~(3u << shift)) | (1u << shift);
	port->OTYPER &= ~(1u << pinNum);
	port->OSPEEDR = (port->OSPEEDR & ~(3u << shift)) | (2u << shift);
	if (levelHigh)
		port->BSRR = (1u << pinNum);
	else
		port->BSRR = (1u << pinNum) << 16;
}

static pinType pin_with_timer_af(pinType pin, TIM_TypeDef *timer)
{
	pinType afBits;

	afBits = 0;
	if (timer == TIM2)
		afBits = PIN_AF_TIM2;
	else if (timer == TIM3)
		afBits = PIN_AF_TIM3;
	else if (timer == TIM4)
		afBits = PIN_AF_TIM4;
	else if (timer == TIM5)
		afBits = PIN_AF_TIM5;
	else if (timer == TIM8)
		afBits = PIN_AF_TIM8;
#if defined(STM32H743xx)
	else if (timer == TIM15)
		afBits = PIN_AF_TIM15;
#endif
	if (afBits == 0u)
		return PIN_UNDEFINED;
	return (pin & 0x00FFu) | afBits; /* keep port and pin number */
}

static void servo_arm(MotorStructure *motor)
{
	TIM_TypeDef *timer;
	uint32_t timerClk;
	uint32_t prescale;
	uint32_t ccmr;
	pinType dirAf;
	int axis;
	float machineUnits;

	if ((motor == 0) || (motor->Timer.TIMx == 0))
		return;
	timer = motor->Timer.TIMx;
	axis = (int)(motor - Motors);
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	gpio_open_analog_switch(motor->Timer.Ch1);
	gpio_open_analog_switch(motor->Timer.Ch2);
	pin_drive_gpio(motor->Timer.Ch1, 0); /* STEP idle low */
	dirAf = pin_with_timer_af(motor->Timer.Ch2, timer);
	if (dirAf == PIN_UNDEFINED)
		return;
	pinInit(dirAf);

	/* H743 timer clock is 200 MHz (2x APB). PSC makes a 1 µs tick. */
	timerClk = axis_timer_clk(motor);
	prescale = timerClk / 1000000u;
	if (prescale < 1u)
		prescale = 1u;
	timer->CR1 = 0;
	timer->CR2 = 0;
	timer->SMCR = 0; /* not slaved to TIM1 */
	timer->DIER = 0;
	timer->PSC = prescale - 1u;
	timer->ARR = 20000u - 1u; /* 20 ms = 50 Hz */
	timer->CCR1 = 0;
	timer->CCR2 = 1500u;
	ccmr = timer->CCMR1;
	ccmr &= ~((7u << 4) | (7u << 12) | TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE);
	ccmr |= (4u << 4); /* CH1 forced inactive */
	ccmr |= (6u << 12) | TIM_CCMR1_OC2PE; /* CH2 PWM mode 1 */
	timer->CCMR1 = ccmr;
	timer->CCER = TIM_CCER_CC2E;
	if (tim_needs_moe(timer))
		timer->BDTR = TIM_BDTR_MOE | TIM_BDTR_AOE;
	timer->EGR = TIM_EGR_UG;
	timer->CNT = 0;
	timer->SR = 0;
	timer->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
	servoPwmOn[axis] = 1;
	machineUnits = (float)motor->POSITION * motor->UnitsPerPulse;
	servo_set_machine(axis, machineUnits);
}

int AxisApplyDriveMode(MotorStructure *motor)
{
	int axis;

	if (motor == 0)
		return 0;
	if (MotionIsMonitor())
		return 1; /* monitor only stores the flag */
	axis = (int)(motor - Motors);
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0;
	if (MotionIsBusy() || HomingIsBusy())
		return 0; /* servo_apply_pending runs from motion_stop */
	if (motor->DriveMode != 0)
		servo_arm(motor);
	else
		init_drive_axis(axis);
	return 1;
}

static void servo_apply_pending(void)
{
	int axis;

	if (MotionIsMonitor())
		return;
	if (MotionIsBusy() || HomingIsBusy())
		return;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if (Motors[axis].Timer.TIMx == 0)
			continue;
		if (Motors[axis].MODE != MtrDriver)
			continue;
		if ((Motors[axis].DriveMode != 0) && (servoPwmOn[axis] == 0u))
			servo_arm(&Motors[axis]);
		if ((Motors[axis].DriveMode == 0) && (servoPwmOn[axis] != 0u))
			init_drive_axis(axis);
	}
}

#if defined(STM32H743xx)
static uint32_t lptim2_hi;     /* ARR overflow count, ++ in LPTIM2_IRQHandler */
static uint32_t lptim2_target; /* TIM1_CH2 edges = majorPulses * K */
static uint32_t lptim2_majorBias; /* major STEPs already issued before a remaining-pulse re-arm */

/* Async LPTIM CNT can increment between two reads. Bound the match loop
   so a fast IN1 clock cannot stall SysTick (heartbeat dies). */
static uint32_t lptim_cnt_match(volatile uint32_t *cnt)
{
	uint32_t a;
	uint32_t b;
	uint32_t n;

	a = *cnt;
	for (n = 0; n < 8u; n++)
	{
		b = *cnt;
		if (a == b)
			return a & 0xFFFFu;
		a = b;
	}
	return a & 0xFFFFu;
}

static uint32_t lptim2_cnt(void)
{
	return lptim_cnt_match(&LPTIM2->CNT);
}

static uint32_t lptim2_total(void)
{
	return (lptim2_hi << 16) + lptim2_cnt();
}

static void lptim2_wait_arrok(void)
{
	uint32_t spin;

	for (spin = 0; spin < 10000u; spin++)
	{
		if (LPTIM2->ISR & LPTIM_ISR_ARROK)
			return;
	}
}

static void lptim2_wait_countrst(void)
{
	uint32_t spin;

	for (spin = 0; spin < 10000u; spin++)
	{
		if ((LPTIM2->CR & LPTIM_CR_COUNTRST) == 0)
			return;
	}
}

static void lptim1_wait_arrok(void)
{
	uint32_t n;

	for (n = 0; n < 10000u; n++)
	{
		if (LPTIM1->ISR & LPTIM_ISR_ARROK)
			return;
	}
}

static uint32_t lptim1_cnt(void)
{
	return lptim_cnt_match(&LPTIM1->CNT);
}

/* Axis 1 (G-code X / TIM5 PA0) shadow: IN1=PD12 STEP, sign from X DIR. ENC off (DIR
   edges were phantom counts). CKSEL off: async external clock eats the
   first ~3–5 IN1 edges to sync, so G28 then G0 X52 read 5195 not 5200.
   COUNTMODE=1 samples IN1 with the kernel clock so COUNTRST and the
   first STEP are not lost. */
static void lptim1_wait_countrst(void)
{
	uint32_t n;

	for (n = 0; n < 10000u; n++)
	{
		if ((LPTIM1->CR & LPTIM_CR_COUNTRST) == 0)
			return;
	}
}

static void lptim1_arm_zero(void)
{
	LPTIM1->CR = 0;
	LPTIM1->IER = 0;
	LPTIM1->CFGR = LPTIM_CFGR_COUNTMODE; /* kernel clk, count IN1 rising */
	LPTIM1->CFGR2 = 0;
	LPTIM1->ICR = 0x7Fu;
	LPTIM1->CR = LPTIM_CR_ENABLE;
	LPTIM1->ICR = LPTIM_ICR_ARROKCF;
	LPTIM1->ARR = 0xFFFFu;
	lptim1_wait_arrok();
	LPTIM1->CR |= LPTIM_CR_COUNTRST;
	lptim1_wait_countrst();
	LPTIM1->CR = LPTIM_CR_ENABLE | LPTIM_CR_CNTSTRT;
	Lptim1Cnt = 0;
	lptim1_last = lptim1_cnt();
	lptim1_pos_at_start = 0;
}

static void init_lptim1_axis1_shadow(void)
{
	RCC->APB1LENR |= RCC_APB1LENR_LPTIM1EN;
	(void)RCC->APB1LENR;
	RCC->D2CCIP2R &= ~RCC_D2CCIP2R_LPTIM1SEL; /* kernel = PCLK */
	pinInit(PIN_LPTIM1_IN1_PD12);
	pinInit(PIN_LPTIM1_IN2_PE1);
	lptim1_arm_zero();
}

#endif /* STM32H743xx LPTIM1 helpers */

/* POSITION no longer counts from home: the next G28 is a blind one. */
void HomeForget(int axis)
{
	homeKnown &= ~(1u << axis);
}

static void axis_load_logical_position(int axis, int32_t pulses, float units)
{
	MotorStructure *M;

	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	M = &Motors[axis];
	HomeForget(axis);
	M->POSITION = pulses;
	M->PULSES_TO_GO = 0;
	M->PULSES_IN_MOVE = 0;
	M->LastReportedPosition = pulses;
	M->Q_POSITION = pulses;
	M->Q_LastRequestedPositionInUnits = units;
	MoveTargetPos[axis] = pulses;
	M->HasBeenHomed = TRUE;
#if defined(STM32H743xx)
	if (!MotionIsMonitor() && (axis == (int)M_X))
		lptim1_arm_zero();
#endif
	if (M->MODE == PulseCounter)
		pulse_counter_hw_zero(axis);
}

void AxisZeroPosition(int axis)
{
	axis_load_logical_position(axis, 0, 0.0f);
}

/* After G28 success: pulse counter = 0. Units = 0 + M216 + G54. */
static void axis_apply_home_destination(int axis)
{
	MotorStructure *M;

	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	M = &Motors[axis];
	axis_load_logical_position(axis, 0, M->HomeDestinationInUnits);
	homeKnown |= (1u << axis);
}

#if defined(STM32H743xx)
static void init_lptim2_counter(void)
{
	RCC->APB4ENR |= RCC_APB4ENR_LPTIM2EN;
	(void)RCC->APB4ENR;
	pinInit(PIN_LPTIM2_IN1_PB10);
	/* PD11 is C Home2 on this PCB — do not steal it as LPTIM2 IN2. */
	LPTIM2->CR = 0;
	LPTIM2->IER = 0;
	LPTIM2->CFGR = LPTIM_CFGR_CKSEL; /* external clock = IN1 PB10 */
	LPTIM2->CFGR2 = 0; /* IN1/IN2 = GPIO */
	LPTIM2->ICR = 0x7Fu;
	lptim2_hi = 0;
	lptim2_target = 0;
	lptim2_majorBias = 0;
	/* Lowest NVIC priority (15 on H7). SysTick slices preempt this.
	   Next ARR overflow is 65535 TIM1 edges away — late ISR cannot lose count. */
	NVIC_SetPriority(LPTIM2_IRQn, (1u << __NVIC_PRIO_BITS) - 1u);
	NVIC_EnableIRQ(LPTIM2_IRQn);
}

/*
 * LPTIM2 counts TIM1_CH2 PWM pulses on PB10 (rising only; CKPOL=00).
 * One PWM period = one pulse = one slave ITR0 clock. Not both edges of the pulse.
 *
 * majorAxisPulses     = |delta| * PPU     (M92 PulsesPerUnit — STEPs this move)
 * tim1PulsesPerMajorStep = k              (oversample 10..200; NOT PPU)
 * tim1PulsesThisMove  = majorAxisPulses * k
 * LP2_Maj             = unwrapped LPTIM2 / k  → majorAxisPulses
 */
static int arm_lptim2_major_counter(void)
{
	uint32_t majorAxisPulses;        /* STEPs this move on the major axis */
	uint32_t tim1PulsesPerMajorStep; /* TIM1 PWM pulses per one of those STEPs (k) */
	uint32_t tim1PulsesThisMove;     /* LPTIM2 counts this many TIM1 PWM pulses */

	majorAxisPulses = MovePlan.majorPulses;
	if (majorAxisPulses == 0u)
		return 0;
	tim1PulsesPerMajorStep = MovePlan.ticksPerMajorPulse;
	if (tim1PulsesPerMajorStep == 0u)
		tim1PulsesPerMajorStep = TIM1_TICKS_PER_MAJOR;
	/* 4002 units * 100 PPU = 400200 STEPs; LPTIM2 sees 400200 * k TIM1 pulses */
	tim1PulsesThisMove = majorAxisPulses * tim1PulsesPerMajorStep;
	lptim2_target = tim1PulsesThisMove;
	lptim2_hi = 0;
	lptim2_majorBias = 0;

	LPTIM2->CR = 0;
	LPTIM2->IER = 0;
	LPTIM2->ICR = 0x7Fu;
	LPTIM2->CFGR = LPTIM_CFGR_CKSEL;
	LPTIM2->CFGR2 = 0;
	LPTIM2->CR = LPTIM_CR_ENABLE;
	LPTIM2->ICR = LPTIM_ICR_ARROKCF | LPTIM_ICR_CMPOKCF;
	if (tim1PulsesThisMove <= 65535u)
		LPTIM2->ARR = tim1PulsesThisMove;
	else
		LPTIM2->ARR = 0xFFFFu;
	lptim2_wait_arrok();
	LPTIM2->CR |= LPTIM_CR_COUNTRST;
	lptim2_wait_countrst();
	MovePlan.pulsesLeft = 0;
	LPTIM2->ICR = LPTIM_ICR_ARRMCF | LPTIM_ICR_CMPMCF;
	LPTIM2->IER = LPTIM_IER_ARRMIE;
	if (tim1PulsesThisMove <= 65535u)
		LPTIM2->CR = LPTIM_CR_ENABLE | (1u << 1); /* SNGSTRT */
	else
		LPTIM2->CR = LPTIM_CR_ENABLE | LPTIM_CR_CNTSTRT;
	lptim2AccountOrigin = lptim2_total();
	return 1;
}

/* Re-arm LPTIM2 as a one-shot for remainingMajor more STEPs without
   dropping TIM1. Used when the coarse home sensor trips on rehome so
   PULSES_TO_GO can become the M206 hysteresis count. */
static void lptim2_arm_remaining_major(uint32_t remainingMajor)
{
	uint32_t k;
	uint32_t remTicks;

	k = MovePlan.ticksPerMajorPulse;
	if (k == 0u)
		k = TIM1_TICKS_PER_MAJOR;
	if (remainingMajor < 1u)
		remainingMajor = 1u;

	remTicks = remainingMajor * k;
	if (remTicks < 1u)
		remTicks = 1u;
	if (remTicks > 65535u)
		remTicks = 65535u;

	TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN;
	lptim2_majorBias += lptim2_total() / k;
	LPTIM2->CR = 0;
	LPTIM2->IER = 0;
	LPTIM2->ICR = 0x7Fu;
	lptim2_hi = 0;
	lptim2_target = remTicks;
	LPTIM2->CFGR = LPTIM_CFGR_CKSEL;
	LPTIM2->CFGR2 = 0;
	LPTIM2->CR = LPTIM_CR_ENABLE;
	LPTIM2->ICR = LPTIM_ICR_ARROKCF;
	LPTIM2->ARR = remTicks;
	lptim2_wait_arrok();
	LPTIM2->CR |= LPTIM_CR_COUNTRST;
	LPTIM2->ICR = LPTIM_ICR_ARRMCF;
	LPTIM2->IER = LPTIM_IER_ARRMIE;
	LPTIM2->CR = LPTIM_CR_ENABLE | (1u << 1); /* SNGSTRT */
	TIM1->CR1 |= TIM_CR1_CEN;
}

#else /* F407 MONITOR: no LPTIM */
static uint32_t lptim2_hi;
static uint32_t lptim2_target;
static uint32_t lptim2_majorBias;
static uint32_t lptim1_cnt(void) { return 0; }
static uint32_t lptim2_cnt(void) { return 0; }
static uint32_t lptim2_total(void) { return 0; }
static int arm_lptim2_major_counter(void) { return 0; }
static void init_lptim1_axis1_shadow(void) { }
static void init_lptim2_counter(void) { }
static void lptim1_arm_zero(void) { }
static void lptim2_arm_remaining_major(uint32_t remainingMajor) { (void)remainingMajor; }
#endif

void SetTim1SyncRole(int slave)
{
	if (MotionIsMonitor())
		return;
	/* One net: PE11 -- PE7 -- PB10.
	   Master: PE11 TIM1_CH2 PWM is the only driver. PE7 GPIO floating.
	   LPTIM2 IN1 on PB10 hears PE11. Slave: PE7 AF ETR, PE11 Hi-Z. */
	TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN;
	TIM1->CCER &= (uint16_t)~(TIM_CCER_CC2E | TIM_CCER_CC2NE);
	TIM1->CR2 = (2u << 4); /* MMS = update TRGO */
	TIM1->DIER = 0;

	if (slave)
	{
		pinInit(PIN_TIM1_CH2_PE11_HIZ);
		pinInit(PIN_TIM1_ETR_PE7);
		TIM1->SMCR = TIM_SMCR_SMS_2 | TIM_SMCR_TS_2 | TIM_SMCR_TS_1 | TIM_SMCR_TS_0;
		TIM1->CCMR1 = 0;
		TIM1->CCER = 0;
		TIM1->CCR2 = 0;
		TIM1->PSC = 65535u;
		TIM1->ARR = 65535u;
		Tim1IsSlave = TIM1_SYNC_SLAVE;
	}
	else
	{
		pinInit(PIN_TIM1_ETR_PE7_IN);
		pinInit(PIN_TIM1_CH2_PE11);
		TIM1->SMCR = 0;
		TIM1->PSC = 65535u;
		TIM1->ARR = TIM1_ARR_VAL;
		TIM1->CCR2 = 1u;
		TIM1->CCMR1 = (6u << 12) | TIM_CCMR1_OC2PE;
		TIM1->CCER = TIM_CCER_CC2E;
		Tim1IsSlave = TIM1_SYNC_MASTER;
	}

	TIM1->BDTR = TIM_BDTR_MOE | TIM_BDTR_AOE;
	TIM1->EGR = TIM_EGR_UG;
	TIM1->SR = 0;
	TIM1->CNT = 0;
	TIM1->CR1 = TIM_CR1_ARPE; /* CEN only in StartCoordinatedMove */
}

#if defined(STM32H743xx)
static void delay_10us(void)
{
	/* ~4 cycles per decrement. 400 MHz / 400000 = 1000 loops ≈ 10 us. */
	volatile uint32_t n = SystemCoreClock / 400000u;

	while (n > 0u)
		n--;
}

void Axis456GpioPulseTest(void)
{
	uint32_t pulse;
	uint32_t wait;
	char note[80];
	pinType stepA = (PIN_PORT_A | PIN_NUM_05 | PIN_INIT_LOW | OUTPUT_PP_50MHZ);
	pinType stepB = (PIN_PORT_E | PIN_NUM_05 | PIN_INIT_LOW | OUTPUT_PP_50MHZ);
	pinType stepC = (PIN_PORT_B | PIN_NUM_06 | PIN_INIT_LOW | OUTPUT_PP_50MHZ);

	sendHostMsg("PC", "GPIOTEST start PA5 PE5 PB6 x100");

	TIM2->CCER &= (uint16_t)~TIM_CCER_CC1E;
	TIM15->CCER &= (uint16_t)~TIM_CCER_CC1E;
	TIM4->CCER &= (uint16_t)~TIM_CCER_CC1E;

	pinInit(stepA);
	pinInit(stepB);
	pinInit(stepC);
	pinSet(PIN_AXIS4_DIR_PB3);
	pinSet(PIN_AXIS5_DIR_PE6);
	pinSet(PIN_AXIS6_DIR_PB7);
	for (wait = 0; wait < 200u; wait++)
		delay_10us(); /* 2 ms so 407 samples DIR high */

	for (pulse = 0; pulse < 100u; pulse++)
	{
		pinSet(stepA);
		pinSet(stepB);
		pinSet(stepC);
		delay_10us();
		pinClear(stepA);
		pinClear(stepB);
		pinClear(stepC);
		delay_10us();
		pinToggleOutput(HEARTBEAT_PIN);
	}

	pinInit(PIN_AXIS4_STEP_PA5);
	pinInit(PIN_AXIS5_STEP_PE5);
	pinInit(PIN_AXIS6_STEP_PB6);
	TIM2->CCER |= TIM_CCER_CC1E;
	TIM15->CCER |= TIM_CCER_CC1E;
	if (tim_needs_moe(TIM15))
		TIM15->BDTR = TIM_BDTR_MOE | TIM_BDTR_AOE;
	TIM4->CCER |= TIM_CCER_CC1E;

	for (wait = 0; wait < 2000u; wait++)
		delay_10us(); /* 20 ms for 407 10 Hz CAN */
	snprintf(note, sizeof(note), "GPIOTEST 100 A=%ld B=%ld C=%ld",
		(long)CanMonCount(M_A), (long)CanMonCount(M_B),
		(long)CanMonCount(M_C));
	sendHostMsg("PC", note);
}
#else
void Axis456GpioPulseTest(void)
{
}
#endif

void InitMotionTimers(void)
{
	int i;

#if defined(STM32H743xx)
	tim1ClkHz = 200000000u;
#else
	tim1ClkHz = 168000000u;
#endif
	if (MotionIsMonitor())
	{
		for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
			init_one_axis_timer(i);
		MonitorApplyDir();
		movePhase = MOVE_IDLE;
		homeAxes = 0;
		homeDeceling = 0;
		homeHysteresisOn = 0;
		homeSawTrip = 0;
		homeRehomeSawOpen = 0;
		homeFine = 0;
		homeOut = 0;
		homeSettleOn = 0;
		homeAxis = -1;
		homeReq = 0;
		for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		{
			homeState[i] = HOME_ST_IDLE;
			homeMoveArmed[i] = 0;
		}
		motionStopKeepPos = 0;
		abortDecelActive = 0;
		return;
	}
	rcc_enable_tim(TIM1);
	SetTim1SyncRole(TIM1_SYNC_MASTER);

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		init_one_axis_timer(i);
#if MOTION_ROLE != MOTION_ROLE_MONITOR
	nvic_enable_slave_dither();
#endif
	init_lptim1_axis1_shadow();
	init_lptim2_counter();
	/* Drive-axis ITR0 init must not leave PulseCounter SMCR at TS=ITR0. */
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if ((Motors[i].MODE == PulseCounter) && (Motors[i].Timer.TIMx != 0))
		{
			Motors[i].Timer.TIMx->CR1 = 0;
			Motors[i].Timer.TIMx->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1 |
				TIM_SMCR_SMS_2 | TIM_SMCR_TS_0 | TIM_SMCR_TS_2;
			Motors[i].Timer.TIMx->CNT = 0;
		}
	}

	DisableMotionTimers();
	movePhase = MOVE_IDLE;
	homeAxes = 0;
	homeDeceling = 0;
	homeHysteresisOn = 0;
	homeSawTrip = 0;
	homeRehomeSawOpen = 0;
	homeFine = 0;
	homeOut = 0;
	homeSettleOn = 0;
	homeAxis = -1;
	homeReq = 0;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		homeState[i] = HOME_ST_IDLE;
		homeMoveArmed[i] = 0;
	}
	motionStopKeepPos = 0;
	abortDecelActive = 0;
}

static void motion_stop(void)
{
	int i;
	uint32_t k;
	uint32_t ticks;
	uint64_t t64;

	TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN;
	k = MovePlan.ticksPerMajorPulse;
	if (k == 0u)
		k = TIM1_TICKS_PER_MAJOR;
	t64 = (uint64_t)lptim2_total() + (uint64_t)lptim2_majorBias * (uint64_t)k;
	if (t64 > 0xFFFFFFFFu)
		t64 = 0xFFFFFFFFu;
	ticks = (uint32_t)t64;
	Lptim2Cnt = lptim2_cnt();
	Lptim2Maj = (k != 0u) ? (ticks / k) : 0u;
	if (ticks != 0u)
		apply_lptim2_actual_positions(ticks);
	else if (!motionStopKeepPos)
	{
		for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		{
			if (Motors[i].PULSES_IN_MOVE > 0)
				Motors[i].POSITION = MoveTargetPos[i];
		}
	}
#if defined(STM32H743xx)
	LPTIM2->IER = 0;
	LPTIM2->CR = 0;
#endif
	MovePlan.pulsesLeft = 0;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		Motors[i].PULSES_TO_GO = 0;
		Motors[i].PULSES_IN_MOVE = 0;
		MoveTargetPos[i] = Motors[i].POSITION;
		if (axis_is_servo(&Motors[i]))
			continue; /* keep the 50 Hz DIR pulse holding the servo */
		if (Motors[i].Timer.TIMx != 0)
		{
			if (Motors[i].MODE != PulseCounter)
				axis_ch1_mode(Motors[i].Timer.TIMx, 4u, 0);
			Motors[i].Timer.TIMx->CR1 &= (uint16_t)~TIM_CR1_CEN;
		}
		pulseTickResid[i] = 0;
	}
	trgoTickResid = 0;
	movePhase = MOVE_IDLE;
	coordMajorFinished = 1u;
	coordSlavesBusy = 0;
	coordSpliceDue = 0;
	abortDecelActive = 0;
	homeDeceling = 0;
	if (lineSegActive || (AppendQueueCount() > 0))
		MotionLineReport("STOP");
	lineSegActive = 0;
	AppendQueueFlush();
	CanVerifyAfterMove();
	servo_apply_pending(); /* M212 that arrived during the move */
}

static void apply_tim1_psc(uint32_t psc);
static void axis_hold_idle(int i);
static void calculate_move_timing(float Vpath, int keepLut);

#define APPEND_Q_MASK (APPEND_QUEUE_SIZE - 1)

typedef struct {
	uint8_t collinear;
	int8_t majorAxis;
	int8_t dir[MAX_NUMBER_OF_MOTORS];
	int32_t pulses[MAX_NUMBER_OF_MOTORS];
	int32_t targetPos[MAX_NUMBER_OF_MOTORS];
	float endUnits[MAX_NUMBER_OF_MOTORS];
	float unit[MAX_NUMBER_OF_MOTORS];
	uint32_t majorPulses;
	uint32_t ticksPerMajor;
	uint32_t lptim2Ticks;
	uint32_t pscCruise;
	uint32_t slaveTicks[MAX_NUMBER_OF_MOTORS];
	uint16_t slavePsc[MAX_NUMBER_OF_MOTORS];
	uint16_t slaveArr[MAX_NUMBER_OF_MOTORS];
	float pathV;
	float deltaUnits[MAX_NUMBER_OF_MOTORS]; /* THIS chord; splice must not keep leftover */
} AppendSlot_t;

static AppendSlot_t appendSlots[APPEND_QUEUE_SIZE];
static int moveUseJogAccel;
static volatile uint32_t appendHead;
static volatile uint32_t appendCount;
static uint32_t appendDecelPulses; /* pulses to decel from cruise; handed to last splice */
static int startMoveKeepAppend; /* 1: StartCoordinatedMove must not flush the queue */

static float axis_live_units(int axis)
{
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0.0f;
	return (float)Motors[axis].POSITION * Motors[axis].UnitsPerPulse;
}

static float axis_tgt_units(int axis)
{
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0.0f;
	return (float)MoveTargetPos[axis] * Motors[axis].UnitsPerPulse;
}

void MotionLineReport(const char *why)
{
	char note[140];

	if (why == 0)
		why = "?";
	snprintf(note, sizeof(note),
		"%s q=%d J2=%.1f/%.1f J3=%.1f/%.1f",
		why, AppendQueueCount(),
		axis_live_units(M_Y), axis_tgt_units(M_Y),
		axis_live_units(M_Z), axis_tgt_units(M_Z));
	sendHostMsg("LN", note);
}

void MotionLineG0Note(int appending, int seg, float tgtJ2, float tgtJ3,
	float dJ2, float dJ3)
{
	char note[140];

	if (seg <= 0)
		return;
	lineSegActive = 1;
	snprintf(note, sizeof(note),
		"%s Q%d tgt=%.1f/%.1f live=%.1f/%.1f d=%.2f/%.2f q=%d",
		appending ? "APP" : "GO", seg, tgtJ2, tgtJ3,
		axis_live_units(M_Y), axis_live_units(M_Z),
		dJ2, dJ3, AppendQueueCount());
	sendHostMsg("LN", note);
}

int AppendQueueCount(void)
{
	return (int)appendCount;
}

int AppendQueueHasRoom(void)
{
	return (appendCount < (uint32_t)(APPEND_QUEUE_SIZE - 1u)) ? 1 : 0;
}

void AppendQueueFlush(void)
{
	appendCount = 0;
	appendHead = 0;
	appendDecelPulses = 0;
}

float AppendQueueEndUnits(int axis)
{
	uint32_t last;
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0.0f;
	if (appendCount > 0u)
	{
		last = (appendHead + appendCount - 1u) & (uint32_t)APPEND_Q_MASK;
		return appendSlots[last].endUnits[axis];
	}
	if (movePhase != MOVE_IDLE)
		return (float)MoveTargetPos[axis] * Motors[axis].UnitsPerPulse;
	return (float)Motors[axis].POSITION * Motors[axis].UnitsPerPulse;
}

/* machineUnits is pulses/PPU, 0 at the home switch. Slider angle is that plus M216. */
static void servo_set_machine(int axis, float machineUnits)
{
	MotorStructure *motor;
	float workDeg;
	float pulseUs;
	float pulseCount;
	int32_t pos;
	uint32_t last;

	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	motor = &Motors[axis];
	if (!axis_is_servo(motor))
		return;
	workDeg = machineUnits + AxisWorkShift(axis);
	/* M92 is µs per degree, M216 is the pulse at 0°, M94 flips the sign.
	   CW: negative angle shortens the pulse. CCW: negative angle lengthens it. */
	{
		float usPerDeg;
		float zeroUs;
		float pulseSign;

		usPerDeg = motor->PulsesPerUnit;
		/* Stepper pulses/deg must not become µs/deg at the M212 edge. */
		if ((motor->ServoScaleValid == 0) || (usPerDeg < 0.01f)) usPerDeg = 10.0f;
		zeroUs = motor->ServoZeroUs;
		if (zeroUs < 500.0f) zeroUs = 1500.0f; /* M216 not set */
		pulseSign = (motor->Direction.InvertDefault == YES) ? -1.0f : 1.0f;
		pulseUs = zeroUs + (pulseSign * workDeg * usPerDeg);
	}
	if (pulseUs < 500.0f) pulseUs = 500.0f; /* servo electrical minimum */
	if (pulseUs > 2500.0f) pulseUs = 2500.0f; /* servo electrical maximum */
	if ((servoPwmOn[axis] != 0u) && (motor->Timer.TIMx != 0))
		motor->Timer.TIMx->CCR2 = (uint32_t)(pulseUs + 0.5f);
	if (motor->PulsesPerUnit > 0.0f)
	{
		pulseCount = machineUnits * motor->PulsesPerUnit;
		if (pulseCount >= 0.0f)
			pos = (int32_t)(pulseCount + 0.5f);
		else
			pos = (int32_t)(pulseCount - 0.5f);
		motor->POSITION = pos;
		MoveTargetPos[axis] = pos;
	}
	if (appendCount > 0u)
	{
		last = (appendHead + appendCount - 1u) & (uint32_t)APPEND_Q_MASK;
		appendSlots[last].endUnits[axis] = machineUnits;
		appendSlots[last].targetPos[axis] = motor->POSITION;
		appendSlots[last].pulses[axis] = 0;
		appendSlots[last].dir[axis] = 0;
		appendSlots[last].deltaUnits[axis] = 0.0f;
	}
}

int AppendQueueHoldCruise(void)
{
	if (appendCount == 0u)
		return 0;
	return (appendSlots[appendHead].collinear != 0u) ? 1 : 0;
}

static void append_capture_slot(AppendSlot_t *slot, float Vpath, int forceCollinear)
{
	int axis;
	float dot;
	int dirFlip;
	uint32_t last;
	const AppendSlot_t *prev;
	int32_t startPos;
	float startUnits;

	(void)Vpath;
	memset(slot, 0, sizeof(*slot));
	slot->majorAxis = (int8_t)MovePlan.majorAxis;
	slot->majorPulses = MovePlan.majorPulses;
	slot->ticksPerMajor = MovePlan.ticksPerMajorPulse;
	if (slot->ticksPerMajor == 0u)
		slot->ticksPerMajor = TIM1_TICKS_PER_MAJOR;
	slot->lptim2Ticks = slot->majorPulses * slot->ticksPerMajor;
	slot->pscCruise = MovePlan.pscCruise;
	slot->pathV = MovePlan.pathV;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if (appendCount > 0u)
		{
			last = (appendHead + appendCount - 1u) & (uint32_t)APPEND_Q_MASK;
			startPos = appendSlots[last].targetPos[axis];
			startUnits = appendSlots[last].endUnits[axis];
		}
		else if (movePhase != MOVE_IDLE)
		{
			startPos = MoveTargetPos[axis];
			startUnits = (float)MoveTargetPos[axis] * Motors[axis].UnitsPerPulse;
		}
		else
		{
			startPos = Motors[axis].POSITION;
			startUnits = (float)Motors[axis].POSITION * Motors[axis].UnitsPerPulse;
		}
		slot->dir[axis] = (int8_t)Motors[axis].DIRECTION;
		slot->pulses[axis] = Motors[axis].PULSES_IN_MOVE;
		slot->targetPos[axis] = startPos +
			(int32_t)slot->dir[axis] * slot->pulses[axis];
		slot->deltaUnits[axis] = MovePlan.deltaUnits[axis];
		slot->endUnits[axis] = startUnits + MovePlan.deltaUnits[axis];
		slot->unit[axis] = Motors[axis].unitVector;
		slot->slaveTicks[axis] = Motors[axis].MasterTicksPerStep;
		slot->slavePsc[axis] = (uint16_t)Motors[axis].TimerPSC;
		slot->slaveArr[axis] = (uint16_t)Motors[axis].TimerARR;
	}
	slot->collinear = 0;
	dirFlip = 0;
	dot = 0.0f;
	prev = 0;
	if (appendCount > 0u)
	{
		last = (appendHead + appendCount - 1u) & (uint32_t)APPEND_Q_MASK;
		prev = &appendSlots[last];
	}
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if (prev != 0)
			dot += prev->unit[axis] * slot->unit[axis];
		else
			dot += Motors[axis].unitVector * slot->unit[axis];
		if ((slot->pulses[axis] > 0) && (prev != 0) && (prev->pulses[axis] > 0) &&
			(slot->dir[axis] != prev->dir[axis]))
			dirFlip = 1;
		if ((slot->pulses[axis] > 0) && (prev == 0) && (movePhase != MOVE_IDLE) &&
			(Motors[axis].PULSES_IN_MOVE > 0) &&
			(slot->dir[axis] != (int8_t)Motors[axis].DIRECTION))
			dirFlip = 1;
	}
	if (dirFlip)
		slot->collinear = 0;
	else if (forceCollinear)
		slot->collinear = 1;
	else if (dot >= 0.98f)
		slot->collinear = 1;
	else
		slot->collinear = 0;
}

int AppendQueuePushCurrent(float Vpath, int forceCollinear)
{
	AppendSlot_t *slot;
	uint32_t idx;

	if (appendCount >= (uint32_t)APPEND_QUEUE_SIZE)
		return 0;
	if (MovePlan.majorPulses == 0u)
		return 0;
	idx = (appendHead + appendCount) & (uint32_t)APPEND_Q_MASK;
	slot = &appendSlots[idx];
	append_capture_slot(slot, Vpath, forceCollinear);
	appendCount++;
	return 1;
}

int AppendQueuePushFromDeltas(const float deltaUnits[MAX_NUMBER_OF_MOTORS],
	float Vpath, int forceCollinear)
{
	AppendSlot_t *slot;
	const AppendSlot_t *prev;
	uint32_t idx;
	uint32_t last;
	int axis;
	int dirFlip;
	int8_t newDir;
	int32_t pulsesSigned;
	int32_t startPos;
	float startUnits;

	/* Store G90 numbers only. Do not PrepareMoveFromDeltas / MoveTargetPos
	   until LPTIM2 has counted this chord's master pulses (ARRM). */
	if (deltaUnits == 0)
		return 0;
	{
		int anyStep;
		float mag;

		anyStep = 0;
		for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
		{
			if (axis_is_servo(&Motors[axis]))
			{
				mag = deltaUnits[axis];
				if (mag < 0.0f)
					mag = -mag;
				if (mag > 0.0001f)
					servo_set_machine(axis, AppendQueueEndUnits(axis) + deltaUnits[axis]);
				continue;
			}
			mag = deltaUnits[axis];
			if (mag < 0.0f)
				mag = -mag;
			if (mag > 0.0001f)
				anyStep = 1;
		}
		if (!anyStep)
			return 1; /* servo pulse updated; nothing to put on the step queue */
	}
	if (!AppendQueueHasRoom())
	{
		MotionLineReport("DROP");
		return 0;
	}
	idx = (appendHead + appendCount) & (uint32_t)APPEND_Q_MASK;
	slot = &appendSlots[idx];
	memset(slot, 0, sizeof(*slot));
	slot->pathV = (Vpath > 0.1f) ? Vpath : 0.1f;
	prev = 0;
	if (appendCount > 0u)
	{
		last = (appendHead + appendCount - 1u) & (uint32_t)APPEND_Q_MASK;
		prev = &appendSlots[last];
	}
	dirFlip = 0;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		startUnits = AppendQueueEndUnits(axis);
		if (axis_is_servo(&Motors[axis]))
		{
			/* Pulse was set above. Do not plan STEPs on this pin. */
			slot->deltaUnits[axis] = 0.0f;
			slot->endUnits[axis] = (float)Motors[axis].POSITION * Motors[axis].UnitsPerPulse;
			slot->dir[axis] = 0;
			slot->pulses[axis] = 0;
			slot->targetPos[axis] = Motors[axis].POSITION;
			continue;
		}
		if (prev != 0)
			startPos = prev->targetPos[axis];
		else if (movePhase != MOVE_IDLE)
			startPos = MoveTargetPos[axis];
		else
			startPos = Motors[axis].POSITION;
		slot->deltaUnits[axis] = deltaUnits[axis];
		slot->endUnits[axis] = startUnits + deltaUnits[axis];
		pulsesSigned = pulses_from_delta(deltaUnits[axis], Motors[axis].PulsesPerUnit);
		if (pulsesSigned > 0)
			newDir = 1;
		else if (pulsesSigned < 0)
			newDir = -1;
		else
			newDir = 0;
		slot->dir[axis] = newDir;
		if (pulsesSigned < 0)
			pulsesSigned = -pulsesSigned;
		slot->pulses[axis] = pulsesSigned;
		slot->targetPos[axis] = startPos + (int32_t)newDir * pulsesSigned;
		if ((pulsesSigned > 0) && (prev != 0) && (prev->pulses[axis] > 0)
			&& (newDir != prev->dir[axis]))
			dirFlip = 1;
		if ((pulsesSigned > 0) && (prev == 0) && (movePhase != MOVE_IDLE)
			&& (Motors[axis].PULSES_IN_MOVE > 0)
			&& (newDir != (int8_t)Motors[axis].DIRECTION))
			dirFlip = 1;
	}
	if (dirFlip)
		slot->collinear = 0;
	else if (forceCollinear)
		slot->collinear = 1;
	else
		slot->collinear = 1;
	slot->majorPulses = 0; /* filled when master of the previous chord is done */
	appendCount++;
	return 1;
}

#if defined(STM32H743xx)
/* Same sequence as arm_lptim2_major_counter: SNGSTRT leaves LPTIM2 stopped.
   Must CR=0, ENABLE, ARR+ARROK, COUNTRST, then SNGSTRT. TIM1 must be off
   so PB10 is not clocking LPTIM2 during the rewrite. */
static int append_lptim2_rearm(uint32_t ticks)
{
	if (ticks < 1u)
		ticks = 1u;
	lptim2_target = ticks;
	lptim2_hi = 0;
	lptim2_majorBias = 0;
	LPTIM2->CR = 0;
	LPTIM2->IER = 0;
	LPTIM2->ICR = 0x7Fu;
	LPTIM2->CFGR = LPTIM_CFGR_CKSEL;
	LPTIM2->CFGR2 = 0;
	LPTIM2->CR = LPTIM_CR_ENABLE;
	LPTIM2->ICR = LPTIM_ICR_ARROKCF | LPTIM_ICR_CMPOKCF;
	if (ticks <= 65535u)
		LPTIM2->ARR = ticks;
	else
		LPTIM2->ARR = 0xFFFFu;
	lptim2_wait_arrok();
	LPTIM2->CR |= LPTIM_CR_COUNTRST;
	lptim2_wait_countrst();
	LPTIM2->ICR = LPTIM_ICR_ARRMCF | LPTIM_ICR_CMPMCF;
	LPTIM2->IER = LPTIM_IER_ARRMIE;
	if (ticks <= 65535u)
		LPTIM2->CR = LPTIM_CR_ENABLE | (1u << 1); /* SNGSTRT */
	else
		LPTIM2->CR = LPTIM_CR_ENABLE | LPTIM_CR_CNTSTRT;
	lptim2AccountOrigin = lptim2_total();
	return 1;
}

int AppendIsrTrySplice(void)
{
	AppendSlot_t *slot;
	int axis;
	MotorStructure *M;
	TIM_TypeDef *t;

	if (appendCount == 0u)
		return 0;
	slot = &appendSlots[appendHead];
	if (slot->collinear == 0u)
		return 0; /* corner: AppendStartNextAsNewMove replans this slot */
	if (slot->majorPulses == 0u)
		return 0;

	TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN; /* stop clocking LPTIM2 during re-arm */

	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if (Motors[axis].PULSES_IN_MOVE > 0)
			Motors[axis].POSITION = MoveTargetPos[axis];
		Motors[axis].PULSES_TO_GO = 0;
	}

	MovePlan.majorAxis = slot->majorAxis;
	MovePlan.majorPulses = slot->majorPulses;
	MovePlan.ticksPerMajorPulse = slot->ticksPerMajor;
	MovePlan.pscCruise = slot->pscCruise;
	MovePlan.pathV = slot->pathV;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
		MovePlan.deltaUnits[axis] = slot->deltaUnits[axis];
	coordSlavesBusy = 0;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		M = &Motors[axis];
		M->DIRECTION = slot->dir[axis];
		M->PULSES_IN_MOVE = slot->pulses[axis];
		M->PULSES_TO_GO = slot->pulses[axis];
		M->MasterTicksPerStep = slot->slaveTicks[axis];
		M->CurrentMasterTicks = slot->slaveTicks[axis];
		M->TimerPSC = slot->slavePsc[axis];
		M->TimerARR = slot->slaveArr[axis];
		MoveStartPos[axis] = M->POSITION;
		MoveTargetPos[axis] = slot->targetPos[axis];
		t = M->Timer.TIMx;
		if ((M->MODE != MtrDriver) || (t == 0))
			continue;
		if (slot->pulses[axis] <= 0)
		{
			axis_hold_idle(axis);
			continue;
		}
		set_dir_gpio(M);
		t->CR1 &= (uint16_t)~TIM_CR1_CEN;
		t->PSC = slot->slavePsc[axis];
		t->ARR = slot->slaveArr[axis];
		t->CCR1 = (slot->slaveArr[axis] > 1u) ? (uint16_t)(slot->slaveArr[axis] / 2u) : 1u;
		t->CNT = 0;
		t->EGR = TIM_EGR_UG;
		t->SR = 0;
		if (axis != slot->majorAxis)
			coordSlavesBusy++;
	}
	if (slot->majorAxis >= 0)
		DominantAxisPtr = &Motors[slot->majorAxis];
	apply_tim1_psc(slot->pscCruise);
	if (!append_lptim2_rearm(slot->lptim2Ticks))
	{
		movePhase = MOVE_IDLE;
		return 0;
	}
	appendHead = (appendHead + 1u) & (uint32_t)APPEND_Q_MASK;
	appendCount--;
	coordMajorFinished = 0;
	coordSpliceDue = 0;
	lutIdx = VEL_LUT_N - 1u;
	movePhase = MOVE_CRUISE;
	/* Last queued move gets the original decel pulse count; others stay at cruise. */
	if (appendCount == 0u)
	{
		if (appendDecelPulses == 0u)
			appendDecelPulses = slot->majorPulses / 4u;
		MovePlan.decelStartCount = appendDecelPulses;
	}
	else
		MovePlan.decelStartCount = 0x7fffffffu;
	TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		t = Motors[axis].Timer.TIMx;
		if ((Motors[axis].MODE != MtrDriver) || (t == 0))
			continue;
		if (slot->pulses[axis] <= 0)
			continue;
		if (axis == slot->majorAxis)
			t->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
		else
			t->CR1 = TIM_CR1_CEN;
	}
	lptim2StallLastTotal = lptim2_total();
	lptim2StallLastMs = milliseconds;
	return 1;
}

int AppendStartNextAsNewMove(void)
{
	AppendSlot_t *slot;
	int axis;
	float V;
	float delta[MAX_NUMBER_OF_MOTORS];
	uint32_t k;
	uint32_t ticks;
	uint64_t t64;

	if (appendCount == 0u)
		return 0;
	{
		int cruiseFirst;

		cruiseFirst = (appendSlots[appendHead].collinear != 0u) ? 1 : 0;
		TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN;
		k = MovePlan.ticksPerMajorPulse;
		if (k == 0u)
			k = TIM1_TICKS_PER_MAJOR;
		t64 = (uint64_t)lptim2_total() + (uint64_t)lptim2_majorBias * (uint64_t)k;
		if (t64 > 0xFFFFFFFFu)
			t64 = 0xFFFFFFFFu;
		ticks = (uint32_t)t64;
		if (ticks != 0u)
			apply_lptim2_actual_positions(ticks);
		else
		{
			for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
			{
				if (Motors[axis].PULSES_IN_MOVE > 0)
					Motors[axis].POSITION = MoveTargetPos[axis];
			}
		}
		LPTIM2->IER = 0;
		LPTIM2->CR = 0;
		/* Cruise: do not force-idle every millimetre (that was the staircase).
		   Corner: full stop then a new trapezoid. */
		if (!cruiseFirst)
		{
			for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
			{
				Motors[axis].PULSES_TO_GO = 0;
				Motors[axis].PULSES_IN_MOVE = 0;
				if (axis_is_servo(&Motors[axis]))
					continue; /* corner between stepper chords keeps the servo pulse */
				if ((Motors[axis].Timer.TIMx != 0) && (Motors[axis].MODE != PulseCounter))
				{
					axis_ch1_mode(Motors[axis].Timer.TIMx, 4u, 0);
					Motors[axis].Timer.TIMx->CR1 &= (uint16_t)~TIM_CR1_CEN;
				}
			}
			movePhase = MOVE_IDLE;
		}
		coordSpliceDue = 0;
		coordMajorFinished = 1u;
		coordSlavesBusy = 0;
	}

	/* Store-only slots have majorPulses==0 until Prepare. Do not skip them
	   (that made every 1 mm G0 a new accel from the command queue). */
	while (appendCount > 0u)
	{
		int cruise;

		slot = &appendSlots[appendHead];
		cruise = (slot->collinear != 0u) ? 1 : 0;
		for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
			delta[axis] = slot->endUnits[axis]
				- (float)Motors[axis].POSITION * Motors[axis].UnitsPerPulse;
		V = slot->pathV;
		if (V < 0.1f)
			V = 0.1f;
		appendHead = (appendHead + 1u) & (uint32_t)APPEND_Q_MASK;
		appendCount--;
		if (PrepareMoveFromDeltas(delta) != PASS)
			continue;
		if (cruise)
		{
			lutIdx = VEL_LUT_N - 1u;
			movePhase = MOVE_CRUISE;
			ContinueCoordinatedMove(V);
			if (appendCount == 0u)
				MovePlan.decelStartCount = (MovePlan.majorPulses / 4u) + 1u;
			else
				MovePlan.decelStartCount = 0x7fffffffu;
			if (movePhase != MOVE_IDLE)
				return 1;
		}
		else
		{
			startMoveKeepAppend = 1;
			StartCoordinatedMove(V);
			if (movePhase != MOVE_IDLE)
			{
				MotionLineReport("CORNER");
				return 1;
			}
		}
	}
	return 0;
}
#else
int AppendIsrTrySplice(void)
{
	return 0;
}

int AppendStartNextAsNewMove(void)
{
	return 0;
}
#endif

#if MOTION_ROLE != MOTION_ROLE_MONITOR
static void coordinated_try_finish(void)
{
	if (coordMajorFinished == 0u)
		return;
	if (coordSlavesBusy != 0u)
		return;
	motion_stop();
}
#endif

#if defined(STM32H743xx)
void LPTIM2_IRQHandler(void)
{
	int maj;

	if ((LPTIM2->ISR & LPTIM_ISR_ARRM) == 0)
		return;
	LPTIM2->ICR = LPTIM_ICR_ARRMCF;
	if (movePhase == MOVE_IDLE)
		return;
	if ((lptim2_target > 65535u) && (lptim2_total() < lptim2_target))
	{
		lptim2_hi++;
		if (lptim2_total() < lptim2_target)
			return;
	}
	coordMajorFinished = 1u;
	/* Master pulses for THIS chord are done. Do not retarget in the ISR.
	   1 kHz applies the next G0 (Prepare + cruise/corner) only now. */
	if (appendCount > 0u)
	{
		TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN;
		coordSpliceDue = 1u;
		return;
	}
	if (CartWantsHoldCruise())
	{
		TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN;
		coordSpliceDue = 1u;
		return;
	}
	maj = MovePlan.majorAxis;
	if ((maj >= 0) && (Motors[maj].Timer.TIMx != 0))
	{
		axis_ch1_mode(Motors[maj].Timer.TIMx, 4u, 0);
		Motors[maj].Timer.TIMx->CR1 &= (uint16_t)~TIM_CR1_CEN;
	}
#if MOTION_ROLE != MOTION_ROLE_MONITOR
	coordinated_try_finish();
#else
	motion_stop();
#endif
}
#endif

static uint32_t psc_from_v(float Vpath, float D, uint32_t pulsesMajor, uint32_t k)
{
	float pps;
	float trgo;
	uint32_t psc;

	if ((Vpath <= 0.0f) || (D <= 0.0f) || (pulsesMajor == 0u) || (k == 0u))
		return 65535u;
	/* Path speed V → major STEP rate, then TIM1 rate = pps * k. PSC from that. */
	pps = ((float)pulsesMajor * Vpath) / D;
	if (pps < 1.0f)
		pps = 1.0f;
	trgo = pps * (float)k;
	if (trgo > (float)TIM1_TRGO_CRUISE_HZ)
		trgo = (float)TIM1_TRGO_CRUISE_HZ;
	psc = (uint32_t)((float)tim1ClkHz / (trgo * (float)(TIM1_ARR_VAL + 1u)) + 0.5f);
	if (psc <= 1u)
		return 0u;
	psc -= 1u;
	if (psc > 65535u)
		psc = 65535u;
	return psc;
}

static void build_vel_lut(uint32_t pscStart, uint32_t pscCruise)
{
	uint32_t k;
	float t0;
	float t1;
	float tk;
	float vk;
	uint32_t psc;

	if (pscCruise > pscStart)
		pscCruise = pscStart;
	t0 = (float)(pscStart + 1u);
	t1 = (float)(pscCruise + 1u);
	for (k = 0; k < VEL_LUT_N; k++)
	{
		vk = (float)k / (float)(VEL_LUT_N - 1u);
		/* period ∝ 1/v with v linear in idx => constant accel */
		tk = t1 / (1.0f / (t0 / t1) + vk * (1.0f - 1.0f / (t0 / t1)));
		if (vk <= 0.0f)
			tk = t0;
		else if (vk >= 1.0f)
			tk = t1;
		else
		{
			/* v = v0 + (v1-v0)*vk; T = T1 * (v1/v) = T1 / (T1/T0 * (1-vk) + vk) wait
			   T = c/v, v = v0+(v1-v0)k, T0=c/v0, T1=c/v1
			   T(k) = T0 * T1 / (T1 + (T0-T1)*k) */
			tk = (t0 * t1) / (t1 + (t0 - t1) * vk);
		}
		psc = (uint32_t)(tk + 0.5f);
		if (psc <= 1u)
			psc = 0u;
		else
			psc -= 1u;
		if (psc > 65535u)
			psc = 65535u;
		velLutPsc[k] = (uint16_t)psc;
	}
	velLutPsc[0] = (uint16_t)pscStart;
	velLutPsc[VEL_LUT_N - 1u] = (uint16_t)pscCruise;
}

static void apply_tim1_psc(uint32_t psc)
{
	int i;
	uint32_t pscSlave;
	uint32_t sclk;

	if (Tim1IsSlave)
		return;
	if (psc > 65535u)
		psc = 65535u;
	TIM1->PSC = psc;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if (Motors[i].MODE != MtrDriver)
			continue;
		if (Motors[i].PULSES_IN_MOVE == 0)
			continue;
		if (axisUsesItr0[i])
			continue;
		if (Motors[i].Timer.TIMx == 0)
			continue;
		sclk = axis_timer_clk(&Motors[i]);
		/* psc_s+1 = sclk * (psc1+1) * (ARR1+1) / tim1Clk so PWM = TRGO/K */
		pscSlave = (uint32_t)(((uint64_t)sclk * (uint64_t)(psc + 1u) *
			(uint64_t)(TIM1_ARR_VAL + 1u)) / (uint64_t)tim1ClkHz);
		if (pscSlave <= 1u)
			pscSlave = 0u;
		else
			pscSlave -= 1u;
		if (pscSlave > 65535u)
			pscSlave = 65535u;
		Motors[i].Timer.TIMx->PSC = pscSlave;
	}
}

static void axis_hold_idle(int i)
{
	MotorStructure *M = &Motors[i];

	if ((M->MODE != MtrDriver) || (M->Timer.TIMx == 0))
		return;
	if (axis_is_servo(M))
		return; /* CEN clear would drop the 50 Hz pulse */
	axis_ch1_mode(M->Timer.TIMx, 4u, 0);
	M->Timer.TIMx->CR1 &= (uint16_t)~TIM_CR1_CEN;
	M->Timer.TIMx->DIER &= (uint16_t)~TIM_DIER_UIE;
	MoveTargetPos[i] = M->POSITION;
}

static void load_slave_for_move(int i)
{
	MotorStructure *M = &Motors[i];
	uint32_t ticks;

	if (axis_is_servo(M))
		return; /* DIR pin stays on the 50 Hz pulse */
	if ((M->MODE != MtrDriver) || (M->Timer.TIMx == 0) || (M->PULSES_IN_MOVE <= 0))
	{
		axis_hold_idle(i);
		return;
	}
	set_dir_gpio(M);
	if (axisUsesItr0[i])
		M->Timer.TIMx->SMCR = 7u; /* TIM1_TRGO ITR0, every move */
	ticks = M->CurrentMasterTicks;
	if (ticks == 0u)
		ticks = M->MasterTicksPerStep;
	if (ticks == 0u)
		ticks = 1u;
	/* ITR0 → PSC → CNT. Major: PSC=0, ARR=k-1. Slow 16-bit: PSC*ARR = T. */
	apply_slave_t1_period(M, ticks);
	M->Timer.TIMx->CR2 = 0;
#if !defined(STM32H743xx)
	/* F407 TIM5 ITR0 is TIM2_TRGO, not TIM1. TIM2 must emit update. */
	if (M->Timer.TIMx == TIM2)
		M->Timer.TIMx->CR2 = (2u << 4);
#endif
	axis_ch1_mode(M->Timer.TIMx, 6u, 1);
	M->Timer.TIMx->CCER |= TIM_CCER_CC1E;
	if (tim_needs_moe(M->Timer.TIMx))
		M->Timer.TIMx->BDTR = TIM_BDTR_MOE | TIM_BDTR_AOE;
	M->Timer.TIMx->EGR = TIM_EGR_UG;
	M->Timer.TIMx->CNT = 0;
	M->Timer.TIMx->SR = 0;
	M->Timer.TIMx->DIER &= (uint16_t)~TIM_DIER_UIE;
	if (i != MovePlan.majorAxis)
		M->Timer.TIMx->DIER |= TIM_DIER_UIE;
	/* CEN after all slaves are armed. */
}

static void calculate_move_timing(float Vpath, int keepLut);

void CalculateMoveTiming(float Vpath)
{
	calculate_move_timing(Vpath, 0);
}

static void calculate_move_timing(float Vpath, int keepLut)
{
	int axis;
	int major;
	float D;
	float d;
	float vmin;
	uint32_t k;

	major = MovePlan.majorAxis;
	if ((major < 0) || (MovePlan.majorPulses == 0u))
		return;

	D = 0.0f;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		d = MovePlan.deltaUnits[axis];
		D += d * d;
	}
	if (D <= 0.0f)
		return;
	D = fsqrt(D);
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if (D > 0.0f)
			Motors[axis].unitVector = MovePlan.deltaUnits[axis] / D;
		else
			Motors[axis].unitVector = 0.0f;
	}

	if (Vpath <= 0.0f)
		Vpath = Motors[major].RatesInUPS[RAPID];
	if (Vpath > Motors[major].RatesInUPS[AXIS_MAX])
		Vpath = Motors[major].RatesInUPS[AXIS_MAX];
	vmin = Motors[major].RatesInUPS[AXIS_MIN];
	if (vmin <= 0.0f)
		vmin = 0.1f;
	if (vmin >= Vpath)
		vmin = Vpath * 0.05f;
	if (vmin <= 0.0f)
		vmin = 0.01f;

	{
		float pps;
		uint32_t kMax;

		pps = ((float)MovePlan.majorPulses * Vpath) / D;
		if (pps < 1.0f)
			pps = 1.0f;
		k = (uint32_t)((float)TIM1_TRGO_CRUISE_HZ / pps);
		if (k < TIM1_OVERSAMPLE_MIN)
			k = TIM1_OVERSAMPLE_MIN;
		kMax = TIM1_TICKS_PER_MAJOR;
		if (k > kMax)
			k = kMax;
		rebuild_axis_tick_periods(k);
	}
	MovePlan.pathD = D;
	MovePlan.pathV = Vpath;
	k = MovePlan.ticksPerMajorPulse;
	if (k == 0u)
		k = TIM1_OVERSAMPLE_MIN;
	MovePlan.pscCruise = psc_from_v(Vpath, D, MovePlan.majorPulses, k);
	if (!keepLut)
	{
		MovePlan.pscStart = psc_from_v(vmin, D, MovePlan.majorPulses, k);
		if (MovePlan.pscStart < MovePlan.pscCruise)
			MovePlan.pscStart = MovePlan.pscCruise;
		build_vel_lut(MovePlan.pscStart, MovePlan.pscCruise);
		moveVStart = vmin;
		lutIdx = 0;
	}
	else
	{
		/* Splice stays in cruise (no per-chord trapezoid) but TIM1 must
		   match this chord's major-step count. Holding the first chord's
		   PSC races the tip when a joint peaks (few steps per mm). */
		build_vel_lut(MovePlan.pscCruise, MovePlan.pscCruise);
		moveVStart = Vpath;
		lutIdx = VEL_LUT_N - 1u;
	}
	moveVCruise = Vpath;
	if (moveUseJogAccel)
		moveAccel = Motors[major].JogAccelerationConstant;
	else
		moveAccel = Motors[major].AccelerationConstant;
	if (moveAccel <= 0.0f)
		moveAccel = moveUseJogAccel ? 250.0f : 500.0f;
	MovePlan.pathAccel = moveAccel;
}

void MotionUseJogAccel(int on)
{
	moveUseJogAccel = (on != 0) ? 1 : 0;
}

void StartCoordinatedMove(float Vpath)
{
	if (MotionIsMonitor())
		return;
	int i;

	if (movePhase != MOVE_IDLE)
		return;
	if (!startMoveKeepAppend)
	{
		CanNoteMoveStart(); /* 743 vs 407 pulse snapshot */
		/* Do not flush queued G0s here. >>Point during >>Line must stay
		   behind the remaining line chords (same FIFO as G-code). Abort
		   (0x08) still flushes. */
	}
	startMoveKeepAppend = 0;
	CalculateMoveTiming(Vpath);
	if ((MovePlan.majorAxis < 0) || (MovePlan.majorPulses == 0u))
		return;

	lutIdx = 0;
	MovePlan.decelStartCount = 0;
	trgoTickResid = 0;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		pulseTickResid[i] = 0;
	ditherLastMajor = 0;
	coordMajorFinished = 0;
	coordSpliceDue = 0;
	coordSlavesBusy = 0;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		axisTickAcc[i] = 0;
		axisPulsesIssued[i] = 0;
		if ((i != MovePlan.majorAxis) && (Motors[i].MODE == MtrDriver) &&
			(Motors[i].PULSES_IN_MOVE > 0))
			coordSlavesBusy++;
	}

	TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		MoveStartPos[i] = Motors[i].POSITION;
		if (Motors[i].PULSES_IN_MOVE > 0)
			MoveTargetPos[i] = Motors[i].POSITION +
				Motors[i].DIRECTION * Motors[i].PULSES_IN_MOVE;
		else
			MoveTargetPos[i] = Motors[i].POSITION;
	}
	load_move_tick_scales();
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		load_slave_for_move(i);
	pulse_counter_apply_dir();
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if ((Motors[i].MODE == PulseCounter) && (Motors[i].Timer.TIMx != 0))
			Motors[i].Timer.TIMx->CR1 |= TIM_CR1_CEN;
	}
#if defined(STM32H743xx)
	if ((LPTIM1->CR & LPTIM_CR_ENABLE) == 0)
	{
		LPTIM1->CR = LPTIM_CR_ENABLE;
		LPTIM1->CR = LPTIM_CR_ENABLE | LPTIM_CR_CNTSTRT;
	}
#endif
	if (!arm_lptim2_major_counter())
		return;
	lptim1_pos_at_start = Lptim1Cnt;

	if (!Tim1IsSlave)
	{
		pinInit(PIN_TIM1_CH2_PE11);
		apply_tim1_psc(velLutPsc[0]);
		TIM1->ARR = TIM1_ARR_VAL;
		TIM1->CCR2 = 1u;
		TIM1->CCMR1 = (6u << 12) | TIM_CCMR1_OC2PE;
		TIM1->CCER = TIM_CCER_CC2E;
		TIM1->BDTR = TIM_BDTR_MOE | TIM_BDTR_AOE;
		TIM1->EGR = TIM_EGR_UG;
		TIM1->CNT = 0;
	}
	TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if ((Motors[i].MODE == MtrDriver) && (Motors[i].Timer.TIMx != 0) &&
			(Motors[i].PULSES_IN_MOVE > 0))
		{
			/* Non-major: no ARPE so T/T+1 ARR written in UIF takes effect now. */
			if (i == MovePlan.majorAxis)
				Motors[i].Timer.TIMx->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
			else
				Motors[i].Timer.TIMx->CR1 = TIM_CR1_CEN;
		}
	}

#if defined(STM32H743xx)
	lptim2StallLastTotal = lptim2_total();
	lptim2StallLastMs = milliseconds;
#endif
	movePhase = MOVE_ACCEL;
}

void ContinueCoordinatedMove(float Vpath)
{
	int axis;

	if (MotionIsMonitor())
		return;
	if (movePhase == MOVE_IDLE)
	{
		StartCoordinatedMove(Vpath);
		return;
	}
	calculate_move_timing(Vpath, 1);
	if ((MovePlan.majorAxis < 0) || (MovePlan.majorPulses == 0u))
		return;

	TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN;
	coordMajorFinished = 0;
	coordSpliceDue = 0;
	coordSlavesBusy = 0;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		axisTickAcc[axis] = 0;
		axisPulsesIssued[axis] = 0;
		if ((axis != MovePlan.majorAxis) && (Motors[axis].MODE == MtrDriver) &&
			(Motors[axis].PULSES_IN_MOVE > 0))
			coordSlavesBusy++;
		MoveStartPos[axis] = Motors[axis].POSITION;
		if (Motors[axis].PULSES_IN_MOVE > 0)
			MoveTargetPos[axis] = Motors[axis].POSITION +
				Motors[axis].DIRECTION * Motors[axis].PULSES_IN_MOVE;
		else
			MoveTargetPos[axis] = Motors[axis].POSITION;
	}
	load_move_tick_scales();
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
		load_slave_for_move(axis);
	pulse_counter_apply_dir();
	if (!arm_lptim2_major_counter())
	{
		motion_stop();
		return;
	}
	if (lutIdx >= (VEL_LUT_N - 1u))
		lutIdx = VEL_LUT_N - 1u;
	apply_tim1_psc(velLutPsc[lutIdx]);
	TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if ((Motors[axis].MODE == MtrDriver) && (Motors[axis].Timer.TIMx != 0) &&
			(Motors[axis].PULSES_IN_MOVE > 0))
		{
			if (axis == MovePlan.majorAxis)
				Motors[axis].Timer.TIMx->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
			else
				Motors[axis].Timer.TIMx->CR1 = TIM_CR1_CEN;
		}
	}
#if defined(STM32H743xx)
	lptim2StallLastTotal = lptim2_total();
	lptim2StallLastMs = milliseconds;
#endif
	if (lutIdx >= (VEL_LUT_N - 1u))
		movePhase = MOVE_CRUISE;
}

static void account_pulses_1ms(void)
{
	int i;
	uint32_t remain;
	uint32_t done;
	uint32_t majorPulses;
	uint32_t pAbs;
	uint32_t want;
	uint32_t have;
	uint32_t np;
	MotorStructure *M;

	majorPulses = MovePlan.majorPulses;
	if (majorPulses == 0u)
		return;

	{
		uint32_t k = MovePlan.ticksPerMajorPulse;
		uint32_t ticks;
		if (k == 0u)
			k = TIM1_TICKS_PER_MAJOR;
#if defined(STM32H743xx)
		if ((LPTIM2->CR & LPTIM_CR_ENABLE) == 0)
			remain = 0;
		else
		{
			ticks = lptim2_total();
			done = lptim2_majorBias + ticks / k;
			if (done > majorPulses)
				done = majorPulses;
			remain = majorPulses - done;
		}
#else
		(void)k;
		(void)ticks;
		remain = 0;
#endif
	}
	if (remain > majorPulses)
		remain = majorPulses;
	done = majorPulses - remain;
	MovePlan.pulsesLeft = remain;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		M = &Motors[i];
		pAbs = (uint32_t)M->PULSES_IN_MOVE;
		if (pAbs == 0u)
			continue;
		if (i == MovePlan.majorAxis)
			want = done;
		else
			want = (uint32_t)(((uint64_t)done * (uint64_t)pAbs) / (uint64_t)majorPulses);
		if (want > pAbs)
			want = pAbs;
		have = (uint32_t)(M->PULSES_IN_MOVE - M->PULSES_TO_GO);
		if (want <= have)
			continue;
		np = want - have;
		M->PULSES_TO_GO = (int32_t)(pAbs - want);
		M->POSITION += M->DIRECTION * (int32_t)np;
	}
}

static void home_account_pulses_1ms(void)
{
	int i;
	uint32_t ticks;
	uint32_t tps;
	uint32_t pAbs;
	uint32_t want;
	uint32_t have;
	uint32_t np;
	MotorStructure *M;

	ticks = lptim2_total();
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		uint32_t axisTicks;
		uint32_t origin;

		M = &Motors[i];
		pAbs = (uint32_t)M->PULSES_IN_MOVE;
		if (pAbs == 0u)
			continue;
		origin = homeAxisTickOrigin[i];
		if (ticks >= origin)
			axisTicks = ticks - origin;
		else
			axisTicks = 0;
		tps = M->MasterTicksPerStep;
		if (tps == 0u)
			tps = 1u;
		want = axisTicks / tps;
		if (want > pAbs)
			want = pAbs;
		have = (uint32_t)(M->PULSES_IN_MOVE - M->PULSES_TO_GO);
		if (want <= have)
			continue;
		np = want - have;
		M->PULSES_TO_GO = (int32_t)(pAbs - want);
		M->POSITION += M->DIRECTION * (int32_t)np;
	}
}

/* X and Y, and only when M235 says so: H2 may be enabled (M98) for the LCD
   on an axis that has no fine sensor. */
static int home_has_fine(int axis)
{
	return (((axis == (int)M_X) || (axis == (int)M_Y)) &&
		(Motors[axis].FineHomeInstalled != FALSE) &&
		(Motors[axis].FineHomeSense.Enabled != FALSE) &&
		(Motors[axis].Timer.Home2 != PIN_UNDEFINED)) ? 1 : 0;
}

/* Live GPIO of the sensor being homed on (H1, or H2 in the fine stage), same
   pin and polarity as the LCD. Homing never uses a cached State — other
   slices only read; they do not own this pin. */
static int home_live_tripped(int axis)
{
	MotorStructure *M;
	const sensorStruct *sense;
	pinType pin;
	uint32_t high;

	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0;
	M = &Motors[axis];
	if (homeFine & (1u << axis))
	{
		sense = &M->FineHomeSense;
		pin = M->Timer.Home2;
	}
	else
	{
		sense = &M->HomeSense;
		pin = M->Timer.Home1;
	}
	if (sense->Enabled == FALSE)
		return 0;
	if (pin == PIN_UNDEFINED)
		return 0;
	high = pinRead(pin);
	if (sense->Polarity == ACTIVE_LOW)
		return (high == 0u) ? 1 : 0;
	return (high != 0u) ? 1 : 0;
}

/* The hunt for H2 is short and has no H1 to stop it: re-home speed. */
static rate_t home_axis_rate(int axis, int isPopOff, rate_t rate)
{
	if (!isPopOff && ((homeFine & (1u << axis)) != 0u))
		return REHOMING;
	return rate;
}

static void home_fail_axis(int axis, const char *msg)
{
	char line[96];
	MotorStructure *M;

	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	M = &Motors[axis];
	M->HomingFailed = TRUE;
	M->SearchingForHomeSensor = FALSE;
	if (msg != 0)
	{
		snprintf(line, sizeof(line), msg, M->AxisLabel,
			(homeFine & (1u << axis)) ? M->FineHomePopOffDistanceInUnits : M->HomePopOffDistanceInUnits);
		sendError(line);
	}
	homeDeceling &= ~(1u << axis);
	homeHysteresisOn &= ~(1u << axis);
	homeSawTrip &= ~(1u << axis);
	homeRehomeSawOpen &= ~(1u << axis);
	homeFine &= ~(1u << axis);
	homeOut &= ~(1u << axis);
	homeSettleOn &= ~(1u << axis);
	homeAxes &= ~(1u << axis);
	homeState[axis] = HOME_ST_IDLE;
	homeMoveArmed[axis] = 0;
}

static void home_freeze_axis(int axis)
{
	MotorStructure *M;

	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	M = &Motors[axis];
	if (M->Timer.TIMx != 0)
	{
		axis_ch1_mode(M->Timer.TIMx, 4u, 0);
		M->Timer.TIMx->CR1 &= (uint16_t)~TIM_CR1_CEN;
	}
	M->PULSES_TO_GO = 0;
	M->PULSES_IN_MOVE = 0;
	M->SearchingForHomeSensor = FALSE;
	homeDeceling &= ~(1u << axis);
}

static void home_fail_unable(int axis)
{
	char line[96];
	int32_t steps;

	if (homeFine & (1u << axis))
	{
		snprintf(line, sizeof(line), "Fine home sensor (Home2) not found on %c axis",
			Motors[axis].AxisLabel);
		sendError(line);
		home_fail_axis(axis, 0);
		return;
	}
	if (homeSeekMax[axis] > 0.0f)
	{
		snprintf(line, sizeof(line), "Coarse home (Home1) not found on %c axis in %.0f. Is it past the sensor?",
			Motors[axis].AxisLabel, (double)homeSeekMax[axis]);
		sendError(line);
		home_fail_axis(axis, 0);
		return;
	}
	steps = Motors[axis].MaximumTravelInPulses;
	if (steps < 1)
		steps = Motors[axis].PULSES_IN_MOVE;
	snprintf(line, sizeof(line), "Axis unable to home in %ld steps", (long)steps);
	sendError(line);
	home_fail_axis(axis, 0);
}

static int home_start_axis_move(int axis, int isPopOff, rate_t rate)
{
	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return 0;
	if (movePhase == MOVE_IDLE)
		return home_group_move((1u << axis), isPopOff, rate);
	/* TIM1 already running: add this slave with its own origin. */
	{
		MotorStructure *M;
		float delta;
		int32_t pulsesSigned;
		uint32_t pulsesAbs;
		uint32_t pulsesPerSecond;
		uint32_t ticks;
		float trgoHz;

		M = &Motors[axis];
		delta = isPopOff ? home_pop_delta(axis) : home_seek_delta(axis);
		pulsesSigned = pulses_from_delta(delta, M->PulsesPerUnit);
		if (pulsesSigned > 0)
			M->DIRECTION = 1;
		else if (pulsesSigned < 0)
			M->DIRECTION = -1;
		else
			M->DIRECTION = 0;
		pulsesAbs = pulses_abs_u32(pulsesSigned);
		if ((pulsesAbs == 0u) && isPopOff)
		{
			pulsesAbs = 1u;
			if (M->DIRECTION == 0)
				M->DIRECTION = (M->HomingDirection == HOME_AWAY_FROM_ZERO) ? -1 : 1;
		}
		if (pulsesAbs == 0u)
			return 0;
		M->PULSES_IN_MOVE = (int32_t)pulsesAbs;
		M->PULSES_TO_GO = (int32_t)pulsesAbs;
		M->SearchingForHomeSensor = isPopOff ? FALSE : TRUE;
		M->HomingFailed = FALSE;
		/* Size STEP period from cruise TIM1, not the current accel PSC.
		   Joining during X accel at vmin made Y run HOMING*(cruise/vmin). */
		{
			uint32_t pscCruise;
			pscCruise = velLutPsc[VEL_LUT_N - 1u];
			trgoHz = (float)tim1ClkHz /
				((float)(pscCruise + 1u) * (float)(TIM1_ARR_VAL + 1u));
		}
		pulsesPerSecond = (uint32_t)(M->RatesInUPS[home_axis_rate(axis, isPopOff, rate)] * M->PulsesPerUnit);
		if (pulsesPerSecond < 1u)
			pulsesPerSecond = 1u;
		ticks = (uint32_t)(trgoHz / (float)pulsesPerSecond + 0.5f);
		if (ticks < 1u)
			ticks = 1u;
		M->MasterTicksPerStep = ticks;
		M->MasterTicksPerStepPlus1 = ticks;
		M->CurrentMasterTicks = ticks;
		homeAxisTickOrigin[axis] = lptim2_total();
		load_slave_for_move(axis);
		if (M->Timer.TIMx != 0)
		{
			M->Timer.TIMx->DIER &= (uint16_t)~TIM_DIER_UIE;
			M->Timer.TIMx->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
		}
	}
	return 1;
}

static void home_finish_ok(int axis)
{
	/* Freeze first so motion_stop cannot snap POSITION to the pop-off target. */
	home_freeze_axis(axis);
	homeAxes &= ~(1u << axis);
	homeState[axis] = HOME_ST_IDLE;
	homeMoveArmed[axis] = 0;
	homeHysteresisOn &= ~(1u << axis);
	homeSawTrip &= ~(1u << axis);
	homeRehomeSawOpen &= ~(1u << axis);
	homeFine &= ~(1u << axis);
	homeOut &= ~(1u << axis);
	homeSettleOn &= ~(1u << axis);
	if (!home_any_busy() && (movePhase != MOVE_IDLE))
		motion_stop(); /* leftover TIM1 from rehome; PULSES_IN_MOVE already 0 */
	/* Pulses = 0 on 743 now. Do NOT CAN-zero 407 yet: TIM1 may still
	   be stopping (motion_stop below) and those STEPs would land on 407. */
	axis_apply_home_destination(axis);
	homeZeroMask |= (1u << axis);
	homeZeroPhase = 1;
	homeZeroAtMs = 0; /* start 100 ms settle on first idle tick */
	sendHostMsg("HOME", "DBG freeze, wait TIM1 idle before 407 zero");
	Motors[axis].HasBeenHomed = TRUE;
	Motors[axis].HomingFailed = FALSE;
	Motors[axis].SearchingForHomeSensor = FALSE;
}

static float home_seek_delta(int axis)
{
	float travel;
	float fine;

	travel = Motors[axis].MaximumTravelInUnits;
	if (travel < 1.0f)
		travel = 300.0f;
	if (homeFine & (1u << axis))
	{
		fine = home_pop_delta(axis) * 3.0f; /* a re-home starts up to 2 pop-offs away */
		if (fine < 0.0f)
			fine = -fine;
		if (fine < HOME_FINE_MAX_UNITS)
			fine = HOME_FINE_MAX_UNITS;
		if (travel > fine)
			travel = fine;
		if (homeOut & (1u << axis))
			travel = -travel; /* back to the side the axis came from */
	}
	else if ((homeSeekMax[axis] > 0.0f) && (travel > homeSeekMax[axis]))
		travel = homeSeekMax[axis];
	if (Motors[axis].HomingDirection == HOME_AWAY_FROM_ZERO)
		return travel;
	return -travel;
}

static float home_pop_delta(int axis)
{
	float popOffDistance;

	popOffDistance = (homeFine & (1u << axis)) ? Motors[axis].FineHomePopOffDistanceInUnits :
		Motors[axis].HomePopOffDistanceInUnits;
	if (popOffDistance <= 0.0f)
		popOffDistance = 5.0f; /* M233 / M234 not set */
	if (homeState[axis] == HOME_ST_BACK_START)
		popOffDistance = homeBackUnits[axis];
	if (Motors[axis].HomingDirection == HOME_AWAY_FROM_ZERO)
		return -popOffDistance;
	return popOffDistance;
}

static int home_group_move(uint32_t mask, int isPopOff, rate_t rate)
{
	MotorStructure *M;
	int axis;
	int movingAxisCount;
	int major;
	float delta;
	float pulsesPerSecond;
	float maxPulsesPerSecond;
	float trgo;
	uint32_t pulsesAbs;
	uint32_t ticks;
	uint32_t maxTicks;
	uint32_t psc;
	int32_t pulsesSigned;
	uint64_t axisTicks;

	movingAxisCount = 0;
	maxPulsesPerSecond = 1.0f;
	major = -1;
	maxTicks = 0;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		M = &Motors[axis];
		if ((mask & (1u << axis)) == 0u)
		{
			M->PULSES_IN_MOVE = 0;
			M->PULSES_TO_GO = 0;
			MoveTickScale[axis] = 0.0f;
			MoveStartPos[axis] = M->POSITION;
			continue;
		}
		delta = isPopOff ? home_pop_delta(axis) : home_seek_delta(axis);
		pulsesSigned = pulses_from_delta(delta, M->PulsesPerUnit);
		if (pulsesSigned > 0)
			M->DIRECTION = 1;
		else if (pulsesSigned < 0)
			M->DIRECTION = -1;
		else
			M->DIRECTION = 0;
		pulsesAbs = pulses_abs_u32(pulsesSigned);
		if ((pulsesAbs == 0u) && isPopOff)
		{
			pulsesAbs = 1u; /* at least one STEP off the flag */
			if (M->DIRECTION == 0)
			{
				if (M->HomingDirection == HOME_AWAY_FROM_ZERO)
					M->DIRECTION = -1;
				else
					M->DIRECTION = 1;
			}
		}
		M->PULSES_IN_MOVE = (int32_t)pulsesAbs;
		M->PULSES_TO_GO = (int32_t)pulsesAbs;
		if (pulsesAbs == 0u)
			continue;
		pulsesPerSecond = M->RatesInUPS[home_axis_rate(axis, isPopOff, rate)] * M->PulsesPerUnit;
		if (pulsesPerSecond < 1.0f)
			pulsesPerSecond = 1.0f;
		if (pulsesPerSecond > maxPulsesPerSecond)
			maxPulsesPerSecond = pulsesPerSecond;
		M->SearchingForHomeSensor = isPopOff ? FALSE : TRUE;
		M->HomingFailed = FALSE;
		movingAxisCount++;
	}
	if (movingAxisCount == 0)
		return 0;

	trgo = maxPulsesPerSecond * (float)TIM1_OVERSAMPLE_MIN;
	if (trgo > (float)TIM1_TRGO_CRUISE_HZ)
		trgo = (float)TIM1_TRGO_CRUISE_HZ;
	psc = (uint32_t)((float)tim1ClkHz / (trgo * (float)(TIM1_ARR_VAL + 1u)) + 0.5f);
	if (psc <= 1u)
		psc = 0u;
	else
		psc -= 1u;
	if (psc > 65535u)
		psc = 65535u;
	trgo = (float)tim1ClkHz / ((float)(psc + 1u) * (float)(TIM1_ARR_VAL + 1u));

	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		M = &Motors[axis];
		pulsesAbs = (uint32_t)M->PULSES_IN_MOVE;
		if ((mask & (1u << axis)) == 0u || (pulsesAbs == 0u))
			continue;
		pulsesPerSecond = M->RatesInUPS[home_axis_rate(axis, isPopOff, rate)] * M->PulsesPerUnit;
		if (pulsesPerSecond < 1.0f)
			pulsesPerSecond = 1.0f;
		ticks = (uint32_t)(trgo / pulsesPerSecond + 0.5f);
		if (ticks < 1u)
			ticks = 1u;
		M->MasterTicksPerStep = ticks;
		M->MasterTicksPerStepPlus1 = ticks;
		M->CurrentMasterTicks = ticks;
		M->Plus1StepCount = 0;
		M->DitherAcc = 0;
		MoveTickScale[axis] = 1.0f / (float)ticks;
		MoveStartPos[axis] = M->POSITION;
		MoveTargetPos[axis] = M->POSITION + M->DIRECTION * (int32_t)pulsesAbs;
		axisTicks = (uint64_t)pulsesAbs * (uint64_t)ticks;
		if (axisTicks > (uint64_t)maxTicks)
		{
			maxTicks = (uint32_t)((axisTicks > 0xFFFFFFFFu) ? 0xFFFFFFFFu : axisTicks);
			major = axis;
		}
	}

	MovePlan.majorAxis = major;
	MovePlan.ticksPerMajorPulse = 1u;
	MovePlan.majorPulses = (maxTicks != 0u) ? maxTicks : 1u;
	MovePlan.decelStartCount = 0x7fffffffu;
	DominantAxisPtr = ((major >= 0) ? &Motors[major] : 0);
	{
		float vminPulsesPerSecond;
		uint32_t pscStart;
		int rateAxis;

		rateAxis = (major >= 0) ? major : 0;
		vminPulsesPerSecond = Motors[rateAxis].RatesInUPS[AXIS_MIN] *
			Motors[rateAxis].PulsesPerUnit;
		if (vminPulsesPerSecond < 1.0f)
			vminPulsesPerSecond = 1.0f;
		pscStart = (uint32_t)((float)tim1ClkHz /
			((vminPulsesPerSecond * (float)TIM1_OVERSAMPLE_MIN) *
			(float)(TIM1_ARR_VAL + 1u)) + 0.5f);
		if (pscStart <= 1u)
			pscStart = 0u;
		else
			pscStart -= 1u;
		if (pscStart < psc)
			pscStart = psc;
		if (pscStart > 65535u)
			pscStart = 65535u;
		if (isPopOff)
		{
			/* Short pop never reached cruise if LUT started at AXIS_MIN. */
			build_vel_lut(psc, psc);
			moveVStart = Motors[rateAxis].RatesInUPS[rate];
			moveVCruise = moveVStart;
			lutIdx = VEL_LUT_N - 1u;
		}
		else
		{
			build_vel_lut(pscStart, psc);
			moveVStart = Motors[rateAxis].RatesInUPS[AXIS_MIN];
			if (moveVStart <= 0.0f)
				moveVStart = 0.1f;
			moveVCruise = maxPulsesPerSecond / ((Motors[rateAxis].PulsesPerUnit > 0.0f) ?
				Motors[rateAxis].PulsesPerUnit : 100.0f);
			lutIdx = 0;
		}
		moveAccel = Motors[rateAxis].AccelerationConstant;
		if (moveAccel <= 0.0f)
			moveAccel = 500.0f;
	}
	coordMajorFinished = 0;
	coordSlavesBusy = 0;
	motionStopKeepPos = 1;

	TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
		load_slave_for_move(axis);
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if ((mask & (1u << axis)) && (Motors[axis].Timer.TIMx != 0))
			Motors[axis].Timer.TIMx->DIER &= (uint16_t)~TIM_DIER_UIE;
	}
	if (!arm_lptim2_major_counter())
		return 0;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if (mask & (1u << axis))
			homeAxisTickOrigin[axis] = lptim2AccountOrigin;
	}
	if (!Tim1IsSlave)
	{
		pinInit(PIN_TIM1_CH2_PE11);
		apply_tim1_psc(psc);
		TIM1->ARR = TIM1_ARR_VAL;
		TIM1->CCR2 = 1u;
		TIM1->CCMR1 = (6u << 12) | TIM_CCMR1_OC2PE;
		TIM1->CCER = TIM_CCER_CC2E;
		TIM1->BDTR = TIM_BDTR_MOE | TIM_BDTR_AOE;
		TIM1->EGR = TIM_EGR_UG;
		TIM1->CNT = 0;
	}
	TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if ((Motors[axis].MODE == MtrDriver) && (Motors[axis].Timer.TIMx != 0) &&
			(Motors[axis].PULSES_IN_MOVE > 0))
			Motors[axis].Timer.TIMx->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
	}
#if defined(STM32H743xx)
	lptim2StallLastTotal = lptim2_total();
	lptim2StallLastMs = milliseconds;
#endif
	movePhase = isPopOff ? MOVE_CRUISE : MOVE_ACCEL;
	return 1;
}

static void home_begin_axis_decel(int axis)
{
	MotorStructure *M;
	uint32_t t;

	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	if (homeDeceling & (1u << axis))
		return; /* already ramping — a closed H1 must not restart the LUT */
	M = &Motors[axis];
	t = M->MasterTicksPerStep;
	if (t < 1u)
		t = 1u;
	homeDecelFrom[axis] = t;
	homeDecelIdx[axis] = VEL_LUT_N - 1u;
	homeDeceling |= (1u << axis);
	M->SearchingForHomeSensor = FALSE;
}

/* Last remaining mover: TIM1 rapid-decel. Several still moving: ARR-ramp each. */
static void home_try_last_axis_tim1_decel(void)
{
	int i;
	int n;
	int last;
	uint32_t running;

	if (movePhase == MOVE_IDLE)
		return;
	if (abortDecelActive)
		return;
	running = homeDeceling;
	n = 0;
	last = -1;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if ((running & (1u << i)) == 0u)
			continue;
		if (Motors[i].PULSES_TO_GO <= 0)
			continue;
		n++;
		last = i;
	}
	if (n != 1)
		return;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if (i == last)
			continue;
		if (Motors[i].PULSES_TO_GO > 0)
			return; /* another axis still running — do not slow TIM1 */
	}
	homeDeceling &= ~(1u << last);
	abortDecelActive = 1;
	motionStopKeepPos = 1;
	movePhase = MOVE_DECEL;
}

static void home_ramp_decel_axes(uint32_t step)
{
	int i;
	uint32_t idx;
	uint32_t ticks;
	uint32_t vminIdx;
	MotorStructure *M;

	if (homeDeceling == 0u)
		return;
	if (abortDecelActive)
		return;
	if (moveVCruise > 0.01f)
		vminIdx = (uint32_t)((float)(VEL_LUT_N - 1u) * moveVStart / moveVCruise + 0.5f);
	else
		vminIdx = 1u;
	if (vminIdx < 1u)
		vminIdx = 1u;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if ((homeDeceling & (1u << i)) == 0u)
			continue;
		M = &Motors[i];
		idx = homeDecelIdx[i];
		if (idx > step)
			idx -= step;
		else
			idx = 0;
		homeDecelIdx[i] = idx;
		if (idx <= vminIdx)
		{
			home_freeze_axis(i);
			continue;
		}
		ticks = (uint32_t)(((uint64_t)homeDecelFrom[i] * (uint64_t)(VEL_LUT_N - 1u)) / (uint64_t)idx);
		if (ticks < homeDecelFrom[i])
			ticks = homeDecelFrom[i];
		M->MasterTicksPerStep = ticks;
		M->MasterTicksPerStepPlus1 = ticks;
		M->CurrentMasterTicks = ticks;
		apply_slave_t1_period(M, ticks);
	}
}

static int home_move_finished(int axis)
{
	return (Motors[axis].PULSES_TO_GO <= 0) ? 1 : 0;
}

static int home_any_other_pulses(int exceptAxis)
{
	int axis;

	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if (axis == exceptAxis)
			continue;
		if (Motors[axis].PULSES_TO_GO > 0)
			return 1;
	}
	return 0;
}

/* H1 on this seeker: if anyone else still needs TIM1, kill this slave now.
   ARR-ramp cannot stop Y while X holds TIM1 at HOMING cruise. */
static void home_on_seek_h1(int axis)
{
	homeSawTrip |= (1u << axis);
	if (home_any_other_pulses(axis))
	{
		home_freeze_axis(axis);
		return;
	}
	home_begin_axis_decel(axis);
	home_try_last_axis_tim1_decel();
}

static void home_poll_seek_sensors(void)
{
	int axis;

	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if ((homeAxes & (1u << axis)) == 0u)
			continue;
		if (homeState[axis] != HOME_ST_SEEK_WAIT)
			continue;
		if (!homeMoveArmed[axis])
			continue;
		if (Motors[axis].PULSES_TO_GO <= 0)
			continue;
		if (home_live_tripped(axis))
			home_on_seek_h1(axis);
	}
}

/* After pop pulses hit 0: idle TIM1, then 20 ms so H1 is not sampled on the last STEP. */
static int home_pop_ready_to_sample(int axis)
{
	if (!home_any_other_pulses(axis) && (movePhase != MOVE_IDLE))
		motion_stop();
	if (movePhase != MOVE_IDLE)
		return 0;
	if ((homeSettleOn & (1u << axis)) == 0u)
	{
		homeSettleOn |= (1u << axis);
		homeSettleUntil[axis] = milliseconds + HOME_POP_SETTLE_MS;
		return 0;
	}
	if ((int32_t)(milliseconds - homeSettleUntil[axis]) < 0)
		return 0;
	homeSettleOn &= ~(1u << axis);
	return 1;
}

static void home_run_one_axis(int axis)
{
	MotorStructure *M;
	int32_t hysteresisPulses;

	M = &Motors[axis];
	switch (homeState[axis])
	{
	case HOME_ST_CHECK:
		if (home_live_tripped(axis))
			homeState[axis] = HOME_ST_POP1_START; /* already on flag — pop first */
		else
			homeState[axis] = HOME_ST_SEEK_WAIT; /* far — HOME speed hunt */
		homeMoveArmed[axis] = 0;
		homeSawTrip &= ~(1u << axis);
		return;

	case HOME_ST_SEEK_WAIT:
		if (!homeMoveArmed[axis])
			return; /* HomeTroll starts all pending seeks as one TIM1 group */
		if (Motors[axis].PULSES_TO_GO > 0)
		{
			if (home_live_tripped(axis))
				home_on_seek_h1(axis);
			return;
		}
		homeDeceling &= ~(1u << axis);
		homeMoveArmed[axis] = 0;
		if (!home_any_other_pulses(axis) && (movePhase != MOVE_IDLE))
			motion_stop(); /* last axis: drop TIM1 so pop is a fresh HOMING */
		if (movePhase != MOVE_IDLE)
			return;
		if (((homeSawTrip & (1u << axis)) == 0u) && !home_live_tripped(axis))
		{
			home_fail_unable(axis);
			return;
		}
		homeState[axis] = HOME_ST_POP1_START;
		return;

	case HOME_ST_POP1_START:
		if (movePhase != MOVE_IDLE)
		{
			if (!home_any_other_pulses(axis))
				motion_stop();
			if (movePhase != MOVE_IDLE)
				return;
		}
		if (!home_start_axis_move(axis, 1, HOMING))
		{
			home_fail_axis(axis, "Insufficient Home Pop-Off Distance on %c axis (%4.3f)");
			return;
		}
		homeMoveArmed[axis] = 1;
		homeState[axis] = HOME_ST_POP1_WAIT;
		return;

	case HOME_ST_POP1_WAIT:
		if (!home_move_finished(axis))
			return;
		if (!home_pop_ready_to_sample(axis))
			return;
		homeMoveArmed[axis] = 0;
		if (home_live_tripped(axis))
			homeState[axis] = HOME_ST_POP2_START;
		else
			homeState[axis] = HOME_ST_REHOME_START;
		return;

	case HOME_ST_POP2_START:
		if (movePhase != MOVE_IDLE)
		{
			if (!home_any_other_pulses(axis))
				motion_stop();
			if (movePhase != MOVE_IDLE)
				return;
		}
		if (!home_start_axis_move(axis, 1, HOMING))
		{
			home_fail_axis(axis, "Insufficient Home Pop-Off Distance on %c axis (%4.3f)");
			return;
		}
		homeMoveArmed[axis] = 1;
		homeState[axis] = HOME_ST_POP2_WAIT;
		return;

	case HOME_ST_POP2_WAIT:
		if (!home_move_finished(axis))
			return;
		if (!home_pop_ready_to_sample(axis))
			return;
		homeMoveArmed[axis] = 0;
		if (home_live_tripped(axis))
		{
			home_fail_axis(axis, "Insufficient Home Pop-Off Distance on %c axis (%4.3f)");
			return;
		}
		homeState[axis] = HOME_ST_REHOME_START;
		return;

	case HOME_ST_REHOME_START:
		if (movePhase != MOVE_IDLE)
		{
			if (!home_any_other_pulses(axis))
				motion_stop();
			if (movePhase != MOVE_IDLE)
				return;
		}
		if (home_live_tripped(axis))
		{
			homeState[axis] = HOME_ST_POP2_START; /* still on flag — pop again, do not re-home */
			return;
		}
		if (!home_start_axis_move(axis, 0, REHOMING))
		{
			home_fail_unable(axis);
			return;
		}
		homeMoveArmed[axis] = 1;
		homeHysteresisOn &= ~(1u << axis);
		homeRehomeSawOpen &= ~(1u << axis);
		homeState[axis] = HOME_ST_REHOME_WAIT;
		return;

	case HOME_ST_REHOME_WAIT:
		if (!home_live_tripped(axis))
			homeRehomeSawOpen |= (1u << axis); /* off the flag — now the trip is the real edge */
		if (home_live_tripped(axis) && ((homeRehomeSawOpen & (1u << axis)) != 0u) &&
			((homeHysteresisOn & (1u << axis)) == 0u))
		{
			hysteresisPulses = M->HomeHysteresisInPulses;
			if (hysteresisPulses < 1)
				hysteresisPulses = 1;
			M->PULSES_IN_MOVE = hysteresisPulses;
			M->PULSES_TO_GO = hysteresisPulses;
			homeAxisTickOrigin[axis] = lptim2_total();
			homeHysteresisOn |= (1u << axis);
			homeDeceling &= ~(1u << axis);
			M->SearchingForHomeSensor = FALSE;
			return;
		}
		if (!home_move_finished(axis))
			return;
		if ((homeHysteresisOn & (1u << axis)) != 0u)
		{
			homeState[axis] = HOME_ST_APPLY;
			return;
		}
		home_fail_unable(axis);
		return;

	case HOME_ST_APPLY:
		if (home_has_fine(axis) && ((homeFine & (1u << axis)) == 0u))
		{
			home_freeze_axis(axis); /* on the coarse trip */
			homeMoveArmed[axis] = 0;
			homeState[axis] = HOME_ST_FINE_START;
			return;
		}
		home_finish_ok(axis);
		return;

	case HOME_ST_FINE_START:
		if (!home_any_other_pulses(axis) && (movePhase != MOVE_IDLE))
			motion_stop();
		if (movePhase != MOVE_IDLE)
			return;
		homeFine |= (1u << axis); /* from here H1 is not looked at */
		homeOut |= (1u << axis);
		homeHysteresisOn &= ~(1u << axis);
		homeRehomeSawOpen &= ~(1u << axis);
		if (!home_start_axis_move(axis, 0, REHOMING))
		{
			home_fail_unable(axis);
			return;
		}
		homeMoveArmed[axis] = 1;
		homeState[axis] = HOME_ST_FINE_OUT;
		return;

	case HOME_ST_FINE_OUT:
		if (!home_live_tripped(axis))
			homeRehomeSawOpen |= (1u << axis); /* a mark lying over H1 itself does not count */
		else if ((homeRehomeSawOpen & (1u << axis)) != 0u)
		{
			home_freeze_axis(axis);
			homeOut &= ~(1u << axis);
			homeRehomeSawOpen &= ~(1u << axis);
			homeMoveArmed[axis] = 0;
			homeState[axis] = HOME_ST_POP1_START; /* on past the mark, then back onto it */
			return;
		}
		if (home_move_finished(axis))
			home_fail_unable(axis);
		return;

	case HOME_ST_BACK_START: /* beyond home: back to the side H1 is hunted from */
		if (movePhase != MOVE_IDLE)
			return;
		if (!home_start_axis_move(axis, 1, HOMING))
		{
			home_fail_axis(axis, 0);
			return;
		}
		homeMoveArmed[axis] = 1;
		homeState[axis] = HOME_ST_BACK_WAIT;
		return;

	case HOME_ST_BACK_WAIT:
		if (!home_move_finished(axis))
			return;
		if (!home_pop_ready_to_sample(axis))
			return;
		homeMoveArmed[axis] = 0;
		HomeForget(axis);
		homeState[axis] = HOME_ST_CHECK;
		return;

	default:
		homeState[axis] = HOME_ST_IDLE;
		return;
	}
}

static void home_service_move_1ms(void)
{
	uint32_t step;
	float vspan;
	float di;
	int i;
	int any;

	if (movePhase == MOVE_IDLE)
		return;
#if defined(STM32H743xx)
	{
		uint32_t tot = lptim2_total();
		if (tot != lptim2StallLastTotal)
		{
			lptim2StallLastTotal = tot;
			lptim2StallLastMs = milliseconds;
		}
		else if ((milliseconds - lptim2StallLastMs) >= LPTIM2_STALL_MS)
		{
			sendError("LPTIM2 stall: no major pulses for 2s");
			homeKnown = 0; /* steps went out uncounted */
			MotionAbortRapidDecel();
			return;
		}
	}
#endif
	home_account_pulses_1ms();
	vspan = moveVCruise - moveVStart;
	if (vspan < 0.01f)
		vspan = 0.01f;
	di = ((float)(VEL_LUT_N - 1u) * moveAccel * 0.001f) / vspan;
	step = (uint32_t)(di + 0.5f);
	if (step == 0u)
		step = 1u;
	if (abortDecelActive != 0)
	{
		if (lutIdx > step)
			lutIdx -= step;
		else
			lutIdx = 0;
		if (lutIdx == 0u)
		{
			abortDecelActive = 0;
			motion_stop();
			return;
		}
		apply_tim1_psc(velLutPsc[lutIdx]);
		return;
	}
	home_ramp_decel_axes(step);
	home_try_last_axis_tim1_decel();
	any = 0;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if (Motors[i].PULSES_TO_GO > 0)
			any = 1;
	}
	if (!any)
	{
		motion_stop();
		return;
	}
	if (abortDecelActive != 0)
	{
		apply_tim1_psc(velLutPsc[lutIdx]);
		return;
	}
	if (movePhase == MOVE_ACCEL)
	{
		lutIdx += step;
		if (lutIdx >= (VEL_LUT_N - 1u))
		{
			lutIdx = VEL_LUT_N - 1u;
			movePhase = MOVE_CRUISE;
		}
	}
	apply_tim1_psc(velLutPsc[lutIdx]);
}

/* All SEEK_WAIT axes share one TIM1 plan so H1 is watched independently
   at the programmed HOMING rate, not as a late slave on X's accel PSC. */
static void home_start_pending_seeks(void)
{
	uint32_t seekMask;
	int axis;

	seekMask = 0;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if ((homeAxes & (1u << axis)) == 0u)
			continue;
		if (homeState[axis] != HOME_ST_SEEK_WAIT)
			continue;
		if (homeMoveArmed[axis])
			continue;
		seekMask |= (1u << axis);
	}
	if (seekMask == 0u)
		return;
	if (movePhase == MOVE_IDLE)
	{
		if (!home_group_move(seekMask, 0, HOMING))
		{
			for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
			{
				if (seekMask & (1u << axis))
					home_fail_unable(axis);
			}
			return;
		}
		for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
		{
			if (seekMask & (1u << axis))
				homeMoveArmed[axis] = 1;
		}
		return;
	}
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if ((seekMask & (1u << axis)) == 0u)
			continue;
		if (!home_start_axis_move(axis, 0, HOMING))
			home_fail_unable(axis);
		else
			homeMoveArmed[axis] = 1;
	}
}

void HomeTroll_1kHz(void)
{
	int axis;

	if (MotionIsMonitor())
		return;
	if (!home_any_busy())
		return;
	home_poll_seek_sensors(); /* freeze a tripped slave before TIM1 service */
	home_service_move_1ms();
	home_start_pending_seeks();
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if ((homeAxes & (1u << axis)) == 0u)
			continue;
		if (homeState[axis] == HOME_ST_IDLE)
			continue;
		home_run_one_axis(axis);
	}
	home_start_pending_seeks(); /* CHECK→SEEK this slice: start X+Y together */
}

/* X and Y: where the hunt starts and how far it may go. */
static void home_plan_start(int axis)
{
	MotorStructure *M;
	float beyond;
	float finePop;

	homeBackUnits[axis] = 0.0f;
	homeSeekMax[axis] = 0.0f;
	homeState[axis] = HOME_ST_CHECK; /* state 10 next slice */
	if ((axis != (int)M_X) && (axis != (int)M_Y))
		return;
	M = &Motors[axis];
	if (((homeKnown & (1u << axis)) == 0u) || (M->PulsesPerUnit <= 0.0f))
	{
		homeSeekMax[axis] = HOME_BLIND_MAX_UNITS;
		return;
	}
	beyond = -(float)M->POSITION / M->PulsesPerUnit;
	if (M->HomingDirection == HOME_AWAY_FROM_ZERO)
		beyond = -beyond;
	finePop = M->FineHomePopOffDistanceInUnits;
	if (finePop <= 0.0f)
		finePop = 5.0f;
	homeSeekMax[axis] = HOME_FINE_MAX_UNITS + (2.0f * finePop) + HOME_KNOWN_MARGIN;
	if (beyond > 0.0f)
	{
		homeBackUnits[axis] = beyond + ((M->HomePopOffDistanceInUnits > 0.0f) ?
			M->HomePopOffDistanceInUnits : 5.0f);
		homeSeekMax[axis] += homeBackUnits[axis] - beyond;
		homeState[axis] = HOME_ST_BACK_START; /* still knows its place if stopped here */
		return;
	}
	homeSeekMax[axis] -= beyond;
	HomeForget(axis); /* until this G28 is finished */
}

void HomingBeginG28(void)
{
	int i;
	int any;
	char line[80];

	if (MotionIsMonitor())
	{
		any = 0;
		for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		{
			if (motorArgPresent(&Motors[i]))
			{
				any = 1;
				pulse_counter_hw_zero(i);
			}
		}
		if (!any)
		{
			for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
				pulse_counter_hw_zero(i);
		}
		return;
	}
	if (home_any_busy())
		return; /* already in G28 */
	AppendQueueFlush();
	CartAbort();
	if (movePhase != MOVE_IDLE)
		motion_stop(); /* leftover spliced jog: TIM1/LPTIM2 must be idle */
	homeHoldGcode = 1; /* parser holds later G-code until HOME DONE */
	homeAxes = 0;
	any = 0;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if (!Motors[i].MotorInstalled)
			continue;
		if (motorArgPresent(&Motors[i]))
		{
			any = 1;
			if (Motors[i].DriveMode != 0)
			{
				snprintf(line, sizeof(line), "home skip %c", Motors[i].AxisLabel);
				sendHostMsg("SRV", line);
				continue; /* servo has no STEP hunt */
			}
			if (Motors[i].HomeSense.Enabled == FALSE)
			{
				snprintf(line, sizeof(line),
					"Trying to home %c axis which does not have a home sensor enabled",
					Motors[i].AxisLabel);
				sendError(line);
				continue;
			}
			homeAxes |= (1u << i);
		}
	}
	if (!any)
	{
		for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		{
			if (!Motors[i].MotorInstalled)
				continue;
			if (Motors[i].DriveMode != 0)
				continue; /* servo: no STEP hunt */
			if (Motors[i].HomeSense.Enabled == FALSE)
				continue;
			homeAxes |= (1u << i);
		}
	}
	if (homeAxes == 0u)
	{
		homeHoldGcode = 0;
		if (any)
			sendHostMsg("HOME", "DONE"); /* named axes were servo or had no sensor */
		return;
	}
	sendHostMsg("HOME", "BEGIN");
	homeReq = homeAxes;
	homeAxis = -1;
	homeDeceling = 0;
	homeHysteresisOn = 0;
	homeSawTrip = 0;
	homeRehomeSawOpen = 0;
	homeFine = 0;
	homeOut = 0;
	homeSettleOn = 0;
	homeZeroMask = 0;
	homeZeroPhase = 0;
	homeZeroAtMs = 0;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		homeMoveArmed[i] = 0;
		if (homeAxes & (1u << i))
		{
			if (homeAxis < 0)
				homeAxis = i;
			home_plan_start(i);
		}
		else
			homeState[i] = HOME_ST_IDLE;
	}
}

void MotionService_1kHz(void)
{
	uint32_t done;
	uint32_t remain;
	float vspan;
	float di;
	uint32_t step;
	int i;
	int any;

	if (MotionIsMonitor())
	{
		int ai;
		MotorStructure *PM;
		TIM_TypeDef *t;

		MonitorApplyDir();
		for (ai = 0; ai < (int)MAX_NUMBER_OF_MOTORS; ai++)
		{
			uint32_t now;
			uint32_t delta;
			int down;

			PM = &Motors[ai];
			t = PM->Timer.TIMx;
			if ((t == 0) || (PM->MODE != PulseCounter))
				continue;
			if (monitor_uses_hw_dir(t))
			{
				PM->POSITION = MonitorReadCount(ai);
				continue;
			}
			now = timer_is_32bit(t) ? t->CNT : (t->CNT & 0xFFFFu);
			if (timer_is_32bit(t))
				delta = now - pulseCntLast[ai];
			else
				delta = (now - pulseCntLast[ai]) & 0xFFFFu;
			pulseCntLast[ai] = now;
			down = monitor_dir_down(PM);
			/* B TIM5 PA0/PA1 and C TIM4 PB6/PB7: DIR edge couples into STEP. */
			if (((t == TIM4) || (t == TIM5)) &&
				(monDirDownLast[ai] >= 0) &&
				(down != (int)monDirDownLast[ai]) &&
				(delta <= 1u))
				delta = 0;
			monDirDownLast[ai] = (int8_t)down;
			if (delta == 0u)
				continue;
			if (down)
				PM->POSITION -= (int32_t)delta;
			else
				PM->POSITION += (int32_t)delta;
		}
		Tim2Raw = TIM2->CNT;
		Axis1DirPin = pinRead(Motors[M_X].Timer.Ch2);
		if (Motors[M_X].Timer.TIMx != 0)
			Tim4Cnt = Motors[M_X].Timer.TIMx->CNT;
		return;
	}

	{
		uint32_t c = lptim1_cnt();
		uint32_t d = (c - lptim1_last) & 0xFFFFu;
		lptim1_last = c;
		if (d != 0u)
		{
			if (pinRead(Motors[M_X].Timer.Ch2) != 0u)
				Lptim1Cnt += (int32_t)d;
			else
				Lptim1Cnt -= (int32_t)d;
		}
	}
	{
		int ai;
		MotorStructure *PM;
		TIM_TypeDef *t;

		pulse_counter_apply_dir();
		for (ai = 0; ai < (int)MAX_NUMBER_OF_MOTORS; ai++)
		{
			PM = &Motors[ai];
			t = PM->Timer.TIMx;
			if ((PM->MODE != PulseCounter) || (t == 0))
				continue;
			if ((t == TIM2) || (t == TIM5))
				PM->POSITION = (int32_t)t->CNT;
			else
				PM->POSITION = (int32_t)(int16_t)(t->CNT & 0xFFFFu);
		}
		Tim2Raw = TIM2->CNT;
		Tim2Smcr = TIM2->SMCR;
#if defined(STM32H743xx)
		Tim15Smcr = TIM15->SMCR;
#else
		Tim15Smcr = 0;
#endif
		Tim4Smcr = TIM4->SMCR;
		Pa5Pin = pinRead(PIN_AXIS4_STEP_PA5);
		Pe5Pin = pinRead(PIN_AXIS5_STEP_PE5);
		Pb6Pin = pinRead(PIN_AXIS6_STEP_PB6);
	}
#if defined(STM32H743xx)
	{
		uint32_t k = MovePlan.ticksPerMajorPulse;
		if (k == 0u)
			k = TIM1_TICKS_PER_MAJOR;
		Lptim2Cnt = lptim2_cnt(); /* raw LPTIM2->CNT even if ENABLE is 0 */
		Lptim2Maj = lptim2_total() / k; /* major-axis STEP count */
	}
#endif
	if (Motors[M_X].Timer.TIMx != 0)
		Tim4Cnt = Motors[M_X].Timer.TIMx->CNT;
	else
		Tim4Cnt = 0;
	Axis1DirPin = pinRead(Motors[M_X].Timer.Ch2);
	{
		{
			uint32_t k = MovePlan.ticksPerMajorPulse;
			uint32_t maj;
			if (k == 0u)
				k = TIM1_TICKS_PER_MAJOR;
			maj = lptim2_total() / k;
			if (maj >= MovePlan.majorPulses)
				DiagMptg = 0;
			else
				DiagMptg = MovePlan.majorPulses - maj;
		}
	}
	CartService_1kHz((!home_any_busy()) && (movePhase == MOVE_IDLE));
	if (home_any_busy())
	{
		HomeTroll_1kHz();
		return;
	}
	if (homeHoldGcode && (movePhase == MOVE_IDLE) && (homeZeroMask == 0u))
	{
		homeHoldGcode = 0;
		sendHostMsg("HOME", "DONE");
	}
	if ((homeZeroMask != 0u) && (movePhase == MOVE_IDLE) && !home_any_busy())
	{
		int ax;
		char note[96];

		if (homeZeroPhase == 1)
		{
			if (homeZeroAtMs == 0u)
			{
				homeZeroAtMs = milliseconds + 100u;
				sendHostMsg("HOME", "DBG TIM1 idle, zero in 100ms");
			}
			else if ((int32_t)(milliseconds - homeZeroAtMs) >= 0)
			{
				for (ax = 0; ax < (int)MAX_NUMBER_OF_MOTORS; ax++)
				{
					if ((homeZeroMask & (1u << ax)) == 0u)
						continue;
					axis_apply_home_destination(ax); /* pulses 0 again */
					CanPulseZero(ax);
				}
				sendHostMsg("HOME", "DBG counters zeroed after idle");
				homeZeroPhase = 2;
				homeZeroAtMs = milliseconds + 2000u;
			}
		}
		else if (homeZeroPhase == 2)
		{
			if ((int32_t)(milliseconds - homeZeroAtMs) >= 0)
			{
				for (ax = 0; ax < (int)MAX_NUMBER_OF_MOTORS; ax++)
				{
					if ((homeZeroMask & (1u << ax)) == 0u)
						continue;
					snprintf(note, sizeof(note),
						"COMPARE %c t+2s 743=%ld 407=%ld",
						Motors[ax].AxisLabel,
						(long)Motors[ax].POSITION,
						(long)CanMonCount(ax));
					sendHostMsg("HOME", note);
				}
				homeZeroMask = 0;
				homeZeroPhase = 0;
				if (homeHoldGcode)
				{
					homeHoldGcode = 0;
					sendHostMsg("HOME", "DONE");
				}
			}
		}
	}
	if (movePhase != MOVE_IDLE)
	{
#if defined(STM32H743xx)
		if (coordSpliceDue == 0u)
		{
			if ((TIM1->CR1 & TIM_CR1_CEN) != 0u)
			{
				uint32_t tot = lptim2_total();
				if (tot != lptim2StallLastTotal)
				{
					lptim2StallLastTotal = tot;
					lptim2StallLastMs = milliseconds;
				}
				else if ((milliseconds - lptim2StallLastMs) >= LPTIM2_STALL_MS)
				{
					sendError("LPTIM2 stall: no major pulses for 2s, move aborted");
					homeKnown = 0; /* steps went out uncounted */
					motionStopKeepPos = 1;
					motion_stop();
				}
			}
			else if ((milliseconds - lptim2StallLastMs) >= 100u)
			{
				sendError("TIM1 stopped mid-move, motion recovered");
				motionStopKeepPos = 1;
				motion_stop();
			}
		}
#endif
	}
	if (coordSpliceDue)
	{
		coordSpliceDue = 0;
		for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		{
			if (Motors[i].PULSES_IN_MOVE <= 0)
				continue;
			Motors[i].POSITION = MoveTargetPos[i];
			Motors[i].PULSES_TO_GO = 0;
		}
		if (!CartTrySplice())
			motion_stop();
	}
	else if (movePhase != MOVE_IDLE)
	{
		account_pulses_1ms();

		any = 0;
		for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		{
			if (Motors[i].PULSES_TO_GO > 0)
				any = 1;
		}
		if (!any)
		{
			if (!CartTrySplice())
				motion_stop();
		}
		else if (DominantAxisPtr != 0)
		{
			done = (uint32_t)(DominantAxisPtr->PULSES_IN_MOVE - DominantAxisPtr->PULSES_TO_GO);
			remain = (uint32_t)DominantAxisPtr->PULSES_TO_GO;

			vspan = moveVCruise - moveVStart;
			if (vspan < 0.01f)
				vspan = 0.01f;
			di = ((float)(VEL_LUT_N - 1u) * moveAccel * 0.001f) / vspan;
			step = (uint32_t)(di + 0.5f);
			if (step == 0u)
				step = 1u;

			if (CartWantsHoldCruise())
			{
				/* Next jog is queued: do not stop. Remaining decel pulses
				   stay on this move at cruise (passed through, not wasted). */
				if (movePhase == MOVE_DECEL)
					movePhase = MOVE_ACCEL;
				if (movePhase == MOVE_ACCEL)
				{
					lutIdx += step;
					if (lutIdx >= (VEL_LUT_N - 1u))
					{
						lutIdx = VEL_LUT_N - 1u;
						MovePlan.decelStartCount = done;
						appendDecelPulses = done;
						movePhase = MOVE_CRUISE;
					}
				}
			}
			else if (movePhase == MOVE_ACCEL)
			{
				if (remain <= done)
					movePhase = MOVE_DECEL;
				else
				{
					lutIdx += step;
					if (lutIdx >= (VEL_LUT_N - 1u))
					{
						lutIdx = VEL_LUT_N - 1u;
						MovePlan.decelStartCount = done;
						appendDecelPulses = done;
						movePhase = MOVE_CRUISE;
					}
				}
			}
			if (!CartWantsHoldCruise() && (movePhase == MOVE_CRUISE))
			{
				if (remain <= MovePlan.decelStartCount)
					movePhase = MOVE_DECEL;
			}
			if (movePhase == MOVE_DECEL)
			{
				if (lutIdx > step)
					lutIdx -= step;
				else
					lutIdx = 0;
				if (abortDecelActive && (lutIdx == 0u))
				{
					abortDecelActive = 0;
					motion_stop();
				}
			}

			apply_tim1_psc(velLutPsc[lutIdx]);
			ApplyMovePeriodDither();
		}
	}
}

void loadMotorTimer(MotorStructure *M) { (void)M; }
void StartMove(void) { }
void setupLatheModeToRun(MotorStructure *M, float s, direction_t d)
{
	(void)M;
	(void)s;
	(void)d;
}

passFail_t ExecuteSingleAxisMove(MotorStructure *M, float dest, float rate)
{
	(void)M;
	(void)dest;
	(void)rate;
	return FAIL;
}

passFail_t ExecuteHomingMove(float rate)
{
	(void)rate;
	return FAIL;
}

boolean UpdateNextAccelerationFactor(MotorStructure *M)
{
	(void)M;
	return FALSE;
}

void CalculateTimerControls(MotorStructure *M) { (void)M; }
void SpeedControl(void) { }
void latheSpeedControl(void) { }
void ProcessMotion(MotorStructure *M) { (void)M; }

void motionQ_init(void)
{
	int i;

	memset(&motionQ, 0, sizeof(motionQ));
	for (i = 0; i < SIZE_OF_MOTION_QUEUE; i++)
	{
		motionQ.entries[i].index = i;
		motionQ.entries[i].next = &motionQ.entries[(i + 1) % SIZE_OF_MOTION_QUEUE];
		motionQ.entries[i].prev = &motionQ.entries[(i + SIZE_OF_MOTION_QUEUE - 1) % SIZE_OF_MOTION_QUEUE];
	}
	motionQ.oldest = &motionQ.entries[0];
	motionQ.newest = &motionQ.entries[0];
	motionQ.planned = &motionQ.entries[0];
}

int motionQ_getCountdownDelayToExecuteMove(void)
{
	return motionQ.countdownDelayToExecuteMove;
}

void motionQ_setCountdownDelayToExecuteMove(int ms)
{
	motionQ.countdownDelayToExecuteMove = ms;
}

void motionQ_decrCountdownDelayToExecuteMove(void)
{
	if (motionQ.countdownDelayToExecuteMove > 0)
		motionQ.countdownDelayToExecuteMove--;
}

boolean motionQ_hasSpace(int n)
{
	return (boolean)((motionQ.validEntries + n) <= SIZE_OF_MOTION_QUEUE);
}

boolean motionQ_almostFull(int n)
{
	return (boolean)((SIZE_OF_MOTION_QUEUE - motionQ.validEntries) <= n);
}

passFail_t motionQ_addCommand(float feed, boolean hadE)
{
	(void)feed;
	(void)hadE;
	return FAIL;
}

void motionQ_primeComplete(void) { }
void motionQ_unprimeComplete(void) { }

void motionQ_reset(void)
{
	motionQ.validEntries = 0;
	motionQ.countdownDelayToExecuteMove = 0;
}

void motionQ_update(void) { }
void motionQ_executeMove(void) { }
void motionQ_deleteCurrentMoveAndExecuteNextMove(void) { }
void JogMotor(MotorStructure *M, float d) { (void)M; (void)d; }
void joggingDeInit(void) { }
void joggingComplete(void) { }
void joggingAbort(char *s) { (void)s; }
void joggingCalculateTimerControls(void) { }
void joggingUpdatePulses(motorIndex_t a, float p) { (void)a; (void)p; }
void CalibrateZHomeSensors(void) { }

void InitializeMotorParameters(void)
{
	int i;
	static const char labels[MAX_NUMBER_OF_MOTORS] = { 'X', 'Y', 'Z', 'A', 'B', 'C' };

	memset(Motors, 0, sizeof(Motors));
	memset(&_MachineLimits, 0, sizeof(_MachineLimits));
	memset(&_Dominant, 0, sizeof(_Dominant));
	memset(&_jogZ, 0, sizeof(_jogZ));
	memset(&_jogging, 0, sizeof(_jogging));
	memset(&_ABjogging, 0, sizeof(_ABjogging));
	_jogZ.jogValueInUnits = JOG_DEFAULT_VALUE_IN_MICRONS * MICRONS_TO_MM;
	_jogging.direction = DIRECTION_FORWARD;
	_jogging.axisIndex = M_X;
	_ABjogging.offMode = JOG_OFF_MODE_GUI;

	FirstAxisMotor = M_X;
	LastAxisMotor = M_C;
	FirstAxisMotorPtr = &Motors[M_X];
	LastAxisMotorPtr = &Motors[M_C];
	DominantAxisPtr = &Motors[M_X];
	_numMovingAxes = 0;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		Motors[i].Axis = (uint32_t)i;
		Motors[i].AxisLabel = labels[i];
		/* X Y Z A are arm joints; negative M216 is legal. B C mill until M214. */
		if (i <= (int)M_A)
			Motors[i].AxisType = ROTARY;
		else
			Motors[i].AxisType = LINEAR;
		Motors[i].MotorInstalled = TRUE;
		Motors[i].DriveMode = 0; /* Stepper STEP+DIR until M212 */
		Motors[i].ServoZeroUs = 1500.0f; /* servo 0 degrees until M216 */
		Motors[i].ServoScaleValid = 0; /* stepper PPU is not µs/deg */
		Motors[i].DIRECTION = 1;
		Motors[i].PulsesPerUnit = 100.0f;
		Motors[i].UnitsPerPulse = 1.0f / 100.0f;
		Motors[i].MaximumTravelInUnits = 300.0f;
		Motors[i].SoftMinWorkUnits = 0.0f; /* M247/M248 off until Max > Min */
		Motors[i].SoftMaxWorkUnits = 0.0f;
		Motors[i].RatesInUPS[AXIS_MIN] = 0.1f;
		Motors[i].RatesInUPS[AXIS_MAX] = 500.0f;
		Motors[i].RatesInUPS[NO_RAMP] = 5.0f;
		Motors[i].RatesInUPS[RAPID] = 100.0f;
		Motors[i].RatesInUPS[HOMING] = 25.0f;
		Motors[i].RatesInUPS[REHOMING] = 10.0f;
		Motors[i].RatesInUPS[JOG_NO_RAMP] = 5.0f;
		Motors[i].RatesInUPS[JOGGING] = 25.0f;
		Motors[i].AccelerationConstant = 500.0f;
		Motors[i].JogAccelerationConstant = 250.0f;
		Motors[i].HomingDirection = HOME_TOWARD_ZERO;
		Motors[i].HomePopOffDistanceInUnits = 5.0f;
		Motors[i].FineHomePopOffDistanceInUnits = 5.0f;
		Motors[i].FineHomeInstalled = FALSE; /* until M235: coarse only, as before */
		Motors[i].HomeHysteresisInPulses = 10;
		Motors[i].Direction.InvertDefault = NO;
		Motors[i].HomeSense.Enabled = FALSE;
		Motors[i].FineHomeSense.Enabled = FALSE;
		UpdateAxisLimitAndRates(&Motors[i]);
		_movingAxesPtrs[i] = 0;
	}

	BindMotorTimers();
	InitMotionTimers();
	motionQ_init();
}
