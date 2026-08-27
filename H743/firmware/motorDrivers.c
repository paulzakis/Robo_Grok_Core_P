////////////////////////////////////////////////////////////////////////////////
//
// File:    motorDrivers.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: ROBO25 motor table, motionQ, and API. InitializeMotorParameters
//          sets X/Y/Z/A/B/C. Step generation is stubbed until timers/CAN.
//
////////////////////////////////////////////////////////////////////////////////

#include <string.h>
#include "Main.h"
#include "motorDrivers.h"

MotorStructure Motors[MAX_NUMBER_OF_MOTORS];
motionQStruct motionQ;
int Tim1IsSlave = TIM1_SYNC_MASTER;
int32_t Lptim1Cnt = 0;
uint32_t Lptim2Cnt = 0;
uint32_t Axis1DirPin = 0;
uint32_t Tim2Raw = 0;
uint32_t Tim2Smcr = 0;
uint32_t Pa5Pin = 0;
uint32_t Tim4Cnt = 0;
uint32_t DiagMptg = 0;
int32_t MoveTargetPos[MAX_NUMBER_OF_MOTORS];

boolean _IncrementalMove  = FALSE;
boolean _IncrementalEMove = FALSE;
float _TargetFeedRateInMmPerMin = 100.0f; /* G-code F, mm/min */
float _CurrentRequestedFeedrateInMmPerSec = 100.0f / 60.0f;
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

float SumOfAllMotorOffsets(MotorStructure *M)
{
	if (M == 0)
		return 0.0f;
	return M->G92Offset;
}

void ResetAllMotionOffsetIndices(void) { }
void DisableMotionTimers(void) { }
void loadDominantTimer(void) { }
#define AXIS6_TIM  TIM15

typedef struct {
	TIM_TypeDef *tim;
	pinType ch1;
	pinType ch2;
	pinType home1;
	pinType home2;
	boolean countUpOnly;
	axisMode_t mode;
} MotorTimerMapEntry;

/* CH1 = STEP, CH2 = DIR GPIO. ITR0 = TIM1. LPTIM2 shadows the PE11-PE7-PB10 net.
   G-code X is physical axis 6: TIM15 PE5/PE6, homes PC5/PB2 (count-up only). */
static const MotorTimerMapEntry MotorTimerMap[MAX_NUMBER_OF_MOTORS] = {
	{ AXIS6_TIM, PIN_AXIS6_STEP_PE5,  PIN_AXIS6_DIR_PE6,  PIN_AXIS2_HOME1_PC5,  PIN_AXIS2_HOME2_PB2,  1, MtrDriver },
	{ TIM5,      PIN_AXIS2_STEP_PA0,  PIN_AXIS2_DIR_PA1,  PIN_AXIS1_HOME1_PE12, PIN_AXIS1_HOME2_PE13,  0, MtrDriver },
	{ TIM2,      PIN_AXIS3_STEP_PA5,  PIN_AXIS3_DIR_PB3,  PIN_AXIS3_HOME1_PB13, PIN_AXIS3_HOME2_PB12, 0, PulseCounter },
	{ TIM3,      PIN_AXIS4_STEP_PB4,  PIN_AXIS4_DIR_PB5,  PIN_AXIS4_HOME1_PB15, PIN_AXIS4_HOME2_PE14, 0, MtrDriver },
	{ TIM8,      PIN_AXIS5_STEP_PC6,  PIN_AXIS5_DIR_PC7,  PIN_AXIS5_HOME1_PD9,  PIN_AXIS5_HOME2_PD10, 0, MtrDriver },
	{ TIM4,      PIN_AXIS1_STEP_PB6,  PIN_AXIS1_DIR_PB7,  PIN_AXIS6_HOME1_PD15, PIN_AXIS6_HOME2_PD14, 0, MtrDriver },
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
}

void BindMotorTimers(void)
{
	int i;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		BindOneMotorTimer(&Motors[i], &MotorTimerMap[i]);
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
	float p;

	p = deltaUnits * pulsesPerUnit;
	if (p >= 0.0f)
		return (int32_t)(p + 0.5f);
	return (int32_t)(p - 0.5f);
}

static uint32_t pulses_abs_u32(int32_t p)
{
	if (p < 0)
		return (uint32_t)(-p);
	return (uint32_t)p;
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
 * Prepare one coordinated segment from per-axis deltas (units).
 * Major = most pulses, first axis wins a tie.
 * TIM1 / K scale from the major axis only.
 * Non-major axes get T and T+1; 1 kHz dithers between them (Bresenham)
 * so path error stays ~1 pulse, not one lump in the middle of the move.
 */
static uint32_t lptim1_cnt(void);
static uint32_t lptim2_total(void);

passFail_t PrepareMoveFromDeltas(const float deltaUnits[MAX_NUMBER_OF_MOTORS])
{
	int i;
	int major;
	uint32_t maxPulses;
	uint32_t kMajor;
	uint32_t totalTicks;
	uint32_t pAbs;
	uint32_t t;
	uint32_t r;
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

		if (Motors[i].MODE != MtrDriver)
			continue;
		if (Motors[i].Timer.TIMx == 0)
			continue;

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
	totalTicks = maxPulses * kMajor;
	MovePlan.totalMasterTicks = totalTicks;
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
			Motors[i].MasterTicksPerStep = kMajor;
			Motors[i].MasterTicksPerStepPlus1 = kMajor;
			Motors[i].Plus1StepCount = 0;
			Motors[i].CurrentMasterTicks = kMajor;
			Motors[i].DitherAcc = 0;
			continue;
		}

		t = totalTicks / pAbs;
		r = totalTicks % pAbs;
		if (t == 0u)
			t = 1u;
		if (t > 65535u)
			t = 65535u;
		Motors[i].MasterTicksPerStep = t;
		Motors[i].MasterTicksPerStepPlus1 = (t < 65535u) ? (t + 1u) : t;
		Motors[i].Plus1StepCount = r;
		Motors[i].CurrentMasterTicks = t;
		Motors[i].DitherAcc = 0;
	}

	return PASS;
}

static uint32_t ditherLastMajor;
static uint32_t axisTickAcc[MAX_NUMBER_OF_MOTORS];
static uint32_t axisPulsesIssued[MAX_NUMBER_OF_MOTORS];
static uint32_t lptim1_last;
static int32_t lptim1_pos_at_start;
static uint32_t pulseCntLast[MAX_NUMBER_OF_MOTORS];

/* 1 kHz: non-major slaves divide TIM1 between T and T+1.
 * have must be actual (or modeled) steps, not software POSITION — that is
 * already set to want, which locked every axis on T+1 (X 10200/3 = 3400). */
void ApplyMovePeriodDither(void)
{
	int i;
	int major;
	uint32_t majorDone;
	uint32_t majorPulses;
	uint32_t pAbs;
	uint32_t have;
	uint32_t want;
	uint32_t dmaj;
	uint32_t k;
	uint32_t tnow;
	MotorStructure *M;

	major = MovePlan.majorAxis;
	majorPulses = MovePlan.majorPulses;
	if ((major < 0) || (majorPulses == 0u))
		return;

	k = MovePlan.ticksPerMajorPulse;
	if (k == 0u)
		k = TIM1_TICKS_PER_MAJOR;
	majorDone = lptim2_total() / k;
	if (majorDone > majorPulses)
		majorDone = majorPulses;
	dmaj = (majorDone >= ditherLastMajor) ? (majorDone - ditherLastMajor) : 0u;
	ditherLastMajor = majorDone;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if (i == major)
			continue;
		M = &Motors[i];
		pAbs = (uint32_t)M->PULSES_IN_MOVE;
		if (pAbs == 0u)
			continue;

		tnow = M->CurrentMasterTicks;
		if (tnow == 0u)
			tnow = M->MasterTicksPerStep;
		axisTickAcc[i] += dmaj * k;
		while ((tnow > 0u) && (axisTickAcc[i] >= tnow))
		{
			axisTickAcc[i] -= tnow;
			axisPulsesIssued[i]++;
		}

		want = (uint32_t)(((uint64_t)majorDone * (uint64_t)pAbs) / (uint64_t)majorPulses);
		if (i == (int)M_X)
		{
			int32_t dh = Lptim1Cnt - lptim1_pos_at_start;
			if (dh < 0)
				dh = -dh;
			have = (uint32_t)dh;
		}
		else
			have = axisPulsesIssued[i];
		if (have > pAbs)
			have = pAbs;
		if (have < want)
			M->CurrentMasterTicks = M->MasterTicksPerStep;
		else
			M->CurrentMasterTicks = M->MasterTicksPerStepPlus1;
		if ((M->Timer.TIMx != 0) && (M->CurrentMasterTicks > 0u))
			M->Timer.TIMx->ARR = M->CurrentMasterTicks - 1u;
	}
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
static uint32_t tim1ClkHz;
static uint32_t trgoTickResid;
static uint32_t pulseTickResid[MAX_NUMBER_OF_MOTORS];
static float moveVStart;
static float moveVCruise;
static float moveAccel;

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
	return (axisUsesItr0[i] != 0);
}

boolean MotionIsBusy(void)
{
	return (boolean)(movePhase != MOVE_IDLE);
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
	if (t == TIM1) { RCC->APB2ENR |= RCC_APB2ENR_TIM1EN; (void)RCC->APB2ENR; }
	else if (t == TIM8) { RCC->APB2ENR |= RCC_APB2ENR_TIM8EN; (void)RCC->APB2ENR; }
	else if (t == TIM9) { RCC->APB2ENR |= RCC_APB2ENR_TIM9EN; (void)RCC->APB2ENR; }
	else if (t == TIM2) { RCC->APB1ENR |= RCC_APB1ENR_TIM2EN; (void)RCC->APB1ENR; }
	else if (t == TIM3) { RCC->APB1ENR |= RCC_APB1ENR_TIM3EN; (void)RCC->APB1ENR; }
	else if (t == TIM4) { RCC->APB1ENR |= RCC_APB1ENR_TIM4EN; (void)RCC->APB1ENR; }
	else if (t == TIM5) { RCC->APB1ENR |= RCC_APB1ENR_TIM5EN; (void)RCC->APB1ENR; }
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

	if (M->DIRECTION < 0)
		port->BSRR = (1u << n) << 16;
	else
		port->BSRR = (1u << n);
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
	t->CR1 = TIM_CR1_CEN;
	pulseCntLast[i] = t->CNT;
}

/* Ext-clk-1 only counts. CR1 DIR makes CNT up or down from the DIR pin (no IRQ). */
static void pulse_counter_apply_dir(void)
{
	int i;
	MotorStructure *M;
	TIM_TypeDef *t;
	uint32_t cr1;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		M = &Motors[i];
		t = M->Timer.TIMx;
		if ((M->MODE != PulseCounter) || (t == 0))
			continue;
		cr1 = t->CR1;
		if (pinRead(M->Timer.Ch2) != 0u)
			cr1 &= ~TIM_CR1_DIR;
		else
			cr1 |= TIM_CR1_DIR;
		t->CR1 = cr1;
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
	t->CR1 = 0;
	t->CNT = 0;
	t->EGR = TIM_EGR_UG;
	t->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1 | TIM_SMCR_SMS_2 |
		TIM_SMCR_TS_0 | TIM_SMCR_TS_2;
	t->CNT = 0;
	t->SR = 0;
	t->CR1 = TIM_CR1_CEN;
	pulse_counter_apply_dir();
	pulseCntLast[i] = t->CNT;
}

static void init_drive_axis(int i)
{
	MotorStructure *M = &Motors[i];
	TIM_TypeDef *t = M->Timer.TIMx;

	rcc_enable_tim(t);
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
		t->SMCR = 7u; /* SMS=111 ext clk 1, TS=ITR0. Not H7 TIM_SMCR_SMS (includes SMS_3). */
	t->EGR = TIM_EGR_UG;
	t->SR = 0;
}

static void init_one_axis_timer(int i)
{
	MotorStructure *M = &Motors[i];

	if (M->Timer.TIMx == 0)
		return;
	if (M->MODE == PulseCounter)
		init_pulse_counter_axis(i);
	else
		init_drive_axis(i);
}

static uint32_t lptim2_hi;     /* high 16 bits: each LPTIM2 ARR overflow */
static uint32_t lptim2_target; /* TIM1_CH2 edges = majorPulses * K */

static uint32_t lptim2_cnt(void)
{
	uint32_t a;
	uint32_t b;

	do {
		a = LPTIM2->CNT;
		b = LPTIM2->CNT;
	} while (a != b);
	return a & 0xFFFFu;
}

static uint32_t lptim2_total(void)
{
	uint32_t h1;
	uint32_t h2;
	uint32_t c;

	do {
		h1 = lptim2_hi;
		c = lptim2_cnt();
		h2 = lptim2_hi;
	} while (h1 != h2);
	return (h1 << 16) + c;
}

static void lptim2_wait_arrok(void)
{
	uint32_t n;

	for (n = 0; n < 10000u; n++)
	{
		if (LPTIM2->ISR & LPTIM_ISR_ARROK)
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
	uint32_t a;
	uint32_t b;

	do {
		a = LPTIM1->CNT;
		b = LPTIM1->CNT;
	} while (a != b);
	return a & 0xFFFFu;
}

/* Axis 1 (G-code X / TIM15 PE5) shadow: IN1=PD12 STEP, sign from X DIR. ENC off (DIR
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

void AxisZeroPosition(int axis)
{
	MotorStructure *M;

	if ((axis < 0) || (axis >= (int)MAX_NUMBER_OF_MOTORS))
		return;
	M = &Motors[axis];
	M->POSITION = 0;
	M->PULSES_TO_GO = 0;
	M->PULSES_IN_MOVE = 0;
	M->LastReportedPosition = 0;
	M->Q_POSITION = 0;
	M->Q_LastRequestedPositionInUnits = 0.0f;
	MoveTargetPos[axis] = 0;
	M->HasBeenHomed = TRUE;
	if (axis == (int)M_X)
		lptim1_arm_zero();
	if (M->MODE == PulseCounter)
		pulse_counter_hw_zero(axis);
}

static void init_lptim2_counter(void)
{
	RCC->APB4ENR |= RCC_APB4ENR_LPTIM2EN;
	(void)RCC->APB4ENR;
	pinInit(PIN_LPTIM2_IN1_PB10);
	pinInit(PIN_LPTIM2_IN2_PD11);
	LPTIM2->CR = 0;
	LPTIM2->IER = 0;
	LPTIM2->CFGR = LPTIM_CFGR_CKSEL; /* external clock = IN1 PB10 */
	LPTIM2->CFGR2 = 0; /* IN1/IN2 = GPIO */
	LPTIM2->ICR = 0x7Fu;
	lptim2_hi = 0;
	lptim2_target = 0;
	NVIC_SetPriority(LPTIM2_IRQn, 4u);
	NVIC_EnableIRQ(LPTIM2_IRQn);
}

/*
 * LPTIM2 counts TIM1_CH2 edges on PB10 (PRESC /1). Target = majorPulses * K.
 * Display / software major steps = total / K.
 */
static int arm_lptim2_major_counter(void)
{
	uint32_t pulses;
	uint32_t k;
	uint32_t target;

	pulses = MovePlan.majorPulses;
	if (pulses == 0u)
		return 0;
	k = MovePlan.ticksPerMajorPulse;
	if (k == 0u)
		k = TIM1_TICKS_PER_MAJOR;
	target = pulses * k;
	lptim2_target = target;
	lptim2_hi = 0;

	LPTIM2->CR = 0;
	LPTIM2->IER = 0;
	LPTIM2->ICR = 0x7Fu;
	LPTIM2->CFGR = LPTIM_CFGR_CKSEL;
	LPTIM2->CFGR2 = 0;
	LPTIM2->CR = LPTIM_CR_ENABLE;
	LPTIM2->ICR = LPTIM_ICR_ARROKCF | LPTIM_ICR_CMPOKCF;
	if (target <= 65535u)
		LPTIM2->ARR = target;
	else
		LPTIM2->ARR = 0xFFFFu;
	lptim2_wait_arrok();
	LPTIM2->CR |= LPTIM_CR_COUNTRST;
	MovePlan.pulsesLeft = 0;
	LPTIM2->ICR = LPTIM_ICR_ARRMCF | LPTIM_ICR_CMPMCF;
	LPTIM2->IER = LPTIM_IER_ARRMIE;
	if (target <= 65535u)
		LPTIM2->CR = LPTIM_CR_ENABLE | (1u << 1); /* SNGSTRT */
	else
		LPTIM2->CR = LPTIM_CR_ENABLE | LPTIM_CR_CNTSTRT;
	return 1;
}

void SetTim1SyncRole(int slave)
{
	/* One net: PE11 -- PE7 -- PB10.
	   PE7 is TIM1_ETR (input only) on silicon — there is no TIM1 CHx on PE7.
	   Master: PE11 TIM1_CH2 PWM is the only driver. PE7 is GPIO floating so
	           AF push-pull ETR cannot fight PE11. LPTIM2 IN1 on PB10 hears PE11.
	   Slave:  PE7 AF ETR, PE11 Hi-Z. Reset mode + TS=ETRF. No ECE. */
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
	TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

void InitMotionTimers(void)
{
	int i;

#if defined(STM32H743xx)
	tim1ClkHz = 200000000u;
#else
	tim1ClkHz = 168000000u;
#endif
	rcc_enable_tim(TIM1);
	SetTim1SyncRole(TIM1_SYNC_MASTER);

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		init_one_axis_timer(i);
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
			Motors[i].Timer.TIMx->CR1 = TIM_CR1_CEN;
		}
	}

	movePhase = MOVE_IDLE;
}

static void motion_stop(void)
{
	int i;

	TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN;
	{
		uint32_t k = MovePlan.ticksPerMajorPulse;
		if (k == 0u)
			k = TIM1_TICKS_PER_MAJOR;
		Lptim2Cnt = lptim2_total() / k;
	}
	LPTIM2->IER = 0;
	LPTIM2->CR = 0;
	MovePlan.pulsesLeft = 0;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if (Motors[i].PULSES_IN_MOVE > 0)
			Motors[i].POSITION = MoveTargetPos[i];
		Motors[i].PULSES_TO_GO = 0;
		if ((Motors[i].Timer.TIMx != 0) &&
			(Motors[i].MODE != PulseCounter))
		{
			axis_ch1_mode(Motors[i].Timer.TIMx, 4u, 0);
			Motors[i].Timer.TIMx->CR1 &= (uint16_t)~TIM_CR1_CEN;
		}
		pulseTickResid[i] = 0;
	}
	trgoTickResid = 0;
	movePhase = MOVE_IDLE;
}

void LPTIM2_IRQHandler(void)
{
	if ((LPTIM2->ISR & LPTIM_ISR_ARRM) == 0)
		return;
	LPTIM2->ICR = LPTIM_ICR_ARRMCF;
	if (movePhase == MOVE_IDLE)
		return;
	if (lptim2_target <= 65535u)
	{
		motion_stop();
		return;
	}
	lptim2_hi++;
	if (lptim2_total() >= lptim2_target)
		motion_stop();
}

static uint32_t psc_from_v(float Vpath, float D, uint32_t pulsesMajor, uint32_t k)
{
	float pps;
	float trgo;
	uint32_t psc;

	if ((Vpath <= 0.0f) || (D <= 0.0f) || (pulsesMajor == 0u) || (k == 0u))
		return 65535u;
	pps = ((float)pulsesMajor * Vpath) / D;
	if (pps < 1.0f)
		pps = 1.0f;
	trgo = pps * (float)k;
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

static void load_slave_for_move(int i)
{
	MotorStructure *M = &Motors[i];
	uint32_t ticks;

	if ((M->MODE != MtrDriver) || (M->Timer.TIMx == 0) || (M->PULSES_IN_MOVE <= 0))
		return;
	set_dir_gpio(M);
	ticks = M->CurrentMasterTicks;
	if (ticks == 0u)
		ticks = M->MasterTicksPerStep;
	if (ticks == 0u)
		ticks = 1u;
	M->Timer.TIMx->PSC = axisUsesItr0[i] ? 0u : M->Timer.TIMx->PSC;
	M->Timer.TIMx->ARR = ticks - 1u;
	M->Timer.TIMx->CCR1 = (ticks > 1u) ? (ticks / 2u) : 1u;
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
	/* CEN after TIM5 is armed so the first step is counted. */
}

void CalculateMoveTiming(float Vpath)
{
	int i;
	int major;
	float D;
	float d;
	float vmin;
	uint32_t k;

	major = MovePlan.majorAxis;
	if ((major < 0) || (MovePlan.majorPulses == 0u))
		return;

	D = 0.0f;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		d = MovePlan.deltaUnits[i];
		D += d * d;
	}
	if (D <= 0.0f)
		return;
	D = fsqrt(D);
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if (D > 0.0f)
			Motors[i].unitVector = MovePlan.deltaUnits[i] / D;
		else
			Motors[i].unitVector = 0.0f;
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

	k = MovePlan.ticksPerMajorPulse;
	if (k == 0u)
		k = TIM1_OVERSAMPLE_MIN;
	MovePlan.pathD = D;
	MovePlan.pathV = Vpath;
	MovePlan.pscCruise = psc_from_v(Vpath, D, MovePlan.majorPulses, k);
	MovePlan.pscStart = psc_from_v(vmin, D, MovePlan.majorPulses, k);
	if (MovePlan.pscStart < MovePlan.pscCruise)
		MovePlan.pscStart = MovePlan.pscCruise;
	build_vel_lut(MovePlan.pscStart, MovePlan.pscCruise);
	moveVStart = vmin;
	moveVCruise = Vpath;
	moveAccel = Motors[major].AccelerationConstant;
	if (moveAccel <= 0.0f)
		moveAccel = 500.0f;
	MovePlan.pathAccel = moveAccel;
}

void StartCoordinatedMove(float Vpath)
{
	int i;

	if (movePhase != MOVE_IDLE)
		return;
	CalculateMoveTiming(Vpath);
	if ((MovePlan.majorAxis < 0) || (MovePlan.majorPulses == 0u))
		return;

	lutIdx = 0;
	MovePlan.decelStartCount = 0;
	trgoTickResid = 0;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		pulseTickResid[i] = 0;
	ditherLastMajor = 0;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		axisTickAcc[i] = 0;
		axisPulsesIssued[i] = 0;
	}

	TIM1->CR1 &= (uint16_t)~TIM_CR1_CEN;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if (Motors[i].PULSES_IN_MOVE > 0)
			MoveTargetPos[i] = Motors[i].POSITION +
				Motors[i].DIRECTION * Motors[i].PULSES_IN_MOVE;
		else
			MoveTargetPos[i] = Motors[i].POSITION;
	}
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		load_slave_for_move(i);
	pulse_counter_apply_dir();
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
			Motors[i].Timer.TIMx->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
	}

	movePhase = MOVE_ACCEL;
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
		if ((LPTIM2->CR & LPTIM_CR_ENABLE) == 0)
			remain = 0;
		else
		{
			ticks = lptim2_total();
			done = ticks / k;
			if (done > majorPulses)
				done = majorPulses;
			remain = majorPulses - done;
		}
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

void MotionService_1kHz(void)
{
	uint32_t done;
	uint32_t remain;
	float vspan;
	float di;
	uint32_t step;
	int i;
	int any;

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
		Pa5Pin = pinRead(PIN_AXIS3_STEP_PA5);
	}
	if ((LPTIM2->CR & LPTIM_CR_ENABLE) != 0)
	{
		uint32_t k = MovePlan.ticksPerMajorPulse;
		if (k == 0u)
			k = TIM1_TICKS_PER_MAJOR;
		Lptim2Cnt = lptim2_total() / k;
	}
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
	if (movePhase == MOVE_IDLE)
		return;

	account_pulses_1ms();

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

	if (DominantAxisPtr == 0)
		return;
	done = (uint32_t)(DominantAxisPtr->PULSES_IN_MOVE - DominantAxisPtr->PULSES_TO_GO);
	remain = (uint32_t)DominantAxisPtr->PULSES_TO_GO;

	vspan = moveVCruise - moveVStart;
	if (vspan < 0.01f)
		vspan = 0.01f;
	di = ((float)(VEL_LUT_N - 1u) * moveAccel * 0.001f) / vspan;
	step = (uint32_t)(di + 0.5f);
	if (step == 0u)
		step = 1u;

	if (movePhase == MOVE_ACCEL)
	{
		if (remain <= done)
		{
			movePhase = MOVE_DECEL;
		}
		else
		{
			lutIdx += step;
			if (lutIdx >= (VEL_LUT_N - 1u))
			{
				lutIdx = VEL_LUT_N - 1u;
				MovePlan.decelStartCount = done;
				movePhase = MOVE_CRUISE;
			}
		}
	}
	if (movePhase == MOVE_CRUISE)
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
	}

	apply_tim1_psc(velLutPsc[lutIdx]);
	ApplyMovePeriodDither();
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
		Motors[i].AxisType = LINEAR;
		Motors[i].MotorInstalled = TRUE;
		Motors[i].DIRECTION = 1;
		Motors[i].PulsesPerUnit = 100.0f;
		Motors[i].UnitsPerPulse = 1.0f / 100.0f;
		Motors[i].MaximumTravelInUnits = 300.0f;
		Motors[i].RatesInUPS[AXIS_MIN] = 0.1f;
		Motors[i].RatesInUPS[AXIS_MAX] = 500.0f;
		Motors[i].RatesInUPS[NO_RAMP] = 5.0f;
		Motors[i].RatesInUPS[RAPID] = 100.0f;
		Motors[i].RatesInUPS[HOMING] = 25.0f;
		Motors[i].RatesInUPS[REHOMING] = 10.0f;
		Motors[i].RatesInUPS[JOG_NO_RAMP] = 5.0f;
		Motors[i].RatesInUPS[JOGGING] = 25.0f;
		Motors[i].AccelerationConstant = 500.0f;
		UpdateAxisLimitAndRates(&Motors[i]);
		_movingAxesPtrs[i] = 0;
	}

	BindMotorTimers();
	InitMotionTimers();
	motionQ_init();
}
