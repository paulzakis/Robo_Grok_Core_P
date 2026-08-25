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

boolean _IncrementalMove  = FALSE;
boolean _IncrementalEMove = FALSE;
float _TargetFeedRateInMmPerSec = 5.0f;
float _CurrentRequestedFeedrateInMmPerSec = 5.0f;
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
		Motors[i].MotorInstalled = (boolean)(i <= (int)M_Z);
		Motors[i].DIRECTION = 1;
		Motors[i].PulsesPerUnit = 80.0f;
		Motors[i].UnitsPerPulse = 1.0f / 80.0f;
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

	motionQ_init();
}
