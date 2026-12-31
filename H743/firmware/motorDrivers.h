#pragma once
#ifndef Motordriver_HEADER
#define Motordriver_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    motorDrivers.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: ROBO25 MotorStructure, motionQ, and motor API. Motion bodies
//          fill in as timers and CAN are ported.
//
////////////////////////////////////////////////////////////////////////////////

#include <stdint.h>
#include "PinOut.h"

/* CPU role. CONTROL = this project's motion generator (default).
   MONITOR = 743 STEP/DIR 1:1 onto TIM CH1/CH2. Extclk-1 falling CH1.
   407 B = TIM1 PE9/PE11. X TIM5, Y TIM8, Z TIM3, A TIM2, C TIM4.
   PE5/PE6 are inputs on 407 (743 B TIM15). */
#define MOTION_ROLE_CONTROL  0
#define MOTION_ROLE_MONITOR  1
#ifndef MOTION_ROLE
#define MOTION_ROLE          MOTION_ROLE_CONTROL
#endif

#define SIZE_OF_MOTION_QUEUE     30
#define NUM_HEAD_OFFSETS         60
#define NUM_FIXTURE_OFFSETS      16
#define MAX_NUM_CAN_MOTORS_PER_AXIS 4
#define INVALID_ARG_VALUE        ((float)-999999)
#define MICRONS_TO_MM            0.001f
#define DEFAULT_MIN_ACCELERATION_CONSTANT 0.1f
#define M208_ACCEL_MIN_UPS2               100.0f
#define M208_ACCEL_MAX_UPS2               1000.0f
#define JOG_MAXIMUM_VALUE_IN_MICRONS 10000.0f
#define JOG_DEFAULT_VALUE_IN_MICRONS 20.0f
#define JOG_MINIMUM_CHANGE_OF_DIRECTION_DELAY_MS 100
#define JOG_MAXIMUM_CHANGE_OF_DIRECTION_DELAY_MS 5000
#define JOG_DEFAULT_CHANGE_OF_DIRECTION_DELAY_MS 500
#define JOG_OFF_MODE_GUI         0
#define JOG_OFF_MODE_FILAMENT    1
#define JOG_OFF_MODE_FILAMENT_DEVICE 16
#define MOTIONQ_FIRST_ENTRY_AGE_TIME_MS 50
#define MOTIONQ_WAIT_FOR_MOTOR_EN_TIME_MS 500
#define MOTIONQ_ENTIRES_TO_START_PROCESSING 4
/* TIM1 TRGO ticks per major-axis step. Was 2; 100x gives 200 so slave T/T+1 is fine. */
#define TIM1_TICKS_PER_MAJOR          200u
#define MASTER_TICKS_PER_MAJOR_PULSE  TIM1_TICKS_PER_MAJOR
#define TIM1_OVERSAMPLE_MIN           10u
#define TIM1_OVERSAMPLE_MAX           100u
/* Max TIM1 TRGO (PE11). K is chosen so major PPS * K stays at or under this. */
#define TIM1_TRGO_CRUISE_HZ           10000000u

typedef enum {
	FAIL = 0,
	PASS = 1
} passFail_t;

typedef enum {
	FLUSH_THEN_ABORT = 0,
	FLUSH_THEN_CONTINUE = 1
} flushAction_t;

typedef enum {
	M_X = 0,
	M_Y = 1,
	M_Z = 2,
	M_A = 3,
	M_B = 4,
	M_C = 5,
	MAX_NUMBER_OF_MOTORS
} motorIndex_t;

typedef enum {
	LATHE_MODE_OFF = 0,
	LATHE_MODE_ON  = 1
} latheMode_t;

typedef enum {
	AXIS_MIN    = 0,
	AXIS_MAX    = 1,
	NO_RAMP     = 2,
	RAPID       = 3,
	HOMING      = 4,
	REHOMING    = 5,
	JOG_NO_RAMP = 6,
	JOGGING     = 7,
	NUM_RATES
} rate_t;

typedef enum {
	LINEAR = 0,
	ROTARY
} axis_t;

typedef enum {
	NO  = 0,
	YES = 1
} yes_no_t;

typedef enum {
	HOME_TOWARD_ZERO = 0,
	HOME_AWAY_FROM_ZERO = 1
} homingDirection_t;

typedef enum {
	DIRECTION_FORWARD = 0,
	DIRECTION_REVERSE = 1
} direction_t;

typedef enum {
	ACTIVE_HIGH = 0,
	ACTIVE_LOW  = 1
} polarity_t;

typedef enum {
	SENSOR_OPEN    = 0,
	SENSOR_TRIPPED = 1
} sensorState_t;

typedef enum {
	SENSOR_INDEX_NONE = 0,
	SENSOR_INDEX_FAULT,
	SENSOR_INDEX_LIMIT1,
	SENSOR_INDEX_LIMIT2,
	SENSOR_INDEX_START,
	SENSOR_INDEX_EMO,
	SENSOR_INDEX_HOME,
	SENSOR_INDEX_ABSEL
} sensorIndex_t;

typedef enum {
	IGNORE_E_VALUES   = 0,
	USE_E_VALUES      = 1,
	INVALID_E_CONTROL = 2
} E_control_t;

typedef struct {
	sensorIndex_t   SensorIndex;
	uint32_t        Bit;
	GPIO_TypeDef    *gpioPort;
	uint32_t        gpioMask;
	char            Name[8];
	polarity_t      Polarity;
	int             NumDebounceMaskBits;
	uint32_t        DebounceMask;
	sensorState_t   State;
	uint32_t        History;
	boolean         Enabled;
	boolean         ErrorMessageSent;
	boolean         StateChangeDetected;
	boolean         TransientDetected;
} sensorStruct;

typedef struct {
	uint32_t        Bit;
	GPIO_TypeDef    *gpioPort;
	uint32_t        gpioMask;
	polarity_t      Polarity;
} controlBitStruct;

typedef struct {
	uint32_t        Bit;
	GPIO_TypeDef    *gpioPort;
	uint32_t        gpioMask;
	yes_no_t        InvertDefault;
} directionBitStruct;

typedef struct {
	byte canAddress;
	boolean selfHomingInProgress;
	boolean selfHomed;
} canMotorState_t;

/* CH1 = STEP (or encoder A). CH2 = DIR (or encoder B).
   DRIVE:  timer outputs step/dir to a motor driver connector.
   MONITOR: same pins as inputs; jumper from a DRIVE connector to count
            actual position (hardware up/down except Axis 5 B TIM15). */
typedef enum {
	AXIS_TIMER_DRIVE   = 0,
	AXIS_TIMER_MONITOR = 1
} axisTimerRole_t;

/* Axis MODE: drive a motor, or count STEP/DIR from another axis. */
typedef enum {
	MtrDriver = 0,
	PulseCounter = 1
} axisMode_t;

typedef struct {
	axisTimerRole_t Role;
	boolean         CountUpOnly;
	TIM_TypeDef    *TIMx;
	pinType         Ch1;
	pinType         Ch2;
	pinType         Home1;
	pinType         Home2;
} MotorTimerHw_t;

typedef struct MotorStructure MotorStructure;

typedef struct MotorStructure {
	uint32_t Axis;
	uint32_t GCodeArgOffset;
	axis_t AxisType;
	char AxisLabel;
	boolean canMotor;
	int32_t maxCanMotors;
	boolean axisSelfHomingInProgress;
	canMotorState_t canMotors[MAX_NUM_CAN_MOTORS_PER_AXIS];
	boolean MotorInstalled;
	int32_t MODE; /* MtrDriver=0, PulseCounter=1 */
	int32_t DriveMode; /* M212: 0=Stepper STEP+DIR, 1=Servo PWM on DIR */
	float ServoZeroUs; /* M216 while servo: PWM microseconds at 0 degrees */
	uint8_t ServoScaleValid; /* 1 after M92 while servo: PulsesPerUnit is µs/deg */
	boolean SendStepViaCanbus;
	boolean SubstituteAxisArgWithArgE;
	int32_t POSITION;
	int32_t DIRECTION;
	int32_t PULSES_TO_GO;
	int32_t PULSES_IN_MOVE;
	float RatesInUPS[NUM_RATES];
	int32_t LastReportedPosition;
	float Q_LastRequestedPositionInUnits;
	int32_t Q_POSITION;
	int32_t TouchPosition;
	float startVelocity;
	float cruiseVelocity;
	float cruiseVelocitySquared;
	float endVelocity;
	float currentVelocity;
	int32_t AccelerationPulses;
	int32_t DecelerationPulses;
	float AccelerationScaled;
	float AccelerationScaledTimes2;
	float MotionRateInSPP;
	float unitVector;
	float scaleDegreesToMm;
	float Dominant2AxisPulseRatio;
	float AxisFirstPulseOffset;
	boolean PulsePending;
	float RotaryOffset[MAX_NUMBER_OF_MOTORS];
	int32_t unprimePulseToGo;
	int32_t residualUnprimeTime;
	float AccelerationConstant;
	float AbortDecelerationRate;
	float JogAccelerationConstant;
	float JogIncrement;
	int32_t JogPauseTimeMs;
	struct {
		unsigned JOG_NO_RAMP : 1;
		unsigned JOGGING : 1;
		unsigned ACCEL : 1;
	} joggingRatesSet;
	float PulsesPerUnit;
	float UnitsPerPulse;
	int32_t PulsesPerRevolution;
	float MaximumTravelInUnits;
	int MaximumTravelInPulses;
	float AbortTravelScaling;
	float MinimumAbortTravelInUnits;
	float MaximumAbortTravelInUnits;
	int32_t MinimumAbortTravelInPulses;
	int32_t MaximumAbortTravelInPulses;
	float AbortAbsolutePosition;
	float AbortRelativePosition;
	float G92Offset;
	float FixtureOffsets[NUM_FIXTURE_OFFSETS];
	float HeadOffsets[NUM_HEAD_OFFSETS];
	boolean SearchingForHomeSensor;
	homingDirection_t HomingDirection;
	float HomeDestinationInUnits; /* M216: G28 POSITION and G90 joint add */
	float SoftMinWorkUnits; /* M247: lowest joint angle (work units). Off while Max <= Min */
	float SoftMaxWorkUnits; /* M248: highest joint angle (work units) */
	int32_t HomeDestinationInPulses;
	int32_t HomeHysteresisInPulses;
	float HomeHysteresisInUnits;
	float HomePopOffDistanceInUnits;     /* M233: off the coarse sensor */
	float FineHomePopOffDistanceInUnits; /* M234: off the fine sensor */
	boolean FineHomeInstalled;           /* M235: 1 = coarse and fine sensor, 0 = coarse only */
	boolean HasBeenHomed;
	boolean HasBeenHomed_BlockedMsgSent;
	boolean HomingFailed;
	boolean autoReportPosition;
	boolean reportPositionWithStatus;
	latheMode_t latheMode;
	float latheAccelPer10ms;
	float latheTargetSpeedPPS;
	float latheCurrSpeedPPS;
	sensorStruct HomeSense;      /* coarse home, Home1 pin; M93 0=act LOW 1=act HIGH 2=ignore */
	sensorStruct FineHomeSense;  /* fine home, Home2 pin; M98 same encoding */
	sensorStruct FaultSense;
	sensorStruct Limit1Sense;
	sensorStruct Limit2Sense;
	controlBitStruct Enable;
	controlBitStruct Step;
	directionBitStruct Direction;
	MotorTimerHw_t Timer;
	TIM_TypeDef *TimerBase;
	float TimerFreq;
	uint32_t TimerPSC;
	uint32_t TimerARR;
	uint32_t MasterTicksPerStep;
	uint32_t MasterTicksPerStepPlus1;
	uint32_t Plus1StepCount;
	uint32_t CurrentMasterTicks;
	int32_t  DitherAcc;
} MotorStructure;

typedef struct {
	int      majorAxis;           /* Motors[] index of the axis with the most STEPs */
	uint32_t majorPulses;         /* STEPs this move on that axis = |delta| * PPU (M92) */
	uint32_t ticksPerMajorPulse;  /* k: TIM1 PWM pulses per one major STEP (ARR=k-1). Not PPU. Not TIM1 PSC. */
	uint32_t totalMasterTicks;    /* majorPulses * k */
	uint32_t decelStartCount;     /* major STEPs done when accel hit cruise; decel when remain <= this */
	uint32_t movingMask;
	float    pathD;
	float    pathV;
	float    pathAccel;
	uint32_t pscStart;            /* TIM1->PSC at vmin (slow); LUT[0] */
	uint32_t pscCruise;           /* TIM1->PSC at Vpath (fast); LUT[N-1] */
	uint32_t pulsesLeft; /* live copy of TIM5->CNT (major remaining) */
	float    deltaUnits[MAX_NUMBER_OF_MOTORS];
} MovePlan_t;

#define AxisIsMoving(axisPtr)   ((axisPtr)->PULSES_TO_GO)
#define motionQ_empty()         (motionQ.validEntries == 0)
#define motionQ_notEmpty()      (motionQ.validEntries != 0)
#define motionQ_full()          (motionQ.validEntries == SIZE_OF_MOTION_QUEUE)
#define motionQ_notFull()       (motionQ.validEntries < SIZE_OF_MOTION_QUEUE)
#define motionQ_numEntries()    (motionQ.validEntries)

typedef struct {
	float CentripetalAccelRadius;
	float DraftModeTolerance;
} MachineLimitsStruct;

typedef struct {
	uint32_t TimerPSC;
	uint32_t TimerARR;
	float TimerFreq;
	TIM_TypeDef *TimerBase;
} DominantStruct;

typedef struct {
	uint32_t TimerPSC;
	uint32_t TimerARR;
	float TimerFreq;
	TIM_TypeDef *TimerBase;
	int pulsesToGo;
	MotorStructure *M;
	float jogValueInUnits;
} jogZStruct;

typedef struct {
	int             Hz;
	boolean         enabled;
	boolean         firstMove;
	boolean         reloadTimerControls;
	int             dirChangePauseTimeMs;
	int             ignoreInputsCountdownTimer;
	direction_t     direction;
	int             axisIndex;
	float           minRate;
	float           maxRate;
	float           acceleration;
	MotorStructure  *M;
} joggingStruct;

typedef struct {
	boolean         enabled;
	boolean         reverseDefaultDirection;
	int             axisIndex;
	float           incrAmount;
	int             offMode;
} ABjoggingStruct;

typedef struct MotionEntryStruct {
	int lineNumber;
	int cmdQueIndex;
	struct {
		unsigned needToPrimeBeforeMove   : 1;
		unsigned needToUnprimeAfterMove  : 1;
		unsigned needToUnprimeDuringMove : 1;
		unsigned unprimeIssued           : 1;
		unsigned hadAnE                  : 1;
		unsigned homingMove              : 1;
		unsigned rasterMove              : 1;
		unsigned dominantAxis            : 3;
		unsigned inMotion                : 1;
		unsigned lastInSequence          : 1;
		unsigned needToPuffBeforeMove    : 1;
		unsigned pauseAfterThisMove      : 1;
		unsigned abortAfterThisMove      : 1;
		unsigned hasDeferredCommands     : 1;
	} flags;
	int8_t direction[MAX_NUMBER_OF_MOTORS];
	int32_t PULSES_TO_GO[MAX_NUMBER_OF_MOTORS];
	float unitVector[MAX_NUMBER_OF_MOTORS];
	float requestedFeedrate;
	float moveTime;
	float perfectMoveTime;
	float distance;
	float speed;
	float startSpeed;
	float startSpeedLimit;
	float noRampSpeed;
	float acceleration;
	float scaleDegreesToMm;
	float flowOverridePct;
	float flowCrossSectionTimesPPU;
	int32_t flowPulses;
	E_control_t extrusionControl;
	int index;
	struct MotionEntryStruct *next;
	struct MotionEntryStruct *prev;
} motionEntryStruct;

typedef struct {
	int validEntries;
	int countdownDelayToExecuteMove;
	motionEntryStruct entries[SIZE_OF_MOTION_QUEUE];
	motionEntryStruct *oldest;
	motionEntryStruct *newest;
	motionEntryStruct *planned;
} motionQStruct;

extern MotorStructure Motors[MAX_NUMBER_OF_MOTORS];
extern motionQStruct motionQ;
extern boolean _IncrementalMove;
extern boolean _IncrementalEMove;
extern float _TargetFeedRateInUPS; /* modal F, units/s */
extern float _CurrentRequestedFeedrateInMmPerSec;
extern float _ActualVectorRateInMmPerSec;
extern int FirstAxisMotor;
extern int LastAxisMotor;
extern MotorStructure *FirstAxisMotorPtr;
extern MotorStructure *LastAxisMotorPtr;
extern MotorStructure *DominantAxisPtr;
extern MotorStructure *_movingAxesPtrs[MAX_NUMBER_OF_MOTORS];
extern MovePlan_t MovePlan;
extern int _numMovingAxes;
extern MachineLimitsStruct _MachineLimits;
extern float _LastExtrusionRate;
extern DominantStruct _Dominant;
extern jogZStruct _jogZ;
extern joggingStruct _jogging;
extern ABjoggingStruct _ABjogging;
extern int LivePositionTracking; /* M780 S1: >PO: on change, else 10 s */
extern int PositionReportForceAll; /* 1 = next tick report all axes */

char getAxisLabel(int axisIndex);
float ClampToMachineLimitsInPulsesPerSec(float);
float ClampToAxisLimitsInUPS(MotorStructure *, float);
void UpdateAxisLimitAndRates(MotorStructure *);
void UpdateAxisTravelLimits(MotorStructure *);
float AxisClampTargetUnits(int axis, float target);
float AxisWorkShift(int axis); /* SumOfAllMotorOffsets */
float AxisWorkUnits(int axis); /* pulses/PPU + Sum */
void AxisSelectWorkSys(int g54to59); /* G53=0, G54=1 … */
int AxisFixtureIndex(void);
void EnableAllMotionMotors(void);
void DisableAllMotionMotors(void);
void cleanupAfterAbortFinishes(void);
void motionQ_pauseMotionWhenSafe(void);
void motionQ_abortMotionWhenSafe(flushAction_t);
boolean NoAxisIsMoving(void);
boolean AnyPotentialMotion(void);
void ClearAllMotorG92Offset(void);
void ClearMotorFixtureOffsets(MotorStructure *);
void ClearAllMotorFixtureOffsets(void);
void ClearMotorHeadOffsets(MotorStructure *);
void ClearAllMotorHeadOffsets(void);
float SumOfAllMotorOffsets(MotorStructure *);
void ResetAllMotionOffsetIndices(void);
void DisableMotionTimers(void);
#define STOP_ALL_TIMERS() DisableMotionTimers()
void loadDominantTimer(void);
void BindMotorTimers(void);
int MotionIsMonitor(void); /* 1 = MOTION_ROLE_MONITOR */
extern const char MotionRoleName[];
int32_t MonitorReadCount(int axis); /* 32-bit STEP/DIR count */
void MonitorZeroCount(int axis); /* 407: CNT and overflow hi = 0 */
int MonitorTimerNumber(int axis); /* 1,2,3,4,5,8 */
void SetAxisTimerRole(MotorStructure *M, axisTimerRole_t role);
int32_t ReadAxisMonitorCount(MotorStructure *M);
passFail_t PrepareMoveFromDeltas(const float deltaUnits[MAX_NUMBER_OF_MOTORS]);
void CalculateMoveTiming(float Vpath);
void ApplyMovePeriodDither(void);
void InitMotionTimers(void);
void Axis456GpioPulseTest(void); /* 743: 100 GPIO pulses on PA5/PE5/PB6 */
#define TIM1_SYNC_MASTER  0
#define TIM1_SYNC_SLAVE   1
extern int Tim1IsSlave; /* 0 = PE11 drives net, 1 = PE11 Hi-Z, PE7 ETR */
extern int32_t Lptim1Cnt;  /* Axis 1 encoder pos (LPTIM1 IN1/IN2), unwrapped */
extern uint32_t Lptim2Cnt; /* LPTIM2->CNT hardware, 16-bit 0..65535 */
extern uint32_t Lptim2Maj; /* unwrapped TIM1_CH2 edges / K (major steps) */
extern uint32_t Axis1DirPin; /* X DIR PE6, refreshed 1 kHz */
extern uint32_t Tim2Raw;   /* TIM2->CNT hardware pulse count */
extern uint32_t Tim2Smcr;
extern uint32_t Tim15Smcr;
extern uint32_t Tim4Smcr;
extern uint32_t Pa5Pin;    /* GPIOA IDR PA5 Axis 4 A STEP */
extern uint32_t Pe5Pin;    /* GPIOE IDR PE5 Axis 5 B STEP */
extern uint32_t Pb6Pin;    /* GPIOB IDR PB6 Axis 6 C STEP */
extern uint32_t Tim4Cnt;   /* TIM4->CNT, intra-step PWM count not pulse count */
extern uint32_t DiagMptg;
extern int32_t MoveTargetPos[MAX_NUMBER_OF_MOTORS];
void SetTim1SyncRole(int slave);
int AxisApplyDriveMode(MotorStructure *motor); /* 1 = timer updated, 0 = deferred */
void MonitorApplyDriveMask(uint8_t mask); /* 407: bit set = measure DIR pulse width */
int MonitorPwmActive(int axis); /* 1 when that 407 timer is capturing DIR */
int32_t MonitorReadPwmUs(int axis); /* last high time in 400..3000 µs, else 0 */
uint16_t MonitorPwmRawHigh(int axis); /* last edge delta, before the range gate */
uint16_t MonitorPwmRawPeriod(int axis);
void AxisZeroPosition(int axis);
void MotionUseJogAccel(int on); /* 1: accel/decel = half of M208 */
void StartCoordinatedMove(float Vpath);
void ContinueCoordinatedMove(float Vpath); /* reload deltas; hold cruise, retune TIM1 */
#define APPEND_QUEUE_SIZE 16
int AppendQueueCount(void);
int AppendQueueHasRoom(void);
void AppendQueueFlush(void);
float AppendQueueEndUnits(int axis);
int AppendQueuePushCurrent(float Vpath, int forceCollinear);
int AppendQueuePushFromDeltas(const float deltaUnits[MAX_NUMBER_OF_MOTORS],
	float Vpath, int forceCollinear);
int AppendQueueHoldCruise(void);
int AppendIsrTrySplice(void); /* 1 = next slot loaded, TIM1 still running */
int AppendStartNextAsNewMove(void); /* corner: accel next queued G0, keep the rest */
void MotionLineG0Note(int appending, int seg, float tgtJ2, float tgtJ3,
	float dJ2, float dJ3); /* >LN: per joint G0 */
void MotionLineReport(const char *why); /* >LN: CORNER/STOP/DROP live vs target */
void MotionService_1kHz(void);
void MonitorApplyDir(void); /* 407: CH2 DIR high=up, low=down into CR1 DIR */
boolean MotionIsBusy(void);
boolean HomingIsBusy(void); /* G28 sequence; parser holds later G-code */
boolean MotionDriveIsBusy(void); /* TIM1/G28 only; not Cartesian cartRun */
void MotionAbortRapidDecel(void); /* 0x08: keep pos, DECEL to vmin, then stop */
void HomingBeginG28(void); /* G28: coarse-home canned sequence */
void HomeForget(int axis); /* POSITION was rewritten: next G28 may not trust it */
void HomeTroll_1kHz(void); /* watch home sensors while a seek/pop move runs */
void loadMotorTimer(MotorStructure *M);
void StartMove(void);
void setupLatheModeToRun(MotorStructure *, float, direction_t);
passFail_t ExecuteSingleAxisMove(MotorStructure *, float, float);
passFail_t ExecuteHomingMove(float);
boolean UpdateNextAccelerationFactor(MotorStructure *);
void CalculateTimerControls(MotorStructure *);
void SpeedControl(void);
void latheSpeedControl(void);
void ProcessMotion(MotorStructure *);
void InitializeMotorParameters(void);
void motionQ_init(void);
int motionQ_getCountdownDelayToExecuteMove(void);
void motionQ_setCountdownDelayToExecuteMove(int);
void motionQ_decrCountdownDelayToExecuteMove(void);
boolean motionQ_hasSpace(int);
boolean motionQ_almostFull(int);
passFail_t motionQ_addCommand(float, boolean);
void motionQ_primeComplete(void);
void motionQ_unprimeComplete(void);
void motionQ_reset(void);
void motionQ_update(void);
void motionQ_executeMove(void);
void motionQ_deleteCurrentMoveAndExecuteNextMove(void);
void JogMotor(MotorStructure *, float);
void joggingDeInit(void);
void joggingComplete(void);
void joggingAbort(char *);
void joggingCalculateTimerControls(void);
void joggingUpdatePulses(motorIndex_t, float);
void CalibrateZHomeSensors(void);

#endif
