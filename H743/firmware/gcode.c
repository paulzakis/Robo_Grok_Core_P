////////////////////////////////////////////////////////////////////////////////
//
// File:    gcode.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: ROBO25 G-code handlers. Called from ProcessCommandQueue.
//          Motion/queue bodies are stubs until motors are ported.
//
////////////////////////////////////////////////////////////////////////////////

#include "gcode.h"
#include "motorDrivers.h"
#include "kinematics.h"

uint16_t IncrementalMove;

static volatile int dwellActive;
static volatile uint32_t dwellUntilMs;

static const uint32_t axisPresentBit[MAX_NUMBER_OF_MOTORS] = {
	GCODE_PRESENT_X, GCODE_PRESENT_Y, GCODE_PRESENT_Z,
	GCODE_PRESENT_A, GCODE_PRESENT_B, GCODE_PRESENT_C
};

static float axis_word(int i)
{
	switch (i)
	{
	case M_X: return WorkingCommand.X;
	case M_Y: return WorkingCommand.Y;
	case M_Z: return WorkingCommand.Z;
	case M_A: return WorkingCommand.A;
	case M_B: return WorkingCommand.B;
	case M_C: return WorkingCommand.C;
	default: return 0.0f;
	}
}

static void execute_linear_move(int useRapid)
{
	float delta[MAX_NUMBER_OF_MOTORS];
	float cur;
	float target;
	float V;
	int i;

	/* S1 this line (or M211 S1 with no S): world XYZ mm, IK to X Y Z joints.
	   S0 this line (or M211 S0): letters are joint angles (rotary deg). */
	{
		int useCart;

		useCart = CartMode;
		if (WorkingCommand.Present & GCODE_PRESENT_S)
			useCart = (WorkingCommand.S >= 0.5f) ? 1 : 0;
		if (useCart)
		{
			CartBeginLinear(useRapid);
			return;
		}
	}
	if (CartInterpIsBusy())
	{
		CartAbort(); /* M211 S0 / joint G0: drop leftover mm interp */
		if (CartInterpIsBusy())
			return;
	}

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		delta[i] = 0.0f;
		if (!Motors[i].MotorInstalled)
			continue;
		if (Motors[i].MODE != MtrDriver)
			continue;
		if ((WorkingCommand.Present & axisPresentBit[i]) == 0u)
			continue;
		cur = AppendQueueEndUnits(i); /* machine units: pulses/PPU, 0 at home */
		target = axis_word(i);
		if (_IncrementalMove)
			target = cur + target; /* G91: delta in units */
		else
			target = target - AxisWorkShift(i); /* G90 work → machine */
		if (Motors[i].DriveMode != 0)
		{
			/* Servo word is the angle. Stepper travel must not force it >= 0.
			   B and C are linear axes; -135 degrees is a legal servo command. */
			delta[i] = target - cur;
			continue;
		}
		/* Linear mill travel stays >= 0. Rotary machine may be negative. */
		if ((Motors[i].AxisType != ROTARY) && (target < 0.0f))
			target = 0.0f;
		target = AxisClampTargetUnits(i, target);
		delta[i] = target - cur;
	}

	{
		int seg = 0;
		int appending;
		if (WorkingCommand.Present & GCODE_PRESENT_Q)
			seg = (int)(WorkingCommand.Q + 0.5f);
		appending = MotionIsBusy() ? 1 : 0;
		MotionLineG0Note(appending, seg,
			AppendQueueEndUnits(M_Y) + delta[M_Y],
			AppendQueueEndUnits(M_Z) + delta[M_Z],
			delta[M_Y], delta[M_Z]);
	}

	if (WorkingCommand.Present & GCODE_PRESENT_F)
	{
		if (WorkingCommand.F > 0.0f)
			_TargetFeedRateInUPS = WorkingCommand.F;
	}
	if (useRapid && ((WorkingCommand.Present & GCODE_PRESENT_F) == 0u))
	{
		int maj;
		float best;
		float a;

		maj = -1;
		best = 0.0f;
		for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		{
			a = delta[i];
			if (a < 0.0f)
				a = -a;
			if (a > best)
			{
				best = a;
				maj = i;
			}
		}
		if (maj >= 0)
			V = Motors[maj].RatesInUPS[RAPID];
		else
			V = Motors[M_X].RatesInUPS[RAPID];
	}
	else
		V = _TargetFeedRateInUPS;
	if (V <= 0.0f)
		V = 100.0f;

	{
		int nJog;
		int axis;
		float mag;
		nJog = 0;
		for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
		{
			mag = delta[axis];
			if (mag < 0.0f)
				mag = -mag;
			if (mag > 0.0001f)
				nJog++;
		}
		MotionUseJogAccel(nJog == 1); /* single-axis jog: half M208 accel/decel */
	}

	if (MotionIsBusy() || (AppendQueueCount() > 0))
	{
		/* Queue G90 numbers only. Do not StartCoordinatedMove (that
		   flushed leftover >>Line chords and lost a >>Point issued
		   during the line). Target/Prepare wait until master pulses
		   of the current chord have been counted (LPTIM2 ARRM). */
		AppendQueuePushFromDeltas(delta, V, 1);
		MotionUseJogAccel(0);
		return;
	}
	if (PrepareMoveFromDeltas(delta) != PASS)
	{
		MotionUseJogAccel(0);
		return;
	}
	StartCoordinatedMove(V);
	MotionUseJogAccel(0);
}

void G_Code_G0(void) { execute_linear_move(1); }
void G_Code_G1(void) { execute_linear_move(0); }
void G_Code_G2(void) { (void)WorkingCommand; }
void G_Code_G3(void) { (void)WorkingCommand; }
int DwellIsBusy(void)
{
	return dwellActive;
}

void DwellAbort(void)
{
	dwellActive = 0;
}

static volatile int gcodePaused;

int GcodePauseIsBusy(void)
{
	return gcodePaused;
}

void GcodePauseBegin(void)
{
	gcodePaused = 1;
}

void GcodePauseClear(void)
{
	gcodePaused = 0;
	DwellAbort(); /* ROBO25 0x01 also ends a G4 wait */
}

void DwellPoll(void)
{
	if (!dwellActive)
		return;
	if ((int32_t)(milliseconds - dwellUntilMs) >= 0)
		dwellActive = 0;
}

void G_Code_G4(void)
{
	float dwellMs;
	float pMs;
	float sMs;

	if (dwellActive)
		return;
	pMs = 0.0f;
	sMs = 0.0f;
	if (WorkingCommand.Present & GCODE_PRESENT_P)
		pMs = WorkingCommand.P; /* milliseconds */
	if (WorkingCommand.Present & GCODE_PRESENT_S)
		sMs = WorkingCommand.S * 1000.0f; /* seconds */
	dwellMs = pMs + sMs;
	if (dwellMs < 0.0f)
		dwellMs = 0.0f;
	if (dwellMs > 3600000.0f)
		dwellMs = 3600000.0f;
	if (dwellMs < 0.5f)
		return;
	dwellUntilMs = milliseconds + (uint32_t)(dwellMs + 0.5f);
	dwellActive = 1;
}
void G_Code_G12(void) { (void)WorkingCommand; }
void G_Code_G13(void) { (void)WorkingCommand; }
void G_Code_G16(void) { (void)WorkingCommand; }
void G_Code_G17(void) { (void)WorkingCommand; }
void G_Code_G18(void) { (void)WorkingCommand; }
void G_Code_G19(void) { (void)WorkingCommand; }
void G_Code_G20(void) { (void)WorkingCommand; }
void G_Code_G21(void) { (void)WorkingCommand; }
void G_Code_G28(void)
{
	/* Coarse-home canned cycle. Each axis that finishes: pulses = 0,
	   407 CNT = 0, units = M216 + G54. G90 word is those units. */
	CartSetMode(0);
	HomingBeginG28();
}
void G_Code_G29(void) { (void)WorkingCommand; }
void G_Code_G38(void) { (void)WorkingCommand; }
static void capture_fixture_args(void)
{
	int axis;
	int idx;
	MotorStructure *M;

	idx = AxisFixtureIndex();
	if ((idx < 0) || (idx >= NUM_FIXTURE_OFFSETS))
		return;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		M = &Motors[axis];
		if (!motorArgPresent(M))
			continue;
		M->FixtureOffsets[idx] = getMotorArgInNativeUnits(M);
	}
}

void G_Code_G53(void) { AxisSelectWorkSys(53); }
void G_Code_G54(void) { AxisSelectWorkSys(54); capture_fixture_args(); }
void G_Code_G55(void) { AxisSelectWorkSys(55); capture_fixture_args(); }
void G_Code_G56(void) { AxisSelectWorkSys(56); capture_fixture_args(); }
void G_Code_G57(void) { AxisSelectWorkSys(57); capture_fixture_args(); }
void G_Code_G58(void) { AxisSelectWorkSys(58); capture_fixture_args(); }
void G_Code_G59(void) { AxisSelectWorkSys(59); capture_fixture_args(); }
void G_Code_G70(void) { (void)WorkingCommand; }
void G_Code_G71(void) { (void)WorkingCommand; }
void G_Code_G73(void) { (void)WorkingCommand; }
void G_Code_G74(void) { (void)WorkingCommand; }
void G_Code_G76(void) { (void)WorkingCommand; }
void G_Code_G77(void) { (void)WorkingCommand; }
void G_Code_G80(void) { (void)WorkingCommand; }
void G_Code_G81(void) { (void)WorkingCommand; }
void G_Code_G82(void) { (void)WorkingCommand; }
void G_Code_G83(void) { (void)WorkingCommand; }
void G_Code_G84(void) { (void)WorkingCommand; }
void G_Code_G85(void) { (void)WorkingCommand; }

boolean motorArgPresent(MotorStructure *M)
{
	return (boolean)(getMotorArg(M) != INVALID_ARG_VALUE);
}

float getMotorArg(MotorStructure *M)
{
	if (M == 0)
		return INVALID_ARG_VALUE;
	switch ((int)M->Axis)
	{
	case M_X: return (WorkingCommand.Present & GCODE_PRESENT_X) ? WorkingCommand.X : INVALID_ARG_VALUE;
	case M_Y: return (WorkingCommand.Present & GCODE_PRESENT_Y) ? WorkingCommand.Y : INVALID_ARG_VALUE;
	case M_Z: return (WorkingCommand.Present & GCODE_PRESENT_Z) ? WorkingCommand.Z : INVALID_ARG_VALUE;
	case M_A: return (WorkingCommand.Present & GCODE_PRESENT_A) ? WorkingCommand.A : INVALID_ARG_VALUE;
	case M_B: return (WorkingCommand.Present & GCODE_PRESENT_B) ? WorkingCommand.B : INVALID_ARG_VALUE;
	case M_C: return (WorkingCommand.Present & GCODE_PRESENT_C) ? WorkingCommand.C : INVALID_ARG_VALUE;
	default: return INVALID_ARG_VALUE;
	}
}

float getMotorArgInNativeUnits(MotorStructure *M)
{
	return getMotorArg(M);
}

void G_Code_G90(void)
{
	IncrementalMove = 0;
	_IncrementalMove = FALSE;
}

void G_Code_G91(void)
{
	IncrementalMove = 1u;
	_IncrementalMove = TRUE;
}

void G_Code_G92(void) { (void)WorkingCommand; }
void G_Code_G93(void) { (void)WorkingCommand; }
void G_Code_G214(void) { (void)WorkingCommand; }
void G_Code_G215(void) { (void)WorkingCommand; }
void G_Code_G702(boolean flipDir) { (void)flipDir; (void)WorkingCommand; }
void G_Code_G928(void)
{
	/* Present axes: set location to -arg (units), then G0 to 0.
	   Jog past logical 0, then pull back onto 0. */
	float delta[MAX_NUMBER_OF_MOTORS];
	float arg;
	float loc;
	float p;
	float V;
	float a;
	float best;
	int i;
	int maj;
	int any;

	if (MotionIsBusy())
		return;

	any = 0;
	best = 0.0f;
	maj = -1;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		delta[i] = 0.0f;
		if (!Motors[i].MotorInstalled)
			continue;
		if (Motors[i].MODE != MtrDriver)
			continue;
		if ((WorkingCommand.Present & axisPresentBit[i]) == 0u)
			continue;
		arg = axis_word(i);
		loc = -arg;
		p = loc * Motors[i].PulsesPerUnit;
		if (p >= 0.0f)
			Motors[i].POSITION = (int32_t)(p + 0.5f);
		else
			Motors[i].POSITION = (int32_t)(p - 0.5f);
		HomeForget(i);
		Motors[i].Q_LastRequestedPositionInUnits = loc;
		delta[i] = 0.0f - loc;
		any = 1;
		a = delta[i];
		if (a < 0.0f)
			a = -a;
		if (a > best)
		{
			best = a;
			maj = i;
		}
	}
	if (!any)
		return;
	if (maj >= 0)
		V = Motors[maj].RatesInUPS[RAPID];
	else
		V = Motors[M_X].RatesInUPS[RAPID];
	if (V <= 0.0f)
		V = 100.0f;
	if (PrepareMoveFromDeltas(delta) != PASS)
		return;
	StartCoordinatedMove(V);
}

void ProcessGcode(void)
{
	switch ((int)WorkingCommand.G)
	{
	case 0:   G_Code_G0(); break;
	case 1:   G_Code_G1(); break;
	case 2:   G_Code_G2(); break;
	case 3:   G_Code_G3(); break;
	case 4:   G_Code_G4(); break;
	case 12:  G_Code_G12(); break;
	case 13:  G_Code_G13(); break;
	case 16:  G_Code_G16(); break;
	case 17:  G_Code_G17(); break;
	case 18:  G_Code_G18(); break;
	case 19:  G_Code_G19(); break;
	case 20:  G_Code_G20(); break;
	case 21:  G_Code_G21(); break;
	case 28:  G_Code_G28(); break;
	case 29:  G_Code_G29(); break;
	case 38:  G_Code_G38(); break;
	case 53:  G_Code_G53(); break;
	case 54:  G_Code_G54(); break;
	case 55:  G_Code_G55(); break;
	case 56:  G_Code_G56(); break;
	case 57:  G_Code_G57(); break;
	case 58:  G_Code_G58(); break;
	case 59:  G_Code_G59(); break;
	case 70:  G_Code_G70(); break;
	case 71:  G_Code_G71(); break;
	case 73:  G_Code_G73(); break;
	case 74:  G_Code_G74(); break;
	case 76:  G_Code_G76(); break;
	case 77:  G_Code_G77(); break;
	case 80:  G_Code_G80(); break;
	case 81:  G_Code_G81(); break;
	case 82:  G_Code_G82(); break;
	case 83:  G_Code_G83(); break;
	case 84:  G_Code_G84(); break;
	case 85:  G_Code_G85(); break;
	case 90:  G_Code_G90(); break;
	case 91:  G_Code_G91(); break;
	case 92:  G_Code_G92(); break;
	case 93:  G_Code_G93(); break;
	case 214: G_Code_G214(); break;
	case 215: G_Code_G215(); break;
	case 702: G_Code_G702(FALSE); break;
	case 703: G_Code_G702(TRUE); break;
	case 928: G_Code_G928(); break;
	default:
		break;
	}
}
