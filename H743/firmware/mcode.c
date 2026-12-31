////////////////////////////////////////////////////////////////////////////////
//
// File:    mcode.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: ROBO25 M-code handlers. Called from ProcessCommandQueue.
//          Tool/motor bodies are stubs until those modules are ported.
//
////////////////////////////////////////////////////////////////////////////////

#include <stdio.h>
#include "mcode.h"
#include "gcode.h"
#include "motorDrivers.h"
#include "soap.h"
#include "kinematics.h"
#include "Serial.h"
#include "dfu_boot.h"
#include "canbus.h"

void M_Code_M0(void)
{
	/* Program pause after the current move. Resume with 0x01 (not 0x08 abort). */
	sendHostMsg("MC", "M0");
	GcodePauseBegin();
}
void M_Code_M1(void) { (void)WorkingCommand; }
void M_Code_M2(void) { (void)WorkingCommand; }
void M_Code_M3(void) { (void)WorkingCommand; }
void M_Code_M4(void) { (void)WorkingCommand; }
void M_Code_M5(void) { (void)WorkingCommand; }
void M_Code_M6(void) { (void)WorkingCommand; }
void M_Code_M7(void) { (void)WorkingCommand; }
void M_Code_M8(void) { (void)WorkingCommand; }
void M_Code_M9(void) { (void)WorkingCommand; }
void M_Code_M17(void) { (void)WorkingCommand; }
void M_Code_M18(void) { (void)WorkingCommand; }
void M_Code_M30(void) { (void)WorkingCommand; }
void M_Code_M41(void) { (void)WorkingCommand; }
void M_Code_M42(void) { (void)WorkingCommand; }
void M_Code_M44(void) { (void)WorkingCommand; }
void M_Code_M45(void) { (void)WorkingCommand; }
void M_Code_M73(void) { (void)WorkingCommand; }
void M_Code_M82(void) { (void)WorkingCommand; }
void M_Code_M83(void) { (void)WorkingCommand; }
void M_Code_M84(void) { (void)WorkingCommand; }
static int32_t mcode_round_pulses(float v)
{
	if (v < 0.0f)
		return (int32_t)(v - 0.5f);
	return (int32_t)(v + 0.5f);
}

static int mcode_sense_mode(float v)
{
	int n;

	n = mcode_round_pulses(v);
	if (n < 0)
		n = 0;
	if (n > 2)
		n = 2;
	return n;
}

/* 0=active LOW, 1=active HIGH, 2=ignore */
static void apply_home_sense(sensorStruct *s, int mode)
{
	if (s == 0)
		return;
	if (mode == 2)
	{
		s->Enabled = FALSE;
		return;
	}
	s->Enabled = TRUE;
	s->Polarity = (mode == 0) ? ACTIVE_LOW : ACTIVE_HIGH;
}

static void store_rate_ups(MotorStructure *M, rate_t rate, float ups)
{
	if (ups <= 0.0f)
		return;
	if (ups < M->RatesInUPS[AXIS_MIN])
		ups = M->RatesInUPS[AXIS_MIN];
	M->RatesInUPS[rate] = ups;
}

/* Apply the present X/Y/Z/A/B/C words of WorkingCommand to each axis. */
static void apply_axis_mcode(int code)
{
	MotorStructure *M;
	float v;
	int mode;

	if (MotionIsBusy())
		return;

	for (M = FirstAxisMotorPtr; M <= LastAxisMotorPtr; M++)
	{
		if (!motorArgPresent(M))
			continue;
		v = getMotorArgInNativeUnits(M);
		switch (code)
		{
		case 91: /* max travel in units */
			if (v < 0.0f)
				break;
			M->MaximumTravelInUnits = v;
			UpdateAxisLimitAndRates(M);
			break;
		case 92: /* stepper: pulses per unit. servo: microseconds per degree */
			if (v <= 0.0f)
				break;
			if (M->PulsesPerUnit != v)
				HomeForget((int)(M - Motors));
			M->PulsesPerUnit = v;
			M->ServoScaleValid = (M->DriveMode != 0) ? 1 : 0;
			UpdateAxisLimitAndRates(M);
			if (M->DriveMode != 0)
				break; /* µs/deg must not rescale the stepper home offset */
			if (M->PulsesPerUnit > 0.0f)
				M->HomeHysteresisInUnits = (float)M->HomeHysteresisInPulses / M->PulsesPerUnit;
			M->HomeDestinationInPulses = (int32_t)(M->HomeDestinationInUnits * M->PulsesPerUnit);
			break;
		case 93: /* coarse home sense: 0=act LOW, 1=act HIGH, 2=ignore */
			mode = mcode_sense_mode(v);
			apply_home_sense(&M->HomeSense, mode);
			break;
		case 94: /* DIR pin polarity: 0=normal, 1=inverted, 2=leave as-is */
			if ((v < 1.5f) && ((v < 0.5f) != (M->Direction.InvertDefault == NO)))
				HomeForget((int)(M - Motors));
			if (v < 0.5f)
				M->Direction.InvertDefault = NO;
			else if (v < 1.5f)
				M->Direction.InvertDefault = YES;
			break;
		case 95: /* limit 1 sense */
			mode = mcode_sense_mode(v);
			apply_home_sense(&M->Limit1Sense, mode);
			break;
		case 96: /* limit 2 sense */
			mode = mcode_sense_mode(v);
			apply_home_sense(&M->Limit2Sense, mode);
			break;
		case 97: /* fault sense */
			mode = mcode_sense_mode(v);
			apply_home_sense(&M->FaultSense, mode);
			break;
		case 98: /* fine home sense: 0=act LOW, 1=act HIGH, 2=ignore */
			mode = mcode_sense_mode(v);
			apply_home_sense(&M->FineHomeSense, mode);
			break;
		case 99: /* enable polarity: 0=act LOW, 1=act HIGH, 2=ignore */
			mode = mcode_sense_mode(v);
			if (mode != 2)
				M->Enable.Polarity = (mode == 0) ? ACTIVE_LOW : ACTIVE_HIGH;
			break;
		case 203: /* G0 default speed, units/s */
			store_rate_ups(M, RAPID, v);
			break;
		case 204: /* jog / start accel, units/s^2 */
			if (v < 0.0f)
				break;
			M->JogAccelerationConstant = v;
			break;
		case 205: /* coarse home and G28 pop-off speed, units/s */
			store_rate_ups(M, HOMING, v);
			break;
		case 206: /* home hysteresis, pulses past sensor trip */
			if (v < 0.0f)
				break;
			M->HomeHysteresisInPulses = mcode_round_pulses(v);
			if (M->PulsesPerUnit > 0.0f)
				M->HomeHysteresisInUnits = (float)M->HomeHysteresisInPulses / M->PulsesPerUnit;
			else
				M->HomeHysteresisInUnits = 0.0f;
			break;
		case 208: /* acceleration, units/s^2, clamp 100..1000 */
			if (v < M208_ACCEL_MIN_UPS2)
				v = M208_ACCEL_MIN_UPS2;
			if (v > M208_ACCEL_MAX_UPS2)
				v = M208_ACCEL_MAX_UPS2;
			M->AccelerationConstant = v;
			M->JogAccelerationConstant = v * 0.5f; /* jog accel/decel is half */
			break;
		case 210: /* max axis speed, units/s (not path speed) */
			store_rate_ups(M, AXIS_MAX, v);
			store_rate_ups(M, HOMING, v * 0.5f); /* G28 hunt */
			store_rate_ups(M, REHOMING, v * 0.1f); /* fine re-home */
			break;
		case 212: /* 0=Stepper STEP+DIR, 1=Servo PWM on the DIR pin */
			M->DriveMode = (v >= 0.5f) ? 1 : 0;
			M->ServoScaleValid = 0; /* next M92 supplies µs/deg; ignore stepper PPU */
			AxisApplyDriveMode(M);
			break;
		case 213: /* 0=not installed, 1=installed */
			M->MotorInstalled = (v >= 0.5f) ? TRUE : FALSE;
			break;
		case 214: /* 0=Linear, 1=Rotary-Polar */
			M->AxisType = (v >= 0.5f) ? ROTARY : LINEAR;
			break;
		case 215: /* 0=home toward 0, 1=home away from zero */
			HomeForget((int)(M - Motors));
			M->HomingDirection = (v >= 0.5f) ? HOME_AWAY_FROM_ZERO : HOME_TOWARD_ZERO;
			break;
		case 216: /* stepper: home offset. servo: PWM µs at 0 degrees */
			if (M->DriveMode != 0)
			{
				if (v < 500.0f) v = 500.0f; /* shortest hobby pulse */
				if (v > 2500.0f) v = 2500.0f; /* longest hobby pulse */
				M->ServoZeroUs = v;
				M->HomeDestinationInUnits = 0.0f; /* G-code word stays the angle */
				M->HomeDestinationInPulses = 0;
				break;
			}
			M->HomeDestinationInUnits = v;
			M->HomeDestinationInPulses = (int32_t)(v * M->PulsesPerUnit);
			break;
		case 247: /* soft min joint angle, work units (may be below home) */
			M->SoftMinWorkUnits = v;
			break;
		case 248: /* soft max joint angle, work units. Max <= Min turns limits off */
			M->SoftMaxWorkUnits = v;
			break;
		case 217: /* jog increment, units */
			if (v < 0.0f)
				v = -v;
			M->JogIncrement = v;
			break;
		case 223: /* fine-home speed, units/s */
			store_rate_ups(M, REHOMING, v);
			break;
		case 233: /* pop-off distance from the coarse home sensor, units */
			if (v < 0.0f)
				v = -v;
			M->HomePopOffDistanceInUnits = v;
			break;
		case 234: /* pop-off distance from the fine home sensor, units */
			if (v < 0.0f)
				v = -v;
			M->FineHomePopOffDistanceInUnits = v;
			break;
		case 235: /* home sensors: 0=coarse only, 1=coarse and fine (X and Y) */
			M->FineHomeInstalled = (v >= 0.5f) ? TRUE : FALSE;
			break;
		default:
			break;
		}
	}
}

void M_Code_M91(void) { apply_axis_mcode(91); }
void M_Code_M92(void) { apply_axis_mcode(92); }
void M_Code_M93(void) { apply_axis_mcode(93); }
void M_Code_M94(void) { apply_axis_mcode(94); }
void M_Code_M95(void) { apply_axis_mcode(95); }
void M_Code_M96(void) { apply_axis_mcode(96); }
void M_Code_M97(void) { apply_axis_mcode(97); }
void M_Code_M98(void) { apply_axis_mcode(98); }
void M_Code_M99(void) { apply_axis_mcode(99); }
void M_Code_M101(void) { (void)WorkingCommand; }
void M_Code_M102(void) { (void)WorkingCommand; }
void M_Code_M103(void) { (void)WorkingCommand; }
void M_Code_M104(void) { (void)WorkingCommand; }
void M_Code_M105(void) { (void)WorkingCommand; }
void M_Code_M106(void) { (void)WorkingCommand; }
void M_Code_M107(void) { (void)WorkingCommand; }
void M_Code_M108(void) { (void)WorkingCommand; }
void M_Code_M109(void) { (void)WorkingCommand; }
void M_Code_M114(void) { (void)WorkingCommand; }
void M_Code_M115(void) { (void)WorkingCommand; }
void M_Code_M140(void) { (void)WorkingCommand; }
void M_Code_M141(void) { (void)WorkingCommand; }
void M_Code_M190(void) { (void)WorkingCommand; }
void M_Code_M191(void) { (void)WorkingCommand; }
void M_Code_M203(void) { apply_axis_mcode(203); }
void M_Code_M204(void) { apply_axis_mcode(204); }
void M_Code_M205(void) { apply_axis_mcode(205); }
void M_Code_M206(void) { apply_axis_mcode(206); }
void M_Code_M208(void) { apply_axis_mcode(208); }
void M_Code_M209(void)
{
	/* M209 S0 = TIM1 master (PE11 drives PE11-PE7-PB10). M209 S1 = slave. */
	int slave;

	if (MotionIsBusy())
		return;
	slave = 0;
	if ((WorkingCommand.Present & GCODE_PRESENT_S) && (WorkingCommand.S >= 0.5f))
		slave = 1;
	SetTim1SyncRole(slave);
}
void M_Code_M210(void) { apply_axis_mcode(210); }
void M_Code_M211(void)
{
	/* M211 S0 = default G0/G1 joint angles. M211 S1 = default Cartesian mm.
	   A G0/G1 line with S0/S1 overrides this for that move only.
	   Always store — do not skip if a prior G0 is still running. */
	int cart;

	cart = 1;
	if (WorkingCommand.Present & GCODE_PRESENT_S)
		cart = (WorkingCommand.S >= 0.5f) ? 1 : 0;
	CartSetMode(cart);
}
void M_Code_M212(void)
{
	char note[120];

	apply_axis_mcode(212);
	snprintf(note, sizeof(note),
		"X=%ld Y=%ld Z=%ld A=%ld B=%ld C=%ld%s",
		(long)Motors[M_X].DriveMode, (long)Motors[M_Y].DriveMode,
		(long)Motors[M_Z].DriveMode, (long)Motors[M_A].DriveMode,
		(long)Motors[M_B].DriveMode, (long)Motors[M_C].DriveMode,
		(MotionIsBusy() || HomingIsBusy()) ? " busy" : "");
	sendHostMsg("SRV", note);
	CanAnnounceDriveMode();
}
void M_Code_M213(void) { apply_axis_mcode(213); }
void M_Code_M214(void) { apply_axis_mcode(214); }
void M_Code_M215(void) { apply_axis_mcode(215); }
void M_Code_M216(void) { apply_axis_mcode(216); }
void M_Code_M247(void) { apply_axis_mcode(247); }
void M_Code_M248(void) { apply_axis_mcode(248); }
void M_Code_M665(void)
{
	float shoulderZ;
	float upperArm;
	float forearm;
	float wrist;
	float erect;
	char note[96];

	shoulderZ = 0.0f;
	upperArm = 0.0f;
	forearm = 0.0f;
	wrist = 0.0f;
	erect = 0.0f;
	if (WorkingCommand.Present & GCODE_PRESENT_Z)
		shoulderZ = WorkingCommand.Z;
	if (WorkingCommand.Present & GCODE_PRESENT_A)
		upperArm = WorkingCommand.A;
	if (WorkingCommand.Present & GCODE_PRESENT_B)
		forearm = WorkingCommand.B;
	if (WorkingCommand.Present & GCODE_PRESENT_C)
		wrist = WorkingCommand.C;
	if (WorkingCommand.Present & GCODE_PRESENT_S)
		erect = WorkingCommand.S;
	KinSetLengthsMm(shoulderZ, upperArm, forearm, wrist, erect);
	snprintf(note, sizeof(note), "Z%.1f A%.1f B%.1f C%.1f S%.1f",
		KinD1, KinA2, KinA3, KinTool, KinErect);
	sendHostMsg("KIN", note);
}
void M_Code_M217(void) { apply_axis_mcode(217); }
void M_Code_M218(void)
{
	int axis;
	int any;

	any = 0;
	if (WorkingCommand.Present & (GCODE_PRESENT_X | GCODE_PRESENT_Y
		| GCODE_PRESENT_Z | GCODE_PRESENT_A | GCODE_PRESENT_B | GCODE_PRESENT_C))
		any = 1;
	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
	{
		if (!Motors[axis].MotorInstalled)
			continue;
		if (any && !motorArgPresent(&Motors[axis]))
			continue;
		CanPulseZero(axis);
	}
}
void M_Code_M219(void) { (void)WorkingCommand; }
void M_Code_M220(void) { (void)WorkingCommand; }
void M_Code_M221(void) { (void)WorkingCommand; }
void M_Code_M222(void) { (void)WorkingCommand; }
void M_Code_M223(void) { apply_axis_mcode(223); }
void M_Code_M224(void) { (void)WorkingCommand; }
void M_Code_M225(void) { (void)WorkingCommand; }
void M_Code_M226(void) { (void)WorkingCommand; }
void M_Code_M227(void) { (void)WorkingCommand; }
void M_Code_M228(void) { (void)WorkingCommand; }
void M_Code_M229(void) { (void)WorkingCommand; }
void M_Code_M230(void) { (void)WorkingCommand; }
void M_Code_M231(void) { (void)WorkingCommand; }
void M_Code_M232(void) { (void)WorkingCommand; }
void M_Code_M233(void) { apply_axis_mcode(233); }
void M_Code_M234(void) { apply_axis_mcode(234); }
void M_Code_M235(void) { apply_axis_mcode(235); }
void M_Code_M236(void) { (void)WorkingCommand; }
void M_Code_M237(void) { (void)WorkingCommand; }
void M_Code_M238(void) { (void)WorkingCommand; }
void M_Code_M240(void) { (void)WorkingCommand; }
void M_Code_M241(void) { (void)WorkingCommand; }
void M_Code_M242(void) { (void)WorkingCommand; }
void M_Code_M243(void) { (void)WorkingCommand; }
void M_Code_M244(void) { (void)WorkingCommand; }
void M_Code_M245(void) { (void)WorkingCommand; }
void M_Code_M253(void) { (void)WorkingCommand; }
void M_Code_M254(void) { (void)WorkingCommand; }
void M_Code_M255(void) { (void)WorkingCommand; }
void M_Code_M260(void) { (void)WorkingCommand; }
void M_Code_M261(void) { (void)WorkingCommand; }
void M_Code_M262(void) { (void)WorkingCommand; }
void M_Code_M263(void) { (void)WorkingCommand; }
void M_Code_M600(void) { (void)WorkingCommand; }
void M_Code_M601(void) { (void)WorkingCommand; }
void M_Code_M602(void) { (void)WorkingCommand; }
void M_Code_M603(void) { (void)WorkingCommand; }
void M_Code_M604(void) { (void)WorkingCommand; }
void M_Code_M605(void) { (void)WorkingCommand; }
void M_Code_M606(void) { (void)WorkingCommand; }
void M_Code_M607(void) { (void)WorkingCommand; }
void M_Code_M608(void) { (void)WorkingCommand; }
void M_Code_M610(void) { (void)WorkingCommand; }
void M_Code_M611(void) { (void)WorkingCommand; }
void M_Code_M612(void) { (void)WorkingCommand; }
void M_Code_M792(void)
{
	/* Notify host after preceding motion (ROBO25 "SEND A TEXT").
	   Comment is the message. Does not pause — follow with M0 to wait. */
	const char *note;
	char line[120];

	note = WorkingCommand.Comment;
	while ((*note == ';') || (*note == '/') || (*note == '(') || (*note == ' '))
		note++;
	if (*note != 0)
	{
		char clipped[96];
		uint32_t idx;

		idx = 0;
		while ((note[idx] != 0) && (idx < (sizeof(clipped) - 1u)))
		{
			clipped[idx] = note[idx];
			idx++;
		}
		clipped[idx] = 0;
		snprintf(line, sizeof(line), "M792 %s", clipped);
		sendHostMsg("MC", line);
	}
	else
		sendHostMsg("MC", "M792");
}

void M_Code_M997(void)
{
	STOP_ALL_TIMERS();
	sendHostMsg("DFU", "ROM");
	DfuRequestReset();
}

void M_Code_M780(void)
{
	/* S1 = >PO: on (changed axes at 1 Hz, all axes every 10 s). S0 = off.
	   P1 = Parsing/>RX/>PA echo on. P0 = off. S and P are independent. */
	if (WorkingCommand.Present & GCODE_PRESENT_S)
	{
		if (WorkingCommand.S < 0.5f)
			LivePositionTracking = 0;
		else
		{
			LivePositionTracking = 1;
			PositionReportForceAll = 1;
		}
	}
	if (WorkingCommand.Present & GCODE_PRESENT_P)
		ParseReportingEnable = (WorkingCommand.P >= 0.5f) ? 1 : 0;
}

void ProcessMcode(void)
{
	switch ((int)WorkingCommand.M)
	{
	case 0:   M_Code_M0(); break;
	case 1:   M_Code_M1(); break;
	case 2:   M_Code_M2(); break;
	case 3:   M_Code_M3(); break;
	case 4:   M_Code_M4(); break;
	case 5:   M_Code_M5(); break;
	case 6:   M_Code_M6(); break;
	case 7:   M_Code_M7(); break;
	case 8:   M_Code_M8(); break;
	case 9:   M_Code_M9(); break;
	case 17:  M_Code_M17(); break;
	case 18:  M_Code_M18(); break;
	case 30:  M_Code_M30(); break;
	case 41:  M_Code_M41(); break;
	case 42:  M_Code_M42(); break;
	case 44:  M_Code_M44(); break;
	case 45:  M_Code_M45(); break;
	case 73:  M_Code_M73(); break;
	case 82:  M_Code_M82(); break;
	case 83:  M_Code_M83(); break;
	case 84:  M_Code_M84(); break;
	case 91:  M_Code_M91(); break;
	case 92:  M_Code_M92(); break;
	case 93:  M_Code_M93(); break;
	case 94:  M_Code_M94(); break;
	case 95:  M_Code_M95(); break;
	case 96:  M_Code_M96(); break;
	case 97:  M_Code_M97(); break;
	case 98:  M_Code_M98(); break;
	case 99:  M_Code_M99(); break;
	case 101: M_Code_M101(); break;
	case 102: M_Code_M102(); break;
	case 103: M_Code_M103(); break;
	case 104: M_Code_M104(); break;
	case 105: M_Code_M105(); break;
	case 106: M_Code_M106(); break;
	case 107: M_Code_M107(); break;
	case 108: M_Code_M108(); break;
	case 109: M_Code_M109(); break;
	case 114: M_Code_M114(); break;
	case 115: M_Code_M115(); break;
	case 140: M_Code_M140(); break;
	case 141: M_Code_M141(); break;
	case 190: M_Code_M190(); break;
	case 191: M_Code_M191(); break;
	case 203: M_Code_M203(); break;
	case 204: M_Code_M204(); break;
	case 201: M_Code_M206(); break; /* alias: hysteresis pulses */
	case 205: M_Code_M205(); break;
	case 206: M_Code_M206(); break;
	case 208: M_Code_M208(); break;
	case 209: M_Code_M209(); break;
	case 210: M_Code_M210(); break;
	case 211: M_Code_M211(); break;
	case 212: M_Code_M212(); break;
	case 213: M_Code_M213(); break;
	case 214: M_Code_M214(); break;
	case 215: M_Code_M215(); break;
	case 216: M_Code_M216(); break;
	case 247: M_Code_M247(); break;
	case 248: M_Code_M248(); break;
	case 217: M_Code_M217(); break;
	case 218: M_Code_M218(); break;
	case 219: M_Code_M219(); break;
	case 220: M_Code_M220(); break;
	case 221: M_Code_M221(); break;
	case 222: M_Code_M222(); break;
	case 223: M_Code_M223(); break;
	case 224: M_Code_M224(); break;
	case 225: M_Code_M225(); break;
	case 226: M_Code_M226(); break;
	case 227: M_Code_M227(); break;
	case 228: M_Code_M228(); break;
	case 229: M_Code_M229(); break;
	case 230: M_Code_M230(); break;
	case 231: M_Code_M231(); break;
	case 232: M_Code_M232(); break;
	case 233: M_Code_M233(); break;
	case 234: M_Code_M234(); break;
	case 235: M_Code_M235(); break;
	case 236: M_Code_M236(); break;
	case 237: M_Code_M237(); break;
	case 238: M_Code_M238(); break;
	case 240: M_Code_M240(); break;
	case 241: M_Code_M241(); break;
	case 242: M_Code_M242(); break;
	case 243: M_Code_M243(); break;
	case 244: M_Code_M244(); break;
	case 245: M_Code_M245(); break;
	case 253: M_Code_M253(); break;
	case 254: M_Code_M254(); break;
	case 255: M_Code_M255(); break;
	case 260: M_Code_M260(); break;
	case 261: M_Code_M261(); break;
	case 262: M_Code_M262(); break;
	case 263: M_Code_M263(); break;
	case 600: M_Code_M600(); break;
	case 601: M_Code_M601(); break;
	case 602: M_Code_M602(); break;
	case 603: M_Code_M603(); break;
	case 604: M_Code_M604(); break;
	case 605: M_Code_M605(); break;
	case 606: M_Code_M606(); break;
	case 607: M_Code_M607(); break;
	case 608: M_Code_M608(); break;
	case 665: M_Code_M665(); break;
	case 610: M_Code_M610(); break;
	case 611: M_Code_M611(); break;
	case 612: M_Code_M612(); break;
	case 761: M_Code_M761(); break;
	case 762: M_Code_M762(); break;
	case 780: M_Code_M780(); break;
	case 792: M_Code_M792(); break;
	case 997: M_Code_M997(); break;
	default:
		break;
	}
}
