////////////////////////////////////////////////////////////////////////////////
//
// File:    kinematics.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: 3R arm. Tool at the end of the forearm (no wrist yet).
//          World XYZ: origin at base axis (X,Y) and shoulder pivot (Z).
//          Floor is Z = -KIN_D1 (190 mm below the shoulder). Envelope later.
//          a2=320 mm upper arm, a3=230 mm forearm.
//          J1=0: arm in +Y (Cartesian X=0 is the centerline).
//          J2=0: upper arm straight up. J3=0: stretched.
//          IK: elbow high, forearm downhill (tip below elbow).
//          Folded home (shoulder past vertical, radial < 0) unfolds in
//          joint space to the world-frame IK so J1 does not spin 180°.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"
#include "motorDrivers.h"
#include "Serial.h"
#include "kinematics.h"
#include <math.h>
#include <stdio.h>

float KinD1 = 190.0f;
float KinA2 = 320.0f;
float KinA3 = 230.0f;
float KinTool = 40.0f;
float KinErect = 780.0f;
#define KIN_SEG_MM  0.5f
#define DEG2RAD     0.01745329252f
#define RAD2DEG     57.29577951f

int CartMode;
float CartTcpX;
float CartTcpY;
float CartTcpZ;

static volatile int cartRun;
static float cartX0, cartY0, cartZ0;
static float cartX1, cartY1, cartZ1;
static float cartLen;
static float cartS;
static float cartFeed;
static volatile int cartNextValid;
static float cartNx1, cartNy1, cartNz1;
static float cartNfeed;

static float wrap_deg(float a)
{
	while (a > 180.0f)
		a -= 360.0f;
	while (a < -180.0f)
		a += 360.0f;
	return a;
}

static float joint_deg(int ax)
{
	if (Motors[ax].UnitsPerPulse <= 0.0f)
		return 0.0f;
	return (float)Motors[ax].POSITION * Motors[ax].UnitsPerPulse;
}

static void fk_deg(float j1d, float j2d, float j3d, float *x, float *y, float *z)
{
	float j1 = j1d * DEG2RAD;
	float j2 = j2d * DEG2RAD;
	float j3 = j3d * DEG2RAD;
	float radialMm;

	radialMm = KinA2 * sinf(j2) + KinA3 * sinf(j2 + j3);
	*z = KinA2 * cosf(j2) + KinA3 * cosf(j2 + j3); /* Z=0 at shoulder */
	*x = radialMm * sinf(j1); /* +J1 toward +X; J1=0 is +Y */
	*y = radialMm * cosf(j1);
}

static void fk_now(float *x, float *y, float *z)
{
	fk_deg(joint_deg(KIN_J1), joint_deg(KIN_J2), joint_deg(KIN_J3), x, y, z);
}

/* 2-link IK in the J1 plane. radialMm may be negative (shoulder past vertical). */
static int ik_planar(float radialMm, float heightFromShoulderMm, float *j2d, float *j3d)
{
	float reachMmSq;
	float reachMm;
	float cosElbow;
	float j3;
	float alpha;
	float beta;
	float minFoldMm;

	reachMmSq = radialMm * radialMm + heightFromShoulderMm * heightFromShoulderMm;
	reachMm = sqrtf(reachMmSq);
	if (reachMm > (KinA2 + KinA3 - 0.5f))
		return 0;
	minFoldMm = (KinA2 > KinA3) ? (KinA2 - KinA3) : (KinA3 - KinA2);
	if (reachMm < (minFoldMm + 0.5f))
		return 0;
	cosElbow = (reachMmSq - KinA2 * KinA2 - KinA3 * KinA3) /
		(2.0f * KinA2 * KinA3);
	if (cosElbow > 1.0f)
		cosElbow = 1.0f;
	if (cosElbow < -1.0f)
		cosElbow = -1.0f;
	j3 = acosf(cosElbow); /* +J3: elbow high, forearm points downhill */
	alpha = atan2f(radialMm, heightFromShoulderMm);
	beta = atan2f(KinA3 * sinf(j3), KinA2 + KinA3 * cosf(j3));
	*j2d = (alpha - beta) * RAD2DEG;
	*j3d = j3 * RAD2DEG;
	return 1;
}

/* Canonical world-frame IK: J1=atan2(x,y) so X=0 Y>0 is J1=0, radial >= 0. */
static int ik_deg(float x, float y, float z, float *j1d, float *j2d, float *j3d)
{
	float hypotXy;

	hypotXy = sqrtf(x * x + y * y);
	if (hypotXy < 0.5f)
		*j1d = joint_deg(KIN_J1);
	else
		*j1d = atan2f(x, y) * RAD2DEG;
	return ik_planar(hypotXy, z, j2d, j3d);
}

/*
 * Same TCP, either J1=atan2 (radial >= 0) or J1+180 (radial <= 0).
 * Pick the pair closest to the live joints so a folded home does not
 * command a 180° base spin on the first Cartesian chord.
 */
static int ik_nearest(float x, float y, float z, float *j1d, float *j2d, float *j3d)
{
	float hypotXy;
	float j1Now;
	float j1Front;
	float j1Back;
	float j2Front, j3Front;
	float j2Back, j3Back;
	float errFront;
	float errBack;

	hypotXy = sqrtf(x * x + y * y);
	j1Now = joint_deg(KIN_J1);
	if (hypotXy < 0.5f)
	{
		*j1d = j1Now;
		return ik_planar(0.0f, z, j2d, j3d);
	}
	j1Front = atan2f(x, y) * RAD2DEG;
	j1Back = wrap_deg(j1Front + 180.0f);
	if (!ik_planar(hypotXy, z, &j2Front, &j3Front))
		return 0;
	if (!ik_planar(-hypotXy, z, &j2Back, &j3Back))
		return 0;
	errFront = wrap_deg(j1Front - j1Now);
	if (errFront < 0.0f)
		errFront = -errFront;
	errBack = wrap_deg(j1Back - j1Now);
	if (errBack < 0.0f)
		errBack = -errBack;
	if (errFront <= errBack)
	{
		*j1d = j1Front;
		*j2d = j2Front;
		*j3d = j3Front;
	}
	else
	{
		*j1d = j1Back;
		*j2d = j2Back;
		*j3d = j3Back;
	}
	return 1;
}

/* 1 if live J1 is the +180° image of canonical IK (folded home, radial < 0). */
static int cart_j1_branch_mismatch(float x, float y, float z)
{
	float hypotXy;
	float j1Canon;
	float j2Canon;
	float j3Canon;
	float err;

	hypotXy = sqrtf(x * x + y * y);
	if (hypotXy < 0.5f)
		return 0;
	if (!ik_deg(x, y, z, &j1Canon, &j2Canon, &j3Canon))
		return 0;
	err = wrap_deg(j1Canon - joint_deg(KIN_J1));
	if (err < 0.0f)
		err = -err;
	return (err > 90.0f);
}

static float hypot3(float dx, float dy, float dz)
{
	return sqrtf(dx * dx + dy * dy + dz * dz);
}

static void fmt_mm(char *buf, uint32_t n, float v)
{
	int neg;
	int ip;
	int frac;
	float av;

	neg = 0;
	av = v;
	if (av < 0.0f)
	{
		neg = 1;
		av = -av;
	}
	ip = (int)av;
	frac = (int)((av - (float)ip) * 10.0f + 0.5f);
	if (frac >= 10)
	{
		ip++;
		frac = 0;
	}
	if (neg)
		snprintf(buf, n, "-%d.%d", ip, frac);
	else
		snprintf(buf, n, "%d.%d", ip, frac);
}

static int start_joint_segment(float x, float y, float z, float ds)
{
	float j1, j2, j3;
	float j1Now, j2Now, j3Now;
	float delta[MAX_NUMBER_OF_MOTORS];
	float D;
	float V;
	int i;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		delta[i] = 0.0f;
	j1Now = AppendQueueEndUnits(KIN_J1);
	j2Now = AppendQueueEndUnits(KIN_J2);
	j3Now = AppendQueueEndUnits(KIN_J3);
	if (!ik_nearest(x, y, z, &j1, &j2, &j3))
	{
		sendError("CART IK unreachable");
		return 0;
	}
	delta[KIN_J1] = wrap_deg(j1 - j1Now);
	delta[KIN_J2] = wrap_deg(j2 - j2Now);
	delta[KIN_J3] = wrap_deg(j3 - j3Now);
	D = hypot3(delta[KIN_J1], delta[KIN_J2], delta[KIN_J3]);
	if (D < 0.0001f)
		return -1;
	if (ds < 0.01f)
		ds = 0.01f;
	V = D * cartFeed / ds; /* deg/s so the chord takes ds/F seconds */
	if (V < 0.1f)
		V = 0.1f;
	if (MotionIsBusy())
	{
		if (!AppendQueuePushFromDeltas(delta, V, 1))
			return 0;
		return 1;
	}
	if (PrepareMoveFromDeltas(delta) != PASS)
		return -1;
	StartCoordinatedMove(V);
	return 1;
}

/* One coordinated joint move to canonical IK(target). Used when home is
   folded (radial < 0) so a Cartesian line would spin J1 ~180° past 0°. */
static int cart_start_joint_space(float x0, float y0, float z0,
	float tx, float ty, float tz, float lineFeed)
{
	float j1, j2, j3;
	float delta[MAX_NUMBER_OF_MOTORS];
	float cartDist;
	float jointDist;
	float V;
	int axis;

	for (axis = 0; axis < (int)MAX_NUMBER_OF_MOTORS; axis++)
		delta[axis] = 0.0f;
	if (!ik_deg(tx, ty, tz, &j1, &j2, &j3))
	{
		sendError("CART IK unreachable");
		return 0;
	}
	delta[KIN_J1] = wrap_deg(j1 - joint_deg(KIN_J1));
	delta[KIN_J2] = wrap_deg(j2 - joint_deg(KIN_J2));
	delta[KIN_J3] = wrap_deg(j3 - joint_deg(KIN_J3));
	if (PrepareMoveFromDeltas(delta) != PASS)
		return 0;
	cartDist = hypot3(tx - x0, ty - y0, tz - z0);
	jointDist = hypot3(delta[KIN_J1], delta[KIN_J2], delta[KIN_J3]);
	if (jointDist < 0.0001f)
		return 0;
	if (cartDist < 0.05f)
		cartDist = 0.05f;
	if (lineFeed <= 0.0f)
		lineFeed = 50.0f;
	V = jointDist * lineFeed / cartDist;
	if (V < 0.1f)
		V = 0.1f;
	StartCoordinatedMove(V);
	return 1;
}

static void cart_kick_next(void)
{
	int n;
	float ds;
	float remain;
	float u;
	float px, py, pz;
	int rc;

	if (!cartRun)
		return;
	if (MotionIsMonitor())
	{
		cartRun = 0;
		return;
	}
	n = 0;
	while (n < 32)
	{
		n++;
		if (cartS >= (cartLen - 0.001f))
		{
			if (cartNextValid)
			{
				char note[80];

				cartX0 = cartX1;
				cartY0 = cartY1;
				cartZ0 = cartZ1;
				cartX1 = cartNx1;
				cartY1 = cartNy1;
				cartZ1 = cartNz1;
				cartFeed = cartNfeed;
				cartLen = hypot3(cartX1 - cartX0, cartY1 - cartY0, cartZ1 - cartZ0);
				cartS = 0.0f;
				cartNextValid = 0;
				{
					char sl[12], sx[12], sy[12], sz[12], sf[12];

					fmt_mm(sl, sizeof(sl), cartLen);
					fmt_mm(sx, sizeof(sx), cartX1);
					fmt_mm(sy, sizeof(sy), cartY1);
					fmt_mm(sz, sizeof(sz), cartZ1);
					fmt_mm(sf, sizeof(sf), cartFeed);
					snprintf(note, sizeof(note), "NEXT len=%s to X%s Y%s Z%s F%s",
						sl, sx, sy, sz, sf);
				}
				sendHostMsg("CART", note);
				continue;
			}
			sendHostMsg("CART", "DONE");
			cartRun = 0;
			return;
		}
		if (AppendQueueCount() >= 12)
			return; /* ISR consumes; keep 12 chords precomputed */
		remain = cartLen - cartS;
		ds = KIN_SEG_MM;
		if (ds > remain)
			ds = remain;
		u = (cartS + ds) / cartLen;
		px = cartX0 + u * (cartX1 - cartX0);
		py = cartY0 + u * (cartY1 - cartY0);
		pz = cartZ0 + u * (cartZ1 - cartZ0);
		rc = start_joint_segment(px, py, pz, ds);
		if (rc == 1)
		{
			cartS += ds;
			continue; /* fill more slots */
		}
		if (rc == 0)
		{
			cartRun = 0;
			return;
		}
		cartS += ds; /* zero-pulse skip */
	}
}

void CartSetMode(int cartesian)
{
	CartMode = cartesian ? 1 : 0;
	sendHostMsg("CART", CartMode ? "MODE mm" : "MODE deg");
}

int CartInterpIsBusy(void)
{
	return (cartRun || cartNextValid);
}

void CartAbort(void)
{
	cartRun = 0;
	cartNextValid = 0;
}

int CartWantsHoldCruise(void)
{
	if (AppendQueueHoldCruise())
		return 1;
	if (!cartRun)
		return 0;
	if (cartNextValid)
		return 1;
	if (cartS < (cartLen - 0.001f))
		return 1;
	return 0;
}

int CartCommandCanPipeline(const GCodeCommand *cmd)
{
	int g;
	int useCart;

	if ((cmd == 0) || !cartRun || cartNextValid)
		return 0;
	if ((cmd->Present & GCODE_PRESENT_G) == 0u)
		return 0;
	g = (int)cmd->G;
	if ((g != 0) && (g != 1))
		return 0;
	useCart = CartMode;
	if (cmd->Present & GCODE_PRESENT_S)
		useCart = (cmd->S >= 0.5f) ? 1 : 0;
	return useCart;
}

int CartTrySplice(void)
{
	if (AppendIsrTrySplice())
		return 1; /* next Cartesian chord; LPTIM2 re-armed */
	if (!cartRun)
		return 0;
	cart_kick_next();
	if (!cartRun)
		return 0;
	if (Motors[KIN_J1].PULSES_TO_GO > 0)
		return 1;
	if (Motors[KIN_J2].PULSES_TO_GO > 0)
		return 1;
	if (Motors[KIN_J3].PULSES_TO_GO > 0)
		return 1;
	return 0;
}

void CartBeginLinear(int useRapid)
{
	float x, y, z;
	float tx, ty, tz;

	if (MotionIsMonitor())
		return;
	if ((Motors[KIN_J1].AxisType != ROTARY) ||
		(Motors[KIN_J2].AxisType != ROTARY) ||
		(Motors[KIN_J3].AxisType != ROTARY))
	{
		sendError("CART needs M214 Rotary on base/shoulder/elbow (X Y Z)");
		return;
	}
	if (cartRun)
	{
		x = cartX1;
		y = cartY1;
		z = cartZ1;
	}
	else
		fk_now(&x, &y, &z);
	tx = x;
	ty = y;
	tz = z;
	if (WorkingCommand.Present & GCODE_PRESENT_X)
		tx = WorkingCommand.X;
	if (WorkingCommand.Present & GCODE_PRESENT_Y)
		ty = WorkingCommand.Y;
	if (WorkingCommand.Present & GCODE_PRESENT_Z)
		tz = WorkingCommand.Z;
	if (_IncrementalMove)
	{
		if (WorkingCommand.Present & GCODE_PRESENT_X)
			tx = x + WorkingCommand.X;
		if (WorkingCommand.Present & GCODE_PRESENT_Y)
			ty = y + WorkingCommand.Y;
		if (WorkingCommand.Present & GCODE_PRESENT_Z)
			tz = z + WorkingCommand.Z;
	}
	if (WorkingCommand.Present & GCODE_PRESENT_F)
	{
		if (WorkingCommand.F > 0.0f)
			_TargetFeedRateInUPS = WorkingCommand.F;
	}
	{
		float lineFeed;

		if (useRapid && ((WorkingCommand.Present & GCODE_PRESENT_F) == 0u))
			lineFeed = 100.0f;
		else
			lineFeed = _TargetFeedRateInUPS;
		if (lineFeed <= 0.0f)
			lineFeed = 50.0f;
		if (cartRun)
		{
			char note[80];

			cartNx1 = tx;
			cartNy1 = ty;
			cartNz1 = tz;
			cartNfeed = lineFeed;
			cartNextValid = 1;
			{
				char sx[12], sy[12], sz[12], sf[12];

				fmt_mm(sx, sizeof(sx), tx);
				fmt_mm(sy, sizeof(sy), ty);
				fmt_mm(sz, sizeof(sz), tz);
				fmt_mm(sf, sizeof(sf), lineFeed);
				snprintf(note, sizeof(note), "QUEUE to X%s Y%s Z%s F%s",
					sx, sy, sz, sf);
			}
			sendHostMsg("CART", note);
			return;
		}
		cartFeed = lineFeed;
	}
	cartX0 = x;
	cartY0 = y;
	cartZ0 = z;
	cartX1 = tx;
	cartY1 = ty;
	cartZ1 = tz;
	cartLen = hypot3(tx - x, ty - y, tz - z);
	if (cartLen < 0.05f)
	{
		sendHostMsg("CART", "SKIP len<0.05");
		return;
	}
	{
		char note[128];
		char sl[12], sfx[12], sfy[12], sfz[12], stx[12], sty[12], stz[12], sf[12];

		fmt_mm(sl, sizeof(sl), cartLen);
		fmt_mm(sfx, sizeof(sfx), x);
		fmt_mm(sfy, sizeof(sfy), y);
		fmt_mm(sfz, sizeof(sfz), z);
		fmt_mm(stx, sizeof(stx), tx);
		fmt_mm(sty, sizeof(sty), ty);
		fmt_mm(stz, sizeof(stz), tz);
		fmt_mm(sf, sizeof(sf), cartFeed);
		/* Folded home (radial < 0): canonical IK of the current TCP is J1+180.
		   A Cartesian line would spin the base past 0° to that image. Unfold
		   in joint space to the world-frame target (X0 Y>0 => J1=0). */
		if (cart_j1_branch_mismatch(x, y, z))
		{
			if (!cart_start_joint_space(x, y, z, tx, ty, tz, cartFeed))
				return;
			snprintf(note, sizeof(note),
				"START UNFOLD len=%s from X%s Y%s Z%s to X%s Y%s Z%s F%s",
				sl, sfx, sfy, sfz, stx, sty, stz, sf);
			sendHostMsg("CART", note);
			return;
		}
		snprintf(note, sizeof(note),
			"START len=%s from X%s Y%s Z%s to X%s Y%s Z%s F%s",
			sl, sfx, sfy, sfz, stx, sty, stz, sf);
		sendHostMsg("CART", note);
	}
	cartS = 0.0f;
	cartRun = 1;
	cart_kick_next();
}

void CartService_1kHz(int moveIdle)
{
	fk_now(&CartTcpX, &CartTcpY, &CartTcpZ);
	(void)moveIdle;
	cart_kick_next(); /* prefill append queue while TIM1 runs */
}

static void kin_set_one(float *dst, float v)
{
	if (v < 1.0f)
		return;
	if (v > 2000.0f)
		v = 2000.0f;
	*dst = v;
}

void KinSetLengthsMm(float shoulderZ, float upperArm, float forearm, float wrist, float erect)
{
	kin_set_one(&KinD1, shoulderZ);
	kin_set_one(&KinA2, upperArm);
	kin_set_one(&KinA3, forearm);
	kin_set_one(&KinTool, wrist);
	kin_set_one(&KinErect, erect);
}
