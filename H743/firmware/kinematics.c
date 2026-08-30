////////////////////////////////////////////////////////////////////////////////
//
// File:    kinematics.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Dobot-like 3R arm. Tool at the end of the forearm (no wrist yet).
//          d1=190 mm, a2=320 mm, a3=230 mm.
//          J1=0: arm in +X. J2=0: upper arm straight up. J3=0: stretched.
//          Elbow-up IK. Joint units are degrees (M92 = pulses/degree).
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"
#include "motorDrivers.h"
#include "Serial.h"
#include "kinematics.h"
#include <math.h>

#define KIN_D1      190.0f
#define KIN_A2      320.0f
#define KIN_A3      230.0f
#define KIN_SEG_MM  2.0f
#define DEG2RAD     0.01745329252f
#define RAD2DEG     57.29577951f

int CartMode;
float CartTcpX;
float CartTcpY;
float CartTcpZ;

static int cartRun;
static float cartX0, cartY0, cartZ0;
static float cartX1, cartY1, cartZ1;
static float cartLen;
static float cartS;
static float cartFeed;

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
	float r;

	r = KIN_A2 * sinf(j2) + KIN_A3 * sinf(j2 + j3);
	*z = KIN_D1 + KIN_A2 * cosf(j2) + KIN_A3 * cosf(j2 + j3);
	*x = r * cosf(j1);
	*y = r * sinf(j1);
}

static void fk_now(float *x, float *y, float *z)
{
	fk_deg(joint_deg(KIN_J1), joint_deg(KIN_J2), joint_deg(KIN_J3), x, y, z);
}

/* Elbow-up. Returns 0 if unreachable. Joints in degrees. */
static int ik_deg(float x, float y, float z, float *j1d, float *j2d, float *j3d)
{
	float r;
	float h;
	float d2;
	float d;
	float c3;
	float j3;
	float alpha;
	float beta;
	float fold;

	r = sqrtf(x * x + y * y);
	h = z - KIN_D1;
	d2 = r * r + h * h;
	d = sqrtf(d2);
	if (d > (KIN_A2 + KIN_A3 - 0.5f))
		return 0;
	fold = (KIN_A2 > KIN_A3) ? (KIN_A2 - KIN_A3) : (KIN_A3 - KIN_A2);
	if (d < (fold + 0.5f))
		return 0;
	c3 = (d2 - KIN_A2 * KIN_A2 - KIN_A3 * KIN_A3) / (2.0f * KIN_A2 * KIN_A3);
	if (c3 > 1.0f)
		c3 = 1.0f;
	if (c3 < -1.0f)
		c3 = -1.0f;
	j3 = -acosf(c3); /* elbow-up */
	alpha = atan2f(r, h);
	beta = atan2f(KIN_A3 * sinf(j3), KIN_A2 + KIN_A3 * cosf(j3));
	if (r < 0.5f)
		*j1d = joint_deg(KIN_J1);
	else
		*j1d = atan2f(y, x) * RAD2DEG;
	*j2d = (alpha - beta) * RAD2DEG;
	*j3d = j3 * RAD2DEG;
	return 1;
}

static float hypot3(float dx, float dy, float dz)
{
	return sqrtf(dx * dx + dy * dy + dz * dz);
}

static int start_joint_segment(float x, float y, float z, float ds)
{
	float j1, j2, j3;
	float delta[MAX_NUMBER_OF_MOTORS];
	float D;
	float V;
	int i;

	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
		delta[i] = 0.0f;
	if (!ik_deg(x, y, z, &j1, &j2, &j3))
	{
		sendError("CART IK unreachable");
		return 0;
	}
	delta[KIN_J1] = wrap_deg(j1 - joint_deg(KIN_J1));
	delta[KIN_J2] = wrap_deg(j2 - joint_deg(KIN_J2));
	delta[KIN_J3] = wrap_deg(j3 - joint_deg(KIN_J3));
	if (PrepareMoveFromDeltas(delta) != PASS)
		return -1;
	D = hypot3(delta[KIN_J1], delta[KIN_J2], delta[KIN_J3]);
	if (D < 0.0001f)
		return -1;
	if (ds < 0.01f)
		ds = 0.01f;
	V = D * cartFeed / ds; /* deg/s so the chord takes ds/F seconds */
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
	while (n < 8)
	{
		n++;
		if (cartS >= (cartLen - 0.001f))
		{
			cartRun = 0;
			return;
		}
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
			return;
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
}

int CartInterpIsBusy(void)
{
	return cartRun;
}

void CartAbort(void)
{
	cartRun = 0;
}

void CartBeginLinear(int useRapid)
{
	float x, y, z;
	float tx, ty, tz;

	if (MotionIsMonitor())
		return;
	if (cartRun)
		return;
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
	if (useRapid && ((WorkingCommand.Present & GCODE_PRESENT_F) == 0u))
		cartFeed = 100.0f;
	else
		cartFeed = _TargetFeedRateInUPS;
	if (cartFeed <= 0.0f)
		cartFeed = 50.0f;
	cartX0 = x;
	cartY0 = y;
	cartZ0 = z;
	cartX1 = tx;
	cartY1 = ty;
	cartZ1 = tz;
	cartLen = hypot3(tx - x, ty - y, tz - z);
	if (cartLen < 0.05f)
		return;
	cartS = 0.0f;
	cartRun = 1;
	cart_kick_next();
}

void CartService_1kHz(int moveIdle)
{
	fk_now(&CartTcpX, &CartTcpY, &CartTcpZ);
	if (!moveIdle)
		return;
	cart_kick_next();
}
