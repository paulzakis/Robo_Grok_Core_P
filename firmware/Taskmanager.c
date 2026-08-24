////////////////////////////////////////////////////////////////////////////////
//
// File:    Taskmanager.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: 8000 Hz SysTick slice tables (same sizes as ROBO25 so loop timing
//          stays 1/10/100/1000 Hz). Unused slots call ohNoMrBill until the
//          matching ROBO25 section is moved over.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"

void ohNoMrBill(void)
{
}

void loop_1000Hz_simple_work(void)
{
	_gs._milliseconds++;
}

void loop_100Hz_simple_work(void)
{
	if (++_gs._led.heartbeatCount >= (uint8_t)_heartbeatRateControl)
	{
		_gs._led.heartbeatCount = 0;
		_gs._led.heartbeatState ^= 1u;
		pinWrite(HEARTBEAT_PIN, _gs._led.heartbeatState);
	}
}

void loop_10Hz_simple_work(void)
{
}

void loop_1Hz_simple_work(void)
{
	HeartBeat++;
}

const PFUNC F1000HZ[NUM_1000HZ] =
{
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	loop_1000Hz_simple_work,
};

const PFUNC F100HZ[NUM_100HZ] =
{
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	loop_100Hz_simple_work,
};

const PFUNC F10HZ[NUM_10HZ] =
{
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	loop_10Hz_simple_work,
};

const PFUNC F1HZ[NUM_1HZ] =
{
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	ohNoMrBill,
	loop_1Hz_simple_work,
};
