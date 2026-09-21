////////////////////////////////////////////////////////////////////////////////
//
// File:    Taskmanager.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Binary slice tables (8/8/8/8). Slot 0 of F1000HZ is skipped by
//          SysTick_Handler (that tick runs the next slower table). Unported
//          work is Spare with the original name in a comment.
//
////////////////////////////////////////////////////////////////////////////////

#include <stdio.h>
#include "Main.h"
#include "usb_otg_cdc.h"
#include "canbus.h"

void Spare(void)
{
}

/* Wait on the slice millisecond count. Do not touch SysTick LOAD/CTRL.
   Outer/inner are both bounded so a dead tick cannot hang forever. */
void WaitMsec(uint32_t ms)
{
	uint32_t i;
	uint32_t spin;
	uint32_t start;
	uint32_t spinsPerMs;

	if (ms == 0u)
		return;
	if (ms > 10000u)
		ms = 10000u;

	start = milliseconds;
	spinsPerMs = SystemCoreClock / 1000u;
	if (spinsPerMs == 0u)
		spinsPerMs = 1u;

	for (i = 0; i < (ms + 1u); i++)
	{
		for (spin = 0; spin < spinsPerMs; spin++)
		{
			if ((milliseconds - start) >= ms)
				return;
		}
	}
}

void BlinkHeartBeat(void)
{
	HeartbeatWatchKick++;
	if (++heartbeatCount >= (uint8_t)_heartbeatRateControl)
	{
		heartbeatCount = 0;
		heartbeatState ^= 1u;
		pinWrite(HEARTBEAT_PIN, heartbeatState);
	}
}

void ReadMyCanAddress(void)
{
	uint32_t a = 0;

	if (pinRead(PIN_CAN_ADDR0_PE0) != 0u)
		a |= 1u;
	if (pinRead(PIN_CAN_ADDR1_PA8) != 0u)
		a |= 2u;
	if (pinRead(PIN_CAN_ADDR2_PE4) != 0u)
		a |= 4u;
	(void)a;
	/* Role, not DIP: 743 CONTROL = 1, 407 MONITOR = 2. */
	if (MotionIsMonitor())
		MY_CAN_ADDRESS = CAN_ADDR_MONITOR;
	else
		MY_CAN_ADDRESS = CAN_ADDR_CONTROL;
	FormatCanSoapBanner();
}

void FormatCanSoapBanner(void)
{
	/* Title stays HB_STRING + role. HeartBeatString is the CAN/SOAP line. */
	snprintf(LcdTitleString, sizeof(LcdTitleString), "%s %s", HB_STRING, MotionRoleName);
	/* CAN_ADD=## SOAP_L=#### M*0816  — 29 chars. M* is addr[31:16] of last line. */
	if (SoapMemPtr < SOAP_FLASH_BASE)
		snprintf(HeartBeatString, sizeof(HeartBeatString),
			"CAN_ADD=%02u SOAP_L=%04u M*----",
			(unsigned)MY_CAN_ADDRESS, (unsigned)SoapLineCount);
	else
		snprintf(HeartBeatString, sizeof(HeartBeatString),
			"CAN_ADD=%02u SOAP_L=%04u M*%04X",
			(unsigned)MY_CAN_ADDRESS, (unsigned)SoapLineCount,
			(unsigned)(SoapMemPtr >> 16));
}

void loop_1Hz_simple_work(void)
{
	HeartBeat++;
}

void ReportLivePosition(void)
{
	char line[96];
	char num[16];
	int i;
	int n;
	int wr;
	int any;
	int forceAll;
	float u;
	int neg;
	int ip;
	int frac;
	COMPORT *host;
	static uint32_t lastPoSendMs;

	if (LivePositionTracking == 0)
		return;
	host = MasterCommPort;
	if ((host == 0) || (host->TxBuffer.buffer == 0))
		return;

	/* Moving axes every 1 Hz. Idle refresh all installed axes every 10 s. */
	forceAll = PositionReportForceAll;
	PositionReportForceAll = 0;
	if (!forceAll && ((milliseconds - lastPoSendMs) >= 10000u))
		forceAll = 1;
	n = 4;
	line[0] = '>';
	line[1] = 'P';
	line[2] = 'O';
	line[3] = ':';
	any = 0;
	for (i = 0; i < (int)MAX_NUMBER_OF_MOTORS; i++)
	{
		if (!forceAll && !Motors[i].MotorInstalled)
			continue;
		if (!forceAll && (Motors[i].POSITION == Motors[i].LastReportedPosition))
			continue;
		Motors[i].LastReportedPosition = Motors[i].POSITION;
		u = AxisWorkUnits(i); /* pulses/PPU + M216 + G54 */
		neg = 0;
		if (u < 0.0f)
		{
			neg = 1;
			u = -u;
		}
		ip = (int)u;
		frac = (int)((u - (float)ip) * 1000.0f + 0.5f);
		if (frac >= 1000)
		{
			ip++;
			frac = 0;
		}
		snprintf(num, sizeof(num), "%s%d.%03d", neg ? "-" : "", ip, frac);
		if (any)
		{
			if (n >= (int)(sizeof(line) - 2))
				break;
			line[n++] = ':';
		}
		wr = snprintf(line + n, sizeof(line) - (size_t)n, "%c%s",
			Motors[i].AxisLabel, num);
		if (wr < 0)
			return;
		n += wr;
		any = 1;
		if (n >= (int)(sizeof(line) - 2))
			break;
	}
	if (!any)
		return;
	if (n >= (int)(sizeof(line) - 1))
		n = (int)sizeof(line) - 2;
	line[n++] = '\n';
	line[n] = '\0';
	(void)AddSerialStringToBuffer(&host->TxBuffer, line);
	lastPoSendMs = milliseconds;
}

const PFUNC F1000HZ[NUM_1000HZ] =
{
	Spare, /* slot 0: next slower table — never called */
	SoapService_1kHz, /* boot soap is main-loop RX inject, not 1 kHz */
	CanService_1kHz, /* drain CAN RX FIFO */
	ProcessWaitingCommands, /* ReadyForAtof -> AsciiToFloat -> CommandQueue Head++ */
	ProcessCommandQueue, /* one queued command, later G/M switch */
	MotionService_1kHz,
	Spare,
	Spare, /* ProcessCanTxMessage */
};

const PFUNC F100HZ[NUM_100HZ] =
{
	Spare, /* slot 0: next slower table — never called */
	UsbCdc_Service, /* TinyUSB + ComHw_PushRx into Com[0].RxBuffer */
	Spare, /* CAN count broadcast moved to 10 Hz */
	Spare, /* Set420Out_ReadCntrlFreq */
	Spare, /* Latch420maOutPut */
	Spare, /* ProcessCanTxMessage / amplifier_measure_frequency */
	ProcessRawADC_Data,
	BlinkHeartBeat,
};

const PFUNC F10HZ[NUM_10HZ] =
{
	Spare,
	SoapDump_10Hz, /* M761: one soap line per tick if Tx has room */
	Spare, /* CheckUserSwitches */
	Spare, /* SendProcessProgrammingBuffer */
	Spare, /* Tunning_Process_Troll */
	CanBroadcast_10Hz, /* 407: timer counts, 10/s */
	CanVerify_10Hz, /* 743: live 743 vs 407 pulse report */
	Spare, /* SendDiagnosticBuffer */
};

const PFUNC F1HZ[NUM_1HZ] =
{
	Spare,
	PingUsb, /* 1 Hz: "Test\\n" if USB is registered */
	PingUarts, /* 1 Hz: "Test\\n" on UART1/3 (not Com[2]) */
	PingCom2, /* 1 Hz: "L1*test\\n" on Com[2] USART2 PD5/PD6 */
	ReportLivePosition, /* M780 S1: >PO: on change, else 10 s */
	Spare, /* SendChannelStatus */
	ReadMyCanAddress, /* PE0/PA8/PE4/PE3 -> MY_CAN_ADDRESS + HeartBeatString */
	loop_1Hz_simple_work,
};
