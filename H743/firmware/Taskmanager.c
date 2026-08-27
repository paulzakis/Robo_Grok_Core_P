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
	if (pinRead(PIN_CAN_ADDR3_PE3) != 0u)
		a |= 8u;
	MY_CAN_ADDRESS = a;
	snprintf(HeartBeatString, sizeof(HeartBeatString),
		"%s   My_Can_Address %u", HB_STRING, (unsigned)a);
}

void loop_1Hz_simple_work(void)
{
	HeartBeat++;
}

const PFUNC F1000HZ[NUM_1000HZ] =
{
	Spare, /* slot 0: next slower table — never called */
	Spare,
	Spare, /* CheckCanRxMessages */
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
	Spare, /* ProcessCanTxMessage */
	Spare, /* Set420Out_ReadCntrlFreq */
	Spare, /* Latch420maOutPut */
	Spare, /* ProcessCanTxMessage / amplifier_measure_frequency */
	ProcessRawADC_Data,
	BlinkHeartBeat,
};

const PFUNC F10HZ[NUM_10HZ] =
{
	Spare,
	Spare, /* SubTaskBusExtendedMessageProcessor */
	Spare, /* CheckUserSwitches */
	Spare, /* SendProcessProgrammingBuffer */
	Spare, /* Tunning_Process_Troll */
	Spare, /* AckWatchDog / SendChannelStatus */
	Spare, /* MegStateControl */
	Spare, /* SendDiagnosticBuffer */
};

const PFUNC F1HZ[NUM_1HZ] =
{
	Spare,
	PingUsb, /* 1 Hz: "Test\\n" if USB is registered */
	PingUarts, /* 1 Hz: "Test\\n" on UART1/3 (not Com[2]) */
	PingCom2, /* 1 Hz: "L1*test\\n" on Com[2] USART2 PD5/PD6 */
	Spare, /* amplifier_timer_countdown */
	Spare, /* SendChannelStatus */
	ReadMyCanAddress, /* PE0/PA8/PE4/PE3 -> MY_CAN_ADDRESS + HeartBeatString */
	loop_1Hz_simple_work,
};
