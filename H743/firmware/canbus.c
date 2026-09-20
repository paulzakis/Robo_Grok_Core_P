////////////////////////////////////////////////////////////////////////////////
//
// File:    canbus.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: 407 broadcasts PulseCounter timer counts. 743 checks them against
//          software POSITION after each move and while pulses should be flying.
//
////////////////////////////////////////////////////////////////////////////////

#include <string.h>
#include <stdio.h>
#include "Main.h"
#include "canbus.h"

#define CAN_AXIS_N  ((int)MAX_NUMBER_OF_MOTORS)

static volatile int32_t monCount[CAN_AXIS_N];
static volatile uint32_t monCountMs[CAN_AXIS_N];
static int32_t monCountPrev[CAN_AXIS_N];
static uint8_t monFrozenTicks[CAN_AXIS_N];
static int32_t moveStartPos[CAN_AXIS_N];
static int32_t moveStartMon[CAN_AXIS_N];
static uint8_t moveStartValid;
static uint8_t canReady;
static uint32_t canVerifyAtMs;

static const char axisLetter[CAN_AXIS_N] = { 'X', 'Y', 'Z', 'A', 'B', 'C' };

static int32_t load_le_i32(const uint8_t *p)
{
	uint32_t u;

	u = (uint32_t)p[0]
		| ((uint32_t)p[1] << 8)
		| ((uint32_t)p[2] << 16)
		| ((uint32_t)p[3] << 24);
	return (int32_t)u;
}

static void store_le_i32(uint8_t *p, int32_t v)
{
	uint32_t u = (uint32_t)v;

	p[0] = (uint8_t)u;
	p[1] = (uint8_t)(u >> 8);
	p[2] = (uint8_t)(u >> 16);
	p[3] = (uint8_t)(u >> 24);
}

static int32_t abs_i32(int32_t v)
{
	if (v < 0)
		return -v;
	return v;
}

int32_t CanMonCount(int axis)
{
	if ((axis < 0) || (axis >= CAN_AXIS_N))
		return 0;
	return monCount[axis];
}

#if defined(STM32H743xx)

#define CAN_RAM  ((volatile uint32_t *)SRAMCAN_BASE)
#define CAN_FLSSA  0u
#define CAN_F0SA   16u
#define CAN_TBSA   80u
#define CAN_RX_N   16u
#define CAN_TX_N   4u

static void fdcan_put_std_filter(uint32_t idx, uint32_t id, uint32_t mask)
{
	/* SFT=2 classic mask, SFEC=1 FIFO0 */
	CAN_RAM[CAN_FLSSA + idx] = (2u << 30) | (1u << 27) | ((id & 0x7FFu) << 16)
		| (mask & 0x7FFu);
}

static int fdcan_wait_init(uint32_t want)
{
	uint32_t spin;

	for (spin = 0; spin < 1000000u; spin++)
	{
		if (((FDCAN1->CCCR & FDCAN_CCCR_INIT) != 0u) == (want != 0u))
			return 1;
	}
	return 0;
}

static void fdcan_init(void)
{
	uint32_t word;

	RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN;
	(void)RCC->AHB4ENR;
	RCC->APB1HENR |= RCC_APB1HENR_FDCANEN;
	(void)RCC->APB1HENR;
	RCC->D2CCIP1R &= ~RCC_D2CCIP1R_FDCANSEL; /* 00 = HSE 8 MHz */

	pinInit(PIN_CAN1_RX_PD0);
	pinInit(PIN_CAN1_TX_PD1);

	FDCAN1->CCCR |= FDCAN_CCCR_INIT;
	if (!fdcan_wait_init(1u))
		return;
	FDCAN1->CCCR |= FDCAN_CCCR_CCE;
	FDCAN1->CCCR &= ~(FDCAN_CCCR_FDOE | FDCAN_CCCR_BRSE);
	/* 8 MHz / 16 tq = 500 kbit/s */
	FDCAN1->NBTP = (1u << FDCAN_NBTP_NSJW_Pos)
		| (0u << FDCAN_NBTP_NBRP_Pos)
		| (12u << FDCAN_NBTP_NTSEG1_Pos)
		| (1u << FDCAN_NBTP_NTSEG2_Pos);
	FDCAN1->GFC = (2u << 4) | (2u << 2); /* reject non-matching std/ext */
	FDCAN1->SIDFC = (8u << 16) | CAN_FLSSA;
	FDCAN1->XIDFC = 0;
	FDCAN1->RXF0C = (CAN_RX_N << 16) | CAN_F0SA;
	FDCAN1->RXESC = 0; /* 8-byte data */
	FDCAN1->TXESC = 0;
	FDCAN1->TXBC = (CAN_TX_N << 24) | CAN_TBSA;
	FDCAN1->TXEFC = 0;
	for (word = 0; word < 128u; word++)
		CAN_RAM[word] = 0;
	fdcan_put_std_filter(0, CAN_ID_CNT_BASE, 0x7F8u);
	FDCAN1->CCCR &= ~FDCAN_CCCR_CCE;
	FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
	if (!fdcan_wait_init(0u))
		return;
	canReady = 1;
}

static void fdcan_rx_poll(void)
{
	uint32_t fill;
	uint32_t gi;
	uint32_t base;
	uint32_t w0;
	uint32_t id;
	int axis;
	uint8_t data[8];
	uint32_t w2;
	uint32_t w3;

	if (!canReady)
		return;
	fill = (FDCAN1->RXF0S & FDCAN_RXF0S_F0FL) >> FDCAN_RXF0S_F0FL_Pos;
	while (fill > 0u)
	{
		gi = (FDCAN1->RXF0S & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
		base = CAN_F0SA + (gi * 4u);
		w0 = CAN_RAM[base];
		id = (w0 >> 18) & 0x7FFu;
		w2 = CAN_RAM[base + 2u];
		w3 = CAN_RAM[base + 3u];
		data[0] = (uint8_t)w2;
		data[1] = (uint8_t)(w2 >> 8);
		data[2] = (uint8_t)(w2 >> 16);
		data[3] = (uint8_t)(w2 >> 24);
		data[4] = (uint8_t)w3;
		data[5] = (uint8_t)(w3 >> 8);
		data[6] = (uint8_t)(w3 >> 16);
		data[7] = (uint8_t)(w3 >> 24);
		FDCAN1->RXF0A = gi;
		if ((id >= CAN_ID_CNT_BASE) && (id < (CAN_ID_CNT_BASE + (uint32_t)CAN_AXIS_N)))
		{
			axis = (int)(id - CAN_ID_CNT_BASE);
			monCount[axis] = load_le_i32(&data[0]);
			monCountMs[axis] = load_le_i32(&data[4]);
		}
		fill = (FDCAN1->RXF0S & FDCAN_RXF0S_F0FL) >> FDCAN_RXF0S_F0FL_Pos;
	}
}

#elif defined(STM32F407xx)

static uint32_t f407_can_pclk(void)
{
	uint32_t ppre;
	uint32_t div;

	ppre = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
	div = 1u;
	if (ppre >= 4u)
		div = 2u << (ppre - 4u);
	return SystemCoreClock / div;
}

static void bxcan_init(void)
{
	uint32_t pclk;
	uint32_t brp;
	uint32_t spin;

	RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
	(void)RCC->AHB1ENR;
	RCC->APB1ENR |= RCC_APB1ENR_CAN1EN | RCC_APB1ENR_CAN2EN;
	(void)RCC->APB1ENR;

	pinInit(PIN_CAN1_RX_PD0);
	pinInit(PIN_CAN1_TX_PD1);

	CAN1->MCR |= CAN_MCR_INRQ;
	for (spin = 0; spin < 1000000u; spin++)
	{
		if ((CAN1->MSR & CAN_MSR_INAK) != 0u)
			break;
	}
	if ((CAN1->MSR & CAN_MSR_INAK) == 0u)
		return;
	CAN1->MCR &= ~(CAN_MCR_SLEEP | CAN_MCR_TTCM | CAN_MCR_ABOM | CAN_MCR_AWUM
		| CAN_MCR_NART | CAN_MCR_RFLM | CAN_MCR_TXFP);
	CAN1->MCR |= CAN_MCR_ABOM;
	pclk = f407_can_pclk();
	/* 16 tq, 500 kbit/s */
	brp = pclk / (500000u * 16u);
	if (brp < 1u)
		brp = 1u;
	CAN1->BTR = ((brp - 1u) & 0x3FFu)
		| (12u << 16) /* TS1 = 13 tq */
		| (1u << 20)  /* TS2 = 2 tq */
		| (1u << 24); /* SJW = 2 */
	CAN1->FMR |= CAN_FMR_FINIT;
	CAN1->FA1R &= ~1u;
	CAN1->FS1R |= 1u; /* 32-bit */
	CAN1->FM1R &= ~1u; /* mask */
	CAN1->FFA1R &= ~1u; /* FIFO0 */
	CAN1->sFilterRegister[0].FR1 = (CAN_ID_CNT_BASE << 21);
	CAN1->sFilterRegister[0].FR2 = (0x7F8u << 21);
	CAN1->FA1R |= 1u;
	CAN1->FMR &= ~CAN_FMR_FINIT;
	CAN1->MCR &= ~CAN_MCR_INRQ;
	for (spin = 0; spin < 1000000u; spin++)
	{
		if ((CAN1->MSR & CAN_MSR_INAK) == 0u)
			break;
	}
	if ((CAN1->MSR & CAN_MSR_INAK) != 0u)
		return;
	canReady = 1;
}

static void bxcan_tx_std(uint32_t id, const uint8_t data[8])
{
	uint32_t tsr;
	uint32_t mb;

	if (!canReady)
		return;
	tsr = CAN1->TSR;
	if ((tsr & CAN_TSR_TME0) != 0u)
		mb = 0;
	else if ((tsr & CAN_TSR_TME1) != 0u)
		mb = 1;
	else if ((tsr & CAN_TSR_TME2) != 0u)
		mb = 2;
	else
		return;
	CAN1->sTxMailBox[mb].TIR = (id << 21);
	CAN1->sTxMailBox[mb].TDTR = 8u;
	CAN1->sTxMailBox[mb].TDLR = (uint32_t)data[0]
		| ((uint32_t)data[1] << 8)
		| ((uint32_t)data[2] << 16)
		| ((uint32_t)data[3] << 24);
	CAN1->sTxMailBox[mb].TDHR = (uint32_t)data[4]
		| ((uint32_t)data[5] << 8)
		| ((uint32_t)data[6] << 16)
		| ((uint32_t)data[7] << 24);
	CAN1->sTxMailBox[mb].TIR |= CAN_TI0R_TXRQ;
}

static void bxcan_rx_poll(void)
{
	uint32_t id;
	int axis;
	uint8_t data[8];
	uint32_t rir;
	uint32_t rdlr;
	uint32_t rdhr;

	if (!canReady)
		return;
	while ((CAN1->RF0R & CAN_RF0R_FMP0) != 0u)
	{
		rir = CAN1->sFIFOMailBox[0].RIR;
		rdlr = CAN1->sFIFOMailBox[0].RDLR;
		rdhr = CAN1->sFIFOMailBox[0].RDHR;
		CAN1->RF0R |= CAN_RF0R_RFOM0;
		id = (rir >> 21) & 0x7FFu;
		data[0] = (uint8_t)rdlr;
		data[1] = (uint8_t)(rdlr >> 8);
		data[2] = (uint8_t)(rdlr >> 16);
		data[3] = (uint8_t)(rdlr >> 24);
		data[4] = (uint8_t)rdhr;
		data[5] = (uint8_t)(rdhr >> 8);
		data[6] = (uint8_t)(rdhr >> 16);
		data[7] = (uint8_t)(rdhr >> 24);
		if ((id >= CAN_ID_CNT_BASE) && (id < (CAN_ID_CNT_BASE + (uint32_t)CAN_AXIS_N)))
		{
			axis = (int)(id - CAN_ID_CNT_BASE);
			monCount[axis] = load_le_i32(&data[0]);
			monCountMs[axis] = load_le_i32(&data[4]);
		}
	}
}

#endif

void CanInit(void)
{
	int axis;

	for (axis = 0; axis < CAN_AXIS_N; axis++)
	{
		monCount[axis] = 0;
		monCountMs[axis] = 0;
		monCountPrev[axis] = 0;
		monFrozenTicks[axis] = 0;
		moveStartPos[axis] = 0;
		moveStartMon[axis] = 0;
	}
	moveStartValid = 0;
	canReady = 0;
	canVerifyAtMs = 0;
#if defined(STM32H743xx)
	fdcan_init();
#elif defined(STM32F407xx)
	bxcan_init();
#endif
}

static void can_report_move(void);

void CanService_1kHz(void)
{
#if defined(STM32H743xx)
	fdcan_rx_poll();
#elif defined(STM32F407xx)
	bxcan_rx_poll();
#endif
	if ((canVerifyAtMs != 0u) && (milliseconds >= canVerifyAtMs)
		&& !MotionDriveIsBusy())
	{
		canVerifyAtMs = 0;
		can_report_move();
	}
}

void CanBroadcast_100Hz(void)
{
#if defined(STM32F407xx)
	int axis;
	uint8_t data[8];
	int32_t count;

	if (!MotionIsMonitor())
		return;
	if (!canReady)
		return;
	for (axis = 0; axis < CAN_AXIS_N; axis++)
	{
		count = MonitorReadCount(axis);
		monCount[axis] = count;
		store_le_i32(&data[0], count);
		store_le_i32(&data[4], (int32_t)milliseconds);
		bxcan_tx_std(CAN_ID_CNT_BASE + (uint32_t)axis, data);
	}
#else
	(void)0;
#endif
}

void CanNoteMoveStart(void)
{
	int axis;

	if (MotionIsMonitor())
		return;
	for (axis = 0; axis < CAN_AXIS_N; axis++)
	{
		moveStartPos[axis] = Motors[axis].POSITION;
		moveStartMon[axis] = monCount[axis];
	}
	moveStartValid = 1;
	canVerifyAtMs = 0;
}

void CanVerifyAfterMove(void)
{
	if (MotionIsMonitor())
		return;
	if (!moveStartValid)
		return;
	canVerifyAtMs = milliseconds + 20u; /* wait for last 407 100 Hz frames */
}

static void can_report_move(void)
{
	int axis;
	int32_t d743;
	int32_t d407;
	int32_t err;
	int32_t errFlip;
	char note[120];
	const char *verdict;

	if (!moveStartValid)
		return;
	moveStartValid = 0;
	for (axis = 0; axis < CAN_AXIS_N; axis++)
	{
		d743 = Motors[axis].POSITION - moveStartPos[axis];
		d407 = monCount[axis] - moveStartMon[axis];
		if ((abs_i32(d743) < 1) && (abs_i32(d407) < 1) && (axis != (int)M_Y)
			&& (axis != (int)M_Z))
			continue;
		err = abs_i32(d743 - d407);
		errFlip = abs_i32(d743 + d407);
		if (err > errFlip)
			err = errFlip;
		if (err <= CAN_PULSE_SLACK)
			verdict = "OK";
		else
			verdict = "MISS";
		snprintf(note, sizeof(note),
			"%c 743=%ld 407=%ld d743=%ld d407=%ld %s",
			axisLetter[axis],
			(long)Motors[axis].POSITION, (long)monCount[axis],
			(long)d743, (long)d407, verdict);
		sendHostMsg("CAN", note);
	}
}

void CanVerify_10Hz(void)
{
	int axis;
	int32_t now;
	char note[80];

	if (MotionIsMonitor())
		return;
	if (!MotionDriveIsBusy())
	{
		for (axis = 0; axis < CAN_AXIS_N; axis++)
			monFrozenTicks[axis] = 0;
		return;
	}
	for (axis = 0; axis < CAN_AXIS_N; axis++)
	{
		if (Motors[axis].PULSES_TO_GO <= 0)
		{
			monFrozenTicks[axis] = 0;
			continue;
		}
		now = monCount[axis];
		if (now == monCountPrev[axis])
		{
			if (monFrozenTicks[axis] < 250u)
				monFrozenTicks[axis]++;
			if (monFrozenTicks[axis] == 3u)
			{
				snprintf(note, sizeof(note),
					"STALL %c 407=%ld togo=%ld",
					axisLetter[axis], (long)now,
					(long)Motors[axis].PULSES_TO_GO);
				sendHostMsg("CAN", note);
			}
		}
		else
			monFrozenTicks[axis] = 0;
		monCountPrev[axis] = now;
	}
}
