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

volatile int32_t X_407_PulseCount;
volatile int32_t Y_407_PulseCount;
volatile int32_t Z_407_PulseCount;
volatile int32_t A_407_PulseCount;
volatile int32_t B_407_PulseCount;
volatile int32_t C_407_PulseCount;

static volatile int32_t *const pulse407Shadow[CAN_AXIS_N] = {
	&X_407_PulseCount, &Y_407_PulseCount, &Z_407_PulseCount,
	&A_407_PulseCount, &B_407_PulseCount, &C_407_PulseCount
};

static volatile int32_t monCount[CAN_AXIS_N]; /* alias via shadow; keep for compare */
static volatile uint32_t monCountMs[CAN_AXIS_N];
static volatile uint16_t monPwmUs[CAN_AXIS_N]; /* 407 DIR high time, µs */
static int32_t monCountPrev[CAN_AXIS_N];
static uint8_t monFrozenTicks[CAN_AXIS_N];
static int32_t moveStartPos[CAN_AXIS_N];
static int32_t moveStartMon[CAN_AXIS_N];
static uint8_t moveStartValid;
static uint8_t canReady;
static uint32_t canVerifyAtMs;
static int32_t pulseOrigin[CAN_AXIS_N]; /* POSITION at last M218 / G28 */
static uint8_t zeroPendingMask;
static uint8_t zeroTries[CAN_AXIS_N];
static uint32_t zeroSentAtMs[CAN_AXIS_N];
static uint32_t rxAtMs[CAN_AXIS_N];
static uint32_t rxCountFrames;
static uint32_t rxAnyFrames;
static uint32_t lastRxId;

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
	return *pulse407Shadow[axis];
}

int32_t CanMonPwmUs(int axis)
{
	if ((axis < 0) || (axis >= CAN_AXIS_N))
		return 0;
	return (int32_t)monPwmUs[axis];
}

/* Count frame bytes 4..7 carry the DIR high time when bytes 6..7 are the mark.
   Returns 1 when this frame is a pulse-width report, and forces count to 0. */
static int take_pwm_us(int axis, uint8_t data[8], int32_t *count)
{
	uint16_t mark;

	if ((axis < 0) || (axis >= CAN_AXIS_N) || (count == 0))
		return 0;
	mark = (uint16_t)data[6] | ((uint16_t)data[7] << 8);
	if (mark != (uint16_t)CAN_MARK_PWMUS)
	{
		monPwmUs[axis] = 0;
		return 0;
	}
	monPwmUs[axis] = (uint16_t)data[4] | ((uint16_t)data[5] << 8);
	*count = 0; /* capture-timer CNT is not a step count */
	return 1;
}

static void shadow_set(int axis, int32_t count)
{
	if ((axis < 0) || (axis >= CAN_AXIS_N))
		return;
	*pulse407Shadow[axis] = count;
	monCount[axis] = count;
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
	FDCAN1->CCCR &= ~FDCAN_CCCR_CSR;
	{
		uint32_t spin;
		for (spin = 0; spin < 100000u; spin++)
		{
			if ((FDCAN1->CCCR & FDCAN_CCCR_CSA) == 0u)
				break;
		}
	}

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
	/* Unmatched standard IDs → FIFO0. Reject was dropping 407 count frames. */
	FDCAN1->GFC = (0u << 4) | (2u << 2);
	/* SA fields are bits [15:2]: write word index << 2. */
	FDCAN1->SIDFC = (8u << 16) | (CAN_FLSSA << 2);
	FDCAN1->XIDFC = 0;
	FDCAN1->RXF0C = (CAN_RX_N << 16) | (CAN_F0SA << 2);
	FDCAN1->RXESC = 0; /* 8-byte data */
	FDCAN1->TXESC = 0;
	/* 1 dedicated TX buffer at word CAN_TBSA. NDTB is bits [21:16], not
	   bit 0 — that left NDTB=0 so 0x207 zero never left the 743. */
	FDCAN1->TXBC = (1u << FDCAN_TXBC_NDTB_Pos) | (CAN_TBSA << FDCAN_TXBC_TBSA_Pos);
	FDCAN1->TXEFC = 0;
	for (word = 0; word < 128u; word++)
		CAN_RAM[word] = 0;
	fdcan_put_std_filter(0, CAN_ID_CNT_BASE, 0x7F8u); /* 0x200..0x207 */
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
		lastRxId = id;
		rxAnyFrames++;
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
			int32_t count;

			axis = (int)(id - CAN_ID_CNT_BASE);
			count = load_le_i32(&data[0]);
			if (!take_pwm_us(axis, data, &count))
			{
				/* M94 inverts the DIR pin; 407 CNT follows the pin. A (TIM2)
				   is inverted in 407 hardware so do not flip it again. */
				if ((axis != (int)M_A) &&
					(Motors[axis].Direction.InvertDefault == YES))
					count = -count;
			}
			shadow_set(axis, count);
			monCountMs[axis] = load_le_i32(&data[4]);
			rxAtMs[axis] = milliseconds;
			rxCountFrames++;
		}
		fill = (FDCAN1->RXF0S & FDCAN_RXF0S_F0FL) >> FDCAN_RXF0S_F0FL_Pos;
	}
}

static void fdcan_tx_std(uint32_t id, const uint8_t data[8])
{
	uint32_t base;
	uint32_t w2;
	uint32_t w3;
	uint32_t spin;

	if (!canReady)
		return;
	for (spin = 0; spin < 200000u; spin++)
	{
		if ((FDCAN1->TXBRP & 1u) == 0u)
			break;
	}
	if ((FDCAN1->TXBRP & 1u) != 0u)
		return;
	base = CAN_TBSA;
	CAN_RAM[base] = (id & 0x7FFu) << 18; /* STDID [28:18] */
	CAN_RAM[base + 1u] = (8u << 16); /* classic DLC=8 */
	w2 = (uint32_t)data[0]
		| ((uint32_t)data[1] << 8)
		| ((uint32_t)data[2] << 16)
		| ((uint32_t)data[3] << 24);
	w3 = (uint32_t)data[4]
		| ((uint32_t)data[5] << 8)
		| ((uint32_t)data[6] << 16)
		| ((uint32_t)data[7] << 24);
	CAN_RAM[base + 2u] = w2;
	CAN_RAM[base + 3u] = w3;
	__DSB();
	FDCAN1->TXBAR = 1u;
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
	/* APB1 is 42 MHz. 16 tq cannot hit 500 kbit/s (42e6/16 is not
	   500 k * integer) and landed at 525 kbit/s — 743 HSE/16 is 500 k,
	   so 407 TX got ACK errors and 743 rx stayed 0. 14 tq * BRP 6 = 84
	   clocks/bit = 500 kbit/s, sample 12/14 ≈ 743's 14/16. */
	if (pclk == 42000000u)
	{
		CAN1->BTR = ((6u - 1u) & 0x3FFu)
			| ((11u - 1u) << 16) /* TS1 = 11 */
			| ((2u - 1u) << 20)  /* TS2 = 2 */
			| ((1u - 1u) << 24); /* SJW = 1 */
	}
	else
	{
		/* Fallback: 6 tq like Hydra (1+3+2), BRP = pclk / 3e6. */
		brp = pclk / (500000u * 6u);
		if (brp < 1u)
			brp = 1u;
		CAN1->BTR = ((brp - 1u) & 0x3FFu)
			| ((3u - 1u) << 16)
			| ((2u - 1u) << 20)
			| ((1u - 1u) << 24);
	}
	CAN1->FMR |= CAN_FMR_FINIT;
	CAN1->FA1R &= ~1u;
	CAN1->FS1R |= 1u; /* 32-bit */
	CAN1->FM1R &= ~1u; /* mask */
	CAN1->FFA1R &= ~1u; /* FIFO0 */
	CAN1->sFilterRegister[0].FR1 = (CAN_ID_CNT_BASE << 21);
	CAN1->sFilterRegister[0].FR2 = (0x7F8u << 21);
	CAN1->FA1R |= 1u; /* 0x200..0x207 includes ZERO 0x207 */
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
	{
		uint32_t spin;

		/* Wait for a mailbox. Dropping A/B/C made 743 report 407=0 while
		   the 407 LCD was counting. */
		for (spin = 0; spin < 200000u; spin++)
		{
			tsr = CAN1->TSR;
			if ((tsr & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)) != 0u)
				break;
		}
	}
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
			int32_t count;

			axis = (int)(id - CAN_ID_CNT_BASE);
			count = load_le_i32(&data[0]);
			if (!take_pwm_us(axis, data, &count))
				monCountMs[axis] = load_le_i32(&data[4]);
			shadow_set(axis, count);
		}
		if ((id == CAN_ID_ZERO) && (data[1] == CAN_MARK_DRIVE))
			MonitorApplyDriveMask(data[2]);
		if ((id == CAN_ID_ZERO) && (data[1] == 0xA5u))
		{
			char znote[32];

			axis = (int)data[0];
			if (axis == 0xFF)
			{
				for (axis = 0; axis < CAN_AXIS_N; axis++)
					MonitorZeroCount(axis);
				sendHostMsg("407", "ZERO all");
			}
			else if ((axis >= 0) && (axis < CAN_AXIS_N))
			{
				MonitorZeroCount(axis);
				snprintf(znote, sizeof(znote), "ZERO %c", axisLetter[axis]);
				sendHostMsg("407", znote);
			}
		}
	}
}

#endif

void CanInit(void)
{
	int axis;

	for (axis = 0; axis < CAN_AXIS_N; axis++)
	{
		shadow_set(axis, 0);
		monCountMs[axis] = 0;
		monCountPrev[axis] = 0;
		monFrozenTicks[axis] = 0;
		moveStartPos[axis] = 0;
		moveStartMon[axis] = 0;
		pulseOrigin[axis] = 0;
		zeroTries[axis] = 0;
		zeroSentAtMs[axis] = 0;
		rxAtMs[axis] = 0;
	}
	moveStartValid = 0;
	canReady = 0;
	canVerifyAtMs = 0;
	zeroPendingMask = 0;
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
	{
		int axis;
		uint8_t data[8];
		int i;
		char note[64];

		for (axis = 0; axis < CAN_AXIS_N; axis++)
		{
			if ((zeroPendingMask & (uint8_t)(1u << axis)) == 0u)
				continue;
			/* Wait for a 407 count frame after the zero TX. Local
			   shadow_set(0) used to clear this on the first 1 kHz tick. */
			if ((rxAtMs[axis] >= zeroSentAtMs[axis])
				&& (abs_i32(monCount[axis]) <= 4))
			{
				zeroPendingMask &= (uint8_t)~(1u << axis);
				continue;
			}
			if (((milliseconds - zeroSentAtMs[axis]) >= 50u)
				&& (zeroTries[axis] < 20u))
			{
				zeroTries[axis]++;
				zeroSentAtMs[axis] = milliseconds;
				for (i = 0; i < 8; i++)
					data[i] = 0;
				data[0] = (uint8_t)axis;
				data[1] = 0xA5u;
				fdcan_tx_std(CAN_ID_ZERO, data);
			}
			else if ((zeroTries[axis] >= 20u)
				&& ((milliseconds - zeroSentAtMs[axis]) >= 200u))
			{
				zeroPendingMask &= (uint8_t)~(1u << axis);
				snprintf(note, sizeof(note),
					"TXFAIL %c 407=%ld psr=0x%lX tsb=0x%lX",
					axisLetter[axis], (long)monCount[axis],
					(unsigned long)FDCAN1->PSR,
					(unsigned long)FDCAN1->TXBTO);
				sendHostMsg("PC", note);
			}
		}
	}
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

void CanBroadcast_10Hz(void)
{
#if defined(STM32F407xx)
	int axis;
	uint8_t data[8];
	int32_t count;
	int32_t widthUs[CAN_AXIS_N];
	char widthNote[96];

	if (!MotionIsMonitor())
		return;
	for (axis = 0; axis < CAN_AXIS_N; axis++)
		widthUs[axis] = 0;
	for (axis = 0; axis < CAN_AXIS_N; axis++)
	{
		int32_t pulseUs;

		count = MonitorReadCount(axis);
		if (MonitorPwmActive(axis))
		{
			pulseUs = MonitorReadPwmUs(axis);
			if (pulseUs < 0)
				pulseUs = 0;
			widthUs[axis] = pulseUs;
			count = 0;
			store_le_i32(&data[0], 0);
			data[4] = (uint8_t)((uint32_t)pulseUs & 0xFFu);
			data[5] = (uint8_t)(((uint32_t)pulseUs >> 8) & 0xFFu);
			data[6] = (uint8_t)(CAN_MARK_PWMUS & 0xFFu);
			data[7] = (uint8_t)(CAN_MARK_PWMUS >> 8);
		}
		else
		{
			store_le_i32(&data[0], count);
			store_le_i32(&data[4], (int32_t)milliseconds);
		}
		shadow_set(axis, count);
		/* CAN TX waits until the 743 is listening. The VCP line does not. */
		if (canReady && (milliseconds >= 2000u))
			bxcan_tx_std(CAN_ID_CNT_BASE + (uint32_t)axis, data);
	}
	snprintf(widthNote, sizeof(widthNote),
		"X=%ld Y=%ld Z=%ld A=%ld B=%ld C=%ld Ch=%u Cp=%u",
		(long)widthUs[0], (long)widthUs[1], (long)widthUs[2],
		(long)widthUs[3], (long)widthUs[4], (long)widthUs[5],
		(unsigned)MonitorPwmRawHigh(5), (unsigned)MonitorPwmRawPeriod(5));
	sendHostMsg("PW", widthNote);
	{
		static uint8_t bcastNote;
		char note[120];

		bcastNote++;
		if (bcastNote >= 10u)
		{
			bcastNote = 0;
			snprintf(note, sizeof(note),
				"TX X=%ld Y=%ld Z=%ld A=%ld B=%ld C=%ld esr=0x%lX",
				(long)MonitorReadCount(0), (long)MonitorReadCount(1),
				(long)MonitorReadCount(2), (long)MonitorReadCount(3),
				(long)MonitorReadCount(4), (long)MonitorReadCount(5),
				(unsigned long)CAN1->ESR);
			sendHostMsg("407", note);
		}
	}
#else
	(void)0;
#endif
}

void CanPulseZero(int axis)
{
	uint8_t data[8];
	int i;
	char note[48];

	if (axis < 0)
	{
		for (i = 0; i < CAN_AXIS_N; i++)
		{
			if (Motors[i].MotorInstalled)
				CanPulseZero(i);
		}
		return;
	}
	if (axis >= CAN_AXIS_N)
		return;
	pulseOrigin[axis] = Motors[axis].POSITION;
	/* Do not shadow_set(0) here: that made 1 kHz think 407 was already 0
	   and it stopped retrying while CNT was still the home-seek count. */
	zeroPendingMask |= (uint8_t)(1u << axis);
	zeroTries[axis] = 1;
	zeroSentAtMs[axis] = milliseconds;
#if defined(STM32H743xx)
	for (i = 0; i < 8; i++)
		data[i] = 0;
	data[0] = (uint8_t)axis;
	data[1] = 0xA5u;
	fdcan_tx_std(CAN_ID_ZERO, data);
	snprintf(note, sizeof(note), "ZERO %c origin=%ld psr=0x%lX tsb=0x%lX",
		axisLetter[axis], (long)pulseOrigin[axis],
		(unsigned long)FDCAN1->PSR,
		(unsigned long)FDCAN1->TXBTO);
	sendHostMsg("PC", note);
#elif defined(STM32F407xx)
	MonitorZeroCount(axis);
	(void)data;
	snprintf(note, sizeof(note), "ZERO %c origin=%ld",
		axisLetter[axis], (long)pulseOrigin[axis]);
	sendHostMsg("PC", note);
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
	canVerifyAtMs = milliseconds + 150u; /* last 407 10 Hz count frame */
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

void CanAnnounceDriveMode(void)
{
#if defined(STM32H743xx)
	uint8_t data[8];
	int axis;
	uint8_t mask;
	int byteIndex;

	mask = 0;
	for (axis = 0; axis < CAN_AXIS_N; axis++)
	{
		if (Motors[axis].DriveMode != 0)
			mask |= (uint8_t)(1u << axis);
	}
	for (byteIndex = 0; byteIndex < 8; byteIndex++)
		data[byteIndex] = 0;
	data[0] = 0xFFu;
	data[1] = CAN_MARK_DRIVE;
	data[2] = mask;
	fdcan_tx_std(CAN_ID_ZERO, data);
#else
	return;
#endif
}

void CanVerify_10Hz(void)
{
	int axis;
	int32_t now;
	int32_t since;
	int32_t err;
	int n;
	char note[200];

	if (MotionIsMonitor())
		return;
	CanAnnounceDriveMode();
	if (MotionDriveIsBusy())
	{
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
	else
	{
		for (axis = 0; axis < CAN_AXIS_N; axis++)
			monFrozenTicks[axis] = 0;
	}
	n = 0;
	note[0] = 0;
	for (axis = 0; axis < CAN_AXIS_N; axis++)
	{
		since = Motors[axis].POSITION;
		err = since - CanMonCount(axis);
		n += snprintf(note + n, sizeof(note) - (uint32_t)n,
			"%s%c=%ld/%ld/%ld",
			(n > 0) ? " " : "",
			axisLetter[axis],
			(long)since, (long)CanMonCount(axis), (long)err);
		if (n >= (int)sizeof(note) - 8)
			break;
	}
#if defined(STM32H743xx)
	n += snprintf(note + n, sizeof(note) - (uint32_t)n,
		" rx=%lu any=%lu last=0x%lX psr=0x%lX",
		(unsigned long)rxCountFrames, (unsigned long)rxAnyFrames,
		(unsigned long)lastRxId, (unsigned long)FDCAN1->PSR);
#else
	n += snprintf(note + n, sizeof(note) - (uint32_t)n, " rx=%lu",
		(unsigned long)rxCountFrames);
#endif
	sendHostMsg("PC", note);
	{
		char width[80];

		snprintf(width, sizeof(width),
			"X=%u Y=%u Z=%u A=%u B=%u C=%u",
			(unsigned)monPwmUs[0], (unsigned)monPwmUs[1],
			(unsigned)monPwmUs[2], (unsigned)monPwmUs[3],
			(unsigned)monPwmUs[4], (unsigned)monPwmUs[5]);
		sendHostMsg("PW", width);
	}
}
