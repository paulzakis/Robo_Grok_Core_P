////////////////////////////////////////////////////////////////////////////////
//
// File:    usb_otg_cdc.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: COMM Hardware Access Layer for Com[0] using TinyUSB DWC2 CDC.
//          Runtime is non-blocking. F100HZ calls UsbCdc_Service() which
//          runs tud_task_ext(0) and ComHw_PushRx() into Com[0].RxBuffer.
//          IRQ only queues events. Blocking waits only in InitUsbCdc().
//
////////////////////////////////////////////////////////////////////////////////

#include <stdio.h>
#include "Main.h"
#include "usb_otg_cdc.h"
#include "tusb.h"

uint32_t UsbCdcConfigured;
uint32_t UsbGsnpsid;
uint32_t UsbGccfg;
uint32_t UsbIrqCount;
static uint32_t usb_was_mounted;

void OTG_FS_IRQHandler(void)
{
	UsbIrqCount++;
	tud_int_handler(0);
}

static void usb_clock_pins(void)
{
	uint32_t n;

	pinInit(PIN_USB_DM);
	pinInit(PIN_USB_DP);

#if defined(STM32H743xx)
	/* VDD33USB is supplied from the board 3.3 V. Detector only; USBREGEN
	   is the 5 V->3.3 V PHY regulator and is not used in FS (AN2606). */
	PWR->CR3 &= ~PWR_CR3_USBREGEN;
	PWR->CR3 |= PWR_CR3_USB33DEN;
	for (n = 0; n < 100000u; n++)
	{
		if (PWR->CR3 & PWR_CR3_USB33RDY)
			break;
	}

	SYSCFG->CCCSR |= SYSCFG_CCCSR_EN;

	/* PLL3: HSE 8 MHz / M=1 * N=24 / Q=4 = 48 MHz.
	   Input 8 MHz (RGE 8-16), VCO 192 MHz (medium 150-420). */
	RCC->CR &= ~RCC_CR_PLL3ON;
	for (n = 0; n < 10000u; n++)
	{
		if ((RCC->CR & RCC_CR_PLL3RDY) == 0u)
			break;
	}
	RCC->PLLCKSELR = (RCC->PLLCKSELR & ~RCC_PLLCKSELR_DIVM3_Msk)
		| (1u << RCC_PLLCKSELR_DIVM3_Pos);
	RCC->PLLCFGR = (RCC->PLLCFGR
		& ~(RCC_PLLCFGR_PLL3RGE | RCC_PLLCFGR_PLL3VCOSEL | RCC_PLLCFGR_PLL3FRACEN))
		| RCC_PLLCFGR_DIVQ3EN
		| RCC_PLLCFGR_PLL3VCOSEL
		| RCC_PLLCFGR_PLL3RGE_3;
	RCC->PLL3FRACR = 0;
	RCC->PLL3DIVR = ((24u - 1u) << RCC_PLL3DIVR_N3_Pos)
		| ((2u - 1u) << RCC_PLL3DIVR_P3_Pos)
		| ((4u - 1u) << RCC_PLL3DIVR_Q3_Pos)
		| ((2u - 1u) << RCC_PLL3DIVR_R3_Pos);
	RCC->CR |= RCC_CR_PLL3ON;
	for (n = 0; n < 100000u; n++)
	{
		if (RCC->CR & RCC_CR_PLL3RDY)
			break;
	}

	RCC->CR |= RCC_CR_HSI48ON;
	for (n = 0; n < 100000u; n++)
	{
		if (RCC->CR & RCC_CR_HSI48RDY)
			break;
	}

	if (RCC->CR & RCC_CR_PLL3RDY)
		RCC->D2CCIP2R = (RCC->D2CCIP2R & ~RCC_D2CCIP2R_USBSEL)
			| RCC_D2CCIP2R_USBSEL_1; /* pll3_q = 48 MHz */
	else
		RCC->D2CCIP2R = (RCC->D2CCIP2R & ~RCC_D2CCIP2R_USBSEL)
			| (3u << RCC_D2CCIP2R_USBSEL_Pos); /* HSI48 fallback */

	RCC->AHB1ENR |= RCC_AHB1ENR_USB2OTGFSEN;
	(void)RCC->AHB1ENR;
	RCC->AHB1RSTR |= RCC_AHB1RSTR_USB2OTGFSRST;
	for (n = 0; n < 100u; n++)
		(void)RCC->AHB1RSTR;
	RCC->AHB1RSTR &= ~RCC_AHB1RSTR_USB2OTGFSRST;
	for (n = 0; n < 1000u; n++)
		(void)RCC->AHB1ENR;
#if defined(RCC_AHB1LPENR_USB2OTGFSULPILPEN)
	RCC->AHB1LPENR &= ~RCC_AHB1LPENR_USB2OTGFSULPILPEN;
#endif

	RCC->APB1HENR |= RCC_APB1HENR_CRSEN;
	(void)RCC->APB1HENR;
	CRS->CFGR = (CRS->CFGR & ~CRS_CFGR_SYNCSRC) | CRS_CFGR_SYNCSRC_1;
	CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;
#else
	(void)n;
	RCC->AHB2ENR |= RCC_AHB2ENR_OTGFSEN;
	(void)RCC->AHB2ENR;
#endif
}

void InitUsbCdc(void)
{
	UsbCdcConfigured = 0;
	usb_was_mounted = 0;
	UsbGsnpsid = 0;
	UsbGccfg = 0;
	UsbIrqCount = 0;
	usb_clock_pins();
	NVIC_SetPriority(OTG_FS_IRQn, 5u);
	tud_init(BOARD_TUD_RHPORT);
#if defined(STM32H743xx)
	/* PA9 is USART1 TX, not OTG_FS_VBUS. Disable analog VBUS detect and
	   force B-session / VBUS-valid. Cube waits after FDMOD. */
	USB_OTG_FS->GCCFG &= ~USB_OTG_GCCFG_VBDEN;
	USB_OTG_FS->GOTGCTL |= USB_OTG_GOTGCTL_BVALOEN | USB_OTG_GOTGCTL_BVALOVAL
		| USB_OTG_GOTGCTL_VBVALOEN | USB_OTG_GOTGCTL_VBVALOVAL;
	WaitMsec(25u);
#endif
	UsbGsnpsid = *(volatile uint32_t *)((uint32_t)USB_OTG_FS + 0x40u);
	UsbGccfg = USB_OTG_FS->GCCFG;
}

void UsbCdc_Service(void)
{
	uint8_t buf[64];
	uint32_t n;
	uint32_t i;
	COMPORT *com = &Com[COM_USB];

	/* timeout 0: return immediately if the event queue is empty. */
	tud_task_ext(0, false);

	UsbCdcConfigured = tud_mounted() ? 1u : 0u;
	UsbGsnpsid = *(volatile uint32_t *)((uint32_t)USB_OTG_FS + 0x40u);
	UsbGccfg = USB_OTG_FS->GCCFG;

	/* Same as UART: announce when the host attaches (ROBO25 BOOTUP -> master). */
	if ((UsbCdcConfigured != 0u) && (usb_was_mounted == 0u))
		sendRevisionString(com, "PingReply");
	usb_was_mounted = UsbCdcConfigured;

	/* Drain CDC RX into Com[0].RxBuffer. Harvest_Parse classifies and parses. */
	for (i = 0; i < 4u; i++)
	{
		n = tud_cdc_available();
		if (n == 0u)
			break;
		if (n > sizeof(buf))
			n = sizeof(buf);
		n = tud_cdc_read(buf, n);
		if (n == 0u)
			break;
		ComHw_PushRx(com, buf, (uint16_t)n);
	}

	UsbCdc_TryTx(com);
}

void PingUsb(void)
{
	if (TestHeartbeatEnable == 0u)
		return;
	if (UsbCdcConfigured == 0u)
		return;
	{
		char line[24];
		sprintf(line, "Test A%u\n", (unsigned)MY_CAN_ADDRESS);
		AddSerialStringToBuffer(&Com[COM_USB].TxBuffer, line);
	}
}

void UsbCdc_TryTx(COMPORT *com)
{
	uint8_t buf[64];
	uint32_t room;
	uint32_t n;
	uint32_t i;
	uint32_t wr;
	uint32_t ack_n;
	uint32_t data_n;

	/* ROBO25 PrintCheck: ACK first, and only if the host may send another line. */
	if ((com == 0) || (UsbCdcConfigured == 0u))
		return;
	if (!tud_mounted())
		return;

	room = tud_cdc_write_available();
	if (room == 0u)
		return;
	if (room > sizeof(buf))
		room = sizeof(buf);

	n = 0;
	ack_n = 0;
	while ((n < room) && com->AcksWaiting && SerialCanAck(com))
	{
		buf[n++] = (uint8_t)ASCII_ACK;
		com->AcksWaiting--;
		ack_n++;
	}
	if ((com->TxBuffer.buffer != 0) && (n < room))
	{
		for (i = n; i < room; i++)
		{
			if (com->TxBuffer.Head == com->TxBuffer.Tail)
				break;
			buf[i] = com->TxBuffer.buffer[com->TxBuffer.Tail];
			com->TxBuffer.Tail++;
			com->TxBuffer.Tail &= (uint16_t)(com->TxBuffer.Buffer_Size - 1u);
			n++;
		}
	}
	if (n == 0u)
		return;

	wr = tud_cdc_write(buf, n);
	data_n = n - ack_n;
	if (wr < n)
	{
		uint32_t sent_acks = (wr > ack_n) ? ack_n : wr;
		uint32_t sent_data = (wr > ack_n) ? (wr - ack_n) : 0u;
		uint32_t unsent_data = data_n - sent_data;

		com->AcksWaiting += (ack_n - sent_acks);
		if (unsent_data != 0u)
		{
			com->TxBuffer.Tail = (uint16_t)((com->TxBuffer.Tail + com->TxBuffer.Buffer_Size - unsent_data)
				& (com->TxBuffer.Buffer_Size - 1u));
		}
	}
	com->NumberOfCharactersSent += wr;
	(void)tud_cdc_write_flush();
}

void InitComHardware(void)
{
	uint32_t i;

	Com[COM_USB].HwKind = COM_HW_USB;
	MasterCommPort = &Com[COM_USB];
	InitUsbCdc();
	for (i = 0; i < (uint32_t)SERIAL_UART_NUM; i++)
		Init_Uart((uint8_t)i);
}
