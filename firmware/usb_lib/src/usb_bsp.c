////////////////////////////////////////////////////////////////////////////////
//
// File:    usb_bsp.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Board support for the ST USB OTG device library. Register-level
//          clocks, pins, and IRQ. F407 OTG FS and H743 USB2 OTG FS.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"
#include "usb_bsp.h"
#include "usbd_conf.h"

extern USB_OTG_CORE_HANDLE USB_OTG_dev;
extern uint32_t USBD_OTG_ISR_Handler(USB_OTG_CORE_HANDLE *pdev);

void BSP_Init(void)
{
}

void USB_OTG_BSP_Init(USB_OTG_CORE_HANDLE *pdev)
{
	uint32_t n;

	(void)pdev;

	pinInit(PIN_USB_DM);
	pinInit(PIN_USB_DP);

#if defined(STM32H743xx)
	PWR->CR3 |= PWR_CR3_USB33DEN | PWR_CR3_USBREGEN;

	RCC->CR |= RCC_CR_HSI48ON;
	for (n = 0; n < 100000u; n++)
	{
		if (RCC->CR & RCC_CR_HSI48RDY)
			break;
	}
	RCC->D2CCIP2R = (RCC->D2CCIP2R & ~RCC_D2CCIP2R_USBSEL) | (3u << RCC_D2CCIP2R_USBSEL_Pos);
	RCC->AHB1ENR |= RCC_AHB1ENR_USB2OTGFSEN;
	(void)RCC->AHB1ENR;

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

void USB_OTG_BSP_EnableInterrupt(USB_OTG_CORE_HANDLE *pdev)
{
	(void)pdev;
#if defined(STM32H743xx)
	/* Force B-session valid; no VBUS pin on this board. */
	{
		USB_OTG_CORE_HANDLE *dev = &USB_OTG_dev;
		if (dev->regs.GREGS != 0)
		{
			dev->regs.GREGS->GOTGCTL |= (1u << 6) | (1u << 7) | (1u << 2) | (1u << 3);
		}
	}
#endif
	NVIC_SetPriority(OTG_FS_IRQn, 5u);
	NVIC_EnableIRQ(OTG_FS_IRQn);
}

void USB_OTG_BSP_uDelay(const uint32_t usec)
{
	uint32_t n;
	uint32_t loops;
	volatile uint32_t i;

	loops = SystemCoreClock / 1000000u;
	if (loops == 0u)
		loops = 1u;
	n = loops * usec / 5u;
	if (n == 0u)
		n = 1u;
	for (i = 0; i < n; i++)
		;
}

void USB_OTG_BSP_mDelay(const uint32_t msec)
{
	USB_OTG_BSP_uDelay(msec * 1000u);
}

void OTG_FS_IRQHandler(void)
{
	USBD_OTG_ISR_Handler(&USB_OTG_dev);
}

void OTG_FS_WKUP_IRQHandler(void)
{
}
