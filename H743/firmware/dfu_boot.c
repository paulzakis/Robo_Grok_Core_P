////////////////////////////////////////////////////////////////////////////////
//
// File:    dfu_boot.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Jump to the ST USB DFU ROM after M997. Magic lives in .noinit so
//          BSS wipe does not clear it across NVIC_SystemReset.
//
////////////////////////////////////////////////////////////////////////////////

#include "dfu_boot.h"

#if defined(STM32H743xx)
#include "stm32h7xx.h"
#define DFU_SYSMEM  0x1FF09800u
#else
#include "stm32f4xx.h"
#define DFU_SYSMEM  0x1FFF0000u
#endif

#define DFU_BOOT_MAGIC  0x44465531u  /* 'DFU1' */

volatile uint32_t DfuBootMagic __attribute__((section(".noinit"), aligned(32)));

#if defined(STM32H743xx)
static void h743_drop_usb(void)
{
	volatile uint32_t wait;
	USB_OTG_DeviceTypeDef *usbDevice;

	/* Soft-disconnect, then release the USB core. Leaving AHB reset
	   asserted, or GRSTCTL.CSRST stuck, makes the ROM DFU pull-up stay off. */
	NVIC_DisableIRQ(OTG_FS_IRQn);
	RCC->AHB1ENR |= RCC_AHB1ENR_USB2OTGFSEN;
	(void)RCC->AHB1ENR;
	RCC->AHB1RSTR &= ~RCC_AHB1RSTR_USB2OTGFSRST;
	usbDevice = (USB_OTG_DeviceTypeDef *)((uint32_t)USB_OTG_FS + USB_OTG_DEVICE_BASE);
	usbDevice->DCTL |= USB_OTG_DCTL_SDIS;
	USB_OTG_FS->GCCFG = 0u;
	USB_OTG_FS->GOTGCTL &= ~(USB_OTG_GOTGCTL_BVALOEN | USB_OTG_GOTGCTL_BVALOVAL
		| USB_OTG_GOTGCTL_VBVALOEN | USB_OTG_GOTGCTL_VBVALOVAL);
	for (wait = 0u; wait < 20000000u; wait++) __asm volatile ("nop"); /* host must see the CDC drop before ROM DFU */
	RCC->AHB1RSTR |= RCC_AHB1RSTR_USB2OTGFSRST;
	for (wait = 0u; wait < 1000u; wait++) (void)RCC->AHB1RSTR;
	RCC->AHB1RSTR &= ~RCC_AHB1RSTR_USB2OTGFSRST;
	(void)RCC->AHB1RSTR;
}

static void h743_arm_usb48(void)
{
	volatile uint32_t wait;

	/* After system reset the USB kernel clock is off. A debugger session
	   showed GRSTCTL.CSRST never finishes on HSI48 alone, so the ROM leaves
	   D+ down. PLL3Q at 48 MHz from HSI lets the ROM finish its own USB
	   reset. The ROM then switches USBSEL to HSI48 and enumerates DFU.
	   Do not set PHYSEL here: the ROM must start from a clean OTG core. */
	RCC->CR |= RCC_CR_HSI48ON;
	for (wait = 0u; wait < 1000000u; wait++) if (RCC->CR & RCC_CR_HSI48RDY) break;

	RCC->CR &= ~RCC_CR_PLL3ON;
	for (wait = 0u; wait < 10000u; wait++) if ((RCC->CR & RCC_CR_PLL3RDY) == 0u) break;
	RCC->PLLCKSELR = (RCC->PLLCKSELR & ~RCC_PLLCKSELR_DIVM3_Msk)
		| (4u << RCC_PLLCKSELR_DIVM3_Pos); /* HSI 64 MHz / 4 = 16 MHz */
	RCC->PLLCFGR = (RCC->PLLCFGR
		& ~(RCC_PLLCFGR_PLL3RGE | RCC_PLLCFGR_PLL3VCOSEL | RCC_PLLCFGR_PLL3FRACEN))
		| RCC_PLLCFGR_DIVQ3EN
		| RCC_PLLCFGR_PLL3VCOSEL
		| RCC_PLLCFGR_PLL3RGE_3;
	RCC->PLL3FRACR = 0u;
	RCC->PLL3DIVR = ((12u - 1u) << RCC_PLL3DIVR_N3_Pos)
		| ((2u - 1u) << RCC_PLL3DIVR_P3_Pos)
		| ((4u - 1u) << RCC_PLL3DIVR_Q3_Pos)
		| ((2u - 1u) << RCC_PLL3DIVR_R3_Pos); /* 16 MHz * 12 / 4 = 48 MHz */
	RCC->CR |= RCC_CR_PLL3ON;
	for (wait = 0u; wait < 1000000u; wait++) if (RCC->CR & RCC_CR_PLL3RDY) break;

	RCC->D2CCIP2R = (RCC->D2CCIP2R & ~RCC_D2CCIP2R_USBSEL) | RCC_D2CCIP2R_USBSEL_1;
	RCC->AHB1ENR |= RCC_AHB1ENR_USB2OTGFSEN;
	(void)RCC->AHB1ENR;
	RCC->AHB1RSTR |= RCC_AHB1RSTR_USB2OTGFSRST;
	for (wait = 0u; wait < 1000u; wait++) (void)RCC->AHB1RSTR;
	RCC->AHB1RSTR &= ~RCC_AHB1RSTR_USB2OTGFSRST;
	(void)RCC->AHB1RSTR;
#if defined(RCC_AHB1LPENR_USB2OTGFSULPILPEN)
	RCC->AHB1LPENR &= ~RCC_AHB1LPENR_USB2OTGFSULPILPEN; /* FS PHY dies if the ULPI sleep clock stays on */
#endif
}

static void h743_zero_axi_except_magic(void)
{
	uint32_t *word;
	uint32_t *axiEnd = (uint32_t *)(0x24000000u + 0x00080000u);
	volatile uint32_t *magicWord = &DfuBootMagic;

	/* ROM keeps its USB config in AXI SRAM. App leftovers make it skip
	   the FS PHY and then soft-disconnect. Stack is DTCM, so this is safe. */
	for (word = (uint32_t *)0x24000000u; word < axiEnd; word++)
		if (word != (uint32_t *)magicWord) *word = 0u;
}
#endif

static void dfu_jump_rom(void)
{
	uint32_t sysmem = DFU_SYSMEM;
	uint32_t stackPointer = *(volatile uint32_t *)sysmem;
	uint32_t resetHandler = *(volatile uint32_t *)(sysmem + 4u);

#if defined(STM32H743xx)
	h743_arm_usb48();
	RCC->RSR |= RCC_RSR_RMVF; /* ROM skips USB DFU while SFTRSTF is set */
#else
	RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
	(void)RCC->APB2ENR;
	SYSCFG->MEMRMP = (SYSCFG->MEMRMP & ~SYSCFG_MEMRMP_MEM_MODE)
		| SYSCFG_MEMRMP_MEM_MODE_0;
#endif
	SCB->VTOR = sysmem;
	__DSB();
	__ISB();
	__asm volatile (
		"msr msp, %0\n\t"
		"bx %1"
		:
		: "r" (stackPointer), "r" (resetHandler)
		: );
	for (;;)
		;
}

void DfuCheckAndJump(void)
{
	if (DfuBootMagic != DFU_BOOT_MAGIC)
		return;
	DfuBootMagic = 0u;
	dfu_jump_rom();
}

void DfuRequestReset(void)
{
#if defined(STM32H743xx)
	__disable_irq();
	h743_drop_usb();
#endif
	DfuBootMagic = DFU_BOOT_MAGIC;
#if defined(STM32H743xx)
	SCB_CleanDCache(); /* magic must hit SRAM before the cache turns off */
	SCB_DisableDCache();
	SCB_DisableICache();
	h743_zero_axi_except_magic();
#endif
	__DSB();
	__ISB();
	NVIC_SystemReset();
}
