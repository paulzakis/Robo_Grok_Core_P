////////////////////////////////////////////////////////////////////////////////
//
// File:    system_stm32f407.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Bare-metal SystemInit for STM32F407VGT6.
//          HSE 8 MHz -> PLL -> SYSCLK 168 MHz. No HAL / SPL.
//
////////////////////////////////////////////////////////////////////////////////

#include "stm32f4xx.h"

#if !defined(HSE_VALUE)
#define HSE_VALUE  8000000u
#endif
#if !defined(HSI_VALUE)
#define HSI_VALUE  16000000u
#endif

uint32_t SystemCoreClock = 16000000u;
const uint8_t AHBPrescTable[16] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9};
const uint8_t APBPrescTable[8]  = {0, 0, 0, 0, 1, 2, 3, 4};

#define HSE_TIMEOUT  1000000u

static int wait_mask(volatile uint32_t *reg, uint32_t mask)
{
	uint32_t i;
	for (i = 0; i < HSE_TIMEOUT; i++)
	{
		if ((*reg & mask) == mask)
			return 1;
	}
	return 0;
}

void SystemInit(void)
{
	SCB->CPACR |= ((3UL << 10 * 2) | (3UL << 11 * 2));
	__DSB();
	__ISB();

	RCC->CR |= RCC_CR_HSION;
	RCC->CFGR = 0;
	RCC->CR &= ~(RCC_CR_HSEON | RCC_CR_CSSON | RCC_CR_PLLON | RCC_CR_HSEBYP);
	RCC->PLLCFGR = 0x24003010u;
	RCC->CIR = 0;

	RCC->CR |= RCC_CR_HSEON;
	if (wait_mask(&RCC->CR, RCC_CR_HSERDY))
	{
		RCC->APB1ENR |= RCC_APB1ENR_PWREN;
		(void)RCC->APB1ENR;
		PWR->CR |= PWR_CR_VOS;

		FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_LATENCY_5WS;

		RCC->CFGR |= RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE2_DIV2 | RCC_CFGR_PPRE1_DIV4;

		/* PLL: HSE/M * N / P = 8MHz/8 * 336 / 2 = 168 MHz; Q=7 -> 48 MHz USB */
		RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSE
			| (8u << RCC_PLLCFGR_PLLM_Pos)
			| (336u << RCC_PLLCFGR_PLLN_Pos)
			| (0u << RCC_PLLCFGR_PLLP_Pos)
			| (7u << RCC_PLLCFGR_PLLQ_Pos);

		RCC->CR |= RCC_CR_PLLON;
		if (wait_mask(&RCC->CR, RCC_CR_PLLRDY))
		{
			RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
			wait_mask(&RCC->CFGR, RCC_CFGR_SWS_PLL);
			SystemCoreClock = 168000000u;
		}
	}

#ifdef VECT_TAB_SRAM
	SCB->VTOR = SRAM_BASE;
#else
	SCB->VTOR = FLASH_BASE;
#endif
}

void SystemCoreClockUpdate(void)
{
	uint32_t sws = RCC->CFGR & RCC_CFGR_SWS;
	uint32_t pllvco;
	uint32_t pllm;
	uint32_t pllp;
	uint32_t hpre;

	switch (sws)
	{
	case RCC_CFGR_SWS_HSI:
		SystemCoreClock = HSI_VALUE;
		break;
	case RCC_CFGR_SWS_HSE:
		SystemCoreClock = HSE_VALUE;
		break;
	case RCC_CFGR_SWS_PLL:
		pllm = RCC->PLLCFGR & RCC_PLLCFGR_PLLM;
		if ((RCC->PLLCFGR & RCC_PLLCFGR_PLLSRC) == RCC_PLLCFGR_PLLSRC_HSE)
			pllvco = (HSE_VALUE / pllm) * ((RCC->PLLCFGR & RCC_PLLCFGR_PLLN) >> RCC_PLLCFGR_PLLN_Pos);
		else
			pllvco = (HSI_VALUE / pllm) * ((RCC->PLLCFGR & RCC_PLLCFGR_PLLN) >> RCC_PLLCFGR_PLLN_Pos);
		pllp = (((RCC->PLLCFGR & RCC_PLLCFGR_PLLP) >> RCC_PLLCFGR_PLLP_Pos) + 1u) * 2u;
		SystemCoreClock = pllvco / pllp;
		break;
	default:
		SystemCoreClock = HSI_VALUE;
		break;
	}

	hpre = (RCC->CFGR & RCC_CFGR_HPRE) >> RCC_CFGR_HPRE_Pos;
	SystemCoreClock >>= AHBPrescTable[hpre];
}
