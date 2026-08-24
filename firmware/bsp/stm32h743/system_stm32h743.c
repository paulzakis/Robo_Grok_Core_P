////////////////////////////////////////////////////////////////////////////////
//
// File:    system_stm32h743.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Bare-metal SystemInit for STM32H743VGT6.
//          HSE 8 MHz -> PLL1 -> SYSCLK 400 MHz, AXI/AHB 200 MHz. No HAL.
//          400 MHz is used (VOS1) so both rev Y and rev V silicon work.
//
////////////////////////////////////////////////////////////////////////////////

#include "stm32h7xx.h"

#if !defined(HSE_VALUE)
#define HSE_VALUE  8000000u
#endif
#if !defined(HSI_VALUE)
#define HSI_VALUE  64000000u
#endif
#if !defined(CSI_VALUE)
#define CSI_VALUE  4000000u
#endif

uint32_t SystemCoreClock = 64000000u;
uint32_t SystemD2Clock = 64000000u;
const uint8_t D1CorePrescTable[16] = {0, 0, 0, 0, 1, 2, 3, 4, 1, 2, 3, 4, 6, 7, 8, 9};

#define CLOCK_TIMEOUT  1000000u

static int wait_mask(volatile uint32_t *reg, uint32_t mask)
{
	uint32_t i;
	for (i = 0; i < CLOCK_TIMEOUT; i++)
	{
		if ((*reg & mask) == mask)
			return 1;
	}
	return 0;
}

void ExitRun0Mode(void)
{
	/* H743 LQFP100 uses LDO supply; reset state is already LDO. */
}

void SystemInit(void)
{
	SCB->CPACR |= ((3UL << 10 * 2) | (3UL << 11 * 2));
	__DSB();
	__ISB();

	ExitRun0Mode();

	RCC->CR |= RCC_CR_HSION;
	wait_mask(&RCC->CR, RCC_CR_HSIRDY);

	RCC->CFGR = 0;
	RCC->CR &= ~(RCC_CR_PLL1ON | RCC_CR_PLL2ON | RCC_CR_PLL3ON | RCC_CR_HSEON | RCC_CR_HSEBYP | RCC_CR_CSSHSEON);
	RCC->D1CFGR = 0;
	RCC->D2CFGR = 0;
	RCC->D3CFGR = 0;
	RCC->PLLCKSELR = 0x02020200u;
	RCC->PLLCFGR = 0x01FF0000u;
	RCC->PLL1DIVR = 0x01010280u;
	RCC->PLL1FRACR = 0;
	RCC->CIER = 0;

	RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
	(void)RCC->APB4ENR;

	PWR->CR3 |= PWR_CR3_LDOEN;
	PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS) | (3u << PWR_D3CR_VOS_Pos);
	wait_mask(&PWR->D3CR, PWR_D3CR_VOSRDY);

	RCC->CR |= RCC_CR_HSEON;
	if (wait_mask(&RCC->CR, RCC_CR_HSERDY))
	{
		/* PLL1: HSE 8 MHz / M=1 * N=100 / P=2 = 400 MHz */
		RCC->PLLCKSELR = (2u << RCC_PLLCKSELR_PLLSRC_Pos) | (1u << RCC_PLLCKSELR_DIVM1_Pos);
		RCC->PLLCFGR = (3u << RCC_PLLCFGR_PLL1RGE_Pos)
			| RCC_PLLCFGR_DIVP1EN
			| RCC_PLLCFGR_DIVQ1EN
			| RCC_PLLCFGR_DIVR1EN;
		RCC->PLL1DIVR = ((100u - 1u) << RCC_PLL1DIVR_N1_Pos)
			| ((2u - 1u) << RCC_PLL1DIVR_P1_Pos)
			| ((4u - 1u) << RCC_PLL1DIVR_Q1_Pos)
			| ((2u - 1u) << RCC_PLL1DIVR_R1_Pos);

		RCC->CR |= RCC_CR_PLL1ON;
		if (wait_mask(&RCC->CR, RCC_CR_PLL1RDY))
		{
			FLASH->ACR = (4u << FLASH_ACR_LATENCY_Pos) | (2u << FLASH_ACR_WRHIGHFREQ_Pos);
			wait_mask(&FLASH->ACR, 4u << FLASH_ACR_LATENCY_Pos);

			/* CPU 400, AXI/AHB 200, APB 100 */
			RCC->D1CFGR = RCC_D1CFGR_HPRE_DIV2 | RCC_D1CFGR_D1PPRE_DIV2;
			RCC->D2CFGR = RCC_D2CFGR_D2PPRE1_DIV2 | RCC_D2CFGR_D2PPRE2_DIV2;
			RCC->D3CFGR = RCC_D3CFGR_D3PPRE_DIV2;

			RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL1;
			wait_mask(&RCC->CFGR, RCC_CFGR_SWS_PLL1);

			SystemCoreClock = 400000000u;
			SystemD2Clock = 200000000u;
		}
	}

	SCB_EnableICache();
	SCB_EnableDCache();

#ifdef VECT_TAB_SRAM
	SCB->VTOR = D1_AXISRAM_BASE;
#else
	SCB->VTOR = FLASH_BANK1_BASE;
#endif
}

void SystemCoreClockUpdate(void)
{
	uint32_t sws = RCC->CFGR & RCC_CFGR_SWS;
	uint32_t pllsource;
	uint32_t pllm;
	uint32_t pll1n;
	uint32_t pll1p;
	uint32_t common;
	uint32_t d1cpre;
	uint32_t hpre;

	switch (sws)
	{
	case RCC_CFGR_SWS_HSI:
		common = HSI_VALUE >> ((RCC->CR & RCC_CR_HSIDIV) >> RCC_CR_HSIDIV_Pos);
		break;
	case RCC_CFGR_SWS_CSI:
		common = CSI_VALUE;
		break;
	case RCC_CFGR_SWS_HSE:
		common = HSE_VALUE;
		break;
	case RCC_CFGR_SWS_PLL1:
		pllsource = (RCC->PLLCKSELR & RCC_PLLCKSELR_PLLSRC) >> RCC_PLLCKSELR_PLLSRC_Pos;
		pllm = (RCC->PLLCKSELR & RCC_PLLCKSELR_DIVM1) >> RCC_PLLCKSELR_DIVM1_Pos;
		pll1n = ((RCC->PLL1DIVR & RCC_PLL1DIVR_N1) >> RCC_PLL1DIVR_N1_Pos) + 1u;
		pll1p = ((RCC->PLL1DIVR & RCC_PLL1DIVR_P1) >> RCC_PLL1DIVR_P1_Pos) + 1u;
		if (pllm == 0)
		{
			common = 0;
			break;
		}
		if (pllsource == 2u)
			common = (HSE_VALUE / pllm) * pll1n / pll1p;
		else if (pllsource == 1u)
			common = (CSI_VALUE / pllm) * pll1n / pll1p;
		else
			common = ((HSI_VALUE >> ((RCC->CR & RCC_CR_HSIDIV) >> RCC_CR_HSIDIV_Pos)) / pllm) * pll1n / pll1p;
		break;
	default:
		common = HSI_VALUE;
		break;
	}

	d1cpre = (RCC->D1CFGR & RCC_D1CFGR_D1CPRE) >> RCC_D1CFGR_D1CPRE_Pos;
	SystemCoreClock = common >> D1CorePrescTable[d1cpre];
	hpre = (RCC->D1CFGR & RCC_D1CFGR_HPRE) >> RCC_D1CFGR_HPRE_Pos;
	SystemD2Clock = SystemCoreClock >> D1CorePrescTable[hpre];
}
