////////////////////////////////////////////////////////////////////////////////
//
// File:    adc.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Bare-metal ADC2 + circular DMA. Input format is ROBO25:
//          AdcChannelTable[] (Channel, Pin, ConvertionTable) and adcStruct.
//          DMA buffer size is ADC_CHANNEL_NUM; CIRC wraps that scan forever.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"

#if defined(STM32H743xx)
#define ADC_DMA_STREAM  DMA1_Stream0
#else
#define ADC_DMA_STREAM  DMA2_Stream2
#endif

uint16_t RawADCDataBuffer[ADC_CHANNEL_NUM] __attribute__((aligned(32)));
float ScaledADCData[ADC_CHANNEL_NUM];
uint16_t ADC_Work_Channel_Index = 0;
adcStruct ADC_Channel[ADC_CHANNEL_NUM] __attribute__((aligned(32)));
adcStruct *ADC_Work_Channel;

static void adc_delay(uint32_t loops)
{
	volatile uint32_t i;
	for (i = 0; i < loops; i++)
		;
}

static void adc_set_sample_time(uint32_t channel, uint32_t smp)
{
	uint32_t shift;

#if defined(STM32H743xx)
	if (channel >= 10u)
	{
		shift = (channel - 10u) * 3u;
		ADC2->SMPR2 = (ADC2->SMPR2 & ~(7u << shift)) | (smp << shift);
	}
	else
	{
		shift = channel * 3u;
		ADC2->SMPR1 = (ADC2->SMPR1 & ~(7u << shift)) | (smp << shift);
	}
#else
	if (channel >= 10u)
	{
		shift = (channel - 10u) * 3u;
		ADC2->SMPR1 = (ADC2->SMPR1 & ~(7u << shift)) | (smp << shift);
	}
	else
	{
		shift = channel * 3u;
		ADC2->SMPR2 = (ADC2->SMPR2 & ~(7u << shift)) | (smp << shift);
	}
#endif
}

#if defined(STM32H743xx)

#define ADC_DMA_REQ_ADC2         10u
#define ADC_CFGR_DMNGT_CIRCULAR  (ADC_CFGR_DMNGT_0 | ADC_CFGR_DMNGT_1)

static void adc_init_h743(void)
{
	uint32_t i;
	uint32_t timeout;
	uint32_t pcsel;
	uint32_t sqr1;
	uint32_t cr;

	RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_ADC12EN;
	(void)RCC->AHB1ENR;

	ADC12_COMMON->CCR = ADC_CCR_CKMODE_0 | ADC_CCR_CKMODE_1;

	ADC2->CR &= ~ADC_CR_DEEPPWD;
	ADC2->CR |= ADC_CR_ADVREGEN | ADC_CR_BOOST;
	for (timeout = 0; timeout < 100000u; timeout++)
	{
		if (ADC2->ISR & ADC_ISR_LDORDY)
			break;
	}
	if (timeout >= 100000u)
		adc_delay(SystemCoreClock / 10000u);

	ADC2->CR |= ADC_CR_ADCAL;
	for (timeout = 0; timeout < 1000000u; timeout++)
	{
		if ((ADC2->CR & ADC_CR_ADCAL) == 0u)
			break;
	}

	pcsel = 0;
	sqr1 = ((uint32_t)ADC_CHANNEL_NUM - 1u) << ADC_SQR1_L_Pos;
	for (i = 0; i < (uint32_t)ADC_CHANNEL_NUM; i++)
	{
		pcsel |= (1u << AdcChannelTable[i].Channel);
		sqr1 |= (AdcChannelTable[i].Channel << (ADC_SQR1_SQ1_Pos + (i * 6u)));
		adc_set_sample_time(AdcChannelTable[i].Channel, 7u);
		pinInit(AdcChannelTable[i].Pin);
	}
	ADC2->PCSEL = pcsel;
	ADC2->SQR1 = sqr1;
	ADC2->CFGR = ADC_CFGR_DMNGT_CIRCULAR
		| ADC_CFGR_RES_1
		| ADC_CFGR_CONT
		| ADC_CFGR_OVRMOD
		| ADC_CFGR_JQDIS;

	ADC_DMA_STREAM->CR &= ~DMA_SxCR_EN;
	for (timeout = 0; timeout < 100000u; timeout++)
	{
		if ((ADC_DMA_STREAM->CR & DMA_SxCR_EN) == 0u)
			break;
	}
	DMA1->LIFCR = DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0
		| DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0;
	ADC_DMA_STREAM->PAR = (uint32_t)&ADC2->DR;
	ADC_DMA_STREAM->M0AR = (uint32_t)&RawADCDataBuffer[0];
	ADC_DMA_STREAM->NDTR = ADC_CHANNEL_NUM;
	ADC_DMA_STREAM->FCR = 0;
	DMAMUX1_Channel0->CCR = ADC_DMA_REQ_ADC2;
	cr = DMA_SxCR_CIRC | DMA_SxCR_MINC | DMA_SxCR_PSIZE_0 | DMA_SxCR_MSIZE_0
		| DMA_SxCR_TRBUFF;
	ADC_DMA_STREAM->CR = cr;
	ADC_DMA_STREAM->CR = cr | DMA_SxCR_EN;

	ADC2->ISR = ADC_ISR_ADRDY;
	ADC2->CR |= ADC_CR_ADEN;
	for (timeout = 0; timeout < 100000u; timeout++)
	{
		if (ADC2->ISR & ADC_ISR_ADRDY)
			break;
	}
}

static void adc_start_h743(void)
{
	ADC2->CR |= ADC_CR_ADSTART;
}

#else /* STM32F407xx */

static void adc_init_f407(void)
{
	uint32_t i;
	uint32_t sqr3;
	uint32_t cr;

	RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
	RCC->APB2ENR |= RCC_APB2ENR_ADC2EN;
	(void)RCC->AHB1ENR;
	(void)RCC->APB2ENR;

	ADC->CCR = 0;

	ADC_DMA_STREAM->CR &= ~DMA_SxCR_EN;
	for (i = 0; i < 100000u; i++)
	{
		if ((ADC_DMA_STREAM->CR & DMA_SxCR_EN) == 0u)
			break;
	}
	DMA2->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2
		| DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;
	ADC_DMA_STREAM->PAR = (uint32_t)&ADC2->DR;
	ADC_DMA_STREAM->M0AR = (uint32_t)&RawADCDataBuffer[0];
	ADC_DMA_STREAM->NDTR = ADC_CHANNEL_NUM;
	ADC_DMA_STREAM->FCR = 0;
	cr = (1u << DMA_SxCR_CHSEL_Pos)
		| DMA_SxCR_CIRC
		| DMA_SxCR_MINC
		| DMA_SxCR_PSIZE_0
		| DMA_SxCR_MSIZE_0;
	ADC_DMA_STREAM->CR = cr;
	ADC_DMA_STREAM->CR = cr | DMA_SxCR_EN;

	ADC2->CR1 = ADC_CR1_SCAN;
	ADC2->CR2 = ADC_CR2_CONT | ADC_CR2_DMA | ADC_CR2_DDS;

	sqr3 = 0;
	for (i = 0; i < (uint32_t)ADC_CHANNEL_NUM; i++)
	{
		sqr3 |= (AdcChannelTable[i].Channel << (i * 5u));
		adc_set_sample_time(AdcChannelTable[i].Channel, 7u);
		pinInit(AdcChannelTable[i].Pin);
	}
	ADC2->SQR3 = sqr3;
	ADC2->SQR1 = ((uint32_t)ADC_CHANNEL_NUM - 1u) << ADC_SQR1_L_Pos;

	ADC2->CR2 |= ADC_CR2_ADON;
	adc_delay(SystemCoreClock / 100000u);
}

static void adc_start_f407(void)
{
	ADC2->CR2 |= ADC_CR2_SWSTART;
}

#endif

void Init_ADC(void)
{
	uint32_t i;
	uint32_t s;

	for (i = 0; i < (uint32_t)ADC_CHANNEL_NUM; i++)
	{
		ADC_Channel[i].adcRaw = 0;
		ADC_Channel[i].convRaw = 0;
		ADC_Channel[i].adcAvg = 0;
		ADC_Channel[i].convAvg = 0.0f;
		ADC_Channel[i].sampleIndex = 0;
		ADC_Channel[i].inputChannel = (uint8_t)AdcChannelTable[i].Channel;
		ADC_Channel[i].conversionType = (AdcChannelTable[i].ConvertionTable != 0)
			? CONV_INTERPOLATE : CONV_NONE;
		for (s = 0; s < ADC_NUM_SAMPLES; s++)
			ADC_Channel[i].sampleHistory[s] = 0;
		RawADCDataBuffer[i] = 0;
		ScaledADCData[i] = 0.0f;
	}
	ADC_Work_Channel_Index = 0;

#if defined(STM32H743xx)
	adc_init_h743();
#else
	adc_init_f407();
#endif
}

void Start_ADC(void)
{
#if defined(STM32H743xx)
	adc_start_h743();
#else
	adc_start_f407();
#endif
}

static float adc_convert(uint32_t index, uint16_t raw)
{
	const AdcTableStruct *table;

	table = AdcChannelTable[index].ConvertionTable;
	if (table != 0)
		return convertRtdDataFromRawADCValue(table, raw);
	return ((float)raw * VDDA_FLOAT) / 4095.0f;
}

void SmoothDataUsingOlympicVotingAverage(void)
{
	int32_t sum;
	int32_t raw;
	int32_t low;
	int32_t high;
	int i;

#if defined(STM32H743xx)
	SCB_InvalidateDCache_by_Addr((void *)RawADCDataBuffer, 32);
#endif

	ADC_Work_Channel = &ADC_Channel[ADC_Work_Channel_Index];
	ADC_Work_Channel->adcRaw = RawADCDataBuffer[ADC_Work_Channel_Index];
	ADC_Work_Channel->convRaw = (int16_t)adc_convert(ADC_Work_Channel_Index,
		ADC_Work_Channel->adcRaw);

	ADC_Work_Channel->sampleIndex++;
	if (ADC_Work_Channel->sampleIndex > 9)
		ADC_Work_Channel->sampleIndex = 0;
	ADC_Work_Channel->sampleHistory[ADC_Work_Channel->sampleIndex] =
		(int16_t)ADC_Work_Channel->adcRaw;

	low = 0x7fffffff;
	high = (int32_t)0x80000000;
	sum = 0;
	for (i = 0; i < ADC_NUM_SAMPLES; i++)
	{
		raw = ADC_Work_Channel->sampleHistory[i];
		sum += raw;
		if (raw < low)
			low = raw;
		if (raw > high)
			high = raw;
	}
	sum -= (low + high);
	ADC_Work_Channel->adcAvg = (int16_t)(sum >> ADC_SHIFT_FOR_AVG);
	ADC_Work_Channel->convAvg = adc_convert(ADC_Work_Channel_Index,
		(uint16_t)ADC_Work_Channel->adcAvg);
	ScaledADCData[ADC_Work_Channel_Index] = ADC_Work_Channel->convAvg;

	ADC_Work_Channel_Index++;
	if (ADC_Work_Channel_Index >= ADC_CHANNEL_NUM)
		ADC_Work_Channel_Index = 0;
}

void ProcessRawADC_Data(void)
{
	SmoothDataUsingOlympicVotingAverage();
}
