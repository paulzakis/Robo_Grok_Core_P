////////////////////////////////////////////////////////////////////////////////
//
// File:    adc_table.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Channel map and RTD lookup, same layout as ROBO25 adc_table.
//          PA2 / PA3 are current-sense (no table → voltage). PA4 uses 1K RTD.
//          H743 remaps the same pins to INP14 / INP15 / INP18.
//
////////////////////////////////////////////////////////////////////////////////

#include "Main.h"

AdcTableStruct const RtdTable_1K[] __attribute__((aligned(4))) =
{
	{ 0,    (temp_t)(-242 * TEMP_SCALE) },
	{ 347,  (temp_t)(-200 * TEMP_SCALE) },
	{ 678,  (temp_t)(-150 * TEMP_SCALE) },
	{ 948,  (temp_t)(-100 * TEMP_SCALE) },
	{ 1173, (temp_t)(-50 * TEMP_SCALE) },
	{ 1365, (temp_t)(0 * TEMP_SCALE) },
	{ 1531, (temp_t)(50 * TEMP_SCALE) },
	{ 1676, (temp_t)(100 * TEMP_SCALE) },
	{ 1803, (temp_t)(150 * TEMP_SCALE) },
	{ 1916, (temp_t)(200 * TEMP_SCALE) },
	{ 2017, (temp_t)(250 * TEMP_SCALE) },
	{ 2107, (temp_t)(300 * TEMP_SCALE) },
	{ 2189, (temp_t)(350 * TEMP_SCALE) },
	{ 2263, (temp_t)(400 * TEMP_SCALE) },
	{ 2330, (temp_t)(450 * TEMP_SCALE) },
	{ 2392, (temp_t)(500 * TEMP_SCALE) },
	{ 2448, (temp_t)(550 * TEMP_SCALE) },
	{ 2500, (temp_t)(600 * TEMP_SCALE) },
	{ 2809, (temp_t)(999 * TEMP_SCALE) },
	{ MAX_ADC12, MAX_TEMP },
};

#if defined(STM32H743xx)
#define ADC_IN_PA2  14u
#define ADC_IN_PA3  15u
#define ADC_IN_PA4  18u
#else
#define ADC_IN_PA2  2u
#define ADC_IN_PA3  3u
#define ADC_IN_PA4  4u
#endif

ADC_ChannelDef AdcChannelTable[ADC_CHANNEL_NUM] = {
	{ ADC_IN_PA2, ADC2_02_PA2, 0, 0 },
	{ ADC_IN_PA3, ADC2_03_PA3, 0, 0 },
	{ ADC_IN_PA4, ADC2_04_PA4, 0, &RtdTable_1K[0] },
};

float convertRtdDataFromRawADCValue(const AdcTableStruct *adcTable, uint16_t rawData)
{
	uint16_t Index;
	float conversionValue;
	float DeltaTemperatureValue;
	float DeltaRawData;
	float conversionCoeffecient;
	int rawRemainder;
	float offsetTemperatureValue;

	if (adcTable == 0 || rawData == 0)
		return 0.0f;

	for (Index = 0; Index < 32; Index++)
	{
		if (adcTable[Index].adcRaw >= rawData)
			break;
	}

	if ((adcTable[Index].adcRaw == rawData) || (adcTable[Index].adcRaw >= MAX_ADC12))
		return (float)adcTable[Index].value / TEMP_SCALEF;

	if (Index > 0)
		Index--;

	DeltaTemperatureValue = (float)(adcTable[Index + 1].value - adcTable[Index].value);
	DeltaRawData = (float)(adcTable[Index + 1].adcRaw - adcTable[Index].adcRaw);
	if (DeltaRawData == 0.0f)
		return (float)adcTable[Index].value / TEMP_SCALEF;

	conversionCoeffecient = DeltaTemperatureValue / DeltaRawData;
	rawRemainder = (int)rawData - (int)adcTable[Index].adcRaw;
	offsetTemperatureValue = (float)rawRemainder * conversionCoeffecient;
	conversionValue = offsetTemperatureValue + (float)adcTable[Index].value;
	conversionValue /= TEMP_SCALEF;
	return conversionValue;
}
