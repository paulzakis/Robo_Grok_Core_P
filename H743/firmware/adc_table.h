#pragma once
#ifndef adc_table_HEADER
#define adc_table_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    adc_table.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: ROBO25 input map. AdcChannelTable[] is the list of scanned
//          channels: ADC input number, packed pin, conversion table.
//
////////////////////////////////////////////////////////////////////////////////

#include <stdint.h>
#include "PinOut.h"

typedef int16_t temp_t; /* s10.5, 1/32 degree */

#define MAX_ADC12          0x0fffu
#define TEMP_FRAC_BITS     5
#define TEMP_SCALE         32
#define TEMP_SCALEF        32.0f
#define MAX_TEMP           ((temp_t)0x7fff)

typedef struct {
	uint16_t adcRaw;
	temp_t   value;
} AdcTableStruct;

typedef struct {
	uint32_t Channel;
	pinType  Pin;
	uint16_t Prioity;
	const AdcTableStruct *ConvertionTable;
} ADC_ChannelDef;

#define ADC_CHANNEL_NUM  3

extern ADC_ChannelDef AdcChannelTable[ADC_CHANNEL_NUM];
extern AdcTableStruct const RtdTable_1K[];

float convertRtdDataFromRawADCValue(const AdcTableStruct *adcTable, uint16_t raw);

#endif
