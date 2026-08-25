#pragma once
#ifndef adc_HEADER
#define adc_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    adc.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: ADC2 scan + circular DMA. Input map and adcStruct match ROBO25.
//
////////////////////////////////////////////////////////////////////////////////

#include "adc_table.h"

#define ANALOG_VOLTAGE  (0x34cd) /* 3.3 V in 4.12 */
#define VDDA_FLOAT      3.3f

#define ADC_NUM_SAMPLES    10
#define ADC_SHIFT_FOR_AVG  3

typedef enum {
	CONV_UNDEFINED = 0,
	CONV_NONE = 1,
	CONV_NEAREST = 2,
	CONV_INTERPOLATE = 3,
} adcConv_t;

typedef struct {
	uint16_t  adcRaw;
	int16_t   convRaw;
	int16_t   adcAvg;
	float     convAvg;
	int16_t   sampleHistory[ADC_NUM_SAMPLES];
	uint8_t   sampleIndex;
	uint8_t   inputChannel;
	adcConv_t conversionType;
} adcStruct;

extern uint16_t RawADCDataBuffer[ADC_CHANNEL_NUM];
extern float ScaledADCData[ADC_CHANNEL_NUM];
extern adcStruct ADC_Channel[ADC_CHANNEL_NUM];

void Init_ADC(void);
void Start_ADC(void);
void ProcessRawADC_Data(void);
void SmoothDataUsingOlympicVotingAverage(void);

#endif
