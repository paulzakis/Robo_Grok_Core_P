#pragma once
#ifndef main_HEADER
#define main_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    Main.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Project-wide types, scheduler variables, and the includes
//          every module needs. Keep this file small. Peripheral-specific
//          headers belong with those modules and are included from there.
//
////////////////////////////////////////////////////////////////////////////////

#include <stdint.h>
#include <stddef.h>

#if defined(STM32F407xx)
#include "stm32f4xx.h"
#define MCU_NAME "STM32F407VGT6"
#define FLASH_CODE_BASE   0x08000000u
#define FLASH_CODE_SIZE   0x00080000u
#define FLASH_DATA_BASE   0x08080000u
#define FLASH_DATA_SIZE   0x00080000u
#elif defined(STM32H743xx)
#include "stm32h7xx.h"
#define MCU_NAME "STM32H743VGT6"
#define FLASH_CODE_BASE   0x08000000u
#define FLASH_CODE_SIZE   0x00080000u
#define FLASH_DATA_BASE   0x08100000u
#define FLASH_DATA_SIZE   0x00080000u
/* Soapstring: bank 2 sector 3, two 64 KB collections (see soap.h). */
#else
#error "Build config must define STM32F407xx or STM32H743xx"
#endif

#include "RevisionHistory.h"
#include "PinOut.h"
#include "Taskmanager.h"
#include "adc.h"
#include "Serial.h"
#include "soap.h"
#include "display.h"
#include "displayList.h"

typedef uint8_t byte;
typedef void (*PFUNC)(void);

typedef enum {
	FALSE = 0,
	TRUE  = 1
} boolean;

#include "motorDrivers.h"
#include "canbus.h"

enum {
	HZ_1000 = 0,
	HZ_100,
	HZ_10,
	HZ_1,
	HZ_LEVELS
};

#define NUM_1000HZ              8
#define NUM_100HZ               8
#define NUM_10HZ                8
#define NUM_1HZ                 8
#define SYSTICKS_PER_SECOND     8000u

#define HEARTBEAT_MODE_BOOT         5
#define HEARTBEAT_MODE_ABORT        10
#define HEARTBEAT_MODE_PENDING_ACK  25
#define HEARTBEAT_MODE_NORMAL       100

#define LCD_SPI_PORT                3

extern uint32_t SliceCnt;
extern uint32_t tickCount;
extern uint32_t SliceOffset;
extern uint16_t TaskTime[32];
extern volatile uint32_t milliseconds;
extern uint8_t  heartbeatState;
extern uint8_t  heartbeatCount;
extern uint32_t HeartBeat;
extern uint32_t MY_CAN_ADDRESS; /* PE0 b0, PA8 b1, PE4 b2, PE3 b3; PU, 1=high */
extern char HeartBeatString[40]; /* CAN_ADD=## SOAP_L=#### M*xxxx */
extern char LcdTitleString[24]; /* LCD title: RGC_nnn CONTROL|MONITOR */
extern int _heartbeatRateControl;
extern pinType HEARTBEAT_PIN;
extern volatile uint32_t HeartbeatWatchKick;

void InitHeartbeatWatchdog(void);

extern const PFUNC F1000HZ[];
extern const PFUNC F100HZ[];
extern const PFUNC F10HZ[];
extern const PFUNC F1HZ[];

void Crash_Handler(char *source);
void processEverySlice(void);

#endif
