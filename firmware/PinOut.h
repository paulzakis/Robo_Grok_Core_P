#ifndef pinout_HEADER
#define pinout_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    PinOut.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Packed 32-bit pin descriptors and GPIO accessors. Same bit packing
//          as ROBO25 pins_stm32f4xx.h so existing pin #defines can be pasted in.
//          pinInit() writes GPIO registers directly (no HAL / SPL).
//
////////////////////////////////////////////////////////////////////////////////

#include <stdint.h>

#if defined(STM32F407xx)
#include "stm32f4xx.h"
#elif defined(STM32H743xx)
#include "stm32h7xx.h"
#endif

typedef uint32_t pinType;

typedef union {
	uint32_t u32;
	struct {
		unsigned pinNum  : 4;
		unsigned portNum : 4;
		unsigned mode    : 2;
		unsigned speed   : 2;
		unsigned initVal : 1;
		unsigned initEn  : 1;
		unsigned pupd    : 2;
		unsigned af      : 4;
		unsigned otype   : 1;
		unsigned lock    : 1;
	} b;
} pinUnion_t;

#define PIN_NUM_SHIFT          0
#define PIN_PORT_NUM_SHIFT     4
#define PIN_MODE_SHIFT         8
#define PIN_OSPEED_SHIFT       10
#define PIN_INIT_VAL_SHIFT     12
#define PIN_INIT_EN_SHIFT      13
#define PIN_PUPPD_SHIFT        14
#define PIN_AF_SHIFT           16
#define PIN_OTYPE_SHIFT        20
#define PIN_LOCK_SHIFT         21

#define PIN_NUM_00             (0x0u << PIN_NUM_SHIFT)
#define PIN_NUM_01             (0x1u << PIN_NUM_SHIFT)
#define PIN_NUM_02             (0x2u << PIN_NUM_SHIFT)
#define PIN_NUM_03             (0x3u << PIN_NUM_SHIFT)
#define PIN_NUM_04             (0x4u << PIN_NUM_SHIFT)
#define PIN_NUM_05             (0x5u << PIN_NUM_SHIFT)
#define PIN_NUM_06             (0x6u << PIN_NUM_SHIFT)
#define PIN_NUM_07             (0x7u << PIN_NUM_SHIFT)
#define PIN_NUM_08             (0x8u << PIN_NUM_SHIFT)
#define PIN_NUM_09             (0x9u << PIN_NUM_SHIFT)
#define PIN_NUM_10             (0xau << PIN_NUM_SHIFT)
#define PIN_NUM_11             (0xbu << PIN_NUM_SHIFT)
#define PIN_NUM_12             (0xcu << PIN_NUM_SHIFT)
#define PIN_NUM_13             (0xdu << PIN_NUM_SHIFT)
#define PIN_NUM_14             (0xeu << PIN_NUM_SHIFT)
#define PIN_NUM_15             (0xfu << PIN_NUM_SHIFT)

#define PIN_PORT_A             (0x0u << PIN_PORT_NUM_SHIFT)
#define PIN_PORT_B             (0x1u << PIN_PORT_NUM_SHIFT)
#define PIN_PORT_C             (0x2u << PIN_PORT_NUM_SHIFT)
#define PIN_PORT_D             (0x3u << PIN_PORT_NUM_SHIFT)
#define PIN_PORT_E             (0x4u << PIN_PORT_NUM_SHIFT)
#define PIN_PORT_F             (0x5u << PIN_PORT_NUM_SHIFT)
#define PIN_PORT_G             (0x6u << PIN_PORT_NUM_SHIFT)
#define PIN_PORT_H             (0x7u << PIN_PORT_NUM_SHIFT)
#define PIN_PORT_I             (0x8u << PIN_PORT_NUM_SHIFT)

#define PIN_UNDEFINED          (0xffffffffu)

#define PIN_MASK_00  0x0001u
#define PIN_MASK_01  0x0002u
#define PIN_MASK_02  0x0004u
#define PIN_MASK_03  0x0008u
#define PIN_MASK_04  0x0010u
#define PIN_MASK_05  0x0020u
#define PIN_MASK_06  0x0040u
#define PIN_MASK_07  0x0080u
#define PIN_MASK_08  0x0100u
#define PIN_MASK_09  0x0200u
#define PIN_MASK_10  0x0400u
#define PIN_MASK_11  0x0800u
#define PIN_MASK_12  0x1000u
#define PIN_MASK_13  0x2000u
#define PIN_MASK_14  0x4000u
#define PIN_MASK_15  0x8000u

#define PIN_INIT_NONE          (0u << PIN_INIT_EN_SHIFT)
#define PIN_INIT_LOW           ((1u << PIN_INIT_EN_SHIFT) | (0u << PIN_INIT_VAL_SHIFT))
#define PIN_INIT_HIGH          ((1u << PIN_INIT_EN_SHIFT) | (1u << PIN_INIT_VAL_SHIFT))

#define PIN_MODE_IN            (0u << PIN_MODE_SHIFT)
#define PIN_MODE_OUT           (1u << PIN_MODE_SHIFT)
#define PIN_MODE_AF            (2u << PIN_MODE_SHIFT)
#define PIN_MODE_ANALOG        (3u << PIN_MODE_SHIFT)

#define PIN_OTYPE_PUSHPULL     (0u << PIN_OTYPE_SHIFT)
#define PIN_OTYPE_OPENDRAIN    (1u << PIN_OTYPE_SHIFT)

#define PIN_OSPEED_2MHZ        (0u << PIN_OSPEED_SHIFT)
#define PIN_OSPEED_25MHZ       (1u << PIN_OSPEED_SHIFT)
#define PIN_OSPEED_50MHZ       (2u << PIN_OSPEED_SHIFT)
#define PIN_OSPEED_100MHZ      (3u << PIN_OSPEED_SHIFT)

#define PIN_PUPPD_NONE         (0u << PIN_PUPPD_SHIFT)
#define PIN_PUPPD_PULLUP       (1u << PIN_PUPPD_SHIFT)
#define PIN_PUPPD_PULLDOWN     (2u << PIN_PUPPD_SHIFT)

#define OUTPUT_PP_2MHZ         (PIN_MODE_OUT | PIN_OTYPE_PUSHPULL | PIN_OSPEED_2MHZ)
#define OUTPUT_PP_25MHZ        (PIN_MODE_OUT | PIN_OTYPE_PUSHPULL | PIN_OSPEED_25MHZ)
#define OUTPUT_PP_50MHZ        (PIN_MODE_OUT | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define OUTPUT_PP_100MHZ       (PIN_MODE_OUT | PIN_OTYPE_PUSHPULL | PIN_OSPEED_100MHZ)
#define OUTPUT_OD_50MHZ        (PIN_MODE_OUT | PIN_OTYPE_OPENDRAIN | PIN_OSPEED_50MHZ)
#define INPUT_FLOATING         (PIN_MODE_IN | PIN_PUPPD_NONE)
#define INPUT_PULLUP           (PIN_MODE_IN | PIN_PUPPD_PULLUP)
#define INPUT_PULLDOWN         (PIN_MODE_IN | PIN_PUPPD_PULLDOWN)
#define ANALOG_FLOATING        (PIN_MODE_ANALOG | PIN_PUPPD_NONE)

#define PIN_AF_SPI3            (PIN_MODE_AF | (6u << PIN_AF_SHIFT))
#define PIN_AF_USART1          (PIN_MODE_AF | (7u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_USART2          (PIN_MODE_AF | (7u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_USART3          (PIN_MODE_AF | (7u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_UART4           (PIN_MODE_AF | (8u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_UART5           (PIN_MODE_AF | (8u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#if defined(STM32H743xx)
#define PIN_AF_USART6          (PIN_MODE_AF | (7u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#else
#define PIN_AF_USART6          (PIN_MODE_AF | (8u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#endif
#define PIN_AF_OTG_FS          (PIN_MODE_AF | (10u << PIN_AF_SHIFT))

#define pinExtractPinMask(pin)      (1u << (uint32_t)(((pinUnion_t)(pin)).b.pinNum))
#define pinExtractPinNum(pin)       ((uint32_t)(((pinUnion_t)(pin)).b.pinNum))
#define pinExtractPortNum(pin)      ((uint32_t)(((pinUnion_t)(pin)).b.portNum))
#define pinExtractMode(pin)         ((uint32_t)(((pinUnion_t)(pin)).b.mode))
#define pinExtractSpeed(pin)        ((uint32_t)(((pinUnion_t)(pin)).b.speed))
#define pinExtractInitVal(pin)      ((uint32_t)(((pinUnion_t)(pin)).b.initVal))
#define pinExtractInitEn(pin)       ((uint32_t)(((pinUnion_t)(pin)).b.initEn))
#define pinExtractPupd(pin)         ((uint32_t)(((pinUnion_t)(pin)).b.pupd))
#define pinExtractAF(pin)           ((uint32_t)(((pinUnion_t)(pin)).b.af))
#define pinExtractOType(pin)        ((uint32_t)(((pinUnion_t)(pin)).b.otype))

////////////////////////////////////////////////////////////////////////////////
// Board pin map -- start empty except heartbeat. Paste ROBO25 pinout.h
// defines here a section at a time.
////////////////////////////////////////////////////////////////////////////////

#define HEARTBEAT   (PIN_PORT_C | PIN_NUM_13 | PIN_INIT_LOW | OUTPUT_PP_50MHZ)

/* SPI3 ST7789 on J29 / embedded display — same pins as ROBO25 */
#define SPI3_LCD_RS    (PIN_PORT_C | PIN_NUM_11 | PIN_INIT_HIGH | OUTPUT_PP_50MHZ)
#define SPI3_LCD_MOSI  (PIN_PORT_C | PIN_NUM_12 | PIN_AF_SPI3 | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define SPI3_LCD_SCK   (PIN_PORT_C | PIN_NUM_10 | PIN_AF_SPI3 | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define SPI3_LCD_RST   (PIN_PORT_A | PIN_NUM_09 | PIN_INIT_HIGH | OUTPUT_PP_50MHZ)
#define SPI3_LCD_CS    (PIN_PORT_E | PIN_NUM_02 | PIN_INIT_HIGH | OUTPUT_PP_50MHZ)

/* ADC2 analog inputs — same names as ROBO25 pinout.h. Init_ADC() pinInits them. */
#define ADC2_02_PA2  (PIN_PORT_A | PIN_NUM_02 | PIN_INIT_NONE | ANALOG_FLOATING) /* I sense ch1 */
#define ADC2_03_PA3  (PIN_PORT_A | PIN_NUM_03 | PIN_INIT_NONE | ANALOG_FLOATING) /* I sense ch2 */
#define ADC2_04_PA4  (PIN_PORT_A | PIN_NUM_04 | PIN_INIT_NONE | ANALOG_FLOATING) /* RTD */

/* USB OTG FS — PA11 DM, PA12 DP. Com[0]. */
#define PIN_USB_DM  (PIN_PORT_A | PIN_NUM_11 | PIN_AF_OTG_FS | PIN_OTYPE_PUSHPULL | PIN_OSPEED_100MHZ)
#define PIN_USB_DP  (PIN_PORT_A | PIN_NUM_12 | PIN_AF_OTG_FS | PIN_OTYPE_PUSHPULL | PIN_OSPEED_100MHZ)

/* MEG407 UART defaults. Change Uart_Configurations[] for other boards. */
#define PIN_UART2_TX  (PIN_PORT_D | PIN_NUM_05 | PIN_AF_USART2)
#define PIN_UART2_RX  (PIN_PORT_D | PIN_NUM_06 | PIN_AF_USART2)
#define PIN_UART6_TX  (PIN_PORT_C | PIN_NUM_06 | PIN_AF_USART6)
#define PIN_UART6_RX  (PIN_PORT_C | PIN_NUM_07 | PIN_AF_USART6)

GPIO_TypeDef *pinExtractPortPtr(pinType pin);
void pinInit(pinType pin);
void pinInitAll(void);
void pinClear(pinType pin);
void pinSet(pinType pin);
void pinWrite(pinType pin, uint32_t value);
uint32_t pinRead(pinType pin);
uint32_t pinReadOutput(pinType pin);
void pinToggleOutput(pinType pin);

#endif
