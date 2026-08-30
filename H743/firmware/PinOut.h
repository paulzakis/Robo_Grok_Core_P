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
#define PIN_AF_TIM1            (PIN_MODE_AF | (1u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_TIM2            (PIN_MODE_AF | (1u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_TIM3            (PIN_MODE_AF | (2u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_TIM4            (PIN_MODE_AF | (2u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_TIM5            (PIN_MODE_AF | (2u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_TIM8            (PIN_MODE_AF | (3u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ) /* F4+H7 TIM8_CHx; H7 table AF4 is DFSDM */
#define PIN_AF_TIM9            (PIN_MODE_AF | (3u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_TIM10           (PIN_MODE_AF | (3u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_TIM11           (PIN_MODE_AF | (3u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_TIM12           (PIN_MODE_AF | (9u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_TIM13           (PIN_MODE_AF | (9u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_TIM14           (PIN_MODE_AF | (9u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_TIM15           (PIN_MODE_AF | (4u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ) /* H7 Axis 1 X PE5 */
#define PIN_AF_TIM16           (PIN_MODE_AF | (1u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ) /* H7 laser PWM PB8 */
#define PIN_AF_TIM17           (PIN_MODE_AF | (1u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ) /* H7 spindle PWM PB9 */
#define PIN_AF_CAN1            (PIN_MODE_AF | (9u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_SPI2            (PIN_MODE_AF | (5u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_USART1          (PIN_MODE_AF | (7u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_USART2          (PIN_MODE_AF | (7u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_USART3          (PIN_MODE_AF | (7u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ)
#define PIN_AF_LPTIM1          (PIN_MODE_AF | (1u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ) /* IN1 PD12 IN2 PE1 */
#define PIN_AF_LPTIM2          (PIN_MODE_AF | (3u << PIN_AF_SHIFT) | PIN_OTYPE_PUSHPULL | PIN_OSPEED_50MHZ) /* IN1 PB10 IN2 PD11 */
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
#if defined(STM32F407xx)
#define SPI3_LCD_RST   (PIN_PORT_A | PIN_NUM_09 | PIN_INIT_HIGH | OUTPUT_PP_50MHZ) /* 407 LCD RST; not USART1 TX, not VBUS */
#else
#define SPI3_LCD_RST   (PIN_PORT_A | PIN_NUM_15 | PIN_INIT_HIGH | OUTPUT_PP_50MHZ) /* 743: was PA9; PA15 is JTDI — GPIO after reset */
#endif
#define SPI3_LCD_CS    (PIN_PORT_E | PIN_NUM_02 | PIN_INIT_HIGH | OUTPUT_PP_50MHZ)

/* ADC2 analog inputs — same names as ROBO25 pinout.h. Init_ADC() pinInits them. */
#define ADC2_02_PA2  (PIN_PORT_A | PIN_NUM_02 | PIN_INIT_NONE | ANALOG_FLOATING) /* I sense ch1 */
#define ADC2_03_PA3  (PIN_PORT_A | PIN_NUM_03 | PIN_INIT_NONE | ANALOG_FLOATING) /* I sense ch2 */
#define ADC2_04_PA4  (PIN_PORT_A | PIN_NUM_04 | PIN_INIT_NONE | ANALOG_FLOATING) /* RTD */

/* USB OTG FS — PA11 DM, PA12 DP. Com[0]. */
#define PIN_USB_DM  (PIN_PORT_A | PIN_NUM_11 | PIN_AF_OTG_FS | PIN_OTYPE_PUSHPULL | PIN_OSPEED_100MHZ)
#define PIN_USB_DP  (PIN_PORT_A | PIN_NUM_12 | PIN_AF_OTG_FS | PIN_OTYPE_PUSHPULL | PIN_OSPEED_100MHZ)

/* UART1/2/3 only. 743: USART1 TX PA9 (LCD RST is PA15). 407: LCD RST is PA9; USART1 TX is not used (PB6 is Axis 6 C STEP). */
#if defined(STM32F407xx)
#define PIN_UART1_TX  PIN_UNDEFINED
#define PIN_UART1_RX  PIN_UNDEFINED
#else
#define PIN_UART1_TX  (PIN_PORT_A | PIN_NUM_09 | PIN_AF_USART1)
#define PIN_UART1_RX  (PIN_PORT_A | PIN_NUM_10 | PIN_AF_USART1)
#endif
#define PIN_UART2_TX  (PIN_PORT_D | PIN_NUM_05 | PIN_AF_USART2)
#define PIN_UART2_RX  (PIN_PORT_D | PIN_NUM_06 | PIN_AF_USART2)
#define PIN_UART3_TX  (PIN_PORT_D | PIN_NUM_08 | PIN_AF_USART3) /* was PB10; PB10 is LPTIM2_IN1 */
#define PIN_UART3_RX  (PIN_PORT_B | PIN_NUM_11 | PIN_AF_USART3)
#define PIN_LPTIM1_IN1_PD12 (PIN_PORT_D | PIN_NUM_12 | PIN_AF_LPTIM1) /* HARD_ShadowCounter; axis jumper TBD */
#define PIN_LPTIM1_IN2_PE1  (PIN_PORT_E | PIN_NUM_01 | PIN_AF_LPTIM1) /* HARD_ShadowCounter DIR/other; jumper TBD */
#define PIN_LPTIM2_IN1_PB10 (PIN_PORT_B | PIN_NUM_10 | PIN_AF_LPTIM2) /* Major_Shadow_Counter; short to PE11 */
#define PIN_LPTIM2_IN2_PD11 (PIN_PORT_D | PIN_NUM_11 | PIN_AF_LPTIM2)

/* Motion map: X=1 Y=4 Z=3 A=2 B=5 C=6. All six TIM1 ITR0.
   One jumper net: PE11, PE7, PB10. Master: PE11 drives. Slave: PE11 Hi-Z. */
#define PIN_TIM1_ETR_PE7      (PIN_PORT_E | PIN_NUM_07 | PIN_AF_TIM1)
#define PIN_TIM1_ETR_PE7_IN   (PIN_PORT_E | PIN_NUM_07 | INPUT_FLOATING) /* master: do not fight PE11 */
#define PIN_TIM1_CH1_PE9      (PIN_PORT_E | PIN_NUM_09 | PIN_AF_TIM1) /* monitor X STEP; TIM15 cannot up/down */
#define PIN_TIM1_CH2_PE11     (PIN_PORT_E | PIN_NUM_11 | PIN_AF_TIM1)
#define PIN_TIM1_CH2_PE11_HIZ (PIN_PORT_E | PIN_NUM_11 | INPUT_FLOATING)
/* 743 TIM1 is master PWM on PE11. 407 TIM1 is X monitor on PE9/PE11.
   407 CH2 = 743 DIR, 1:1. Y PB3 TIM2_CH2, Z PB5 TIM3_CH2, A PC7 TIM8_CH2,
   B PA1 TIM5_CH2, C PB7 TIM4_CH2. AF input — do not drive (743 owns DIR). */
#define PIN_AXIS2_DIR_IN_PC7  (PIN_PORT_C | PIN_NUM_07 | PIN_AF_TIM8)
#define PIN_AXIS3_DIR_IN_PB5  (PIN_PORT_B | PIN_NUM_05 | PIN_AF_TIM3)
#define PIN_AXIS4_DIR_IN_PB3  (PIN_PORT_B | PIN_NUM_03 | PIN_AF_TIM2)
#define PIN_AXIS5_DIR_IN_PA1  (PIN_PORT_A | PIN_NUM_01 | PIN_AF_TIM5)
#define PIN_AXIS6_DIR_IN_PB7  (PIN_PORT_B | PIN_NUM_07 | PIN_AF_TIM4)
#define PIN_AXIS1_STEP_PE5  (PIN_PORT_E | PIN_NUM_05 | PIN_AF_TIM15) /* X TIM15 count-up only */
#define PIN_AXIS1_DIR_PE6   (PIN_PORT_E | PIN_NUM_06 | PIN_INIT_LOW | OUTPUT_PP_50MHZ)
/* 407 X monitor: TIM1 CH1 PE9 STEP, CH2 PE11 DIR — same CH1/CH2 scheme as A/B/C. */
#define PIN_MON_X_STEP  PIN_TIM1_CH1_PE9
#define PIN_MON_X_DIR   PIN_TIM1_CH2_PE11
#define PIN_AXIS1_HOME1_PD15 (PIN_PORT_D | PIN_NUM_15 | INPUT_PULLUP)
#define PIN_AXIS1_HOME2_PD14 (PIN_PORT_D | PIN_NUM_14 | INPUT_PULLUP)
#define PIN_AXIS2_STEP_PC6  (PIN_PORT_C | PIN_NUM_06 | PIN_AF_TIM8) /* A */
#define PIN_AXIS2_DIR_PC7   (PIN_PORT_C | PIN_NUM_07 | PIN_INIT_LOW | OUTPUT_PP_50MHZ)
#define PIN_AXIS2_HOME1_PD9  (PIN_PORT_D | PIN_NUM_09 | INPUT_PULLUP)
#define PIN_AXIS2_HOME2_PD10 (PIN_PORT_D | PIN_NUM_10 | INPUT_PULLUP)
#define PIN_AXIS3_STEP_PB4  (PIN_PORT_B | PIN_NUM_04 | PIN_AF_TIM3) /* Z NJTRST */
#define PIN_AXIS3_DIR_PB5   (PIN_PORT_B | PIN_NUM_05 | PIN_INIT_LOW | OUTPUT_PP_50MHZ)
#define PIN_AXIS3_HOME1_PB15 (PIN_PORT_B | PIN_NUM_15 | INPUT_PULLUP)
#define PIN_AXIS3_HOME2_PE14 (PIN_PORT_E | PIN_NUM_14 | INPUT_PULLUP)
#define PIN_AXIS4_STEP_PA5  (PIN_PORT_A | PIN_NUM_05 | PIN_AF_TIM2) /* Y */
#define PIN_AXIS4_DIR_PB3   (PIN_PORT_B | PIN_NUM_03 | PIN_INIT_LOW | OUTPUT_PP_50MHZ) /* JTDO */
#define PIN_AXIS4_HOME1_PB12 (PIN_PORT_B | PIN_NUM_12 | INPUT_PULLUP)
#define PIN_AXIS4_HOME2_PB13 (PIN_PORT_B | PIN_NUM_13 | INPUT_PULLUP) /* LPTIM2_OUT — leave OUT off */
#define PIN_AXIS5_STEP_PA0  (PIN_PORT_A | PIN_NUM_00 | PIN_AF_TIM5) /* B */
#define PIN_AXIS5_DIR_PA1   (PIN_PORT_A | PIN_NUM_01 | PIN_INIT_LOW | OUTPUT_PP_50MHZ)
#define PIN_AXIS5_HOME1_PC5  (PIN_PORT_C | PIN_NUM_05 | INPUT_PULLUP)
#define PIN_AXIS5_HOME2_PB2  (PIN_PORT_B | PIN_NUM_02 | INPUT_PULLUP)
#define PIN_AXIS6_STEP_PB6  (PIN_PORT_B | PIN_NUM_06 | PIN_AF_TIM4) /* C */
#define PIN_AXIS6_DIR_PB7   (PIN_PORT_B | PIN_NUM_07 | PIN_INIT_LOW | OUTPUT_PP_50MHZ)
#define PIN_AXIS6_HOME1_PE10 (PIN_PORT_E | PIN_NUM_10 | INPUT_PULLUP) /* leave TIM1 CH2N off */
#define PIN_AXIS6_HOME2_PE8  (PIN_PORT_E | PIN_NUM_08 | INPUT_PULLUP) /* leave TIM1 CH1N off */
#define PIN_TIM12_CH1_PB14 (PIN_PORT_B | PIN_NUM_14 | PIN_AF_TIM12)
#if defined(STM32H743xx)
#define PIN_TIM10_CH1_PB8  (PIN_PORT_B | PIN_NUM_08 | PIN_AF_TIM16)
#define PIN_TIM11_CH1_PB9  (PIN_PORT_B | PIN_NUM_09 | PIN_AF_TIM17)
#else
#define PIN_TIM10_CH1_PB8  (PIN_PORT_B | PIN_NUM_08 | PIN_AF_TIM10)
#define PIN_TIM11_CH1_PB9  (PIN_PORT_B | PIN_NUM_09 | PIN_AF_TIM11)
#endif
#define PIN_TIM13_CH1_PA6  (PIN_PORT_A | PIN_NUM_06 | PIN_AF_TIM13) /* laser gate */
#define PIN_TIM14_CH1_PA7  (PIN_PORT_A | PIN_NUM_07 | PIN_AF_TIM14) /* HSS2 PWM */
#define PIN_HSS1_PE9       (PIN_PORT_E | PIN_NUM_09 | PIN_INIT_LOW | OUTPUT_PP_50MHZ) /* TIM1_CH1 unused */
#define PIN_HSS2_PA7       PIN_TIM14_CH1_PA7 /* HSS2 PWM; PE10 is Axis 6 Home1 */
#define PIN_CAN_ADDR0_PE0  (PIN_PORT_E | PIN_NUM_00 | INPUT_PULLUP)
#define PIN_CAN_ADDR1_PA8  (PIN_PORT_A | PIN_NUM_08 | INPUT_PULLUP)
#define PIN_CAN_ADDR2_PE4  (PIN_PORT_E | PIN_NUM_04 | INPUT_PULLUP)
#define PIN_CAN_ADDR3_PE3  (PIN_PORT_E | PIN_NUM_03 | INPUT_PULLUP)
#define PIN_SAFETY_IN_PE15 (PIN_PORT_E | PIN_NUM_15 | INPUT_PULLUP)
#define PIN_CAN1_TX_PD1    (PIN_PORT_D | PIN_NUM_01 | PIN_AF_CAN1)
#define PIN_CAN1_RX_PD0    (PIN_PORT_D | PIN_NUM_00 | PIN_AF_CAN1)
#define PIN_SPI2_SCK_PD3   (PIN_PORT_D | PIN_NUM_03 | PIN_AF_SPI2)
#define PIN_SPI2_MOSI_PC3  (PIN_PORT_C | PIN_NUM_03 | PIN_AF_SPI2)
#define PIN_SPI2_MISO_PC0  (PIN_PORT_C | PIN_NUM_00 | PIN_AF_SPI2)
#define PIN_SPI2_CS_PD7    (PIN_PORT_D | PIN_NUM_07 | PIN_INIT_HIGH | OUTPUT_PP_50MHZ)
#define PIN_SPI2_RST_PC2   (PIN_PORT_C | PIN_NUM_02 | PIN_INIT_HIGH | OUTPUT_PP_50MHZ)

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
