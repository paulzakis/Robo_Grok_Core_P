#pragma once
#ifndef Serial_HEADER
#define Serial_HEADER
////////////////////////////////////////////////////////////////////////////////
//
// File:    Serial.h
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: One COMPORT type, accessed as Com[n]. Byte rings are tables
//          indexed the same way. DMA rings live in .dma_buffers.
//
////////////////////////////////////////////////////////////////////////////////

#include <stdint.h>
#include <stddef.h>
#include "PinOut.h"

#define SERIAL_RX_BUFFER_SIZE            0x1000u  /* 4K DMA raw ring */
#define SERIAL_TX_BUFFER_SIZE            0x400u   /* 1K */
#define SERIAL_RX_URGENT_BUFFER_SIZE     0x400u   /* 1K */
#define SERIAL_CMD_BUFFER_SIZE           0x400u   /* 1K CommandBuffer */
#define PROCESS_MAX_CHARS_PER_SLICE      50u
#define SLICE_LEFTOVER_USEC              80u
#define KEY_CHAR_LIMIT                   0x1Fu
#define EOL_LF                           0x0Au
#define EOL_CR                           0x0Du
#define ASCII_ACK                        6u

#define DMA_BUF  __attribute__((section(".dma_buffers"), aligned(32)))

enum {
	COM_USB   = 0,
	COM_UART1 = 1,
	COM_UART2 = 2,
	COM_UART3 = 3,
	COM_UART4 = 4,
	COM_UART5 = 5,
	COM_UART6 = 6,
	NUM_COM_PORTS = 7
};

/* Hardware USART table. Index 0 is USB (uart = NULL). MUST have 6 entries.
   Enable a UART by filling the row; comment it out and put { NULL } to drop it. */
#define SERIAL_UART_NUM 6
typedef enum {
	SERIAL_UART1 = 0,
	SERIAL_UART2 = 1,
	SERIAL_UART3 = 2,
	SERIAL_UART4 = 3,
	SERIAL_UART5 = 4,
	SERIAL_UART6 = 5
} SERIAL_TYPE;

#define UART_TX_MAX_PER_SLICE  8u

typedef struct COMPORT COMPORT;

typedef enum {
	COMTYPE_MAIN   = 0,
	COMTYPE_AUX    = 1,
	COMTYPE_EQUIP  = 2,
	COMTYPE_CUSTOM = 3
} ComPortType;

typedef enum {
	COM_HW_NONE = 0,
	COM_HW_USB  = 1,
	COM_HW_UART = 2
} ComHwType;

typedef struct {
	uint8_t  *buffer;
	uint32_t  Buffer_Size;
	uint16_t  Head;
	uint16_t  Tail;
	uint16_t  RxLineCount;
	uint16_t  HeadRoom;
	uint32_t  CommandWaiting;
} ComBuffer;

typedef struct {
	USART_TypeDef *uart;
	uint32_t DefaultBaudRate;
	volatile uint32_t *uart_aphb;
	uint32_t uart_rcc;
	uint32_t Pin_Tx;
	uint32_t Pin_Rx;
	uint32_t Port;
	uint32_t Afunction;
	volatile uint32_t *gpio_aphb;
	uint32_t gpio_rcc;
	volatile uint32_t *dma_aphb;
	uint32_t dma_rcc;
	uint8_t dma_channel;          /* F4 CHSEL, H7 DMAMUX request ID */
	DMA_Stream_TypeDef *dma_stream;
	COMPORT *ComPort;
	uint32_t pclk_hz;
	volatile uint32_t *dma_ifcr;
	uint32_t dma_ifcr_mask;
	volatile uint32_t *dmamux_ccr; /* H7 only; 0 on F4 */
} Uart_configuration;

struct COMPORT {
	USART_TypeDef *UartHandler;
	DMA_Stream_TypeDef *DmaRxStream;
	ComBuffer      RxBuffer;
	ComBuffer      CommandBuffer;
	ComBuffer      RxUrgentCommandBuffer;
	ComBuffer      TxBuffer;
	uint32_t       UrgentFlag;
	uint32_t       AcksWaiting;
	uint32_t       NumberOfCharactersSent;
	uint32_t       NumberOfCharactersReceived;
	ComPortType    ComType;
	ComHwType      HwKind;
};

extern COMPORT Com[NUM_COM_PORTS];
extern COMPORT *MasterCommPort;

extern uint8_t Rx_Buffer[NUM_COM_PORTS][SERIAL_RX_BUFFER_SIZE];
extern uint8_t Tx_Buffer[NUM_COM_PORTS][SERIAL_TX_BUFFER_SIZE];
extern uint8_t RxUrgentCommand_Buffer[NUM_COM_PORTS][SERIAL_RX_URGENT_BUFFER_SIZE];
extern uint8_t Command_Buffer[NUM_COM_PORTS][SERIAL_CMD_BUFFER_SIZE];

void InitSerialBuffers(void);
void InitCom_Buffers(COMPORT *com, uint8_t *rx_buffer, size_t rx_size,
	uint8_t *tx_buffer, size_t tx_size,
	uint8_t *rxUrgent_buffer, size_t rxUrgent_size,
	uint8_t *cmd_buffer, size_t cmd_size);
void AddSerialCharToBuffer(ComBuffer *targetBuffer, uint8_t RawChar);
void AddSerialBufferToBuffer(ComBuffer *targetBuffer, uint8_t *buf, uint16_t size);
void AddSerialStringToBuffer(ComBuffer *targetBuffer, char *SourceString);
void HarvestDmaRx(COMPORT *com);
void ProcessSliceLeftover(void);
void ProcessWaitingCommands(void);
void ComHw_PushRx(COMPORT *com, const uint8_t *data, uint16_t len);
void ComHw_TryTx(COMPORT *com);
void InitComHardware(void);
void Init_Uart(uint8_t port);
void PingUarts(void);

#endif
