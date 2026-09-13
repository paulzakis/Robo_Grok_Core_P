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

/* MEG407 / ROBO25 control chars — classified while copying RxBuffer -> CommandBuffer. */
#define NULL_CHAR                        0
#define BOOT_NOTIFIY_CHAR                1
#define PAUSE_AT_END_OF_MOVE_CHAR        2
#define PAUSE_AT_END_OF_LAYER_CHAR       3
#define AVAILABLE_4                      4
#define SEND_STATUS_CHAR                 5
#define ASCII_ACK                        6
#define PING_CHAR                        7
#define ABORT_CHAR                       8
#define URGENT_911_CMD_CHAR              9
#define CMD_END_CHAR                     10
#define LF_CHAR                          10
#define TOGGLE_DIAG_DISPLAY              11
#define DIAG_DISPLAY_CLEAR               12
#define CR_CHAR                          13
#define REPETREL_COMM_WATCHDOG_CHAR      14
#define JOG_DISPLAYplus                  0x0Fu  /* SI — increment DisplayIndex */
#define JOG_DISPLAYminus                 0x10u  /* DLE — decrement DisplayIndex */
#define VARIABLE_RESET                   17
#define LARGEST_SPECIAL_CHAR             0x1Fu
#define EOL_LF                           CMD_END_CHAR
#define EOL_CR                           CR_CHAR
#define DISPLAY_PAGE_CHAR                PING_CHAR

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
#define COM_TX_INDEX_BITS      12
#define COM_TX_INDEX_MASK      0x0FFFu
#define COM_TX_ACK_MAX         16	/* client may not send more than 10 lines before waiting */

#define MAX_CHARS_FOR_PARAMETER   20
#define COMMENT_STRING_LENGTH     (256 + 3)
#define LAST_RX_LINE_SIZE         40
#define COMMAND_QUEUE_SIZE        16u

#define GCODE_PRESENT_A  (1u << 0)
#define GCODE_PRESENT_B  (1u << 1)
#define GCODE_PRESENT_C  (1u << 2)
#define GCODE_PRESENT_F  (1u << 5)
#define GCODE_PRESENT_G  (1u << 6)
#define GCODE_PRESENT_Q  (1u << 16)
#define GCODE_PRESENT_M  (1u << 12)
#define GCODE_PRESENT_S  (1u << 18)
#define GCODE_PRESENT_T  (1u << 19)
#define GCODE_PRESENT_X  (1u << 23)
#define GCODE_PRESENT_Y  (1u << 24)
#define GCODE_PRESENT_Z  (1u << 25)

typedef struct {
	uint32_t Present;
	float G;
	float M;
	float X;
	float Y;
	float Z;
	float A;
	float B;
	float C;
	float F;
	float Q;
	float S;
	float T;
} GCodeCommand;

typedef struct {
	char GCodeArgA[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgB[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgC[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgD[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgE[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgF[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgG[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgH[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgI[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgJ[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgK[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgL[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgM[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgN[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgO[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgP[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgQ[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgR[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgS[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgT[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgU[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgV[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgW[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgX[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgY[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgZ[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgSplat[MAX_CHARS_FOR_PARAMETER];
	char GCodeArgComment[COMMENT_STRING_LENGTH];
} AsciiArgs;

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
	union { /* one 32-bit SRAM word: Head[11:0] Tail[23:12] Ack[31:24] */
		uint32_t HeadTailAck;
		struct {
			uint32_t Head : 12; /* TX index, 1K buffer uses 10 bits; RX 4K uses 12 */
			uint32_t Tail : 12;
			uint32_t Ack  : 8;  /* RX ACKs (0x06) still to send */
		};
	};
	uint16_t  HeadRoom;
	int       TxAckWaiting; /* command lines queued that ended in \n; wait for client 0x06 */
	uint16_t  RxLineCount;
	uint32_t  CommandWaiting;
} ComBuffer;

/* One 32-bit SRAM fetch. Nonzero if Head != Tail or Ack != 0. */
static inline uint32_t ComBufferHasWork(const ComBuffer *txBuffer)
{
	uint32_t headTailAck = txBuffer->HeadTailAck;
	uint32_t headXorTail = (headTailAck ^ (headTailAck >> 12)) & COM_TX_INDEX_MASK;
	uint32_t ackWaiting = headTailAck >> 24;
	return headXorTail | ackWaiting;
}

static inline uint32_t ComBufferCharsWaiting(const ComBuffer *txBuffer)
{
	uint32_t headTailAck = txBuffer->HeadTailAck;
	uint32_t head = headTailAck & COM_TX_INDEX_MASK;
	uint32_t tail = (headTailAck >> 12) & COM_TX_INDEX_MASK;
	if (head >= tail) return head - tail;
	return txBuffer->Buffer_Size - tail + head;
}

static inline void ComBufferBumpAck(ComBuffer *txBuffer)
{
	uint32_t savedPrimask = __get_PRIMASK();
	__disable_irq();
	if (txBuffer->Ack < COM_TX_ACK_MAX)
		txBuffer->Ack++;
	__set_PRIMASK(savedPrimask);
}

typedef struct {
	USART_TypeDef *uart;
	uint32_t DefaultBaudRate;
	volatile uint32_t *uart_aphb;
	uint32_t uart_rcc;
	uint32_t Pin_Tx;
	uint32_t Pin_Rx;
	uint32_t Port;                /* TX port */
	uint32_t Afunction;
	volatile uint32_t *gpio_aphb;
	uint32_t gpio_rcc;
	uint32_t Port_Rx;
	volatile uint32_t *gpio_rx_aphb;
	uint32_t gpio_rx_rcc;
	volatile uint32_t *dma_aphb;
	uint32_t dma_rcc;
	uint8_t dma_channel;          /* F4 CHSEL, H7 DMAMUX request ID */
	DMA_Stream_TypeDef *dma_stream;
	DMA_Stream_TypeDef *tx_dma_stream; /* F4 TX one-shot; 0 on H7 (polled) */
	COMPORT *ComPort;
	uint32_t pclk_hz;
	volatile uint32_t *dma_ifcr;
	uint32_t dma_ifcr_mask;
	volatile uint32_t *dmamux_ccr; /* H7 only; 0 on F4 */
} Uart_configuration;

struct COMPORT {
	USART_TypeDef *UartHandler;
	DMA_Stream_TypeDef *DmaRxStream;
	DMA_Stream_TypeDef *tx_dma_stream; /* TX one-shot DMA from TxBuffer; 0 = polled */
	uint16_t       TxDmaCount;         /* bytes in the current TX DMA; 0 if idle */
	ComBuffer      RxBuffer;
	ComBuffer      CommandBuffer;
	ComBuffer      RxUrgentCommandBuffer;
	ComBuffer      TxBuffer;
	uint32_t       UrgentFlag;
	uint32_t       NumberOfCharactersSent;
	uint32_t       NumberOfCharactersReceived;
	ComPortType    ComType;
	ComHwType      HwKind;
	AsciiArgs      AsciiArgs;
	char          *GCodeArgPtr;
	uint16_t       ArgumentLength;
	uint16_t       CommentFlag;
	uint16_t       ReadyForAtof;
	uint16_t       ParseStarted; /* 1 after "Parsing" sent for this line */
};

extern COMPORT Com[NUM_COM_PORTS];
extern COMPORT *MasterCommPort;
extern uint32_t TestHeartbeatEnable; /* 0 = off (default). Set 1 to send Test\n on COMs. */
extern uint32_t ParseLineCount;
extern uint32_t ParseCharCount; /* chars fed to AddCharacterToAsciiArgs */
extern uint32_t ParseLastByte;
extern uint32_t ParseReadyForAtof; /* 1 after ReadyForAtof has triggered */
extern uint32_t ParseAtofCount;
extern char LastRxLine[LAST_RX_LINE_SIZE]; /* last command, built in harvest */
extern uint16_t LastRxLineLen;
extern uint16_t LastRxLineComplete;
extern char ParseArgG[MAX_CHARS_FOR_PARAMETER];
extern char ParseArgM[MAX_CHARS_FOR_PARAMETER];
extern char ParseArgX[MAX_CHARS_FOR_PARAMETER];
extern char ParseArgY[MAX_CHARS_FOR_PARAMETER];
extern char ParseArgZ[MAX_CHARS_FOR_PARAMETER];
extern char ParseArgA[MAX_CHARS_FOR_PARAMETER];
extern char ParseArgB[MAX_CHARS_FOR_PARAMETER];
extern char ParseArgC[MAX_CHARS_FOR_PARAMETER];
extern char ParseArgF[MAX_CHARS_FOR_PARAMETER];
extern char ParseArgQ[MAX_CHARS_FOR_PARAMETER];
extern char ParseArgS[MAX_CHARS_FOR_PARAMETER];
extern char ParseArgT[MAX_CHARS_FOR_PARAMETER];
extern float ParseValG;
extern float ParseValM;
extern float ParseValX;
extern float ParseValY;
extern float ParseValZ;
extern float ParseValA;
extern float ParseValB;
extern float ParseValC;
extern float ParseValF;
extern float ParseValQ;
extern float ParseValS;
extern float ParseValT;
extern GCodeCommand WorkingCommand;
extern uint16_t CommandQueueHead;
extern uint16_t CommandQueueTail;
extern uint32_t CommandsQueued;
extern uint32_t CommandsProcessed;

extern uint8_t Rx_Buffer[NUM_COM_PORTS][SERIAL_RX_BUFFER_SIZE];
extern uint8_t Tx_Buffer[NUM_COM_PORTS][SERIAL_TX_BUFFER_SIZE];
extern uint8_t RxUrgentCommand_Buffer[NUM_COM_PORTS][SERIAL_RX_URGENT_BUFFER_SIZE];
extern uint8_t Command_Buffer[NUM_COM_PORTS][SERIAL_CMD_BUFFER_SIZE];

void InitSerialBuffers(void);
void InitCom_Buffers(COMPORT *com, uint8_t *rx_buffer, size_t rx_size,
	uint8_t *tx_buffer, size_t tx_size,
	uint8_t *rxUrgent_buffer, size_t rxUrgent_size,
	uint8_t *cmd_buffer, size_t cmd_size);
uint16_t ComBufferBytesFree(const ComBuffer *cb);
void AddSerialCharToBuffer(ComBuffer *targetBuffer, uint8_t RawChar);
void AddSerialBufferToBuffer(ComBuffer *targetBuffer, uint8_t *buf, uint16_t size);
int AddSerialStringToBuffer(ComBuffer *targetBuffer, char *SourceString);
void Harvest_Parse(COMPORT *com); /* RxBuffer -> parse; EOL sets ReadyForAtof */
void HarvestDmaRx(COMPORT *com);  /* alias of Harvest_Parse */
void ProcessRawRxChar(COMPORT *com, uint8_t rawChar);
void sendRevisionString(COMPORT *com, char *reason);
void pingReply(COMPORT *com);
void ProcessSliceLeftover(void);
void ProcessWaitingCommands(void);
void ProcessCommandQueue(void);
void InitGcodeCommandQueue(void);
void ResetGcodeParseBuffer(COMPORT *com);
void AddCharacterToAsciiArgs(COMPORT *com, uint8_t rawChar);
void AsciiToArgs(COMPORT *com);
void ParseRawLine(COMPORT *com, const char *line);
void ConvertArgs2Float(COMPORT *com);
void AsciiToFloat(COMPORT *com); /* ReadyForAtof -> floats -> CommandQueue Head++ */
void SnapshotParseDisplay(COMPORT *com);
void FinishParsedLine(COMPORT *com);
void ComHw_PushRx(COMPORT *com, const uint8_t *data, uint16_t len);
void ComHw_TryTx(COMPORT *com);
void InitComHardware(void);
void Init_Uart(uint8_t port);
void PingUarts(void);
void PingCom2(void); /* 1 Hz: "L1*test\\n" on Com[2] USART2 */

#endif
