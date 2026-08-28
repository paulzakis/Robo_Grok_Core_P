////////////////////////////////////////////////////////////////////////////////
//
// File:    Serial.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: One COMPORT table Com[n]. Rings are Rx_Buffer[n] / Tx_Buffer[n] /
//          Command_Buffer[n]. USB is Com[0]. UART DMA is attached from the
//          6-entry Uart_Configurations[] table (MEG407 layout).
//
////////////////////////////////////////////////////////////////////////////////

#include <string.h>
#include <stdio.h>
#include "Main.h"
#include "usb_otg_cdc.h"

uint8_t DMA_BUF Rx_Buffer[NUM_COM_PORTS][SERIAL_RX_BUFFER_SIZE];
uint8_t DMA_BUF Tx_Buffer[NUM_COM_PORTS][SERIAL_TX_BUFFER_SIZE];
uint8_t DMA_BUF RxUrgentCommand_Buffer[NUM_COM_PORTS][SERIAL_RX_URGENT_BUFFER_SIZE];
uint8_t Command_Buffer[NUM_COM_PORTS][SERIAL_CMD_BUFFER_SIZE];

COMPORT Com[NUM_COM_PORTS];
COMPORT *MasterCommPort;
uint32_t TestHeartbeatEnable;
int ParseReportingEnable = 0;

static void init_one_combuffer(ComBuffer *cb, uint8_t *buf, size_t size)
{
	cb->buffer = buf;
	cb->Buffer_Size = (uint32_t)size;
	cb->Head = 0;
	cb->Tail = 0;
	cb->RxLineCount = 0;
	cb->HeadRoom = 0;
	cb->CommandWaiting = 0;
	if ((buf != 0) && (size > 0u))
		memset(buf, 0, size);
}

void InitCom_Buffers(COMPORT *com, uint8_t *rx_buffer, size_t rx_size,
	uint8_t *tx_buffer, size_t tx_size,
	uint8_t *rxUrgent_buffer, size_t rxUrgent_size,
	uint8_t *cmd_buffer, size_t cmd_size)
{
	if (com == 0)
		return;

	init_one_combuffer(&com->RxBuffer, rx_buffer, rx_size);
	init_one_combuffer(&com->TxBuffer, tx_buffer, tx_size);
	init_one_combuffer(&com->RxUrgentCommandBuffer, rxUrgent_buffer, rxUrgent_size);
	init_one_combuffer(&com->CommandBuffer, cmd_buffer, cmd_size);

	com->UartHandler = 0;
	com->DmaRxStream = 0;
	com->UrgentFlag = 0;
	com->AcksWaiting = 0;
	com->NumberOfCharactersSent = 0;
	com->NumberOfCharactersReceived = 0;
	com->HwKind = COM_HW_NONE;
	ResetGcodeParseBuffer(com);
}

void InitSerialBuffers(void)
{
	uint32_t i;

	Com[COM_USB].ComType = COMTYPE_MAIN;
	Com[COM_UART1].ComType = COMTYPE_MAIN; /* USART1 PA9/PA10 CH340 */
	Com[COM_UART2].ComType = COMTYPE_MAIN; /* USART2 PD5/PD6 SC01 */
	Com[COM_UART3].ComType = COMTYPE_EQUIP; /* USART3 PD8/PB11 laser */

	for (i = 0; i < (uint32_t)NUM_COM_PORTS; i++)
	{
		InitCom_Buffers(&Com[i],
			Rx_Buffer[i], SERIAL_RX_BUFFER_SIZE,
			Tx_Buffer[i], SERIAL_TX_BUFFER_SIZE,
			RxUrgentCommand_Buffer[i], SERIAL_RX_URGENT_BUFFER_SIZE,
			Command_Buffer[i], SERIAL_CMD_BUFFER_SIZE);
	}

	MasterCommPort = &Com[COM_USB];
	Com[COM_USB].HwKind = COM_HW_USB;
	InitGcodeCommandQueue();
}

uint16_t ComBufferBytesFree(const ComBuffer *cb)
{
	uint32_t size;
	uint32_t used;

	if ((cb == 0) || (cb->buffer == 0) || (cb->Buffer_Size == 0u))
		return 0;
	size = cb->Buffer_Size;
	used = ((uint32_t)cb->Head - (uint32_t)cb->Tail) & (size - 1u);
	if (used >= (size - 1u))
		return 0;
	return (uint16_t)(size - 1u - used);
}

int SerialCanAck(const COMPORT *com)
{
	/* ROBO25 PrintCheck: send ACK only if the host may send another line. */
	if (com == 0)
		return 0;
	if (ComBufferBytesFree(&com->RxBuffer) < SERIAL_ACK_RX_HEADROOM)
		return 0;
	if (ComBufferBytesFree(&com->CommandBuffer) < SERIAL_ACK_CMD_HEADROOM)
		return 0;
	if (CommandQueueFreeSlots() < SERIAL_ACK_QUEUE_HEADROOM)
		return 0;
	if (SoapAppendQueueIsFull())
		return 0;
	return 1;
}

void AddSerialCharToBuffer(ComBuffer *targetBuffer, uint8_t RawChar)
{
	uint16_t next;

	if (targetBuffer == 0)
		return;
	if (targetBuffer->buffer == 0)
		return;
	if (targetBuffer->Buffer_Size == 0u)
		return;

	next = (uint16_t)((targetBuffer->Head + 1u) & (targetBuffer->Buffer_Size - 1u));
	if (next == targetBuffer->Tail)
		return;
	targetBuffer->buffer[targetBuffer->Head] = RawChar;
	targetBuffer->Head = next;
}

void AddSerialBufferToBuffer(ComBuffer *targetBuffer, uint8_t *buf, uint16_t size)
{
	uint16_t index;
	uint16_t next;

	if (targetBuffer == 0)
		return;
	if (targetBuffer->buffer == 0)
		return;
	if (buf == 0)
		return;

	for (index = 0; index < size; index++)
	{
		next = (uint16_t)((targetBuffer->Head + 1u) & (targetBuffer->Buffer_Size - 1u));
		if (next == targetBuffer->Tail)
			break;
		targetBuffer->buffer[targetBuffer->Head] = buf[index];
		targetBuffer->Head = next;
	}
}

int AddSerialStringToBuffer(ComBuffer *targetBuffer, char *SourceString)
{
	uint16_t size;

	if (SourceString == 0)
		return 0;
	size = (uint16_t)strlen(SourceString);
	if (size == 0u)
		return 1;
	if (ComBufferBytesFree(targetBuffer) < size)
		return 0;
	AddSerialBufferToBuffer(targetBuffer, (uint8_t *)SourceString, size);
	return 1;
}

static void update_dma_head(COMPORT *com)
{
	uint32_t size;
	uint32_t ndtr;

	if (com->DmaRxStream == 0)
		return;
	size = com->RxBuffer.Buffer_Size;
	if (size == 0u)
		return;

#if defined(STM32H743xx)
	SCB_InvalidateDCache_by_Addr((void *)com->RxBuffer.buffer, (int32_t)size);
#endif

	ndtr = com->DmaRxStream->NDTR;
	if (ndtr > size)
		ndtr = size;
	com->RxBuffer.Head = (uint16_t)((size - ndtr) & (size - 1u));
}

void sendError(char *s)
{
	COMPORT *host;
	char line[160];

	if ((s == 0) || (s[0] == 0))
		return;
	host = (MasterCommPort != 0) ? MasterCommPort : &Com[COM_USB];
	if ((host == 0) || (host->TxBuffer.buffer == 0))
		return;
	snprintf(line, sizeof(line), ">ER:  0: N=%lu: %s\n",
		(unsigned long)CommandsProcessed, s);
	(void)AddSerialStringToBuffer(&host->TxBuffer, line);
}

void sendRevisionString(COMPORT *com, char *reason)
{
	char line[96];
	const char *port;

	if ((com == 0) || (reason == 0))
		return;
	if (com->HwKind == COM_HW_USB)
		port = "USB";
	else if (com == &Com[COM_UART1])
		port = "UART1";
	else if (com == &Com[COM_UART2])
		port = "UART2";
	else if (com == &Com[COM_UART3])
		port = "UART3";
	else
		port = "UART";
	sprintf(line, ">Hy: %s :%s:%s:%s:%s:A%u\n",
		reason, HeartBeatString, MajorStep, MCU_NAME, port,
		(unsigned)MY_CAN_ADDRESS);
	AddSerialStringToBuffer(&com->TxBuffer, line);
}

void pingReply(COMPORT *com)
{
	if (com != 0)
		MasterCommPort = com;
	sendRevisionString(com, "PingReply");
}

void ProcessRawRxChar(COMPORT *com, uint8_t rawChar)
{
	ComBuffer *cmd;

	/* ROBO25 ProcessRawRxChar: specials first, then copy printable + CMD_END. */
	switch (rawChar)
	{
	case NULL_CHAR:
		break;
	case BOOT_NOTIFIY_CHAR:
		break;
	case PAUSE_AT_END_OF_MOVE_CHAR:
		break;
	case PAUSE_AT_END_OF_LAYER_CHAR:
		break;
	case AVAILABLE_4:
		break;
	case SEND_STATUS_CHAR:
		break;
	case ASCII_ACK:
		break;
	case PING_CHAR:
		TestHeartbeatEnable = 0u;
		pingReply(com);
		break;
	case ABORT_CHAR:
		break;
	case URGENT_911_CMD_CHAR:
		com->UrgentFlag = 1u;
		break;
	case CMD_END_CHAR:
		break;
	case TOGGLE_DIAG_DISPLAY: /* 11 — Com[2] toggles remote LCD TX */
		if (com == &Com[COM_UART2])
		{
			UpdateDiagLcdFlag ^= 1u;
			if (UpdateDiagLcdFlag)
				DiagLcdLineIndex = 0;
		}
		else
			DisplayIndexIncrement();
		break;
	case DIAG_DISPLAY_CLEAR:
		break;
	case CR_CHAR:
		break;
	case REPETREL_COMM_WATCHDOG_CHAR:
		break;
	case JOG_DISPLAYplus: /* 0x0F */
		DisplayIndexIncrement();
		break;
	case JOG_DISPLAYminus: /* 0x10 */
		DisplayIndexDecrement();
		break;
	case VARIABLE_RESET:
		break;
	default:
		break;
	}

	if ((rawChar > LARGEST_SPECIAL_CHAR) || (rawChar == CMD_END_CHAR) || (rawChar == CR_CHAR))
	{
		cmd = com->UrgentFlag ? &com->RxUrgentCommandBuffer : &com->CommandBuffer;
		if (rawChar == CR_CHAR)
			rawChar = CMD_END_CHAR;
		if (com->ReadyForAtof)
		{
			AddSerialCharToBuffer(cmd, rawChar);
			return;
		}
		if (rawChar != CMD_END_CHAR)
		{
			if (LastRxLineComplete)
			{
				LastRxLineLen = 0;
				LastRxLine[0] = 0;
				LastRxLineComplete = 0;
			}
			if (LastRxLineLen < (uint16_t)(LAST_RX_LINE_SIZE - 1u))
			{
				LastRxLine[LastRxLineLen++] = (char)rawChar;
				LastRxLine[LastRxLineLen] = 0;
			}
		}
		else
		{
			LastRxLine[LastRxLineLen] = 0;
			LastRxLineComplete = 1u;
			com->CommandBuffer.CommandWaiting++;
			com->CommandBuffer.RxLineCount++;
			com->UrgentFlag = 0;
		}
		AddCharacterToAsciiArgs(com, rawChar);
	}
}

void Harvest_Parse(COMPORT *com)
{
	uint32_t n;
	uint8_t ch;
	ComBuffer *raw;
	ComBuffer *parked;
	ComBuffer *dst;
	char *slot;

	if ((com == 0) || (com->RxBuffer.buffer == 0))
		return;

	update_dma_head(com);
	raw = &com->RxBuffer;
	parked = &com->CommandBuffer;

	for (n = 0; n < PROCESS_MAX_CHARS_PER_SLICE; n++)
	{
		if ((parked->Tail != parked->Head) && (com->ReadyForAtof == 0u))
		{
			ch = parked->buffer[parked->Tail];
			parked->Tail++;
			parked->Tail &= (uint16_t)(parked->Buffer_Size - 1u);
		}
		else if (raw->Tail != raw->Head)
		{
			ch = raw->buffer[raw->Tail];
			raw->Tail++;
			raw->Tail &= (uint16_t)(raw->Buffer_Size - 1u);
			com->NumberOfCharactersReceived++;
		}
		else
			break;

		ParseLastByte = ch;

		if ((ch <= (uint8_t)LARGEST_SPECIAL_CHAR) &&
			(ch != (uint8_t)CMD_END_CHAR) && (ch != (uint8_t)CR_CHAR))
		{
			if (ch == (uint8_t)PING_CHAR)
			{
				TestHeartbeatEnable = 0u;
				pingReply(com);
			}
			else if (ch == (uint8_t)URGENT_911_CMD_CHAR)
				com->UrgentFlag = 1u;
			else if (ch == (uint8_t)JOG_DISPLAYplus)
				DisplayIndexIncrement();
			else if (ch == (uint8_t)JOG_DISPLAYminus)
				DisplayIndexDecrement();
			else if (ch == (uint8_t)TOGGLE_DIAG_DISPLAY)
			{
				if (com == &Com[COM_UART2])
				{
					UpdateDiagLcdFlag ^= 1u;
					if (UpdateDiagLcdFlag)
						DiagLcdLineIndex = 0;
				}
				else
					DisplayIndexIncrement();
			}
			continue;
		}

		if (ch == (uint8_t)CR_CHAR)
			ch = (uint8_t)CMD_END_CHAR;

		if (com->ReadyForAtof)
		{
			dst = com->UrgentFlag ? &com->RxUrgentCommandBuffer : parked;
			if ((dst->buffer != 0) && (dst->Buffer_Size != 0u))
			{
				dst->buffer[dst->Head] = ch;
				dst->Head++;
				dst->Head &= (uint16_t)(dst->Buffer_Size - 1u);
			}
			continue;
		}

		ParseCharCount++;

		if (ch != (uint8_t)CMD_END_CHAR)
		{
			if (LastRxLineComplete)
			{
				LastRxLineLen = 0;
				LastRxLine[0] = 0;
				LastRxLineComplete = 0;
			}
			if (LastRxLineLen < (uint16_t)(LAST_RX_LINE_SIZE - 1u))
			{
				LastRxLine[LastRxLineLen++] = (char)ch;
				LastRxLine[LastRxLineLen] = 0;
			}
		}
		else
		{
			LastRxLine[LastRxLineLen] = 0;
			LastRxLineComplete = 1u;
			com->CommandBuffer.CommandWaiting++;
			com->CommandBuffer.RxLineCount++;
			com->UrgentFlag = 0;
		}

		if (com->GCodeArgPtr == 0)
			com->GCodeArgPtr = &com->AsciiArgs.GCodeArgComment[0];
		if ((ch >= (uint8_t)'a') && (ch <= (uint8_t)'z'))
			ch = (uint8_t)(ch - 32u);

		if ((com->ParseStarted == 0u) && (ch != (uint8_t)CMD_END_CHAR) &&
			(ch != (uint8_t)' '))
		{
			com->ParseStarted = 1u;
			if (ParseReportingEnable)
				AddSerialStringToBuffer(&com->TxBuffer, "Parsing");
		}

		if (com->CommentFlag)
		{
			if (ch == (uint8_t)CMD_END_CHAR)
			{
				*com->GCodeArgPtr = 0;
				com->CommentFlag = 0;
				com->ReadyForAtof = 1u;
				ParseReadyForAtof = 1u;
				ParseAtofCount++;
				com->AcksWaiting++;
			}
			else
			{
				*com->GCodeArgPtr++ = (char)ch;
				*com->GCodeArgPtr = 0;
			}
			continue;
		}

		if (ch == (uint8_t)CMD_END_CHAR)
		{
			*com->GCodeArgPtr = 0;
			com->ReadyForAtof = 1u;
			ParseReadyForAtof = 1u;
			ParseAtofCount++;
			com->AcksWaiting++;
			continue;
		}
		if (ch == (uint8_t)' ')
			continue;
		if (((ch >= (uint8_t)'0') && (ch <= (uint8_t)'9')) ||
			(ch == (uint8_t)'.') || (ch == (uint8_t)'-') || (ch == (uint8_t)'+'))
		{
			*com->GCodeArgPtr = (char)ch;
			com->GCodeArgPtr++;
			*com->GCodeArgPtr = 0;
			com->ArgumentLength++;
			continue;
		}
		if ((ch >= (uint8_t)'A') && (ch <= (uint8_t)'Z'))
		{
			slot = ((char *)&com->AsciiArgs.GCodeArgA) +
				((uint32_t)(ch - (uint8_t)'A') * (uint32_t)MAX_CHARS_FOR_PARAMETER);
			com->GCodeArgPtr = slot;
			*com->GCodeArgPtr++ = (char)ch;
			*com->GCodeArgPtr = 0;
			com->ArgumentLength = 0;
			continue;
		}
		if (ch == (uint8_t)'*')
		{
			com->GCodeArgPtr = com->AsciiArgs.GCodeArgSplat;
			*com->GCodeArgPtr++ = '*';
			*com->GCodeArgPtr = 0;
			com->ArgumentLength = 0;
			continue;
		}
		if ((ch == (uint8_t)';') || (ch == (uint8_t)'/'))
		{
			com->GCodeArgPtr = com->AsciiArgs.GCodeArgComment;
			com->CommentFlag = 1u;
			com->ArgumentLength = 0;
		}
	}
}

void HarvestDmaRx(COMPORT *com)
{
	Harvest_Parse(com);
}

void ComHw_PushRx(COMPORT *com, const uint8_t *data, uint16_t len)
{
	uint16_t i;
	uint16_t next;

	if ((com == 0) || (data == 0) || (com->RxBuffer.buffer == 0))
		return;

	for (i = 0; i < len; i++)
	{
		next = (uint16_t)((com->RxBuffer.Head + 1u) & (com->RxBuffer.Buffer_Size - 1u));
		if (next == com->RxBuffer.Tail)
			break;
		com->RxBuffer.buffer[com->RxBuffer.Head] = data[i];
		com->RxBuffer.Head = next;
	}
}

void ProcessSliceLeftover(void)
{
	uint32_t i;

	for (i = 0; i < (uint32_t)NUM_COM_PORTS; i++)
	{
		if (TIM6->CNT >= SLICE_LEFTOVER_USEC)
			return;
		Harvest_Parse(&Com[i]);
		if (TIM6->CNT >= SLICE_LEFTOVER_USEC)
			return;
		ComHw_TryTx(&Com[i]);
	}
}

void ProcessWaitingCommands(void)
{
	uint32_t i;

	for (i = 0; i < (uint32_t)NUM_COM_PORTS; i++)
		AsciiToFloat(&Com[i]);
}

/* The table MUST have SERIAL_UART_NUM (6) entries. Index 0 is USB.
   Com[1] = USART1 PA9/PA10. Com[2] = USART2. Com[3] = USART3 PD8/PB11 19200.
   F4 dma_channel = CHSEL. H7 dma_channel = DMAMUX request ID. */
#if defined(STM32H743xx)
#define UART_DMAMUX_USART1_RX  41u
#define UART_DMAMUX_USART2_RX  43u
#define UART_DMAMUX_USART3_RX  45u
static const Uart_configuration Uart_Configurations[SERIAL_UART_NUM] = {
	{ NULL },
	{ USART2, 115200, &RCC->APB1LENR, RCC_APB1LENR_USART2EN,
		PIN_NUM_05, PIN_NUM_06, PIN_PORT_D, PIN_AF_USART2, &RCC->AHB4ENR, RCC_AHB4ENR_GPIODEN,
		PIN_PORT_D, &RCC->AHB4ENR, RCC_AHB4ENR_GPIODEN,
		&RCC->AHB1ENR, RCC_AHB1ENR_DMA1EN, UART_DMAMUX_USART2_RX, DMA1_Stream5, &Com[COM_UART2],
		100000000u, &DMA1->HIFCR, (0xFCu << 6), &DMAMUX1_Channel5->CCR },
	{ USART3, 19200, &RCC->APB1LENR, RCC_APB1LENR_USART3EN,
		PIN_NUM_08, PIN_NUM_11, PIN_PORT_D, PIN_AF_USART3, &RCC->AHB4ENR, RCC_AHB4ENR_GPIODEN,
		PIN_PORT_B, &RCC->AHB4ENR, RCC_AHB4ENR_GPIOBEN,
		&RCC->AHB1ENR, RCC_AHB1ENR_DMA1EN, UART_DMAMUX_USART3_RX, DMA1_Stream1, &Com[COM_UART3],
		100000000u, &DMA1->LIFCR, (0xFCu << 6), &DMAMUX1_Channel1->CCR },
	{ NULL },
	{ NULL },
	{ USART1, 115200, &RCC->APB2ENR, RCC_APB2ENR_USART1EN,
		PIN_NUM_09, PIN_NUM_10, PIN_PORT_A, PIN_AF_USART1, &RCC->AHB4ENR, RCC_AHB4ENR_GPIOAEN,
		PIN_PORT_A, &RCC->AHB4ENR, RCC_AHB4ENR_GPIOAEN,
		&RCC->AHB1ENR, RCC_AHB1ENR_DMA2EN, UART_DMAMUX_USART1_RX, DMA2_Stream2, &Com[COM_UART1],
		100000000u, &DMA2->LIFCR, (0x3Fu << 16), &DMAMUX1_Channel10->CCR },
};
#else
static const Uart_configuration Uart_Configurations[SERIAL_UART_NUM] = {
	{ NULL },
	{ USART2, 115200, &RCC->APB1ENR, RCC_APB1ENR_USART2EN,
		PIN_NUM_05, PIN_NUM_06, PIN_PORT_D, PIN_AF_USART2, &RCC->AHB1ENR, RCC_AHB1ENR_GPIODEN,
		PIN_PORT_D, &RCC->AHB1ENR, RCC_AHB1ENR_GPIODEN,
		&RCC->AHB1ENR, RCC_AHB1ENR_DMA1EN, 4, DMA1_Stream5, &Com[COM_UART2],
		42000000u, &DMA1->HIFCR, (0xFCu << 6), 0 },
	{ USART3, 19200, &RCC->APB1ENR, RCC_APB1ENR_USART3EN,
		PIN_NUM_10, PIN_NUM_11, PIN_PORT_B, PIN_AF_USART3, &RCC->AHB1ENR, RCC_AHB1ENR_GPIOBEN,
		PIN_PORT_B, &RCC->AHB1ENR, RCC_AHB1ENR_GPIOBEN,
		&RCC->AHB1ENR, RCC_AHB1ENR_DMA1EN, 4, DMA1_Stream1, &Com[COM_UART3],
		42000000u, &DMA1->LIFCR, (0xFCu << 6), 0 },
	{ NULL },
	{ NULL },
	{ USART1, 115200, &RCC->APB2ENR, RCC_APB2ENR_USART1EN,
		PIN_NUM_06, PIN_NUM_10, PIN_PORT_B, PIN_AF_USART1, &RCC->AHB1ENR, RCC_AHB1ENR_GPIOBEN,
		PIN_PORT_A, &RCC->AHB1ENR, RCC_AHB1ENR_GPIOAEN,
		&RCC->AHB1ENR, RCC_AHB1ENR_DMA2EN, 4, DMA2_Stream2, &Com[COM_UART1],
		84000000u, &DMA2->LIFCR, (0x3Fu << 16), 0 },
};
#endif

static int uart_txe(USART_TypeDef *uart)
{
	if (uart == 0)
		return 0;
#if defined(STM32H743xx)
	return (uart->ISR & USART_ISR_TXE_TXFNF) ? 1 : 0;
#else
	return (uart->SR & USART_SR_TXE) ? 1 : 0;
#endif
}

static void uart_write_tdr(USART_TypeDef *uart, uint8_t ch)
{
#if defined(STM32H743xx)
	uart->TDR = ch;
#else
	uart->DR = ch;
#endif
}

void Init_Uart(uint8_t port)
{
	Uart_configuration cfg;
	DMA_Stream_TypeDef *dma;
	USART_TypeDef *uart;
	COMPORT *com;
	uint32_t n;
	uint32_t brr;
	uint32_t cr;

	if (port >= SERIAL_UART_NUM)
		return;
	cfg = Uart_Configurations[port];
	if (cfg.uart == 0)
		return;
	if (cfg.ComPort == 0)
		return;

	com = cfg.ComPort;
	uart = cfg.uart;
	dma = cfg.dma_stream;

	com->UartHandler = uart;
	com->DmaRxStream = dma;
	com->HwKind = COM_HW_UART;

	*cfg.gpio_aphb |= cfg.gpio_rcc;
	(void)*cfg.gpio_aphb;
	if (cfg.gpio_rx_aphb != 0)
	{
		*cfg.gpio_rx_aphb |= cfg.gpio_rx_rcc;
		(void)*cfg.gpio_rx_aphb;
	}
	if (cfg.Pin_Tx != PIN_UNDEFINED)
		pinInit(cfg.Pin_Tx | cfg.Port | cfg.Afunction);
	pinInit(cfg.Pin_Rx | cfg.Port_Rx | cfg.Afunction | PIN_PUPPD_PULLUP);

	*cfg.dma_aphb |= cfg.dma_rcc;
	(void)*cfg.dma_aphb;
	*cfg.uart_aphb |= cfg.uart_rcc;
	(void)*cfg.uart_aphb;

	dma->CR &= ~DMA_SxCR_EN;
	for (n = 0; n < 10000u; n++)
	{
		if ((dma->CR & DMA_SxCR_EN) == 0u)
			break;
	}
	if (cfg.dma_ifcr != 0)
		*cfg.dma_ifcr = cfg.dma_ifcr_mask;

#if defined(STM32H743xx)
	if (cfg.dmamux_ccr != 0)
		*cfg.dmamux_ccr = cfg.dma_channel;
	dma->PAR = (uint32_t)&uart->RDR;
	SCB_CleanInvalidateDCache_by_Addr((void *)com->RxBuffer.buffer,
		(int32_t)com->RxBuffer.Buffer_Size);
#else
	dma->PAR = (uint32_t)&uart->DR;
#endif
	dma->M0AR = (uint32_t)com->RxBuffer.buffer;
	dma->NDTR = com->RxBuffer.Buffer_Size;

	cr = DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_PL;
#if !defined(STM32H743xx)
	cr |= ((uint32_t)cfg.dma_channel << DMA_SxCR_CHSEL_Pos);
#endif
	dma->CR = cr;
	dma->CR |= DMA_SxCR_EN;

	uart->CR1 = 0;
#if defined(STM32H743xx)
	uart->PRESC = 0;
#endif
	if (cfg.DefaultBaudRate == 0u)
		cfg.DefaultBaudRate = 115200u;
	brr = cfg.pclk_hz / cfg.DefaultBaudRate;
	if (brr < 16u)
		brr = 16u;
	uart->BRR = brr;
	uart->CR3 |= USART_CR3_DMAR;
	uart->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

static void Uart_TryTx(COMPORT *com)
{
	uint32_t n;
	USART_TypeDef *uart;

	uart = com->UartHandler;
	if (uart == 0)
		return;

	for (n = 0; n < UART_TX_MAX_PER_SLICE; n++)
	{
		if (!uart_txe(uart))
			break;
		if (com->AcksWaiting && SerialCanAck(com))
		{
			uart_write_tdr(uart, (uint8_t)ASCII_ACK);
			com->AcksWaiting--;
			com->NumberOfCharactersSent++;
			continue;
		}
		if (com->TxBuffer.Head == com->TxBuffer.Tail)
			break;
		if (com->TxBuffer.buffer == 0)
			break;
		uart_write_tdr(uart, com->TxBuffer.buffer[com->TxBuffer.Tail]);
		com->TxBuffer.Tail++;
		com->TxBuffer.Tail &= (uint16_t)(com->TxBuffer.Buffer_Size - 1u);
		com->NumberOfCharactersSent++;
	}
}

void ComHw_TryTx(COMPORT *com)
{
	if (com == 0)
		return;
	if (com->HwKind == COM_HW_UART)
		Uart_TryTx(com);
	else if (com->HwKind == COM_HW_USB)
		UsbCdc_TryTx(com);
}

void PingUarts(void)
{
	uint32_t i;

	if (TestHeartbeatEnable == 0u)
		return;
	for (i = 0; i < (uint32_t)NUM_COM_PORTS; i++)
	{
		if (Com[i].HwKind != COM_HW_UART)
			continue;
		if (i == (uint32_t)COM_UART2)
			continue;
		{
			char line[24];
			sprintf(line, "Test A%u\n", (unsigned)MY_CAN_ADDRESS);
			AddSerialStringToBuffer(&Com[i].TxBuffer, line);
		}
	}
}

void PingCom2(void)
{
	if (Com[COM_UART2].HwKind != COM_HW_UART)
		return;
	if (Com[COM_UART2].UartHandler == 0)
		return;
	{
		char line[24];
		sprintf(line, "L1*test A%u\n", (unsigned)MY_CAN_ADDRESS);
		(void)AddSerialStringToBuffer(&Com[COM_UART2].TxBuffer, line);
	}
}
