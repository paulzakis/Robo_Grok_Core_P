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

uint8_t DMA_BUF Rx_Buffer[NUM_COM_PORTS][SERIAL_RX_BUFFER_SIZE];
uint8_t DMA_BUF Tx_Buffer[NUM_COM_PORTS][SERIAL_TX_BUFFER_SIZE];
uint8_t DMA_BUF RxUrgentCommand_Buffer[NUM_COM_PORTS][SERIAL_RX_URGENT_BUFFER_SIZE];
uint8_t Command_Buffer[NUM_COM_PORTS][SERIAL_CMD_BUFFER_SIZE];

COMPORT Com[NUM_COM_PORTS];
COMPORT *MasterCommPort;
uint32_t TestHeartbeatEnable;

static void init_one_combuffer(ComBuffer *cb, uint8_t *buf, size_t size)
{
	cb->buffer = buf;
	cb->Buffer_Size = (uint32_t)size;
	cb->HeadTailAck = 0; /* Head, Tail, Ack */
	cb->TxAckWaiting = 0;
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
	com->tx_dma_stream = 0;
	com->TxDmaCount = 0;
	com->UrgentFlag = 0;
	com->NumberOfCharactersSent = 0;
	com->NumberOfCharactersReceived = 0;
	com->HwKind = COM_HW_NONE;
	ResetGcodeParseBuffer(com);
}

void InitSerialBuffers(void)
{
	uint32_t i;

	Com[COM_USB].ComType = COMTYPE_MAIN;
	Com[COM_UART1].ComType = COMTYPE_MAIN; /* USART1 PB6/PA10 CH340 */
	Com[COM_UART2].ComType = COMTYPE_MAIN; /* USART2 PD5/PD6 SC01 */
	Com[COM_UART3].ComType = COMTYPE_EQUIP; /* USART3 PB10/PB11 laser */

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

void AddSerialCharToBuffer(ComBuffer *targetBuffer, uint8_t RawChar)
{
	uint32_t wrapMask;
	uint32_t next;
	uint32_t savedPrimask;

	if (targetBuffer == 0)
		return;
	if (targetBuffer->buffer == 0)
		return;
	if (targetBuffer->Buffer_Size == 0u)
		return;

	wrapMask = targetBuffer->Buffer_Size - 1u;
	savedPrimask = __get_PRIMASK();
	__disable_irq(); /* Head/Tail/Ack share one word; RMW must not tear */
	next = (targetBuffer->Head + 1u) & wrapMask;
	if (next != targetBuffer->Tail)
	{
		targetBuffer->buffer[targetBuffer->Head] = RawChar;
		targetBuffer->Head = next;
	}
	__set_PRIMASK(savedPrimask);
}

void AddSerialBufferToBuffer(ComBuffer *targetBuffer, uint8_t *buf, uint16_t size)
{
	uint32_t wrapMask;
	uint32_t headIndex;
	uint16_t index;
	uint32_t next;
	uint32_t savedPrimask;

	if (targetBuffer == 0)
		return;
	if (targetBuffer->buffer == 0)
		return;
	if (buf == 0)
		return;

	wrapMask = targetBuffer->Buffer_Size - 1u;
	savedPrimask = __get_PRIMASK();
	__disable_irq(); /* Head/Tail/Ack share one word; RMW must not tear */
	headIndex = targetBuffer->Head;
	for (index = 0; index < size; index++)
	{
		next = (headIndex + 1u) & wrapMask;
		if (next == targetBuffer->Tail)
			break;
		targetBuffer->buffer[headIndex] = buf[index];
		headIndex = next;
	}
	targetBuffer->Head = headIndex;
	__set_PRIMASK(savedPrimask);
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
	if (SourceString[size - 1u] == (char)CMD_END_CHAR)
		targetBuffer->TxAckWaiting++; /* last char \n; wait for 0x06 */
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
	{
		uint32_t savedPrimask = __get_PRIMASK();
		__disable_irq(); /* Head/Tail/Ack share one word; RMW must not tear */
		com->RxBuffer.Head = (size - ndtr) & (size - 1u);
		__set_PRIMASK(savedPrimask);
	}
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
	sprintf(line, ">Hy: %s :%s:%s:%s:%s\n",
		reason, HB_STRING, MajorStep, MCU_NAME, port);
	AddSerialStringToBuffer(&com->TxBuffer, line);
}

void pingReply(COMPORT *com)
{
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
			uint32_t savedPrimask = __get_PRIMASK();
			__disable_irq(); /* Head/Tail/Ack share one word; RMW must not tear */
			ch = parked->buffer[parked->Tail];
			parked->Tail = (parked->Tail + 1u) & (parked->Buffer_Size - 1u);
			__set_PRIMASK(savedPrimask);
		}
		else if (raw->Tail != raw->Head)
		{
			uint32_t savedPrimask = __get_PRIMASK();
			__disable_irq(); /* Head/Tail/Ack share one word; RMW must not tear */
			ch = raw->buffer[raw->Tail];
			raw->Tail = (raw->Tail + 1u) & (raw->Buffer_Size - 1u);
			__set_PRIMASK(savedPrimask);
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
				uint32_t savedPrimask = __get_PRIMASK();
				__disable_irq(); /* Head/Tail/Ack share one word; RMW must not tear */
				dst->buffer[dst->Head] = ch;
				dst->Head = (dst->Head + 1u) & (dst->Buffer_Size - 1u);
				__set_PRIMASK(savedPrimask);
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
				ComBufferBumpAck(&com->TxBuffer);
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
			ComBufferBumpAck(&com->TxBuffer);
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

	{
		uint32_t savedPrimask = __get_PRIMASK();
		__disable_irq(); /* Head/Tail/Ack share one word; RMW must not tear */
		for (i = 0; i < len; i++)
		{
			next = (com->RxBuffer.Head + 1u) & (com->RxBuffer.Buffer_Size - 1u);
			if (next == com->RxBuffer.Tail)
				break;
			com->RxBuffer.buffer[com->RxBuffer.Head] = data[i];
			com->RxBuffer.Head = next;
		}
		__set_PRIMASK(savedPrimask);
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
   Com[1] = USART1 PB6/PA10. Com[2] = USART2. Com[3] = USART3 19200.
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
		&RCC->AHB1ENR, RCC_AHB1ENR_DMA1EN, UART_DMAMUX_USART2_RX, DMA1_Stream5, 0, &Com[COM_UART2],
		100000000u, &DMA1->HIFCR, (0xFCu << 6), &DMAMUX1_Channel5->CCR },
	{ USART3, 19200, &RCC->APB1LENR, RCC_APB1LENR_USART3EN,
		PIN_NUM_10, PIN_NUM_11, PIN_PORT_B, PIN_AF_USART3, &RCC->AHB4ENR, RCC_AHB4ENR_GPIOBEN,
		PIN_PORT_B, &RCC->AHB4ENR, RCC_AHB4ENR_GPIOBEN,
		&RCC->AHB1ENR, RCC_AHB1ENR_DMA1EN, UART_DMAMUX_USART3_RX, DMA1_Stream1, 0, &Com[COM_UART3],
		100000000u, &DMA1->LIFCR, (0xFCu << 6), &DMAMUX1_Channel1->CCR },
	{ NULL },
	{ NULL },
	{ USART1, 115200, &RCC->APB2ENR, RCC_APB2ENR_USART1EN,
		PIN_NUM_06, PIN_NUM_10, PIN_PORT_B, PIN_AF_USART1, &RCC->AHB4ENR, RCC_AHB4ENR_GPIOBEN,
		PIN_PORT_A, &RCC->AHB4ENR, RCC_AHB4ENR_GPIOAEN,
		&RCC->AHB1ENR, RCC_AHB1ENR_DMA2EN, UART_DMAMUX_USART1_RX, DMA2_Stream2, 0, &Com[COM_UART1],
		100000000u, &DMA2->LIFCR, (0x3Fu << 16), &DMAMUX1_Channel10->CCR },
};
#else
static const Uart_configuration Uart_Configurations[SERIAL_UART_NUM] = {
	{ NULL },
	{ USART2, 115200, &RCC->APB1ENR, RCC_APB1ENR_USART2EN,
		PIN_NUM_05, PIN_NUM_06, PIN_PORT_D, PIN_AF_USART2, &RCC->AHB1ENR, RCC_AHB1ENR_GPIODEN,
		PIN_PORT_D, &RCC->AHB1ENR, RCC_AHB1ENR_GPIODEN,
		&RCC->AHB1ENR, RCC_AHB1ENR_DMA1EN, 4, DMA1_Stream5, DMA1_Stream6, &Com[COM_UART2],
		42000000u, &DMA1->HIFCR, (0xFCu << 6), 0 }, /* RX Stream5, TX Stream6 ch4 */
	{ USART3, 19200, &RCC->APB1ENR, RCC_APB1ENR_USART3EN,
		PIN_NUM_10, PIN_NUM_11, PIN_PORT_B, PIN_AF_USART3, &RCC->AHB1ENR, RCC_AHB1ENR_GPIOBEN,
		PIN_PORT_B, &RCC->AHB1ENR, RCC_AHB1ENR_GPIOBEN,
		&RCC->AHB1ENR, RCC_AHB1ENR_DMA1EN, 4, DMA1_Stream1, DMA1_Stream3, &Com[COM_UART3],
		42000000u, &DMA1->LIFCR, (0xFCu << 6), 0 }, /* RX Stream1, TX Stream3 ch4 */
	{ NULL },
	{ NULL },
	{ USART1, 115200, &RCC->APB2ENR, RCC_APB2ENR_USART1EN,
		PIN_NUM_06, PIN_NUM_10, PIN_PORT_B, PIN_AF_USART1, &RCC->AHB1ENR, RCC_AHB1ENR_GPIOBEN,
		PIN_PORT_A, &RCC->AHB1ENR, RCC_AHB1ENR_GPIOAEN,
		&RCC->AHB1ENR, RCC_AHB1ENR_DMA2EN, 4, DMA2_Stream2, DMA2_Stream7, &Com[COM_UART1],
		84000000u, &DMA2->LIFCR, (0x3Fu << 16), 0 }, /* RX Stream2, TX Stream7 ch4 */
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

static void ClearTxDmaFlags(DMA_Stream_TypeDef *txStream)
{
	if (txStream == DMA1_Stream6) DMA1->HIFCR = (0x3Fu << 16); /* USART2 TX */
	else if (txStream == DMA1_Stream3) DMA1->LIFCR = (0x3Fu << 22); /* USART3 TX */
	else if (txStream == DMA2_Stream7) DMA2->HIFCR = (0x3Fu << 22); /* USART1 TX */
	else if (txStream == DMA2_Stream6) DMA2->HIFCR = (0x3Fu << 16); /* USART6 TX */
}

static void CheckForUartTx(COMPORT *workPort)
{
	DMA_Stream_TypeDef *txStream = workPort->tx_dma_stream;
	uint32_t wrapMask = workPort->TxBuffer.Buffer_Size - 1u;
	uint32_t savedPrimask;
	uint32_t charsWaiting;
	uint32_t contig;

	if (workPort->UartHandler == 0)
		return;

	if (txStream != 0)
	{
		if (txStream->CR & DMA_SxCR_EN) return; /* DMA still moving bytes from the ring */
		if (workPort->TxDmaCount)
		{
			savedPrimask = __get_PRIMASK();
			__disable_irq();
			workPort->TxBuffer.Tail = (workPort->TxBuffer.Tail + workPort->TxDmaCount) & wrapMask;
			workPort->NumberOfCharactersSent += workPort->TxDmaCount;
			workPort->TxDmaCount = 0;
			__set_PRIMASK(savedPrimask);
			workPort->UartHandler->CR3 &= ~USART_CR3_DMAT;
			ClearTxDmaFlags(txStream);
		}
	}

	if (!uart_txe(workPort->UartHandler)) return;

	savedPrimask = __get_PRIMASK();
	__disable_irq();
	if (workPort->TxBuffer.Ack) /* ACKs first; never arm DMA while ACK bytes remain */
	{
		uart_write_tdr(workPort->UartHandler, (uint8_t)ASCII_ACK);
		workPort->TxBuffer.Ack--;
		__set_PRIMASK(savedPrimask);
		return;
	}
	charsWaiting = ComBufferCharsWaiting(&workPort->TxBuffer);
	if (charsWaiting == 0)
	{
		__set_PRIMASK(savedPrimask);
		return;
	}
	if ((charsWaiting == 1) || (txStream == 0))
	{
		uart_write_tdr(workPort->UartHandler, workPort->TxBuffer.buffer[workPort->TxBuffer.Tail]);
		workPort->TxBuffer.Tail = (workPort->TxBuffer.Tail + 1u) & wrapMask;
		workPort->NumberOfCharactersSent++;
		__set_PRIMASK(savedPrimask);
		return;
	}
	contig = workPort->TxBuffer.Buffer_Size - workPort->TxBuffer.Tail;
	if (contig > charsWaiting) contig = charsWaiting;
	workPort->TxDmaCount = (uint16_t)contig;
	__set_PRIMASK(savedPrimask);

	txStream->CR &= ~DMA_SxCR_EN;
	while (txStream->CR & DMA_SxCR_EN) { ; }
	ClearTxDmaFlags(txStream);
	txStream->M0AR = (uint32_t)(&workPort->TxBuffer.buffer[workPort->TxBuffer.Tail]);
	txStream->NDTR = contig;
	txStream->CR |= DMA_SxCR_EN; /* enable DMA first, then USART DMAT (F4 misses TXE if reversed) */
	workPort->UartHandler->CR3 |= USART_CR3_DMAT;
}

void Init_Uart(uint8_t port)
{
	Uart_configuration cfg;
	DMA_Stream_TypeDef *dma;
	DMA_Stream_TypeDef *txdma;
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
	txdma = cfg.tx_dma_stream;

	com->UartHandler = uart;
	com->DmaRxStream = dma;
	com->tx_dma_stream = txdma;
	com->TxDmaCount = 0;
	com->HwKind = COM_HW_UART;

	*cfg.gpio_aphb |= cfg.gpio_rcc;
	(void)*cfg.gpio_aphb;
	if (cfg.gpio_rx_aphb != 0)
	{
		*cfg.gpio_rx_aphb |= cfg.gpio_rx_rcc;
		(void)*cfg.gpio_rx_aphb;
	}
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

	if (txdma != 0)
	{
		txdma->CR &= ~DMA_SxCR_EN; /* keep disabled until a burst is armed */
		for (n = 0; n < 10000u; n++)
		{
			if ((txdma->CR & DMA_SxCR_EN) == 0u)
				break;
		}
		ClearTxDmaFlags(txdma);
#if defined(STM32H743xx)
		txdma->PAR = (uint32_t)&uart->TDR;
#else
		txdma->PAR = (uint32_t)&uart->DR;
#endif
		cr = DMA_SxCR_MINC | DMA_SxCR_DIR_0 | DMA_SxCR_PL_1; /* mem-to-periph, high prio */
#if !defined(STM32H743xx)
		cr |= ((uint32_t)cfg.dma_channel << DMA_SxCR_CHSEL_Pos);
#endif
		txdma->CR = cr; /* not circular, not enabled */
	}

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

void ComHw_TryTx(COMPORT *com)
{
	if (com == 0)
		return;
	if (com->HwKind == COM_HW_UART)
		CheckForUartTx(com);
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
		AddSerialStringToBuffer(&Com[i].TxBuffer, "Test\n");
	}
}

void PingCom2(void)
{
	if (Com[COM_UART2].HwKind != COM_HW_UART)
		return;
	if (Com[COM_UART2].UartHandler == 0)
		return;
	(void)AddSerialStringToBuffer(&Com[COM_UART2].TxBuffer, "L1*test\n");
}
