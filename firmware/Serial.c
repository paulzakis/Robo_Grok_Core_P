////////////////////////////////////////////////////////////////////////////////
//
// File:    Serial.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: One COMPORT table Com[n]. Rings are Rx_Buffer[n] / Tx_Buffer[n] /
//          Command_Buffer[n]. Hardware (USB now, UART later) is attached by
//          InitComHardware(). USB IRQ copies into Com[0].RxBuffer.
//
////////////////////////////////////////////////////////////////////////////////

#include <string.h>
#include "Main.h"

uint8_t DMA_BUF Rx_Buffer[NUM_COM_PORTS][SERIAL_RX_BUFFER_SIZE];
uint8_t DMA_BUF Tx_Buffer[NUM_COM_PORTS][SERIAL_TX_BUFFER_SIZE];
uint8_t DMA_BUF RxUrgentCommand_Buffer[NUM_COM_PORTS][SERIAL_RX_URGENT_BUFFER_SIZE];
uint8_t Command_Buffer[NUM_COM_PORTS][SERIAL_CMD_BUFFER_SIZE];

COMPORT Com[NUM_COM_PORTS];
COMPORT *MasterCommPort;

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
}

void InitSerialBuffers(void)
{
	uint32_t i;

	Com[COM_USB].ComType = COMTYPE_MAIN;
	Com[COM_UART1].ComType = COMTYPE_MAIN;
	Com[COM_UART2].ComType = COMTYPE_AUX;
	Com[COM_UART3].ComType = COMTYPE_EQUIP;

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
}

void AddSerialCharToBuffer(ComBuffer *targetBuffer, uint8_t RawChar)
{
	if (targetBuffer == 0)
		return;
	if (targetBuffer->buffer == 0)
		return;
	if (targetBuffer->Buffer_Size == 0u)
		return;

	targetBuffer->buffer[targetBuffer->Head] = RawChar;
	targetBuffer->Head++;
	targetBuffer->Head &= (uint16_t)(targetBuffer->Buffer_Size - 1u);
}

void AddSerialBufferToBuffer(ComBuffer *targetBuffer, uint8_t *buf, uint16_t size)
{
	uint16_t index;

	if (targetBuffer == 0)
		return;
	if (targetBuffer->buffer == 0)
		return;
	if (buf == 0)
		return;

	for (index = 0; index < size; index++)
	{
		targetBuffer->buffer[targetBuffer->Head] = buf[index];
		targetBuffer->Head++;
		targetBuffer->Head &= (uint16_t)(targetBuffer->Buffer_Size - 1u);
	}
}

void AddSerialStringToBuffer(ComBuffer *targetBuffer, char *SourceString)
{
	uint16_t size;

	if (SourceString == 0)
		return;
	size = (uint16_t)strlen(SourceString);
	AddSerialBufferToBuffer(targetBuffer, (uint8_t *)SourceString, size);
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

void HarvestDmaRx(COMPORT *com)
{
	uint32_t n;
	uint8_t ch;
	ComBuffer *raw;
	ComBuffer *cmd;

	if (com == 0)
		return;
	if (com->RxBuffer.buffer == 0)
		return;

	update_dma_head(com);

	raw = &com->RxBuffer;
	cmd = com->UrgentFlag ? &com->RxUrgentCommandBuffer : &com->CommandBuffer;

	for (n = 0; n < PROCESS_MAX_CHARS_PER_SLICE; n++)
	{
		if (raw->Tail == raw->Head)
			break;

		ch = raw->buffer[raw->Tail];
		raw->Tail++;
		raw->Tail &= (uint16_t)(raw->Buffer_Size - 1u);
		com->NumberOfCharactersReceived++;

		if (ch >= KEY_CHAR_LIMIT)
		{
			AddSerialCharToBuffer(cmd, ch);
			continue;
		}

		if ((ch == EOL_LF) || (ch == EOL_CR))
		{
			AddSerialCharToBuffer(cmd, ch);
			cmd->CommandWaiting++;
			cmd->RxLineCount++;
		}
	}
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
		HarvestDmaRx(&Com[i]);
		if (TIM6->CNT >= SLICE_LEFTOVER_USEC)
			return;
		ComHw_TryTx(&Com[i]);
	}
}

void ProcessWaitingCommands(void)
{
	uint32_t i;

	for (i = 0; i < (uint32_t)NUM_COM_PORTS; i++)
	{
		if (Com[i].CommandBuffer.CommandWaiting == 0u)
			continue;
		Com[i].CommandBuffer.CommandWaiting--;
		Com[i].AcksWaiting++;
		break;
	}
}
