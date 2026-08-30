/* Saved copy before rollback to bbb0552. Not compiled.
 * Needs: RcvBufferMask, HandleAbortChar, HarvestLut, GCodeArgPtr.
 */

/* 256-entry class LUT: one load classifies any RX byte. Unlisted 0x00-0x1F = ignore. */
typedef enum {
	H_IGNORE = 0,
	H_PING,
	H_ABORT,
	H_URGENT,
	H_TOGGLE_DIAG,
	H_JOG_PLUS,
	H_JOG_MINUS,
	H_EOL,
	H_SPACE,
	H_SIGNNUM,
	H_LETTER,
	H_SPLAT,
	H_COMMENT,
	H_OTHER
} harvest_act_t;

static const uint8_t HarvestLut[256] = {
	/* 0x00 */ H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE, H_PING,
	           H_ABORT, H_URGENT, H_EOL, H_TOGGLE_DIAG, H_IGNORE, H_EOL, H_IGNORE, H_JOG_PLUS,
	/* 0x10 */ H_JOG_MINUS, H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE,
	           H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE, H_IGNORE,
	/* 0x20 */ H_SPACE, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	           H_OTHER, H_OTHER, H_SPLAT, H_SIGNNUM, H_OTHER, H_SIGNNUM, H_SIGNNUM, H_COMMENT,
	/* 0x30 */ H_SIGNNUM, H_SIGNNUM, H_SIGNNUM, H_SIGNNUM, H_SIGNNUM, H_SIGNNUM, H_SIGNNUM, H_SIGNNUM,
	           H_SIGNNUM, H_SIGNNUM, H_OTHER, H_COMMENT, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	/* 0x40 */ H_OTHER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER,
	           H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER,
	/* 0x50 */ H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER,
	           H_LETTER, H_LETTER, H_LETTER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	/* 0x60 */ H_OTHER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER,
	           H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER,
	/* 0x70 */ H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER, H_LETTER,
	           H_LETTER, H_LETTER, H_LETTER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	/* 0x80 */ H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	           H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	/* 0x90 */ H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	           H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	/* 0xA0 */ H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	           H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	/* 0xB0 */ H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	           H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	/* 0xC0 */ H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	           H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	/* 0xD0 */ H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	           H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	/* 0xE0 */ H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	           H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	/* 0xF0 */ H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER,
	           H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER, H_OTHER
};

/*
 * Harvest_Parse — spec: H743/docs/Harvest_Parse spec.txt
 *
 * Drain RxSourceBuffer (com->RxBuffer) and parse each byte as it is taken.
 * G-code is not copied into CommandBuffer; that ring is not a harvest source.
 */
void Harvest_Parse(COMPORT *com)
{
	uint32_t n;
	uint8_t ch;
	uint8_t act;
	ComBuffer *RxSourceBuffer;

	if (com == 0) return; /* do not process null COMs */

	update_dma_head(com);
	RxSourceBuffer = &com->RxBuffer;

	for (n = 0; n < PROCESS_MAX_CHARS_PER_SLICE; n++)
	{
		if (RxSourceBuffer->Tail == RxSourceBuffer->Head) break; /* source empty */

		ch = RxSourceBuffer->buffer[RxSourceBuffer->Tail];
		ParseLastByte = ch;
		act = HarvestLut[ch];
		if (com->ReadyForAtof && (act > H_JOG_MINUS)) break; /* G-code stays in source */

		RxSourceBuffer->Tail++;
		RxSourceBuffer->Tail &= RcvBufferMask;
		com->NumberOfCharactersReceived++;

		switch (act)
		{
		case H_IGNORE:
			continue;
		case H_PING:
			TestHeartbeatEnable = 0u;
			pingReply(com);
			continue;
		case H_ABORT:
			HandleAbortChar(com);
			continue;
		case H_URGENT:
			com->UrgentFlag = 1u;
			continue;
		case H_TOGGLE_DIAG:
			if (com == &Com[COM_UART2])
			{
				UpdateDiagLcdFlag ^= 1u;
				if (UpdateDiagLcdFlag) DiagLcdLineIndex = 0;
			}
			else DisplayIndexIncrement();
			continue;
		case H_JOG_PLUS:
			DisplayIndexIncrement();
			continue;
		case H_JOG_MINUS:
			DisplayIndexDecrement();
			continue;
		default:
			break;
		}

		ParseCharCount++;
		if (act == H_EOL)
		{
			LastRxLine[LastRxLineLen] = 0;
			LastRxLineComplete = 1u;
			com->CommandBuffer.CommandWaiting++;
			com->CommandBuffer.RxLineCount++;
			com->UrgentFlag = 0;
			if (com->GCodeArgPtr == 0) com->GCodeArgPtr = &com->AsciiArgs.GCodeArgComment[0];
			*com->GCodeArgPtr = 0;
			com->CommentFlag = 0;
			com->ReadyForAtof = 1u;
			ParseReadyForAtof = 1u;
			ParseAtofCount++;
			com->AcksWaiting++;
			continue;
		}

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
		if (com->GCodeArgPtr == 0) com->GCodeArgPtr = &com->AsciiArgs.GCodeArgComment[0];
		if ((ch >= (uint8_t)'a') && (ch <= (uint8_t)'z')) ch = (uint8_t)(ch - 32u); /* fold to A-Z */
		if ((com->ParseStarted == 0u) && (act != H_SPACE))
		{
			com->ParseStarted = 1u;
			if (ParseReportingEnable) AddSerialStringToBuffer(&com->TxBuffer, "Parsing");
		}
		if (com->CommentFlag)
		{
			*com->GCodeArgPtr++ = (char)ch;
			*com->GCodeArgPtr = 0;
			continue;
		}

		switch (act)
		{
		case H_SPACE:
			continue;
		case H_SIGNNUM:
			*com->GCodeArgPtr = (char)ch;
			com->GCodeArgPtr++;
			*com->GCodeArgPtr = 0;
			com->ArgumentLength++;
			continue;
		case H_LETTER:
			/* Retarget GCodeArgPtr to the first char of GCodeArgA..Z. */
			com->GCodeArgPtr = ((char *)&com->AsciiArgs.GCodeArgA) +
				((uint32_t)(ch - (uint8_t)'A') *
				(uint32_t)MAX_CHARS_FOR_PARAMETER);
			*com->GCodeArgPtr++ = (char)ch;
			*com->GCodeArgPtr = 0;
			com->ArgumentLength = 0;
			continue;
		case H_SPLAT:
			com->GCodeArgPtr = com->AsciiArgs.GCodeArgSplat;
			*com->GCodeArgPtr++ = '*';
			*com->GCodeArgPtr = 0;
			com->ArgumentLength = 0;
			continue;
		case H_COMMENT:
			com->GCodeArgPtr = com->AsciiArgs.GCodeArgComment;
			com->CommentFlag = 1u;
			com->ArgumentLength = 0;
			continue;
		default:
			continue;
		}
	}
}

