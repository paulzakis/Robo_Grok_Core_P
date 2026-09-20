////////////////////////////////////////////////////////////////////////////////
//
// File:    parser.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Harvest parses chars into GCodeArgA..Z. \n sets ReadyForAtof.
//          1 kHz converts floats and enqueues. A later slice processes.
//
////////////////////////////////////////////////////////////////////////////////

#include <string.h>
#include <stdio.h>
#include <stddef.h>
#include "Main.h"
#include "gcode.h"
#include "mcode.h"
#include "soap.h"
#include "kinematics.h"
#include "motorDrivers.h"

_Static_assert(offsetof(AsciiArgs, GCodeArgZ) == (25u * MAX_CHARS_FOR_PARAMETER),
	"GCodeArgA..Z must be packed for letter index");

uint32_t ParseLineCount;
uint32_t ParseCharCount;
uint32_t ParseLastByte;
uint32_t ParseReadyForAtof; /* latched: 1 after ReadyForAtof has triggered */
uint32_t ParseAtofCount;    /* times ReadyForAtof went 1 */
char LastRxLine[LAST_RX_LINE_SIZE];
uint16_t LastRxLineLen;
uint16_t LastRxLineComplete;
char ParseArgG[MAX_CHARS_FOR_PARAMETER];
char ParseArgM[MAX_CHARS_FOR_PARAMETER];
char ParseArgX[MAX_CHARS_FOR_PARAMETER];
char ParseArgY[MAX_CHARS_FOR_PARAMETER];
char ParseArgZ[MAX_CHARS_FOR_PARAMETER];
char ParseArgA[MAX_CHARS_FOR_PARAMETER];
char ParseArgB[MAX_CHARS_FOR_PARAMETER];
char ParseArgC[MAX_CHARS_FOR_PARAMETER];
char ParseArgF[MAX_CHARS_FOR_PARAMETER];
char ParseArgQ[MAX_CHARS_FOR_PARAMETER];
char ParseArgS[MAX_CHARS_FOR_PARAMETER];
char ParseArgP[MAX_CHARS_FOR_PARAMETER];
char ParseArgT[MAX_CHARS_FOR_PARAMETER];
float ParseValG;
float ParseValM;
float ParseValX;
float ParseValY;
float ParseValZ;
float ParseValA;
float ParseValB;
float ParseValC;
float ParseValF;
float ParseValQ;
float ParseValS;
float ParseValP;
float ParseValT;
GCodeCommand WorkingCommand;
uint32_t CommandsQueued;
uint32_t CommandsProcessed;

static GCodeCommand CommandQueue[COMMAND_QUEUE_SIZE];
uint16_t CommandQueueHead;
uint16_t CommandQueueTail;
static float modalMotionG; /* last G0/G1; axis-only lines reuse this */

/* Local G-code number parser. Do not call newlib atof from the SysTick slice. */
static float ascii_to_float(const char *s)
{
	float sign = 1.0f;
	float val = 0.0f;
	float frac = 0.0f;
	float div = 1.0f;
	int after_dot = 0;

	if ((s == 0) || (s[0] == 0))
		return 0.0f;
	s++; /* skip G/M/X/... letter */
	if (*s == '-')
	{
		sign = -1.0f;
		s++;
	}
	else if (*s == '+')
		s++;
	while (*s != 0)
	{
		if (*s == '.')
		{
			after_dot = 1;
			s++;
			continue;
		}
		if ((*s < '0') || (*s > '9'))
			break;
		if (after_dot == 0)
			val = (val * 10.0f) + (float)(*s - '0');
		else
		{
			div *= 10.0f;
			frac += (float)(*s - '0') / div;
		}
		s++;
	}
	return sign * (val + frac);
}

static void processArgs(char *work, float *out)
{
	if ((work == 0) || (out == 0))
		return;
	if (work[0] == 0)
	{
		*out = 0.0f;
		return;
	}
	*out = ascii_to_float(work);
}

static int line_has_args(const COMPORT *com)
{
	if (com == 0)
		return 0;
	if (com->AsciiArgs.GCodeArgG[0] != 0)
		return 1;
	if (com->AsciiArgs.GCodeArgM[0] != 0)
		return 1;
	if (com->AsciiArgs.GCodeArgX[0] != 0)
		return 1;
	if (com->AsciiArgs.GCodeArgY[0] != 0)
		return 1;
	if (com->AsciiArgs.GCodeArgZ[0] != 0)
		return 1;
	if (com->AsciiArgs.GCodeArgA[0] != 0)
		return 1;
	if (com->AsciiArgs.GCodeArgB[0] != 0)
		return 1;
	if (com->AsciiArgs.GCodeArgC[0] != 0)
		return 1;
	if (com->AsciiArgs.GCodeArgF[0] != 0)
		return 1;
	if (com->AsciiArgs.GCodeArgQ[0] != 0)
		return 1;
	if (com->AsciiArgs.GCodeArgS[0] != 0)
		return 1;
	if (com->AsciiArgs.GCodeArgT[0] != 0)
		return 1;
	if (com->AsciiArgs.GCodeArgP[0] != 0)
		return 1;
	return 0;
}

static void copy_arg_if_present(char *dst, const char *src)
{
	if ((dst == 0) || (src == 0) || (src[0] == 0))
		return;
	memcpy(dst, src, MAX_CHARS_FOR_PARAMETER);
	dst[MAX_CHARS_FOR_PARAMETER - 1u] = 0;
}

void ConvertArgs2Float(COMPORT *com)
{
	if (com == 0)
		return;
	processArgs(com->AsciiArgs.GCodeArgG, &ParseValG);
	processArgs(com->AsciiArgs.GCodeArgM, &ParseValM);
	processArgs(com->AsciiArgs.GCodeArgX, &ParseValX);
	processArgs(com->AsciiArgs.GCodeArgY, &ParseValY);
	processArgs(com->AsciiArgs.GCodeArgZ, &ParseValZ);
	processArgs(com->AsciiArgs.GCodeArgA, &ParseValA);
	processArgs(com->AsciiArgs.GCodeArgB, &ParseValB);
	processArgs(com->AsciiArgs.GCodeArgC, &ParseValC);
	processArgs(com->AsciiArgs.GCodeArgF, &ParseValF);
	processArgs(com->AsciiArgs.GCodeArgQ, &ParseValQ);
	processArgs(com->AsciiArgs.GCodeArgS, &ParseValS);
	processArgs(com->AsciiArgs.GCodeArgP, &ParseValP);
	processArgs(com->AsciiArgs.GCodeArgT, &ParseValT);
}

void SnapshotParseDisplay(COMPORT *com)
{
	if (com == 0)
		return;
	/* Copy only keys present on this line so a trailing CR/LF does not
	   wipe a completed G/X/Y/Z display. */
	copy_arg_if_present(ParseArgG, com->AsciiArgs.GCodeArgG);
	copy_arg_if_present(ParseArgM, com->AsciiArgs.GCodeArgM);
	copy_arg_if_present(ParseArgX, com->AsciiArgs.GCodeArgX);
	copy_arg_if_present(ParseArgY, com->AsciiArgs.GCodeArgY);
	copy_arg_if_present(ParseArgZ, com->AsciiArgs.GCodeArgZ);
	copy_arg_if_present(ParseArgA, com->AsciiArgs.GCodeArgA);
	copy_arg_if_present(ParseArgB, com->AsciiArgs.GCodeArgB);
	copy_arg_if_present(ParseArgC, com->AsciiArgs.GCodeArgC);
	copy_arg_if_present(ParseArgF, com->AsciiArgs.GCodeArgF);
	copy_arg_if_present(ParseArgQ, com->AsciiArgs.GCodeArgQ);
	copy_arg_if_present(ParseArgS, com->AsciiArgs.GCodeArgS);
	copy_arg_if_present(ParseArgP, com->AsciiArgs.GCodeArgP);
	copy_arg_if_present(ParseArgT, com->AsciiArgs.GCodeArgT);
	SoapCaptureComment(com);
}

void InitGcodeCommandQueue(void)
{
	CommandQueueHead = 0;
	CommandQueueTail = 0;
	CommandsQueued = 0;
	CommandsProcessed = 0;
	modalMotionG = 0.0f; /* G0 */
	memset(&WorkingCommand, 0, sizeof(WorkingCommand));
	memset(CommandQueue, 0, sizeof(CommandQueue));
}

static uint32_t present_mask(const COMPORT *com)
{
	uint32_t m = 0;

	if (com->AsciiArgs.GCodeArgG[0] != 0)
		m |= GCODE_PRESENT_G;
	if (com->AsciiArgs.GCodeArgM[0] != 0)
		m |= GCODE_PRESENT_M;
	if (com->AsciiArgs.GCodeArgX[0] != 0)
		m |= GCODE_PRESENT_X;
	if (com->AsciiArgs.GCodeArgY[0] != 0)
		m |= GCODE_PRESENT_Y;
	if (com->AsciiArgs.GCodeArgZ[0] != 0)
		m |= GCODE_PRESENT_Z;
	if (com->AsciiArgs.GCodeArgA[0] != 0)
		m |= GCODE_PRESENT_A;
	if (com->AsciiArgs.GCodeArgB[0] != 0)
		m |= GCODE_PRESENT_B;
	if (com->AsciiArgs.GCodeArgC[0] != 0)
		m |= GCODE_PRESENT_C;
	if (com->AsciiArgs.GCodeArgF[0] != 0)
		m |= GCODE_PRESENT_F;
	if (com->AsciiArgs.GCodeArgQ[0] != 0)
		m |= GCODE_PRESENT_Q;
	if (com->AsciiArgs.GCodeArgS[0] != 0)
		m |= GCODE_PRESENT_S;
	if (com->AsciiArgs.GCodeArgP[0] != 0)
		m |= GCODE_PRESENT_P;
	if (com->AsciiArgs.GCodeArgT[0] != 0)
		m |= GCODE_PRESENT_T;
	return m;
}

static int command_queue_try_enqueue(COMPORT *com)
{
	uint16_t next;
	GCodeCommand *slot;

	next = (uint16_t)((CommandQueueHead + 1u) & (COMMAND_QUEUE_SIZE - 1u));
	if (next == CommandQueueTail)
		return 0;
	slot = &CommandQueue[CommandQueueHead];
	slot->Present = present_mask(com);
	slot->G = ParseValG;
	slot->M = ParseValM;
	slot->X = ParseValX;
	slot->Y = ParseValY;
	slot->Z = ParseValZ;
	slot->A = ParseValA;
	slot->B = ParseValB;
	slot->C = ParseValC;
	slot->F = ParseValF;
	slot->Q = ParseValQ;
	slot->P = ParseValP;
	slot->S = ParseValS;
	slot->T = ParseValT;
	memcpy(slot->Comment, com->AsciiArgs.GCodeArgComment, COMMENT_STRING_LENGTH);
	slot->Comment[COMMENT_STRING_LENGTH - 1u] = 0;
	CommandQueueHead = next;
	CommandsQueued++;
	return 1;
}

void FlushCommandQueue(void)
{
	CommandQueueHead = CommandQueueTail;
}

int CommandQueueFreeSlots(void)
{
	uint16_t used;

	used = (uint16_t)((CommandQueueHead - CommandQueueTail) & (COMMAND_QUEUE_SIZE - 1u));
	return (int)(COMMAND_QUEUE_SIZE - 1u - used);
}

static void append_cmd_word(char *out, uint32_t outLen, uint32_t *used,
	char letter, float value)
{
	char word[28];
	uint32_t wlen;
	uint32_t idx;

	if ((out == 0) || (used == 0) || (*used + 2u >= outLen))
		return;
	{
		int neg;
		int ip;
		int frac;
		float av;

		neg = 0;
		av = value;
		if (av < 0.0f)
		{
			neg = 1;
			av = -av;
		}
		ip = (int)av;
		frac = (int)((av - (float)ip) * 1000.0f + 0.5f);
		if (frac >= 1000)
		{
			ip++;
			frac = 0;
		}
		if (neg)
			snprintf(word, sizeof(word), " %c-%d.%03d", letter, ip, frac);
		else
			snprintf(word, sizeof(word), " %c%d.%03d", letter, ip, frac);
	}
	wlen = (uint32_t)strlen(word);
	idx = 0;
	while ((idx < wlen) && (*used + 1u < outLen))
		out[(*used)++] = word[idx++];
	out[*used] = 0;
}

static void report_executing_command(const GCodeCommand *cmd)
{
	char line[140];
	uint32_t used;

	if (cmd == 0)
		return;
	if (ExecuteSoapStringInitialization)
		return;
	line[0] = 0;
	used = 0;
	if (cmd->Present & GCODE_PRESENT_G)
		append_cmd_word(line, sizeof(line), &used, 'G', cmd->G);
	if (cmd->Present & GCODE_PRESENT_M)
		append_cmd_word(line, sizeof(line), &used, 'M', cmd->M);
	if (cmd->Present & GCODE_PRESENT_X)
		append_cmd_word(line, sizeof(line), &used, 'X', cmd->X);
	if (cmd->Present & GCODE_PRESENT_Y)
		append_cmd_word(line, sizeof(line), &used, 'Y', cmd->Y);
	if (cmd->Present & GCODE_PRESENT_Z)
		append_cmd_word(line, sizeof(line), &used, 'Z', cmd->Z);
	if (cmd->Present & GCODE_PRESENT_A)
		append_cmd_word(line, sizeof(line), &used, 'A', cmd->A);
	if (cmd->Present & GCODE_PRESENT_B)
		append_cmd_word(line, sizeof(line), &used, 'B', cmd->B);
	if (cmd->Present & GCODE_PRESENT_C)
		append_cmd_word(line, sizeof(line), &used, 'C', cmd->C);
	if (cmd->Present & GCODE_PRESENT_F)
		append_cmd_word(line, sizeof(line), &used, 'F', cmd->F);
	if (cmd->Present & GCODE_PRESENT_Q)
		append_cmd_word(line, sizeof(line), &used, 'Q', cmd->Q);
	if (cmd->Present & GCODE_PRESENT_S)
		append_cmd_word(line, sizeof(line), &used, 'S', cmd->S);
	if (cmd->Present & GCODE_PRESENT_P)
		append_cmd_word(line, sizeof(line), &used, 'P', cmd->P);
	if (used == 0u)
		return;
	sendHostMsg("EX", line + 1); /* skip leading space */
}

static void processcommand(const GCodeCommand *cmd)
{
	int g;

	if (cmd == 0)
		return;
	WorkingCommand = *cmd;
	report_executing_command(cmd);
	/* Concatenated soap RX (missing LF) can set both G and M. During init
	   that looks like a fake G0/G1. Prefer the M-code. */
	if (ExecuteSoapStringInitialization &&
		(cmd->Present & GCODE_PRESENT_G) && (cmd->Present & GCODE_PRESENT_M))
	{
		WorkingCommand.Present &= ~GCODE_PRESENT_G;
		ProcessMcode();
		return;
	}
	if (cmd->Present & GCODE_PRESENT_G)
	{
		g = (int)cmd->G;
		if ((g == 0) || (g == 1))
			modalMotionG = cmd->G;
		ProcessGcode();
	}
	else if (cmd->Present & GCODE_PRESENT_M)
		ProcessMcode();
	else if (cmd->Present & GCODE_PRESENT_AXIS)
	{
		if (ExecuteSoapStringInitialization)
			return;
		WorkingCommand.G = modalMotionG;
		WorkingCommand.Present |= GCODE_PRESENT_G;
		ProcessGcode();
	}
}

static int queued_cmd_needs_motion_idle(const GCodeCommand *cmd)
{
	int g;

	if (cmd == 0)
		return 0;
	if (cmd->Present & GCODE_PRESENT_G)
	{
		g = (int)cmd->G;
		if ((g == 0) || (g == 1))
		{
			int cartG0;

			if (HomingIsBusy())
				return 1;
			cartG0 = CartMode ? 1 : 0;
			if (cmd->Present & GCODE_PRESENT_S)
				cartG0 = (cmd->S >= 0.5f) ? 1 : 0;
			if (cartG0)
			{
				if (CartInterpIsBusy())
					return CartCommandCanPipeline(cmd) ? 0 : 1;
				if (MotionIsBusy())
					return 1; /* wait for joint G0 to P1, then CART from that TCP */
				return 0;
			}
			if (CartInterpIsBusy())
				return CartCommandCanPipeline(cmd) ? 0 : 1;
			if (MotionIsBusy() && AppendQueueHasRoom())
				return 0;
			if (MotionIsBusy())
				return 1;
			return 0;
		}
		if ((g == 4) || (g == 928))
			return 1;
		if (g == 28)
			return 0; /* abort leftover jog, then home */
		return 0;
	}
	if (cmd->Present & GCODE_PRESENT_M)
	{
		int mcode;

		mcode = (int)(cmd->M + 0.5f);
		if ((mcode == 0) || (mcode == 792))
			return 1; /* after the current move, like ROBO25 SYNCS_WITH_MOTION */
		return 0;
	}
	if (cmd->Present & GCODE_PRESENT_AXIS)
		return 1;
	return 0;
}

static int queued_cmd_is_soap_append(const GCodeCommand *cmd)
{
	if (cmd == 0)
		return 0;
	if ((cmd->Present & GCODE_PRESENT_M) == 0u)
		return 0;
	if ((int)(cmd->M + 0.5f) != 762)
		return 0;
	if ((cmd->Present & GCODE_PRESENT_S) == 0u)
		return 0;
	if (cmd->S < 0.5f)
		return 0;
	return 1;
}

void ProcessCommandQueue(void)
{
	GCodeCommand cmd;

	DwellPoll();
	if (DwellIsBusy())
		return; /* G4: do not dequeue until the dwell expires */
	if (GcodePauseIsBusy())
		return; /* M0: hold queue until 0x01 TERMINATE_WAIT */
	if (HomingIsBusy())
		return; /* G28: keep later G-code in CommandQueue until home finishes */
	if (CommandQueueHead == CommandQueueTail)
		return;
	cmd = CommandQueue[CommandQueueTail];
	if (MotionIsBusy() && queued_cmd_needs_motion_idle(&cmd))
	{
		if (!CartCommandCanPipeline(&cmd))
			return;
	}
	/* M762 S1 copies the comment into the soap RAM ring. Do not dequeue
	   if that ring is full — otherwise the line is lost. */
	if (queued_cmd_is_soap_append(&cmd) && SoapAppendQueueIsFull())
		return;
	CommandQueueTail = (uint16_t)((CommandQueueTail + 1u) & (COMMAND_QUEUE_SIZE - 1u));
	CommandsProcessed++;
	processcommand(&cmd);
}

void AsciiToFloat(COMPORT *com)
{
	char line[160];

	if ((com == 0) || (com->ReadyForAtof == 0u))
		return;
	if (line_has_args(com) == 0)
	{
		if (com->CommandBuffer.CommandWaiting > 0u)
			com->CommandBuffer.CommandWaiting--;
		ResetGcodeParseBuffer(com);
		return;
	}
	ConvertArgs2Float(com);
	SnapshotParseDisplay(com);
	if (command_queue_try_enqueue(com) == 0)
		return;
	ParseLineCount++;
	if (ParseReportingEnable)
	{
		sprintf(line, ">RX:%s\n", LastRxLine);
		AddSerialStringToBuffer(&com->TxBuffer, line);
		sprintf(line, ">PA:%s:%s:%s:%s:%s:%s:%s\n",
			ParseArgG, ParseArgM, ParseArgX, ParseArgY,
			ParseArgZ, ParseArgS, ParseArgT);
		AddSerialStringToBuffer(&com->TxBuffer, line);
	}
	if (com->CommandBuffer.CommandWaiting > 0u)
		com->CommandBuffer.CommandWaiting--;
	ResetGcodeParseBuffer(com);
}

void FinishParsedLine(COMPORT *com)
{
	AsciiToFloat(com);
}

static char *gcode_arg_buf(COMPORT *com, uint8_t letter)
{
	if ((com == 0) || (letter < (uint8_t)'A') || (letter > (uint8_t)'Z'))
		return 0;
	return ((char *)&com->AsciiArgs.GCodeArgA) +
		((uint32_t)(letter - (uint8_t)'A') * (uint32_t)MAX_CHARS_FOR_PARAMETER);
}

static void start_key_arg(COMPORT *com, char *buf, uint8_t ch)
{
	if ((com == 0) || (buf == 0))
		return;
	com->GCodeArgPtr = buf;
	*com->GCodeArgPtr++ = (char)ch;
	*com->GCodeArgPtr = 0;
	com->ArgumentLength = 0;
}

void ParseRawLine(COMPORT *com, const char *line)
{
	uint16_t i;

	if (com == 0)
		return;
	ResetGcodeParseBuffer(com);
	if (line == 0)
		return;
	for (i = 0; line[i] != 0; i++)
		AddCharacterToAsciiArgs(com, (uint8_t)line[i]);
	AddCharacterToAsciiArgs(com, CMD_END_CHAR);
	FinishParsedLine(com);
}

void ResetGcodeParseBuffer(COMPORT *com)
{
	if (com == 0)
		return;
	com->AsciiArgs.GCodeArgComment[0] = 0;
	com->AsciiArgs.GCodeArgComment[1] = 0;
	com->AsciiArgs.GCodeArgA[0] = 0;
	com->AsciiArgs.GCodeArgB[0] = 0;
	com->AsciiArgs.GCodeArgC[0] = 0;
	com->AsciiArgs.GCodeArgD[0] = 0;
	com->AsciiArgs.GCodeArgE[0] = 0;
	com->AsciiArgs.GCodeArgF[0] = 0;
	com->AsciiArgs.GCodeArgG[0] = 0;
	com->AsciiArgs.GCodeArgH[0] = 0;
	com->AsciiArgs.GCodeArgI[0] = 0;
	com->AsciiArgs.GCodeArgJ[0] = 0;
	com->AsciiArgs.GCodeArgK[0] = 0;
	com->AsciiArgs.GCodeArgL[0] = 0;
	com->AsciiArgs.GCodeArgM[0] = 0;
	com->AsciiArgs.GCodeArgN[0] = 0;
	com->AsciiArgs.GCodeArgO[0] = 0;
	com->AsciiArgs.GCodeArgP[0] = 0;
	com->AsciiArgs.GCodeArgQ[0] = 0;
	com->AsciiArgs.GCodeArgR[0] = 0;
	com->AsciiArgs.GCodeArgS[0] = 0;
	com->AsciiArgs.GCodeArgT[0] = 0;
	com->AsciiArgs.GCodeArgU[0] = 0;
	com->AsciiArgs.GCodeArgV[0] = 0;
	com->AsciiArgs.GCodeArgW[0] = 0;
	com->AsciiArgs.GCodeArgX[0] = 0;
	com->AsciiArgs.GCodeArgY[0] = 0;
	com->AsciiArgs.GCodeArgZ[0] = 0;
	com->AsciiArgs.GCodeArgSplat[0] = 0;
	com->GCodeArgPtr = &com->AsciiArgs.GCodeArgComment[0];
	com->ArgumentLength = 0;
	com->CommentFlag = 0;
	com->ReadyForAtof = 0;
	com->ParseStarted = 0;
}

static void set_ready_for_atof(COMPORT *com)
{
	com->ReadyForAtof = 1u;
	ParseReadyForAtof = 1u;
	ParseAtofCount++;
}

void AddCharacterToAsciiArgs(COMPORT *com, uint8_t rawChar)
{
	uint16_t limit;

	if (com == 0)
		return;
	ParseCharCount++;
	if (com->ReadyForAtof)
		return;
	if (com->GCodeArgPtr == 0)
		com->GCodeArgPtr = &com->AsciiArgs.GCodeArgComment[0];

	if ((rawChar >= (uint8_t)'a') && (rawChar <= (uint8_t)'z'))
		rawChar = (uint8_t)(rawChar - 32u);

	if ((com->ParseStarted == 0u) && (rawChar != CMD_END_CHAR) && (rawChar != (uint8_t)' '))
	{
		com->ParseStarted = 1u;
		/* No extra LF — the host line already ends with a single 0x0A. */
		if (ParseReportingEnable)
			AddSerialStringToBuffer(&com->TxBuffer, "Parsing");
	}

	if (com->CommentFlag)
	{
		if (rawChar == CMD_END_CHAR)
		{
			*com->GCodeArgPtr = 0;
			com->CommentFlag = 0;
			set_ready_for_atof(com);
			return;
		}
		*com->GCodeArgPtr++ = (char)rawChar;
		*com->GCodeArgPtr = 0;
		return;
	}

	switch (rawChar)
	{
	case CMD_END_CHAR:
		*com->GCodeArgPtr = 0;
		com->CommentFlag = 0;
		set_ready_for_atof(com);
		return;
	case '0':
	case '1':
	case '2':
	case '3':
	case '4':
	case '5':
	case '6':
	case '7':
	case '8':
	case '9':
	case '.':
	case '-':
	case '+':
		*com->GCodeArgPtr = (char)rawChar;
		com->GCodeArgPtr++;
		*com->GCodeArgPtr = 0;
		break;
	case ' ':
		return;
	case '*':
		start_key_arg(com, com->AsciiArgs.GCodeArgSplat, rawChar);
		return;
	case ';':
	case '/':
		com->GCodeArgPtr = com->AsciiArgs.GCodeArgComment;
		com->CommentFlag = 1u;
		com->ArgumentLength = 0;
		return;
	default:
		if ((rawChar >= (uint8_t)'A') && (rawChar <= (uint8_t)'Z'))
		{
			start_key_arg(com, gcode_arg_buf(com, rawChar), rawChar);
			return;
		}
		return;
	}

	com->ArgumentLength++;
	limit = com->CommentFlag ? (uint16_t)COMMENT_STRING_LENGTH : (uint16_t)MAX_CHARS_FOR_PARAMETER;
	if (com->ArgumentLength >= (uint16_t)(limit - 1u))
		return;
}

void AsciiToArgs(COMPORT *com)
{
	uint32_t n;
	uint8_t ch;
	ComBuffer *cmd;

	if (com == 0)
		return;
	if (com->ReadyForAtof)
		return;

	cmd = &com->CommandBuffer;
	if (cmd->buffer == 0)
		return;

	for (n = 0; n < PROCESS_MAX_CHARS_PER_SLICE; n++)
	{
		if (cmd->Tail == cmd->Head)
			break;
		ch = cmd->buffer[cmd->Tail];
		cmd->Tail++;
		cmd->Tail &= (uint16_t)(cmd->Buffer_Size - 1u);
		AddCharacterToAsciiArgs(com, ch);
		if (com->ReadyForAtof)
			break;
	}
}
