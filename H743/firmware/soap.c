////////////////////////////////////////////////////////////////////////////////
//
// File:    soap.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: Two 64 KB soap collections in bank 2 sector 3 (upper 128 KB).
//          Append M-codes as 32-byte flashwords. End of a collection is the
//          first erased 32-byte block (word0 == 0xFFFFFFFF); dump sends EOS
//          then. Only records that start with '*' run at power-up.
//
////////////////////////////////////////////////////////////////////////////////

#include <string.h>
#include <stdio.h>
#include "soap.h"
#include "Main.h"

#if !defined(STM32H743xx)
int32_t SoapBootBlock = -1;
uint32_t SoapLineCount = 0;
uint32_t SoapMemPtr = 0;
int ExecuteSoapStringInitialization = 0;

int SOAP_VALID(void) { return 0; }
void eraseTopSector(void) { }
void SoapInit(void) { }
void InitFromSoapStrings(void) { }
void SoapStartBootPlay(void) { }
void SoapInjectNextInitLine(void) { }
void SoapService_1kHz(void) { }
void SoapDump_10Hz(void) { }
void SoapForeground(void) { }
void SoapCaptureComment(const COMPORT *com) { (void)com; }
int SoapAppendQueueIsFull(void) { return 0; }
const uint8_t *soapstringCollectionStart(void) { return 0; }
void M_Code_M761(void) { }
void M_Code_M762(void) { }
#else

#ifndef FLASH_KEY1
#define FLASH_KEY1  0x45670123u
#define FLASH_KEY2  0xCDEF89ABu
#endif

#define SOAP_CCR_CLR_ALL  (FLASH_CCR_CLR_EOP | FLASH_CCR_CLR_WRPERR | \
	FLASH_CCR_CLR_PGSERR | FLASH_CCR_CLR_STRBERR | FLASH_CCR_CLR_INCERR | \
	FLASH_CCR_CLR_OPERR)
#define SOAP_SR_ERR       (FLASH_SR_WRPERR | FLASH_SR_PGSERR | FLASH_SR_STRBERR | \
	FLASH_SR_INCERR | FLASH_SR_OPERR)

#define SOAP_Q_LEN        64u
#define SOAP_Q_LINE       256u

static int soapPlay;
static const uint8_t *soapPlayPtr;
static const uint8_t *soapPlayEnd;
static int soapDump;
static const uint8_t *soapDumpPtr;
static const uint8_t *soapDumpEnd;
static int soapNeedErase;
static int soapNoSpace;
static int soapPendingSupersede;
static const uint8_t *soapWriteNext;
static char soapComment[COMMENT_STRING_LENGTH];
static char soapQ[SOAP_Q_LEN][SOAP_Q_LINE];
static uint16_t soapQHead;
static uint16_t soapQTail;
static uint8_t soapProgWord[SOAP_FLASH_WORD] __attribute__((aligned(32)));
int32_t SoapBootBlock = -1;
uint32_t SoapLineCount = 0;
uint32_t SoapMemPtr = 0;
int ExecuteSoapStringInitialization = 0;

extern volatile uint32_t HeartbeatWatchKick;

static void soap_kick(void)
{
	HeartbeatWatchKick++;
	IWDG1->KR = 0xAAAAu;
}

static int flash2_wait(void)
{
	uint32_t n;

	for (n = 0; n < 40000000u; n++)
	{
		if ((FLASH->SR2 & (FLASH_SR_BSY | FLASH_SR_QW)) == 0)
			return 1;
		if ((n & 0xFFFFFu) == 0u)
			soap_kick();
	}
	return 0;
}

static void flash2_unlock(void)
{
	if ((FLASH->CR2 & FLASH_CR_LOCK) == 0)
		return;
	FLASH->KEYR2 = FLASH_KEY1;
	FLASH->KEYR2 = FLASH_KEY2;
}

static void flash2_lock(void)
{
	FLASH->CR2 |= FLASH_CR_LOCK;
}

static int flash2_erase_sector(uint32_t snb)
{
	if (!flash2_wait())
		return 0;
	flash2_unlock();
	FLASH->CCR2 = SOAP_CCR_CLR_ALL;
	FLASH->CR2 &= ~FLASH_CR_SNB;
	FLASH->CR2 |= (snb << FLASH_CR_SNB_Pos);
	FLASH->CR2 |= FLASH_CR_SER;
	FLASH->CR2 |= FLASH_CR_START;
	if (!flash2_wait())
	{
		FLASH->CR2 &= ~(FLASH_CR_SER | FLASH_CR_START);
		flash2_lock();
		return 0;
	}
	FLASH->CR2 &= ~FLASH_CR_SER;
	FLASH->CCR2 = SOAP_CCR_CLR_ALL;
	flash2_lock();
	return 1;
}

static int flash2_erase_soap(void)
{
	int ok;

	ok = flash2_erase_sector(SOAP_BANK2_SECTOR);
	SCB_InvalidateDCache_by_Addr((void *)SOAP_FLASH_BASE, (int32_t)SOAP_FLASH_SIZE);
	return ok;
}

static int flash2_program_word(uint32_t addr, const uint8_t data[SOAP_FLASH_WORD])
{
	volatile uint32_t *dst;
	const uint32_t *src;
	uint32_t primask;
	int i;

	if ((addr < SOAP_FLASH_BASE) || (addr + SOAP_FLASH_WORD > SOAP_FLASH_BASE + SOAP_FLASH_SIZE))
		return 0;
	if ((addr & (SOAP_FLASH_WORD - 1u)) != 0u)
		return 0;
	if (!flash2_wait())
		return 0;
	flash2_unlock();
	FLASH->CCR2 = SOAP_CCR_CLR_ALL;
	FLASH->CR2 |= FLASH_CR_PG;
	__DSB();
	__ISB();
	dst = (volatile uint32_t *)addr;
	src = (const uint32_t *)(const void *)data;
	primask = __get_PRIMASK();
	__disable_irq();
	for (i = 0; i < 8; i++)
		dst[i] = src[i];
	__DSB();
	__set_PRIMASK(primask);
	if (!flash2_wait() || ((FLASH->SR2 & SOAP_SR_ERR) != 0u))
	{
		FLASH->CR2 &= ~FLASH_CR_PG;
		FLASH->CCR2 = SOAP_CCR_CLR_ALL;
		flash2_lock();
		return 0;
	}
	FLASH->CR2 &= ~FLASH_CR_PG;
	FLASH->CCR2 = SOAP_CCR_CLR_ALL;
	flash2_lock();
	SCB_InvalidateDCache_by_Addr((void *)addr, (int32_t)SOAP_FLASH_WORD);
	return 1;
}

static const uint8_t *soap_coll_base(int i)
{
	if ((i < 0) || (i >= (int)SOAP_COLLECTION_COUNT))
		return 0;
	return (const uint8_t *)(SOAP_FLASH_BASE + ((uint32_t)i * SOAP_COLLECTION_SIZE));
}

static const uint8_t *soap_coll_end(int i)
{
	const uint8_t *b = soap_coll_base(i);
	const uint8_t *e;
	const uint8_t *flag = (const uint8_t *)SOAP_VALID_FLAG_ADDR;

	if (b == 0)
		return 0;
	e = b + SOAP_COLLECTION_SIZE;
	if (e > flag)
		e = flag;
	return e;
}

static int soap_coll_index(const uint8_t *p)
{
	uint32_t off;

	if (p == 0)
		return -1;
	if ((p < (const uint8_t *)SOAP_FLASH_BASE) ||
		(p >= (const uint8_t *)(SOAP_FLASH_BASE + SOAP_FLASH_SIZE)))
		return -1;
	off = (uint32_t)(p - (const uint8_t *)SOAP_FLASH_BASE);
	return (int)(off / SOAP_COLLECTION_SIZE);
}

static uint32_t soap_word0(const uint8_t *p)
{
	const uint32_t *w;

	if (p == 0)
		return 0xFFFFFFFFu;
	w = (const uint32_t *)(const void *)p;
	return w[0];
}

static int soap_flashword_erased(const uint8_t *p)
{
	if (p == 0)
		return 1;
	return (soap_word0(p) == 0xFFFFFFFFu) ? 1 : 0;
}

int SOAP_VALID(void)
{
	/* Topmost 32-byte token: 0 = valid soap. 0xFFFFFFFF = not reliable. */
	return (soap_word0((const uint8_t *)SOAP_VALID_FLAG_ADDR) == 0x00000000u) ? 1 : 0;
}

static int soap_coll_superseded(int i)
{
	const uint8_t *b = soap_coll_base(i);

	if (b == 0)
		return 1;
	return (soap_word0(b) == 0x00000000u) ? 1 : 0;
}

static const uint8_t *soap_coll_records(int i)
{
	const uint8_t *b = soap_coll_base(i);

	if (b == 0)
		return 0;
	return b + SOAP_HEADER_SIZE;
}

static int soap_coll_has_records(int i)
{
	const uint8_t *r = soap_coll_records(i);

	if (r == 0)
		return 0;
	return soap_flashword_erased(r) ? 0 : 1;
}

static int soap_coll_empty(int i)
{
	if (soap_coll_superseded(i))
		return 0;
	return soap_coll_has_records(i) ? 0 : 1;
}

void eraseTopSector(void)
{
	(void)flash2_erase_soap();
	soapNeedErase = 0;
	soapPlay = 0;
	soapPlayPtr = 0;
	ExecuteSoapStringInitialization = 0;
	soapWriteNext = soap_coll_records(0);
	SoapBootBlock = -1;
	SoapLineCount = 0;
	SoapMemPtr = 0;
	FormatCanSoapBanner();
}

static int soap_write_valid_flag(void)
{
	const uint8_t *flag = (const uint8_t *)SOAP_VALID_FLAG_ADDR;
	int i;

	if (SOAP_VALID())
		return 1;
	if (!soap_flashword_erased(flag))
		return 0;
	for (i = 0; i < (int)SOAP_FLASH_WORD; i++)
		soapProgWord[i] = 0;
	SCB_CleanDCache_by_Addr((void *)soapProgWord, (int32_t)SOAP_FLASH_WORD);
	return flash2_program_word(SOAP_VALID_FLAG_ADDR, soapProgWord);
}

static uint32_t soap_record_bytes_in(const uint8_t *rec, const uint8_t *end)
{
	uint32_t n = 0;

	if ((rec == 0) || (end == 0))
		return 0;
	while ((rec + n) < end)
	{
		if ((rec[n] == 0) || (rec[n] == 0xFFu))
			return (n + 1u + SOAP_FLASH_WORD - 1u) & ~(SOAP_FLASH_WORD - 1u);
		n++;
		if (n > 256u)
			break;
	}
	return (n + SOAP_FLASH_WORD - 1u) & ~(SOAP_FLASH_WORD - 1u);
}

static const uint8_t *soap_next_record_in(const uint8_t *p, const uint8_t *end)
{
	uint32_t n;

	if ((p == 0) || (end == 0))
		return 0;
	while (p < end)
	{
		/* First byte 0xFF or first word 0xFFFFFFFF: end of collection. */
		if (soap_flashword_erased(p) || (*p == 0xFFu))
			return 0;
		if (*p != 0)
			return p;
		n = SOAP_FLASH_WORD - ((uint32_t)p & (SOAP_FLASH_WORD - 1u));
		if (n == 0u)
			n = SOAP_FLASH_WORD;
		p += n;
	}
	return 0;
}

static int soap_record_is_star(const uint8_t *rec)
{
	return ((rec != 0) && (*rec == (uint8_t)'*')) ? 1 : 0;
}

const uint8_t *soapstringCollectionStart(void)
{
	int i;

	/* Highest in-use 64 KB collection of the two (not empty, not superseded). */
	for (i = (int)SOAP_COLLECTION_COUNT - 1; i >= 0; i--)
	{
		if (soap_coll_superseded(i))
			continue;
		if (!soap_coll_has_records(i))
			continue;
		return soap_coll_base(i);
	}
	return 0;
}

static uint32_t soap_coll_line_count(int i)
{
	const uint8_t *p;
	const uint8_t *end;
	uint32_t n = 0;
	uint32_t span;

	/* Count until the first erased 32-byte block. */
	p = soap_coll_records(i);
	end = soap_coll_end(i);
	while (p)
	{
		n++;
		span = soap_record_bytes_in(p, end);
		if (span == 0u)
			span = SOAP_FLASH_WORD;
		p = soap_next_record_in(p + span, end);
	}
	return n;
}

static const uint8_t *soap_coll_last_line(int i)
{
	const uint8_t *p;
	const uint8_t *end;
	const uint8_t *last = 0;
	uint32_t span;

	p = soap_coll_records(i);
	end = soap_coll_end(i);
	while (p)
	{
		last = p;
		span = soap_record_bytes_in(p, end);
		if (span == 0u)
			span = SOAP_FLASH_WORD;
		p = soap_next_record_in(p + span, end);
	}
	return last;
}

static void soap_refresh_lcd_from_flash(void)
{
	const uint8_t *col;
	int i;

	/* Full scan at power-up only. */
	col = soapstringCollectionStart();
	i = soap_coll_index(col);
	SoapBootBlock = i;
	SoapLineCount = (i >= 0) ? soap_coll_line_count(i) : 0u;
	{
		const uint8_t *last = (i >= 0) ? soap_coll_last_line(i) : 0;
		SoapMemPtr = (last != 0) ? (uint32_t)last : 0u;
	}
	FormatCanSoapBanner();
}

static void soap_note_written_line(const char *cmd, int coll_i, int new_coll,
	const uint8_t *line_addr)
{
	(void)cmd;
	if (coll_i < 0)
		return;
	SoapBootBlock = coll_i;
	if (new_coll)
		SoapLineCount = 0u;
	SoapLineCount++;
	if (line_addr != 0)
		SoapMemPtr = (uint32_t)line_addr;
	FormatCanSoapBanner();
}

static int soap_coll_space(int i, uint32_t need)
{
	const uint8_t *p;
	const uint8_t *end;

	end = soap_coll_end(i);
	p = soap_coll_records(i);
	while ((p != 0) && (p < end))
	{
		if (soap_flashword_erased(p))
			return ((p + need) <= end) ? 1 : 0;
		p += SOAP_FLASH_WORD;
	}
	return 0;
}

static const uint8_t *soap_coll_next_erased(int i)
{
	const uint8_t *p;
	const uint8_t *end;

	end = soap_coll_end(i);
	p = soap_coll_records(i);
	while (p < end)
	{
		if (soap_flashword_erased(p))
			return p;
		p += SOAP_FLASH_WORD;
	}
	return 0;
}

static int soap_mark_superseded(int i)
{
	const uint8_t *b = soap_coll_base(i);

	if (b == 0)
		return 0;
	if (soap_coll_superseded(i))
		return 1;
	if (!soap_flashword_erased(b))
		return 0;
	memset(soapProgWord, 0xFF, SOAP_FLASH_WORD);
	soapProgWord[0] = 0;
	soapProgWord[1] = 0;
	soapProgWord[2] = 0;
	soapProgWord[3] = 0;
	SCB_CleanDCache_by_Addr((void *)soapProgWord, (int32_t)SOAP_FLASH_WORD);
	return flash2_program_word((uint32_t)b, soapProgWord);
}

static int soap_find_empty_coll(int after)
{
	int i;

	/* New collections only go to higher addresses. Wrap requires a sector erase. */
	for (i = after + 1; i < (int)SOAP_COLLECTION_COUNT; i++)
	{
		if (soap_coll_empty(i))
			return i;
	}
	return -1;
}

static int soap_prepare_write(uint32_t need)
{
	const uint8_t *cur;
	int cur_i;
	int next_i;

	soapNoSpace = 0;
	soapPendingSupersede = -1;
	if (!SOAP_VALID())
	{
		eraseTopSector();
		soapWriteNext = soap_coll_records(0);
		if (!soap_coll_space(0, need))
		{
			soapNoSpace = 1;
			return 0;
		}
		return 1;
	}
	cur = soapstringCollectionStart();
	if (cur == 0)
	{
		if (!soap_coll_space(0, need))
		{
			soapNoSpace = 1;
			return 0;
		}
		soapWriteNext = soap_coll_records(0);
		return 1;
	}

	cur_i = soap_coll_index(cur);
	if ((cur_i >= 0) && soap_coll_space(cur_i, need))
	{
		soapWriteNext = soap_coll_next_erased(cur_i);
		return (soapWriteNext != 0) ? 1 : 0;
	}

	next_i = soap_find_empty_coll(cur_i);
	if ((next_i < 0) || !soap_coll_space(next_i, need))
	{
		soapNoSpace = 1;
		return 0;
	}
	soapWriteNext = soap_coll_records(next_i);
	soapPendingSupersede = cur_i;
	return 1;
}

static int soap_q_used(void)
{
	return (int)((uint16_t)(soapQHead - soapQTail) & (SOAP_Q_LEN - 1u));
}

int SoapAppendQueueIsFull(void)
{
	return (soap_q_used() >= (int)(SOAP_Q_LEN - 1u)) ? 1 : 0;
}

static int soap_q_push(const char *line)
{
	uint32_t n = 0;
	uint16_t next;

	if ((line == 0) || (line[0] == 0))
		return 0;
	if (SoapAppendQueueIsFull())
		return 0;
	next = (uint16_t)((soapQHead + 1u) & (SOAP_Q_LEN - 1u));
	while ((n + 1u) < SOAP_Q_LINE)
	{
		if (line[n] == 0)
			break;
		soapQ[soapQHead][n] = line[n];
		n++;
	}
	soapQ[soapQHead][n] = 0;
	soapQHead = next;
	return 1;
}

static int soap_append_line(const char *cmd)
{
	const uint8_t *dst;
	const uint8_t *cend;
	uint32_t len;
	uint32_t i;
	uint32_t off;
	uint32_t span;
	int dst_i;
	char rec[260];

	if ((cmd == 0) || (cmd[0] == 0))
		return 0;
	while (*cmd == ' ')
		cmd++;
	len = (uint32_t)strlen(cmd);
	if (len >= 250u)
		return 0;
	/* Store as written. Only lines that start with '*' run at power-up. */
	memcpy(rec, cmd, len);
	rec[len] = 0;
	len = len + 1u;
	span = (len + SOAP_FLASH_WORD - 1u) & ~(SOAP_FLASH_WORD - 1u);

	if (!soap_prepare_write(span))
		return 0;

	dst = soapWriteNext;
	dst_i = soap_coll_index(dst);
	cend = soap_coll_end(dst_i);
	if ((dst == 0) || (cend == 0) || ((dst + span) > cend))
		return 0;

	{
		int new_coll = (soapPendingSupersede >= 0) || (SoapBootBlock < 0);

		off = 0;
		while (off < len)
		{
			memset(soapProgWord, 0xFF, SOAP_FLASH_WORD);
			for (i = 0; (i < SOAP_FLASH_WORD) && ((off + i) < len); i++)
				soapProgWord[i] = (uint8_t)rec[off + i];
			SCB_CleanDCache_by_Addr((void *)soapProgWord, (int32_t)SOAP_FLASH_WORD);
			if (!flash2_program_word((uint32_t)(dst + off), soapProgWord))
				return 0;
			off += SOAP_FLASH_WORD;
			soapWriteNext = dst + off;
			soap_kick();
		}
		if (soapPendingSupersede >= 0)
		{
			(void)soap_mark_superseded(soapPendingSupersede);
			soapPendingSupersede = -1;
		}
		soap_note_written_line(cmd, dst_i, new_coll, dst);
		(void)soap_write_valid_flag();
	}
	return 1;
}

void SoapCaptureComment(const COMPORT *com)
{
	if ((com == 0) || (com->AsciiArgs.GCodeArgComment[0] == 0))
	{
		soapComment[0] = 0;
		return;
	}
	memcpy(soapComment, com->AsciiArgs.GCodeArgComment, COMMENT_STRING_LENGTH);
	soapComment[COMMENT_STRING_LENGTH - 1u] = 0;
}

void SoapInit(void)
{
	soapPlay = 0;
	soapPlayPtr = 0;
	soapPlayEnd = 0;
	soapDump = 0;
	soapDumpPtr = 0;
	soapDumpEnd = 0;
	soapNeedErase = 0;
	soapNoSpace = 0;
	soapPendingSupersede = -1;
	soapWriteNext = 0;
	soapQHead = 0;
	soapQTail = 0;
	soapComment[0] = 0;
	SoapBootBlock = -1;
	SoapLineCount = 0;
	SoapMemPtr = 0;
	ExecuteSoapStringInitialization = 0;
	SCB_InvalidateDCache_by_Addr((void *)SOAP_FLASH_BASE, (int32_t)SOAP_FLASH_SIZE);
}

static void soap_copy_cmd(const uint8_t *rec, char *out, uint32_t outsz);
static void soap_copy_stored(const uint8_t *rec, char *out, uint32_t outsz);

void InitFromSoapStrings(void)
{
	const uint8_t *col;
	int i;

	soapPlay = 0;
	soapPlayPtr = 0;
	soapPlayEnd = 0;
	ExecuteSoapStringInitialization = 0;
	if (!SOAP_VALID())
	{
		eraseTopSector();
		return;
	}
	soap_refresh_lcd_from_flash();
	col = soapstringCollectionStart();
	if (col == 0)
		return;
	i = soap_coll_index(col);
	soapPlayEnd = soap_coll_end(i);
	soapPlayPtr = soap_next_record_in(soap_coll_records(i), soapPlayEnd);
	if (soapPlayPtr != 0)
		ExecuteSoapStringInitialization = 1;
}

void SoapStartBootPlay(void)
{
	InitFromSoapStrings();
}

static void soap_advance_play(void)
{
	uint32_t span;

	span = soap_record_bytes_in(soapPlayPtr, soapPlayEnd);
	soapPlayPtr = soap_next_record_in(
		soapPlayPtr + ((span > 0u) ? span : SOAP_FLASH_WORD), soapPlayEnd);
	if ((soapPlayPtr == 0) || (*soapPlayPtr == 0xFFu))
		soapPlayPtr = 0;
}

static void soap_send_host_eos(void)
{
	COMPORT *host;

	host = (MasterCommPort != 0) ? MasterCommPort : &Com[COM_USB];
	if ((host == 0) || (host->TxBuffer.buffer == 0))
		return;
	(void)AddSerialStringToBuffer(&host->TxBuffer, ">SOAP:EOS\n");
}

static void soap_finish_init_inject(COMPORT *com)
{
	if (ExecuteSoapStringInitialization)
		soap_send_host_eos();
	ExecuteSoapStringInitialization = 0;
	soapPlayPtr = 0;
	/* Drop a truncated last line so it cannot concatenate into a G0. */
	if ((com != 0) && (com->ReadyForAtof == 0u) && (com->ParseStarted != 0u))
		ResetGcodeParseBuffer(com);
}

void SoapInjectNextInitLine(void)
{
	char line[260];
	uint16_t n;
	COMPORT *com;
	char first;

	if (ExecuteSoapStringInitialization == 0)
		return;

	com = (MasterCommPort != 0) ? MasterCommPort : &Com[COM_USB];
	if ((soapPlayPtr == 0) || (*soapPlayPtr == 0xFFu))
	{
		soap_finish_init_inject(com);
		return;
	}

	if ((com == 0) || (com->RxBuffer.buffer == 0))
		return;

	if (!soap_record_is_star(soapPlayPtr))
	{
		soap_advance_play();
		return;
	}

	soap_copy_cmd(soapPlayPtr, line, sizeof(line) - 2u);
	n = (uint16_t)strlen(line);
	if (n == 0u)
	{
		soap_advance_play();
		return;
	}
	first = line[0];
	if ((first != 'G') && (first != 'M') && (first != 'g') && (first != 'm'))
	{
		/* Axis-only leftovers would become modal G0. Skip them. */
		soap_advance_play();
		return;
	}

	if (CommandQueueFreeSlots() < 4)
		return;
	line[n++] = (char)CMD_END_CHAR;
	line[n] = 0;
	if (ComBufferBytesFree(&com->RxBuffer) < n)
		return;
	ComHw_PushRx(com, (const uint8_t *)line, n);
	soap_advance_play();
}

void SoapForeground(void)
{
	if (soapNeedErase)
		eraseTopSector();
	while (soapQTail != soapQHead)
	{
		if (!soap_append_line(soapQ[soapQTail]))
		{
			if (soapNoSpace)
				soapNeedErase = 1;
			else
				soapQTail = (uint16_t)((soapQTail + 1u) & (SOAP_Q_LEN - 1u));
			break;
		}
		soapQTail = (uint16_t)((soapQTail + 1u) & (SOAP_Q_LEN - 1u));
		soap_kick();
	}
}

static void soap_copy_stored(const uint8_t *rec, char *out, uint32_t outsz)
{
	uint32_t n = 0;
	const uint8_t *p;

	if ((rec == 0) || (out == 0) || (outsz < 2u))
		return;
	p = rec;
	while ((n + 1u) < outsz)
	{
		if (*p == 0)
			break;
		if (*p == 0xFFu)
			break;
		out[n++] = (char)*p++;
	}
	out[n] = 0;
}

static void soap_copy_cmd(const uint8_t *rec, char *out, uint32_t outsz)
{
	uint32_t n = 0;
	const uint8_t *p;

	if ((rec == 0) || (out == 0) || (outsz < 2u))
		return;
	p = rec;
	if (*p == (uint8_t)'*')
		p++;
	while ((n + 1u) < outsz)
	{
		if (*p == 0)
			break;
		if (*p == 0xFFu)
			break;
		out[n++] = (char)*p++;
	}
	out[n] = 0;
}

void SoapDump_10Hz(void)
{
	char line[256];
	char out[280];
	COMPORT *host;
	const uint8_t *rec;
	uint32_t span;
	uint16_t need;

	if (soapDump == 0)
		return;
	if (MotionIsBusy())
		return;
	host = (MasterCommPort != 0) ? MasterCommPort : &Com[COM_USB];
	if ((host == 0) || (host->TxBuffer.buffer == 0))
		return;

	rec = soap_next_record_in(soapDumpPtr, soapDumpEnd);
	if (rec == 0)
	{
		need = 11u;
		if (ComBufferBytesFree(&host->TxBuffer) < need)
			return;
		(void)AddSerialStringToBuffer(&host->TxBuffer, ">SOAP:EOS\n");
		soapDump = 0;
		soapDumpPtr = 0;
		soapDumpEnd = 0;
		return;
	}

	soap_copy_stored(rec, line, sizeof(line));
	snprintf(out, sizeof(out), ">SOAP:%s\n", line);
	need = (uint16_t)strlen(out);
	if (ComBufferBytesFree(&host->TxBuffer) < need)
		return;
	if (AddSerialStringToBuffer(&host->TxBuffer, out) == 0)
		return;
	span = soap_record_bytes_in(rec, soapDumpEnd);
	if (span == 0u)
		span = SOAP_FLASH_WORD;
	soapDumpPtr = rec + span;
}

void SoapService_1kHz(void)
{
	/* Boot soap is injected from the main loop into the comm RX buffer. */
}

void M_Code_M761(void)
{
	const uint8_t *col;
	int i;

	if ((WorkingCommand.Present & GCODE_PRESENT_S) && (WorkingCommand.S < 0.5f))
		return;
	if (MotionIsBusy())
		return;
	if (!SOAP_VALID())
	{
		soapDumpPtr = 0;
		soapDumpEnd = 0;
		soapDump = 1;
		return;
	}
	col = soapstringCollectionStart();
	if (col == 0)
	{
		soapDumpPtr = 0;
		soapDumpEnd = 0;
		soapDump = 1;
		return;
	}
	i = soap_coll_index(col);
	soapDumpEnd = soap_coll_end(i);
	soapDumpPtr = soap_coll_records(i);
	soapDump = 1;
}

void M_Code_M762(void)
{
	const char *payload;

	/* M762 S0 P666 erase. M762 S1 P666 ;line append.
	   End of soap is the first erased 32-byte block (host is sent EOS). */
	if (((WorkingCommand.Present & GCODE_PRESENT_P) == 0u) ||
		((uint32_t)(WorkingCommand.P + 0.5f) != SOAP_PASSWORD))
		return;
	if ((WorkingCommand.Present & GCODE_PRESENT_S) == 0u)
		return;
	if (WorkingCommand.S < 0.5f)
	{
		soapNeedErase = 1;
		return;
	}
	payload = WorkingCommand.Comment;
	if ((payload[0] == ';') || (payload[0] == '?'))
		payload++;
	while (*payload == ' ')
		payload++;
	if (*payload == 0)
		return;
	(void)soap_q_push(payload);
}

#endif /* STM32H743xx */
