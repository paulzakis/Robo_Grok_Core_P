////////////////////////////////////////////////////////////////////////////////
//
// File:    sysmem.c
//
////////////////////////////////////////////////////////////////////////////////
//
// Purpose: newlib _sbrk. Heap grows from _end toward the end of the SRAM
//          region used by .data/.bss. H743 stack lives in DTCM, so do not
//          use _estack as the heap ceiling on that part.
//
////////////////////////////////////////////////////////////////////////////////

#include <errno.h>
#include <stdint.h>

extern uint8_t _end;
extern uint8_t _estack;

static uint8_t *__sbrk_heap_end;

void *_sbrk(ptrdiff_t incr)
{
	uint8_t *prev;
	uint8_t *limit;

#if defined(STM32H743xx)
	limit = (uint8_t *)(0x24000000u + (512u * 1024u) - 32u);
#else
	limit = (uint8_t *)&_estack - 4096;
#endif

	if (__sbrk_heap_end == 0)
		__sbrk_heap_end = &_end;

	if (__sbrk_heap_end + incr > limit)
	{
		errno = ENOMEM;
		return (void *)-1;
	}

	prev = __sbrk_heap_end;
	__sbrk_heap_end += incr;
	return prev;
}
