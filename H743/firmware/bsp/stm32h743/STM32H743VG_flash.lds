/* STM32H743VGT6 — 1 MB flash in two banks
 *
 * Bank 1 (faster) 0x08000000, 512 KB: CODE
 * Bank 2 (slower) 0x08100000, 512 KB: SETTINGS / R-W flash data
 *
 * Bank 2 is not contiguous with bank 1 (hole at 0x08080000 .. 0x080FFFFF).
 */

ENTRY(Reset_Handler)

MEMORY
{
	FLASH (RX)      : ORIGIN = 0x08000000, LENGTH = 0x00080000
	FLASH_DATA (R)  : ORIGIN = 0x08100000, LENGTH = 0x00080000
	SRAM (RWX)      : ORIGIN = 0x24000000, LENGTH = 0x00080000
	DTCMRAM (RWX)   : ORIGIN = 0x20000000, LENGTH = 0x00020000
	RAM_D2 (RWX)    : ORIGIN = 0x30000000, LENGTH = 0x00048000
	RAM_D3 (RWX)    : ORIGIN = 0x38000000, LENGTH = 0x00010000
	ITCMRAM (RWX)   : ORIGIN = 0x00000000, LENGTH = 0x00010000
}

_estack = ORIGIN(DTCMRAM) + LENGTH(DTCMRAM);

PROVIDE(_flash_code_base = ORIGIN(FLASH));
PROVIDE(_flash_code_size = LENGTH(FLASH));
PROVIDE(_flash_data_base = ORIGIN(FLASH_DATA));
PROVIDE(_flash_data_size = LENGTH(FLASH_DATA));

SECTIONS
{
	.isr_vector :
	{
		. = ALIGN(4);
		KEEP(*(.isr_vector))
		. = ALIGN(4);
	} > FLASH

	.text :
	{
		. = ALIGN(4);
		_stext = .;

		*(.text)
		*(.text*)
		*(.rodata)
		*(.rodata*)
		*(.glue_7)
		*(.glue_7t)
		KEEP(*(.init))
		KEEP(*(.fini))
		. = ALIGN(4);
		_etext = .;
	} > FLASH

	.ARM.extab :
	{
		. = ALIGN(4);
		*(.ARM.extab)
		*(.gnu.linkonce.armextab.*)
		. = ALIGN(4);
	} > FLASH

	.exidx :
	{
		. = ALIGN(4);
		PROVIDE(__exidx_start = .);
		*(.ARM.exidx*)
		. = ALIGN(4);
		PROVIDE(__exidx_end = .);
	} > FLASH

	.ARM.attributes :
	{
		*(.ARM.attributes)
	} > FLASH

	.preinit_array :
	{
		PROVIDE(__preinit_array_start = .);
		KEEP(*(.preinit_array*))
		PROVIDE(__preinit_array_end = .);
	} > FLASH

	.init_array :
	{
		PROVIDE(__init_array_start = .);
		KEEP(*(SORT(.init_array.*)))
		KEEP(*(.init_array*))
		PROVIDE(__init_array_end = .);
	} > FLASH

	.fini_array :
	{
		PROVIDE(__fini_array_start = .);
		KEEP(*(.fini_array*))
		KEEP(*(SORT(.fini_array.*)))
		PROVIDE(__fini_array_end = .);
	} > FLASH

	.data :
	{
		. = ALIGN(4);
		_sdata = .;
		PROVIDE(__data_start__ = _sdata);
		*(.data)
		*(.data*)
		. = ALIGN(4);
		_edata = .;
		PROVIDE(__data_end__ = _edata);
	} > SRAM AT > FLASH

	_sidata = LOADADDR(.data);

	.bss :
	{
		. = ALIGN(4);
		_sbss = .;
		PROVIDE(__bss_start__ = _sbss);
		*(.bss)
		*(.bss*)
		*(COMMON)
		. = ALIGN(4);
		_ebss = .;
		PROVIDE(__bss_end__ = _ebss);
	} > SRAM

	.noinit (NOLOAD) :
	{
		. = ALIGN(32);
		KEEP(*(.noinit .noinit.*))
		. = ALIGN(32);
	} > SRAM

	/* AXI SRAM 0x24000000 — DMA1/2 can reach this. Not DTCM. 32-byte for D-cache. */
	.dma_buffers (NOLOAD) :
	{
		. = ALIGN(32);
		KEEP(*(.dma_buffers .dma_buffers.*))
		. = ALIGN(32);
	} > SRAM

	PROVIDE(end = .);
	PROVIDE(_end = .);

	.heap (NOLOAD) :
	{
		. = ALIGN(4);
		PROVIDE(__heap_start__ = .);
		KEEP(*(.heap))
		. = ALIGN(4);
		PROVIDE(__heap_end__ = .);
	} > SRAM

	.reserved_for_stack (NOLOAD) :
	{
		. = ALIGN(4);
		PROVIDE(__reserved_for_stack_start__ = .);
		KEEP(*(.reserved_for_stack))
		. = ALIGN(4);
		PROVIDE(__reserved_for_stack_end__ = .);
	} > SRAM

	/* Settings / R-W storage. NOLOAD: not in the .bin, written at runtime. */
	.flash_data (NOLOAD) :
	{
		. = ALIGN(4);
		KEEP(*(.flash_data .flash_data.*))
		. = ORIGIN(FLASH_DATA) + LENGTH(FLASH_DATA);
	} > FLASH_DATA

	ASSERT(LOADADDR(.data) + SIZEOF(.data) <= ORIGIN(FLASH) + LENGTH(FLASH),
		"STM32H743VGT6 code image exceeds the 512 KB code bank")
}
