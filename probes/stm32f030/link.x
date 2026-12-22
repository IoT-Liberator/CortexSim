/* STM32F030C8: 64 KiB flash, 8 KiB SRAM. The top 2 KiB of the SRAM hold
   the report (src/slots.rs), which survives a reset. */
MEMORY
{
  FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 62K
  RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 6K
}
ENTRY(VECTORS)
SECTIONS
{
  .vectors : { LONG(ORIGIN(RAM) + LENGTH(RAM)); KEEP(*(.vectors)) } > FLASH
  .text : { *(.text .text.*) *(.rodata .rodata.*) } > FLASH
  /* The RAM vector table of the remap test sits at the start of SRAM. */
  .ramvec (NOLOAD) : { . += 0xC0; } > RAM
  .bss (NOLOAD) : { *(.bss .bss.*) } > RAM
  .data : { *(.data .data.*) } > RAM AT > FLASH
  ASSERT(SIZEOF(.data) == 0, "the probe has no initialised data")
  /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) *(.ARM.attributes) *(.comment) }
}
