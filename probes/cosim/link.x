/* STM32F412RE, started from reset at the beginning of the flash. */
ENTRY(Reset)
MEMORY { FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 16K }
SECTIONS {
  .vectors : { KEEP(*(.vectors.sp)) KEEP(*(.vectors)) } > FLASH
  .text : { *(.text .text.*) *(.rodata .rodata.*) } > FLASH
  /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) }
}
