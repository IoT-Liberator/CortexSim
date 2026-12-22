/* STM32F412RE: 512 KiB flash, 256 KiB SRAM. Sector 3 (0x0800C000) is the
   one the probe erases and programs. The results stay at the start of SRAM
   (NOLOAD, not cleared). */
ENTRY(Reset)
MEMORY {
  FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 48K
  RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 32K
}
_stack_top = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
  .vectors : { KEEP(*(.vectors)) } > FLASH
  .text : { *(.text .text.*) } > FLASH
  .rodata : { *(.rodata .rodata.*) . = ALIGN(4); } > FLASH
  .results (NOLOAD) : { KEEP(*(.results)) } > RAM
  .data : ALIGN(4) { _sdata = .; *(.data .data.*); . = ALIGN(4); _edata = .; } > RAM AT > FLASH
  _sidata = LOADADDR(.data);
  .bss (NOLOAD) : ALIGN(4) { _sbss = .; *(.bss .bss.*) *(COMMON); . = ALIGN(4); _ebss = .; } > RAM
  /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) }
}
