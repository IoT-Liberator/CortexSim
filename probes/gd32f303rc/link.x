/* GD32F303RC: 256 KiB flash, 48 KiB SRAM. Only the first 64 KiB are used;
   the last page of them is the one the probe erases and programs. The results stay at the start of SRAM and
   survive a reset (NOLOAD, not cleared). The shared build uses 20 KiB. */
ENTRY(Reset)
MEMORY {
  FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 62K
  RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 20K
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
