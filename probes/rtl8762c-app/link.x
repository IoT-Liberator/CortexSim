/* RTL8762C: an application the boot code calls as a function. The header is
   this file's own (fields: Realtek SDK User Guide v1.1, 9.2.2). */
MEMORY
{
  FLASH (rx) : ORIGIN = 0x00810000, LENGTH = 64K
  RAM (rwx)  : ORIGIN = 0x00208000, LENGTH = 8K
}
ENTRY(entry)
/* A ROM function called directly; as `made_up` in src/plan.rs. */
made_up = 0x00001001;
SECTIONS
{
  .header : {
    BYTE(5) BYTE(0) SHORT(0x0101)
    SHORT(0x2793) SHORT(0)
    LONG(image_end - image_start)
    . += 16;
    LONG(code_start) LONG(code_start) LONG(0)
    . += 0x400 - 0x28;
  } > FLASH
  image_start = .;
  .state : { LONG(0xFFFFFFFF) } > FLASH   /* a word the program writes */
  code_start = .;
  .entry : { KEEP(*(.entry)) } > FLASH
  .text : { *(.text .text.*) *(.rodata .rodata.*) . = ALIGN(4); } > FLASH
  data_from = .;
  .data : { data_start = .; *(.data .data.*) . = ALIGN(4); data_end = .; } > RAM AT > FLASH
  .bss (NOLOAD) : { bss_start = .; *(.bss .bss.*) . = ALIGN(4); bss_end = .; } > RAM
  image_end = LOADADDR(.data) + SIZEOF(.data);
  /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) *(.ARM.attributes) *(.comment) }
}
