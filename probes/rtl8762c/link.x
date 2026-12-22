/* RTL8762C: an application image in flash, 1 KiB header first, then the
   vector table. The place in flash is free; the header is this file's own
   (fields: Realtek SDK User Guide v1.1, 9.2.2) and holds no CRC. */
MEMORY
{
  FLASH (rx) : ORIGIN = 0x00810000, LENGTH = 64K
  RAM (rwx)  : ORIGIN = 0x00204000, LENGTH = 32K
}
ENTRY(VECTORS)
SECTIONS
{
  .header : {
    BYTE(5) BYTE(0) SHORT(0x0101)   /* chip, version, in place + valid */
    SHORT(0x2793) SHORT(0)          /* application, no CRC */
    LONG(image_end - image_start)
    . += 16;                        /* UUID */
    LONG(image_start) LONG(image_start) LONG(0)
    . += 0x400 - 0x28;
  } > FLASH
  image_start = .;
  .vectors : { LONG(ORIGIN(RAM) + LENGTH(RAM)); KEEP(*(.vectors)) } > FLASH
  .text : { *(.text .text.*) *(.rodata .rodata.*) . = ALIGN(4); } > FLASH
  image_end = .;
  .bss (NOLOAD) : { *(.bss .bss.*) } > RAM
  .data : { *(.data .data.*) } > RAM AT > FLASH
  ASSERT(SIZEOF(.data) == 0, "the probe has no initialised data")
  ASSERT(image_start == ORIGIN(FLASH) + 0x400, "header size")
  /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) *(.ARM.attributes) *(.comment) }
}
