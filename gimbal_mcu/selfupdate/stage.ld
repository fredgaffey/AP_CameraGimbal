/* First stage at the application base, four pages. */
ENTRY(stage_reset)
MEMORY
{
    FLASH (rx) : ORIGIN = 0x08003800, LENGTH = 8K
    RAM (rw)   : ORIGIN = 0x20000000, LENGTH = 0x2000
}
_stage_stack_top = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS
{
    .vectors : { KEEP(*(.vectors)) } > FLASH
    .marker (ORIGIN(FLASH) + 0x200) : { KEEP(*(.marker)) } > FLASH
    .text : { *(.text*) *(.rodata*) . = ALIGN(8); } > FLASH
    .ARM.exidx : { *(.ARM.exidx* .ARM.extab*) } > FLASH
    .data : { *(.data*) } > RAM AT > FLASH
    .bss (NOLOAD) : { _bss_start = .; *(.bss*) *(COMMON) _bss_end = .; } > RAM
    /DISCARD/ : { *(.comment) *(.ARM.attributes) *(.note*) }
}
ASSERT(SIZEOF(.data) == 0, "the stage has no initialized data")
ASSERT(SIZEOF(.bss) <= 4, "the stage sets its only variable, open_slots, itself")
ASSERT(SIZEOF(.marker) == 4, "marker missing")
