ENTRY(fp2_radar_stage_reset)

MEMORY {
    TCMA (rx) : ORIGIN = 0x0, LENGTH = 256K
    TCMB (rwx) : ORIGIN = 0x08000000, LENGTH = 192K
}

PHDRS {
    vectors PT_LOAD FLAGS(5);
    startup PT_LOAD FLAGS(5);
    stage PT_LOAD FLAGS(5);
}

SECTIONS {
    .vectors ORIGIN(TCMA) : { KEEP(*(.vectors)) } > TCMA :vectors
    .startup 0x100 : { KEEP(*(.startup)) } > TCMA :startup
    .stage ORIGIN(TCMB) : {
        __stage_start = .;
        *(.text .text.* .rodata .rodata.*)
        . = ALIGN(4);
        __stage_end = .;
        /* Preserve the native parser's accepted size. Erased padding
           needs no later NOR writes before the RPRC checksum can pass. */
        FILL(0xffffffff)
        BYTE(0xff)
        . = __stage_start + 0xff70 - 24 * 4 - 64 - SIZEOF(.startup);
    } > TCMB AT > TCMA :stage
    __stage_load = LOADADDR(.stage);

    .data : { *(.data .data.*) } > TCMB :NONE
    .bss (NOLOAD) : { *(.bss .bss.* COMMON) } > TCMB :NONE
    INCLUDE loader/platform/iwr6843/receipt.ld

    /DISCARD/ : { *(.ARM.exidx* .ARM.extab* .comment .note*) }
}

ASSERT(SIZEOF(.vectors) == 60, "FP2 stage requires the 60-byte vector table")
ASSERT(SIZEOF(.startup) % 8 == 0, "RPRC startup padding must not overlap stage payload")
ASSERT(SIZEOF(.data) == 0 && SIZEOF(.bss) == 0, "stage needs explicit data initialization")
ASSERT(__stage_end <= __stack_top - 8K, "stage overlaps its stack")
