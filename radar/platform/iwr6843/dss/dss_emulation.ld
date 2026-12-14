/* GNU instruction-emulation layout; never selects the TI product layout. */
OUTPUT_FORMAT("elf32-tic6x-elf-le")
OUTPUT_ARCH(tic6x)
ENTRY(fp2_dss_reset)

MEMORY {
    L2 (rwx) : ORIGIN = 0x007e0000, LENGTH = 256K
    L3 (rw) : ORIGIN = 0x20000000, LENGTH = 768K
    HSRAM (rw) : ORIGIN = 0x21080000, LENGTH = 32K
}

PHDRS {
    code PT_LOAD FLAGS(5);
    data PT_LOAD FLAGS(6);
    constants PT_LOAD FLAGS(4);
}

SECTIONS {
    .vectors ORIGIN(L2) : { KEEP(*(.vectors)) } > L2 :code
    .text 0x007e0200 : {
        KEEP(*(.startup))
        *(.text .text.*)
        . = ALIGN(4);
    } > L2 :code
    .data ALIGN(8) : {
        *(.data .data.* .neardata .neardata.* .fardata .fardata.*)
        . = ALIGN(4);
    } > L2 :data
    .bss (NOLOAD) : ALIGN(8) {
        __dss_bss_start = .;
        *(.bss .bss.* .far .far.* COMMON)
        . = ALIGN(8);
        __dss_bss_end = .;
    } > L2 :NONE
    .dss_l3 (NOLOAD) : ALIGN(32) {
        *(.dss_l3.sleep_cube)
        *(.dss_l3 .dss_l3.*)
    } > L3 :NONE
    /* Same L3 workspace region as TI; constants use its bench placement. */
    .dss_rodata : ALIGN(8) {
        *(.rodata .rodata.* .const .const.*)
    } > L3 :constants
    .dss_hsram (NOLOAD) : ALIGN(32) {
        *(.dss_hsram .dss_hsram.*)
    } > HSRAM :NONE
    __dss_stack_top = ORIGIN(L2) + LENGTH(L2) - 8;
    __dss_stack_bottom = ORIGIN(L2) + LENGTH(L2) - 4K;

    /DISCARD/ : { *(.comment) *(.note*) }
}

ASSERT(SIZEOF(.vectors) == 512, "FP2 DSS vector table must have sixteen fetch packets")
ASSERT((fp2_dss_reset & 31) == 0, "C674x reset entry must begin a fetch packet")
ASSERT(__dss_bss_end <= __dss_stack_bottom, "DSS data overlaps its stack")
