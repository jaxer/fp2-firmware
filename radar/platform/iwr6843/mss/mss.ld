ENTRY(fp2_mss_reset)

MEMORY {
    TCMA (rx) : ORIGIN = 0x00000000, LENGTH = 256K
    CAPTURE_STAGE (rw) : ORIGIN = 0x00040000, LENGTH = 256K
    TCMB (rw) : ORIGIN = 0x08000000, LENGTH = 192K
}

PHDRS {
    vectors PT_LOAD FLAGS(5);
    code PT_LOAD FLAGS(5);
    data PT_LOAD FLAGS(6);
}

SECTIONS {
    .vectors ORIGIN(TCMA) : { KEEP(*(.vectors)) } > TCMA :vectors

    .text 0x100 : {
        KEEP(*(.startup))
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
    } > TCMA :code

    .ARM.extab : { *(.ARM.extab*) } > TCMA :code
    .ARM.exidx : { *(.ARM.exidx*) } > TCMA :code

    .data ORIGIN(TCMB) : {
        __data_start = .;
        *(.data .data.*)
        . = ALIGN(4);
        __data_end = .;
    } > TCMB AT > TCMA :data
    __data_load = LOADADDR(.data);

    .bss (NOLOAD) : ALIGN(4) {
        __bss_start = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > TCMB :NONE

    /* Capture-only NOLOAD staging uses fixed, otherwise unused upper TCMA.
       The staged loader still loads code/data only below 0x40000. */
    .capture_stage 0x00040000 (NOLOAD) : ALIGN(8) {
        *(.capture_stage)
    } > CAPTURE_STAGE :NONE

    /* Sleep owns fixed IQ history in upper TCMA; never a loaded image section. */
    .sleep_history 0x0004e000 (NOLOAD) : ALIGN(8) {
        __sleep_history_start = .;
        KEEP(*(.sleep_history))
        __sleep_history_end = .;
    } > CAPTURE_STAGE :NONE

    /* Paired timing only. Keep the lower TCMA recording clear of the
       complete load image, including the initial values copied to TCMB. */
    .quiet 0x14500 (NOLOAD) : { *(.quiet) } > TCMA :NONE
    /* Timing-only idle TCMA on either side of the live sleep history. */
    .vital_low 0x40000 (NOLOAD) : { *(.vital_low) } > CAPTURE_STAGE :NONE
    .vital_high 0x60000 (NOLOAD) : { *(.vital_high) } > CAPTURE_STAGE :NONE

    INCLUDE loader/platform/iwr6843/receipt.ld
    __stack_bottom = __stack_top - 8K;

    /DISCARD/ : { *(.comment) *(.note*) }
}

ASSERT(SIZEOF(.quiet) == 0 || __data_load + SIZEOF(.data) <= ADDR(.quiet),
       "Quiet history overlaps the application")
ASSERT(SIZEOF(.vital_low) <= 0xe000 && SIZEOF(.vital_high) <= 0x20000 &&
       ((SIZEOF(.vital_low) + SIZEOF(.vital_high)) == 0 || SIZEOF(.capture_stage) == 0),
       "Vital capture overlaps live history or other staging")
ASSERT(SIZEOF(.vectors) == 60, "FP2 MSS vector table must occupy 60 bytes")
ASSERT((fp2_mss_reset & 3) == 0, "MSS reset entry must be word-aligned")
ASSERT(__bss_end <= __stack_bottom, "MSS data overlaps its stack")

ASSERT(SIZEOF(.capture_stage) <= 256K, "Capture staging exceeds fixed upper TCMA")

ASSERT(SIZEOF(.sleep_history) == 0 || SIZEOF(.sleep_history) == 72240,
       "Sleep IQ history reservation differs from the MSS/DSS contract")
ASSERT(SIZEOF(.sleep_history) == 0 || SIZEOF(.capture_stage) == 0,
       "Sleep IQ history and capture staging require a combined memory layout")
