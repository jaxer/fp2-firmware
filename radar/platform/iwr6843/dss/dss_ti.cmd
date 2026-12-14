/* FP2 DSS image layout for the TI C6000 linker. It mirrors dss.ld. */
--ram_model
--entry_point=fp2_dss_reset
--diag_suppress=10063

MEMORY {
    L2:    origin = 0x007e0000, length = 0x0003f000  /* The last 4 KiB hold the stack. */
    L3:    origin = 0x20000000, length = 0x000c0000
    HSRAM: origin = 0x21080000, length = 0x00008000
}

SECTIONS {
    .vectors > 0x007e0000
    .text: { *(.text:startup) *(.text) } > L2
    .const > L2
    .switch > L2
    .fardata > L2
    .neardata > L2
    .rodata > L2
    GROUP: { .bss .far } > L2, START(__dss_zero_start), END(__dss_zero_end)
    .dss_l3 > L3
    .dss_hsram > HSRAM
}
