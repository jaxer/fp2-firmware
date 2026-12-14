/* Mode 9 TI layout: cube zero must start at L3 base for the MSS EDMA. */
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
    .dss_l3: { *(.dss_l3.sleep_cube) *(.dss_l3) } > L3
    .dss_hsram > HSRAM
    /* Shared records have fixed addresses and are initialized by their owner,
       not by the image BSS clear. Reserve them in the reported HSRAM usage. */
    .sleep_vitals 0x21084c40: { . += 0x28c; } type = NOINIT
    .sleep_runtime 0x21087f00: { . += 0x34; } type = NOINIT
}
