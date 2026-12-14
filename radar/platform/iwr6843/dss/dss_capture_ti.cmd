/* Bench capture: data constants may use L3; every instruction stays in L2. */
--ram_model
--entry_point=fp2_dss_reset
--diag_suppress=10063
MEMORY {
    L2: origin = 0x007e0000, length = 0x0003f000
    L3: origin = 0x20000000, length = 0x000c0000
    HSRAM: origin = 0x21080000, length = 0x00008000
}
SECTIONS {
    .vectors > 0x007e0000
    .text: { *(.text:startup) *(.text) } > L2
    .const > L3
    .switch > L3
    .fardata > L3
    .neardata > L2
    .rodata > L3
    GROUP: { .bss .far } > L2, START(__dss_zero_start), END(__dss_zero_end)
    .dss_l3 > L3
    .dss_hsram > HSRAM
}
