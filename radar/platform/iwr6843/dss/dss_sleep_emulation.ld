/* Match the TI sleep owner's fixed HSRAM reservations. */
INCLUDE radar/platform/iwr6843/dss/dss_emulation.ld
SECTIONS {
    .sleep_vitals 0x21084c40 (NOLOAD) : { . += 0x28c; } > HSRAM :NONE
    .sleep_runtime 0x21087f00 (NOLOAD) : { . += 0x34; } > HSRAM :NONE
}
