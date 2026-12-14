#ifndef FP2_RADAR_MSS_SOC_H
#define FP2_RADAR_MSS_SOC_H

#include <stdbool.h>

// Release the BSS bootloader before configuring the RF command port.
void fp2_mss_soc_release_bss(void);
bool fp2_mss_soc_radio_clock_ready(void);
bool fp2_mss_soc_radio_booted(void);

// Release the DSP program loaded by the ROM. Returns true if the DSP had
// been halted. Call after the radio clock has stabilized.
bool fp2_mss_soc_release_dss(void);
// Poll until the DSP is powered, then enable external monitoring.
bool fp2_mss_soc_finish_dss_release(void);
// The DSP sets its cooperative-ready bit after initializing its mailbox.
bool fp2_mss_soc_dss_ready(void);
void fp2_mss_soc_warm_reset(void);

#endif
