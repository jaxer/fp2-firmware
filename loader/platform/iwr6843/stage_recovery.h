#ifndef FP2_RADAR_STAGE_RECOVERY_H
#define FP2_RADAR_STAGE_RECOVERY_H

#include <stdbool.h>

// With a normal boot pending, listen briefly for an explicit recovery probe.
// Failed boots stay available for the probe indefinitely.
void fp2_radar_stage_recovery(bool boot_window);

#endif
