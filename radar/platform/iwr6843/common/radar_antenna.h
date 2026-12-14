#ifndef FP2_RADAR_ANTENNA_H
#define FP2_RADAR_ANTENNA_H

#include "radar.h"

#include "radar_array.h"

// Load the flash record and initialize the range bias to zero. A missing,
// truncated or corrupt record supplies the factory fallback and returns false.
bool fp2_radar_load_phase_record(const uint8_t *record, size_t size,
                                 Fp2RadarPhaseCalibration *calibration);

void fp2_radar_encode_geometry(uint8_t message[FP2_RADAR_MAILBOX_BYTES],
                               const Fp2RadarAntennaGeometry *geometry);
void fp2_radar_encode_calibration(uint8_t message[FP2_RADAR_MAILBOX_BYTES],
                                  const Fp2RadarPhaseCalibration *calibration);

// Stage the geometry or calibration in one mailbox message. An unrelated or
// wrongly sized message leaves config untouched. The radar start path consumes
// this configuration when it builds the steering tables.
bool fp2_radar_apply_antenna_message(Fp2RadarAntennaConfig *config,
                                     const uint8_t *message, size_t size);

#endif
