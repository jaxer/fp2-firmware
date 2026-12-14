#ifndef FP2_DSS_FALL_CFAR_H
#define FP2_DSS_FALL_CFAR_H

#include "dss_fall_network.h"
#include "dss_fall_twiddle.h"

#include <stdbool.h>
#include <stdint.h>

// Approximate the magnitudes of one 64-bin FFT and shift DC to bin 32.
void fp2_dss_fall_cfar_magnitudes(const Fp2DssFallQ31 spectrum[FP2_DSS_FALL_INPUT_WIDTH],
                                  int32_t magnitudes[FP2_DSS_FALL_INPUT_WIDTH]);

// Form the mode 8 range/Doppler detection mask. Each array has range_count
// rows of 64 cells. Provide disjoint magnitude, integral, and mask storage.
// Each selected cell receives 255.
bool fp2_dss_fall_cfar(const int32_t *magnitudes, uint32_t *integral,
                        uint8_t *mask, uint16_t range_count);

#endif
