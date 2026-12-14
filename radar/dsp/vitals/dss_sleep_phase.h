#ifndef FP2_DSS_SLEEP_PHASE_H
#define FP2_DSS_SLEEP_PHASE_H

#include <stdint.h>

// Phase of an IQ sample with the mode 9 quadrant and axis rules. When real
// is zero, zero_pair records whether imaginary is also zero.
float fp2_dss_sleep_phase(float imaginary, float real, uint32_t *zero_pair);

// Update the accumulated phase correction and return the unwrapped phase.
// Current and previous are the two consecutive wrapped phase angles.
float fp2_dss_sleep_unwrap(float current, float previous, float *correction);

#endif
