#ifndef FP2_DSS_FALL_DOPPLER_H
#define FP2_DSS_FALL_DOPPLER_H

#include "dss_cube.h"
#include "dss_fall_input.h"
#include "dss_fall_network.h"

typedef struct {
    int32_t window[FP2_DSS_FALL_INPUT_WIDTH / 2];
    Fp2DssFallQ31 twiddles[FP2_DSS_FALL_INPUT_WIDTH - 4];
} Fp2DssFallDopplerCoefficients;

typedef struct {
    int16_t conditioned[2 * FP2_DSS_FALL_INPUT_WIDTH];
    Fp2DssFallQ31 windowed[FP2_DSS_FALL_INPUT_WIDTH];
    Fp2DssFallQ31 spectrum[FP2_DSS_FALL_INPUT_WIDTH];
} Fp2DssFallDopplerScratch;

bool fp2_dss_fall_doppler_init(Fp2DssFallDopplerCoefficients *coefficients);

// Transform the packed lanes already stored in scratch->conditioned.
bool fp2_dss_fall_doppler_transform(const Fp2DssFallDopplerCoefficients *coefficients,
                                    Fp2DssFallDopplerScratch *scratch);

// Add one antenna from the 64 conditioned imaginary/real pairs in scratch.
// Clear the power row before its first antenna and add in acquisition order.
bool fp2_dss_fall_doppler_add_conditioned_power(const Fp2DssFallDopplerCoefficients *coefficients,
                                                Fp2DssFallDopplerScratch *scratch,
                                                float power[FP2_DSS_FALL_INPUT_WIDTH]);

// Add one antenna to the current range row. Clear the power row before the
// first antenna and call in acquisition order. Each antenna supplies a
// power-of-two history prefix followed by 64 imaginary/real chirp pairs.
// Keep the coefficients, samples, power row and scratch disjoint.
bool fp2_dss_fall_doppler_accumulate(const Fp2DssFallDopplerCoefficients *coefficients,
                                     Fp2DssFallDopplerScratch *scratch, const int16_t *samples,
                                     uint16_t history_count, float power[FP2_DSS_FALL_INPUT_WIDTH]);

// Form the classifier tensor from the first 80 range bins of a received cube.
// Gathered holds at least 2 * cube->loop_count halfwords for one antenna.
// All buffers are disjoint. Earlier magnitudes take precedence at overlapping
// cube addresses, with a one-antenna DMA prefetch boundary.
bool fp2_dss_fall_build_input(const Fp2DssRadarCube *cube,
                               const Fp2DssFallDopplerCoefficients *coefficients,
                               Fp2DssFallDopplerScratch *scratch, int16_t *gathered,
                               size_t gathered_capacity, float tensor[FP2_DSS_FALL_INPUT_FLOATS]);

#endif
