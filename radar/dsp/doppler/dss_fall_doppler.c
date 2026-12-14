#include "dss_fall_doppler.h"

#include "dss_fall_fft.h"
#include "dss_fall_window.h"

static int16_t signed_halfword(uint16_t word) {
    return (int16_t)(word <= INT16_MAX ? word : (int32_t)word - 65536);
}

static Fp2DssIq16 magnitude_as_iq(float magnitude) {
    union {
        float magnitude;
        uint32_t word;
    } cell = {.magnitude = magnitude};
    return (Fp2DssIq16){
        .imaginary = signed_halfword((uint16_t)cell.word),
        .real = signed_halfword((uint16_t)(cell.word >> 16)),
    };
}

bool fp2_dss_fall_doppler_init(Fp2DssFallDopplerCoefficients *coefficients) {
    enum { BINS = FP2_DSS_FALL_INPUT_WIDTH };
    return coefficients != NULL &&
           fp2_dss_fall_window_coefficients(BINS, coefficients->window, BINS / 2) == BINS / 2 &&
           fp2_dss_fall_twiddles(BINS, coefficients->twiddles, BINS - 4) == BINS - 4;
}

bool fp2_dss_fall_doppler_transform(const Fp2DssFallDopplerCoefficients *coefficients,
                                    Fp2DssFallDopplerScratch *scratch) {
    enum { BINS = FP2_DSS_FALL_INPUT_WIDTH };
    return coefficients != NULL && scratch != NULL &&
           fp2_dss_fall_window_apply(scratch->conditioned, coefficients->window, BINS, scratch->windowed) &&
           fp2_dss_fall_fft(scratch->spectrum, scratch->windowed, coefficients->twiddles, BINS);
}

bool fp2_dss_fall_doppler_add_conditioned_power(const Fp2DssFallDopplerCoefficients *coefficients,
                                                Fp2DssFallDopplerScratch *scratch,
                                                float power[FP2_DSS_FALL_INPUT_WIDTH]) {
    enum { BINS = FP2_DSS_FALL_INPUT_WIDTH };
    if (power == NULL || !fp2_dss_fall_doppler_transform(coefficients, scratch)) {
        return false;
    }
    fp2_dss_fall_add_power(power, scratch->spectrum, BINS);
    return true;
}

bool fp2_dss_fall_doppler_accumulate(const Fp2DssFallDopplerCoefficients *coefficients,
                                     Fp2DssFallDopplerScratch *scratch, const int16_t *samples,
                                     uint16_t history_count, float power[FP2_DSS_FALL_INPUT_WIDTH]) {
    return coefficients != NULL && scratch != NULL && power != NULL &&
           fp2_dss_fall_condition_chirps(samples, history_count, FP2_DSS_FALL_INPUT_WIDTH,
                                        scratch->conditioned) &&
           fp2_dss_fall_doppler_add_conditioned_power(coefficients, scratch, power);
}

bool fp2_dss_fall_build_input(const Fp2DssRadarCube *cube,
                               const Fp2DssFallDopplerCoefficients *coefficients,
                               Fp2DssFallDopplerScratch *scratch, int16_t *gathered,
                               size_t gathered_capacity, float tensor[FP2_DSS_FALL_INPUT_FLOATS]) {
    enum { BINS = FP2_DSS_FALL_INPUT_WIDTH, ROWS = FP2_DSS_FALL_INPUT_HEIGHT };
    if (cube == NULL || cube->bins == NULL || coefficients == NULL || scratch == NULL ||
        gathered == NULL || tensor == NULL || cube->loop_count <= BINS ||
        cube->range_count < ROWS || cube->range_count > 1024 || cube->antenna_count == 0 ||
        cube->antenna_count > FP2_RADAR_ANTENNAS || (cube->antenna_count & 1) != 0 ||
        gathered_capacity < 2 * (size_t)cube->loop_count) {
        return false;
    }
    const uint16_t history = cube->loop_count - BINS;
    const size_t stride = (size_t)cube->range_count * cube->antenna_count;
    if ((history & (history - 1)) != 0 || cube->capacity < stride * cube->loop_count) {
        return false;
    }

    float power[BINS];
    for (size_t range = 0; range < ROWS; ++range) {
        for (size_t bin = 0; bin < BINS; ++bin) {
            power[bin] = 0.0f;
        }
        for (size_t antenna = 0; antenna < cube->antenna_count; ++antenna) {
            // The next row's first transfer starts before this row is stored.
            const size_t written_rows = range - (range != 0 && antenna == 0);
            const size_t written_cells = BINS * written_rows;
            size_t cell = antenna * cube->range_count + range;
            for (size_t loop = 0; loop < cube->loop_count; ++loop, cell += stride) {
                const Fp2DssIq16 lanes = cell < written_cells ? magnitude_as_iq(tensor[cell]) : cube->bins[cell];
                gathered[2 * loop] = lanes.imaginary;
                gathered[2 * loop + 1] = lanes.real;
            }
            if (!fp2_dss_fall_doppler_accumulate(coefficients, scratch, gathered, history, power)) {
                return false;
            }
        }
        fp2_dss_fall_magnitude_row(tensor + range * BINS, power, BINS);
    }
    return true;
}
