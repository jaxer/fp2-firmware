#include "dss_fall_motion.h"

static inline int16_t subtract_mean(int16_t sample, int32_t mean) {
    const int32_t difference = (int32_t)sample - mean;
    if (difference > INT16_MAX) {
        return INT16_MAX;
    }
    return difference < INT16_MIN ? INT16_MIN : (int16_t)difference;
}

void fp2_dss_fall_motion_condition(const Fp2DssIq16 *restrict chirps, size_t stride,
                                    int16_t output[restrict 2 * FP2_DSS_FALL_INPUT_WIDTH]) {
    enum { CHIRPS = FP2_DSS_FALL_INPUT_WIDTH };
    int32_t imaginary_sum = CHIRPS / 2;
    int32_t real_sum = CHIRPS / 2;
    for (size_t chirp = 0; chirp < CHIRPS; ++chirp) {
        const Fp2DssIq16 sample = chirps[chirp * stride];
        imaginary_sum += sample.imaginary;
        real_sum += sample.real;
    }
    const int32_t imaginary_mean = imaginary_sum >> 6;
    const int32_t real_mean = real_sum >> 6;
    for (size_t chirp = 0; chirp < CHIRPS; ++chirp) {
        const Fp2DssIq16 sample = chirps[chirp * stride];
        output[2 * chirp] = subtract_mean(sample.imaginary, imaginary_mean);
        output[2 * chirp + 1] = subtract_mean(sample.real, real_mean);
    }
}

bool fp2_dss_fall_motion_prepare(const Fp2DssRadarCube *cube,
                                 Fp2DssIq16 *conditioned, size_t capacity) {
    enum { ROWS = FP2_RADAR_FALL_PRESENCE_BINS, BINS = FP2_DSS_FALL_INPUT_WIDTH };
    const size_t stride = ROWS * FP2_RADAR_ANTENNAS;
    if (cube == NULL || cube->bins == NULL || conditioned == NULL ||
        cube->range_count != ROWS || cube->antenna_count != FP2_RADAR_ANTENNAS ||
        cube->loop_count < BINS || cube->capacity < stride * cube->loop_count ||
        capacity < stride * BINS) {
        return false;
    }

    // Fall mode always conditions clutter at level 3; it has no sensitivity setting.
    int16_t lanes[2 * BINS];
    for (size_t range = 0; range < ROWS; ++range) {
        for (size_t antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
            fp2_dss_fall_motion_condition(cube->bins + antenna * ROWS + range, stride, lanes);
            for (size_t chirp = 0; chirp < BINS; ++chirp) {
                *conditioned++ = (Fp2DssIq16){.imaginary = lanes[2 * chirp], .real = lanes[2 * chirp + 1]};
            }
        }
    }
    return true;
}

bool fp2_dss_fall_motion_update(const Fp2DssRadarCube *cube,
                                 const Fp2DssFallDopplerCoefficients *coefficients,
                                 Fp2DssFallDopplerScratch *scratch,
                                 Fp2DssFallPresence *presence) {
    enum { ROWS = FP2_RADAR_FALL_PRESENCE_BINS, BINS = FP2_DSS_FALL_INPUT_WIDTH };
    if (cube == NULL || cube->bins == NULL || coefficients == NULL || scratch == NULL ||
        presence == NULL || cube->range_count != ROWS || cube->loop_count < BINS ||
        cube->antenna_count == 0 || cube->antenna_count > FP2_RADAR_ANTENNAS ||
        (cube->antenna_count & 1) != 0) {
        return false;
    }
    const size_t stride = ROWS * (size_t)cube->antenna_count;
    if (cube->capacity < stride * cube->loop_count) {
        return false;
    }

    fp2_dss_fall_presence_begin(presence);
    float power[BINS];
    for (size_t range = 0; range + 1 < ROWS; ++range) {
        for (size_t bin = 0; bin < BINS; ++bin) {
            power[bin] = 0.0f;
        }
        for (size_t antenna = 0; antenna < cube->antenna_count; ++antenna) {
            const Fp2DssIq16 *chirps = cube->bins + antenna * ROWS + range;
            fp2_dss_fall_motion_condition(chirps, stride, scratch->conditioned);
            if (!fp2_dss_fall_doppler_add_conditioned_power(coefficients, scratch, power)) {
                return false;
            }
        }
        // The DMA source is reset to the current range before advancing the
        // presence bin. The first range contributes to both first bins.
        if (range == 0) {
            fp2_dss_fall_presence_bin(presence, 0, power, BINS);
        }
        fp2_dss_fall_presence_bin(presence, range + 1, power, BINS);
    }
    return true;
}
