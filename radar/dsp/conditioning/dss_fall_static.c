#include "dss_fall_static.h"
#if defined(__TI_COMPILER_VERSION__)
#include <c6x.h>
#endif

void fp2_dss_fall_static_reset(Fp2DssFallStaticHistory *history) {
    for (size_t frame = 0; frame < FP2_DSS_FALL_STATIC_FRAMES; ++frame) {
        for (size_t cell = 0; cell < FP2_DSS_FALL_STATIC_CELLS; ++cell) {
            history->planes[frame][cell] = (Fp2DssIq16){0};
        }
    }
    history->oldest = 0;
}

#if !defined(__TI_COMPILER_VERSION__)
static inline int16_t subtract_mean(int16_t sample, int32_t mean) {
    const int32_t difference = (int32_t)sample - mean;
    if (difference > INT16_MAX) {
        return INT16_MAX;
    }
    return difference < INT16_MIN ? INT16_MIN : (int16_t)difference;
}
#endif

// Keep the strided input and contiguous output independent of the history
// update. The mean is within IQ16 range, so SSUB2 has the same saturation.
static Fp2DssIq16 condition_cell(const Fp2DssIq16 *restrict input,
                                 Fp2DssIq16 *restrict output, int32_t imaginary_mean,
                                 int32_t real_mean) {
    int32_t imaginary_sum = 0, real_sum = 0;
#if defined(__TI_COMPILER_VERSION__)
    const unsigned mean = _pack2(real_mean, imaginary_mean);
#endif
    for (size_t chirp = 0; chirp < FP2_DSS_ACTIVE_LOOPS; ++chirp) {
        const Fp2DssIq16 current = input[chirp * FP2_DSS_FALL_STATIC_CELLS];
        imaginary_sum += current.imaginary;
        real_sum += current.real;
#if defined(__TI_COMPILER_VERSION__)
        const unsigned sample = _mem4_const(input + chirp * FP2_DSS_FALL_STATIC_CELLS);
        _mem4(output + chirp) = _ssub2(sample, mean);
#else
        output[chirp] = (Fp2DssIq16){
            .imaginary = subtract_mean(current.imaginary, imaginary_mean),
            .real = subtract_mean(current.real, real_mean),
        };
#endif
    }
    return (Fp2DssIq16){(int16_t)(imaginary_sum >> 6), (int16_t)(real_sum >> 6)};
}

bool fp2_dss_fall_static_prepare(const Fp2DssRadarCube *restrict cube,
                                 Fp2DssFallStaticHistory *restrict history,
                                 Fp2DssIq16 *restrict conditioned, size_t capacity) {
    enum { RANGES = FP2_DSS_FALL_INPUT_HEIGHT, CELLS = FP2_DSS_FALL_STATIC_CELLS };
    if (cube == NULL || cube->bins == NULL || history == NULL || conditioned == NULL ||
        cube->range_count != RANGES || cube->antenna_count != FP2_RADAR_ANTENNAS ||
        cube->loop_count < FP2_DSS_ACTIVE_LOOPS || cube->capacity < (size_t)cube->loop_count * CELLS ||
        capacity < FP2_DSS_FALL_STATIC_SAMPLES || history->oldest >= FP2_DSS_FALL_STATIC_FRAMES) {
        return false;
    }

    for (size_t range = 0; range < RANGES; ++range) {
        for (size_t antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
            const size_t cell = antenna * RANGES + range;
            int32_t imaginary_sum = 0;
            int32_t real_sum = 0;
            for (size_t age = 0; age < FP2_DSS_FALL_STATIC_FRAMES; ++age) {
                const Fp2DssIq16 past = history->planes[age][cell];
                imaginary_sum += past.imaginary;
                real_sum += past.real;
            }
            const int32_t imaginary_mean = imaginary_sum >> 5;
            const int32_t real_mean = real_sum >> 5;
            history->planes[history->oldest][cell] =
                condition_cell(cube->bins + cell, conditioned, imaginary_mean, real_mean);
            conditioned += FP2_DSS_ACTIVE_LOOPS;
        }
    }
    history->oldest = (history->oldest + 1u) % FP2_DSS_FALL_STATIC_FRAMES;
    return true;
}
