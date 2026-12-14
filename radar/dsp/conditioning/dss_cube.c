#include "dss_cube.h"

// Keep the GNU C674x image small; the TI product and host checks use the tiles.
#if defined(__TMS320C6X__) && !defined(__TI_COMPILER_VERSION__)
#define CUBE_SHARED __attribute__((noinline))
#define CUBE_TILED 0
#else
#define CUBE_SHARED
#define CUBE_TILED 1
#endif

#if defined(__TI_COMPILER_VERSION__)
#include <c6x.h>
#pragma FUNC_CANNOT_INLINE(sample_mean)
#pragma FUNC_CANNOT_INLINE(history_range)
#pragma FUNC_CANNOT_INLINE(valid_cube)
#pragma FUNC_CANNOT_INLINE(history_mean)
#pragma FUNC_CANNOT_INLINE(subtract_mean)
#pragma FUNCTION_OPTIONS(fp2_dss_cube_condition_range, "--opt_for_speed=0")
#pragma FUNC_ALWAYS_INLINE(subtract_four)
#pragma FUNC_ALWAYS_INLINE(subtract_trailing_pair)
#pragma FUNCTION_OPTIONS(subtract_trailing_pair, "--opt_for_speed=2")
#pragma FUNCTION_OPTIONS(valid_cube, "--opt_for_speed=0")
#pragma FUNCTION_OPTIONS(fp2_dss_clutter_commit, "--opt_for_speed=0")
#pragma FUNCTION_OPTIONS(fp2_dss_clutter_init, "--opt_for_speed=0")
#endif

static CUBE_SHARED bool valid_cube(const Fp2DssRadarCube *cube) {
    return cube != NULL && cube->bins != NULL && cube->range_count != 0 &&
           cube->range_count <= 1024 && cube->loop_count != 0 && cube->antenna_count != 0 &&
           cube->antenna_count <= FP2_RADAR_ANTENNAS && (cube->antenna_count & 1) == 0 &&
           cube->layout <= FP2_DSS_CUBE_RANGE_MAJOR &&
           cube->capacity >= (size_t)cube->range_count * cube->antenna_count * cube->loop_count;
}

static inline size_t loop_stride(const Fp2DssRadarCube *cube) {
    return cube->antenna_count * (cube->layout == FP2_DSS_CUBE_RANGE_MAJOR ? 1u : cube->range_count);
}

static inline size_t range_offset(const Fp2DssRadarCube *cube, size_t range, size_t antenna) {
    return cube->layout == FP2_DSS_CUBE_RANGE_MAJOR
               ? range * cube->loop_count * cube->antenna_count + antenna
               : antenna * cube->range_count + range;
}

static inline Fp2DssIq16 gather_lanes(Fp2DssIq16 bin) {
    return (Fp2DssIq16){.imaginary = bin.real, .real = bin.imaginary};
}

bool fp2_dss_cube_store_spectrum(const Fp2DssRadarCube *cube, uint16_t loop,
                                 uint8_t antenna, const Fp2DssIq16 *spectrum,
                                 size_t spectrum_count) {
    if (!valid_cube(cube) || loop >= cube->loop_count || antenna >= cube->antenna_count ||
        spectrum == NULL || spectrum_count < cube->range_count) {
        return false;
    }
    const size_t row = (size_t)loop * cube->antenna_count + antenna;
    const bool range_major = cube->layout == FP2_DSS_CUBE_RANGE_MAJOR;
    const size_t step = range_major ? (size_t)cube->loop_count * cube->antenna_count : 1;
    Fp2DssIq16 *bins = cube->bins + (range_major ? row : row * cube->range_count);
    for (size_t range = 0; range < cube->range_count; ++range) {
        bins[range * step] = spectrum[range];
    }
    return true;
}

bool fp2_dss_cube_gather_range(const Fp2DssRadarCube *cube, uint16_t range,
                               Fp2DssIq16 *restrict chirps, size_t capacity) {
    if (!valid_cube(cube) || range >= cube->range_count || chirps == NULL ||
        capacity < (size_t)cube->antenna_count * cube->loop_count) {
        return false;
    }
    const size_t stride = loop_stride(cube);
    for (size_t antenna = 0; antenna < cube->antenna_count; ++antenna) {
        const size_t first_bin = range_offset(cube, range, antenna);
        for (size_t loop = 0; loop < cube->loop_count; ++loop) {
            *chirps++ = gather_lanes(cube->bins[first_bin + loop * stride]);
        }
    }
    return true;
}

static inline int16_t subtract_saturated(int16_t sample, int16_t offset) {
#if defined(__TI_COMPILER_VERSION__)
    return (int16_t)_ssub2(sample, offset);
#else
    const int32_t difference = (int32_t)sample - offset;
    if (difference < INT16_MIN) {
        return INT16_MIN;
    }
    if (difference > INT16_MAX) {
        return INT16_MAX;
    }
    return (int16_t)difference;
#endif
}

#if !defined(__TI_COMPILER_VERSION__)
static inline int16_t wrap_halfword(int32_t value) {
    const int32_t low = (uint16_t)value;
    return (int16_t)(low <= INT16_MAX ? low : low - 65536);
}
#endif

#if CUBE_TILED
// Unaligned word operations also cover the public two-byte alignment case,
// avoiding a second trailing kernel and its dispatch in the L2 image.
static CUBE_SHARED void subtract_trailing_pair(const Fp2DssIq16 *restrict first,
                                                const Fp2DssIq16 *restrict second,
                                                size_t stride, unsigned shift,
                                                Fp2DssIq16 *restrict chirps) {
    const size_t window = (size_t)1 << shift;
    int32_t i0 = 0, r0 = 0, i1 = 0, r1 = 0;
    for (size_t i = 0; i < window; ++i) {
        i0 += first[i * stride].real; r0 += first[i * stride].imaginary;
        i1 += second[i * stride].real; r1 += second[i * stride].imaginary;
    }
    Fp2DssIq16 *restrict out0 = chirps, *restrict out1 = chirps + FP2_DSS_ACTIVE_LOOPS;
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
    for (unsigned loop = 0; loop < FP2_DSS_ACTIVE_LOOPS; ++loop) {
#if defined(__TI_COMPILER_VERSION__)
        const unsigned n0 = _mem4_const(first + window * stride), o0 = _mem4_const(first);
        const unsigned n1 = _mem4_const(second + window * stride), o1 = _mem4_const(second);
        _mem4(out0 + loop) = _sub2(_rotl(n0, 16), _pack2(r0 >> shift, i0 >> shift));
        _mem4(out1 + loop) = _sub2(_rotl(n1, 16), _pack2(r1 >> shift, i1 >> shift));
        // Signed halfword differences need 17 bits; dot products with (+1,-1)
        // form them exactly without the wrap of a packed halfword subtraction.
        i0 += _dotp2(_packh2(n0, o0), 0x0001ffff);
        r0 += _dotp2(_pack2(n0, o0), 0x0001ffff);
        i1 += _dotp2(_packh2(n1, o1), 0x0001ffff);
        r1 += _dotp2(_pack2(n1, o1), 0x0001ffff);
#else
        const Fp2DssIq16 n0 = gather_lanes(first[window * stride]), o0 = gather_lanes(*first);
        const Fp2DssIq16 n1 = gather_lanes(second[window * stride]), o1 = gather_lanes(*second);
        out0[loop] = (Fp2DssIq16){wrap_halfword(n0.imaginary - (i0 >> shift)), wrap_halfword(n0.real - (r0 >> shift))};
        out1[loop] = (Fp2DssIq16){wrap_halfword(n1.imaginary - (i1 >> shift)), wrap_halfword(n1.real - (r1 >> shift))};
        i0 += n0.imaginary - o0.imaginary; r0 += n0.real - o0.real;
        i1 += n1.imaginary - o1.imaginary; r1 += n1.real - o1.real;
#endif
        // The oldest pointers stop at loop 64; trailing modes require 66/72 loops.
        first += stride;
        second += stride;
    }
}

#endif

#if !CUBE_TILED
static CUBE_SHARED void subtract_trailing_mean(const Fp2DssIq16 *restrict row, size_t stride, unsigned shift,
                                   Fp2DssIq16 *restrict chirps) {
    const size_t window = (size_t)1 << shift;
    int32_t imaginary = 0;
    int32_t real = 0;
    for (size_t i = 0; i < window; ++i) {
        const Fp2DssIq16 sample = gather_lanes(row[i * stride]);
        imaginary += sample.imaginary;
        real += sample.real;
    }
    for (size_t i = 0; i < FP2_DSS_ACTIVE_LOOPS; ++i) {
        const Fp2DssIq16 oldest = gather_lanes(row[i * stride]);
        const Fp2DssIq16 newest = gather_lanes(row[(i + window) * stride]);
        chirps[i] = (Fp2DssIq16){
            .imaginary = wrap_halfword(newest.imaginary - (imaginary >> shift)),
            .real = wrap_halfword(newest.real - (real >> shift)),
        };
        imaginary += newest.imaginary - oldest.imaginary;
        real += newest.real - oldest.real;
    }
}

#endif

static void subtract_mean(const Fp2DssIq16 *restrict row, size_t stride, Fp2DssIq16 mean,
                          Fp2DssIq16 *restrict chirps) {
    for (size_t i = 0; i < FP2_DSS_ACTIVE_LOOPS; ++i) {
        const Fp2DssIq16 sample = gather_lanes(row[i * stride]);
        chirps[i] = (Fp2DssIq16){
            .imaginary = subtract_saturated(sample.imaginary, mean.imaginary),
            .real = subtract_saturated(sample.real, mean.real),
        };
    }
}

static CUBE_SHARED Fp2DssIq16 sample_mean(const Fp2DssIq16 *restrict row, size_t stride,
                                         int32_t rounding, unsigned shift) {
    int32_t imaginary = rounding;
    int32_t real = rounding;
    const size_t count = (size_t)1 << shift;
#if defined(__TI_COMPILER_VERSION__)
    _nassert(shift == 3 || shift == 6);
#pragma MUST_ITERATE(8, 64, 8)
#pragma UNROLL(2)
#endif
    for (size_t i = 0; i < count; ++i) {
        const Fp2DssIq16 sample = gather_lanes(row[i * stride]);
        imaginary += sample.imaginary;
        real += sample.real;
    }
    return (Fp2DssIq16){(int16_t)(imaginary >> shift), (int16_t)(real >> shift)};
}

static CUBE_SHARED Fp2DssIq16 *history_range(const Fp2DssClutterHistory *history,
                                            unsigned range, unsigned antennas) {
    const unsigned bank = range >= history->split_range;
    const size_t row = bank ? range - history->split_range : range;
    return history->planes[bank] + row * antennas * FP2_DSS_CLUTTER_FRAMES;
}

static inline Fp2DssIq16 history_mean(const Fp2DssClutterHistory *history, size_t bin) {
    int32_t imaginary = 0;
    int32_t real = 0;
    for (size_t frame = 0; frame < FP2_DSS_CLUTTER_FRAMES; ++frame) {
        const Fp2DssIq16 mean = history->planes[frame][bin];
        imaginary += mean.imaginary;
        real += mean.real;
    }
    return (Fp2DssIq16){(int16_t)(imaginary >> 3), (int16_t)(real >> 3)};
}

bool fp2_dss_clutter_init(Fp2DssClutterHistory *history, const Fp2DssRadarCube *cube,
                          Fp2DssIq16 *const planes[FP2_DSS_CLUTTER_FRAMES], size_t plane_capacity) {
    if (!history || !planes || !valid_cube(cube) || cube->loop_count < FP2_DSS_ACTIVE_LOOPS) {
        return false;
    }
    const size_t bins = (size_t)cube->antenna_count * cube->range_count;
    if (plane_capacity < bins) {
        return false;
    }
    for (size_t frame = 0; frame < FP2_DSS_CLUTTER_FRAMES; ++frame) {
        if (!planes[frame]) {
            return false;
        }
    }
    history->plane_samples = bins;
    history->oldest = 0;
    history->layout = FP2_DSS_HISTORY_PLANES;
    history->split_range = 0;
    for (size_t frame = 0; frame < FP2_DSS_CLUTTER_FRAMES; ++frame) {
        history->planes[frame] = planes[frame];
        for (size_t bin = 0; bin < bins; ++bin) {
#if defined(__TI_COMPILER_VERSION__)
            _mem4(planes[frame] + bin) = 0;
#else
            planes[frame][bin] = (Fp2DssIq16){0};
#endif
        }
    }
    return true;
}

#if CUBE_TILED
// A tile's input spans 3 KB and its four contiguous output streams span 1 KB.
// Keep means in registers and do not interleave scattered history-plane reads.
static CUBE_SHARED void subtract_four(const Fp2DssIq16 *restrict input, size_t stride,
                           const Fp2DssIq16 *restrict means, Fp2DssIq16 *restrict chirps) {
#if defined(__TI_COMPILER_VERSION__)
    _nassert(((uintptr_t)input & 7) == 0 && ((uintptr_t)chirps & 3) == 0 && !(stride & 1));
    const unsigned m0 = _amem4_const(means), m1 = _amem4_const(means + 1);
    const unsigned m2 = _amem4_const(means + 2), m3 = _amem4_const(means + 3);
#endif
    Fp2DssIq16 *restrict out0 = chirps;
    Fp2DssIq16 *restrict out1 = chirps + FP2_DSS_ACTIVE_LOOPS;
    Fp2DssIq16 *restrict out2 = chirps + 2 * FP2_DSS_ACTIVE_LOOPS;
    Fp2DssIq16 *restrict out3 = chirps + 3 * FP2_DSS_ACTIVE_LOOPS;
    for (unsigned loop = 0; loop < FP2_DSS_ACTIVE_LOOPS; ++loop) {
        const Fp2DssIq16 *row = input + loop * stride;
#if defined(__TI_COMPILER_VERSION__)
        const long long a = _amem8_const(row), b = _amem8_const(row + 2);
        _amem4(out0 + loop) = _ssub2(_rotl(_loll(a), 16), m0);
        _amem4(out1 + loop) = _ssub2(_rotl(_hill(a), 16), m1);
        _amem4(out2 + loop) = _ssub2(_rotl(_loll(b), 16), m2);
        _amem4(out3 + loop) = _ssub2(_rotl(_hill(b), 16), m3);
#else
        Fp2DssIq16 *out[4] = {out0 + loop, out1 + loop, out2 + loop, out3 + loop};
        for (unsigned antenna = 0; antenna < 4; ++antenna) {
            const Fp2DssIq16 sample = gather_lanes(row[antenna]);
            *out[antenna] = (Fp2DssIq16){
                subtract_saturated(sample.imaginary, means[antenna].imaginary),
                subtract_saturated(sample.real, means[antenna].real),
            };
        }
#endif
    }
}

#endif

bool fp2_dss_cube_condition_range(const Fp2DssRadarCube *cube, uint16_t range,
                                  Fp2DssClutterMode mode, const Fp2DssClutterHistory *history,
                                  Fp2DssIq16 *restrict chirps, size_t capacity) {
    const unsigned shift = mode == FP2_DSS_CLUTTER_PREVIOUS_TWO ? 1 : 3;
    const bool trailing = mode == FP2_DSS_CLUTTER_PREVIOUS_TWO ||
                          mode == FP2_DSS_CLUTTER_PREVIOUS_EIGHT;
    const size_t required_loops = FP2_DSS_ACTIVE_LOOPS + (trailing ? 1u << shift : 0);
    if (!valid_cube(cube) || range >= cube->range_count || cube->loop_count < required_loops ||
        chirps == NULL || capacity < (size_t)cube->antenna_count * FP2_DSS_ACTIVE_LOOPS ||
        (unsigned)mode > FP2_DSS_CLUTTER_FRAME_HISTORY) {
        return false;
    }
    if (mode == FP2_DSS_CLUTTER_RETAIN_OUTPUT) {
        return true;
    }
    const size_t stride = loop_stride(cube);
    const bool use_history = mode == FP2_DSS_CLUTTER_FRAME_HISTORY;
    if (use_history && (!history || history->plane_samples != (size_t)cube->antenna_count * cube->range_count)) {
        return false;
    }
    const Fp2DssIq16 *range_start = cube->bins + range_offset(cube, range, 0);
    const size_t antenna_step = cube->layout == FP2_DSS_CUBE_RANGE_MAJOR ? 1 : cube->range_count;
    if (trailing) {
#if CUBE_TILED
        for (unsigned antenna = 0; antenna < cube->antenna_count; antenna += 2) {
            subtract_trailing_pair(range_start + antenna * antenna_step,
                                   range_start + (antenna + 1) * antenna_step, stride, shift,
                                   chirps + antenna * FP2_DSS_ACTIVE_LOOPS);
        }
#else
        for (unsigned antenna = 0; antenna < cube->antenna_count; ++antenna) {
            subtract_trailing_mean(range_start + antenna * antenna_step, stride, shift,
                                   chirps + antenna * FP2_DSS_ACTIVE_LOOPS);
        }
#endif
        return true;
    }
#if CUBE_TILED
    {
        Fp2DssIq16 means[FP2_RADAR_ANTENNAS] __attribute__((aligned(8)));
        const bool banked = use_history && history->layout == FP2_DSS_HISTORY_RANGE_BANKS;
        const Fp2DssIq16 *mean_start = banked ? history_range(history, range, cube->antenna_count) : range_start;
        const size_t mean_step = banked ? FP2_DSS_CLUTTER_FRAMES : antenna_step;
        const size_t mean_stride = banked ? 1 : stride;
        const unsigned mean_shift = banked ? 3 : 6;
        for (unsigned antenna = 0; antenna < cube->antenna_count; ++antenna) {
            const size_t bin = antenna * cube->range_count + range;
            means[antenna] = use_history && !banked ? history_mean(history, bin) :
                sample_mean(mean_start + antenna * mean_step, mean_stride,
                            banked ? 0 : FP2_DSS_ACTIVE_LOOPS / 2, mean_shift);
            // sample_mean swaps FFT lanes; stored history already has gather order.
            if (banked) means[antenna] = gather_lanes(means[antenna]);
        }
        unsigned antenna = 0;
        for (; cube->layout == FP2_DSS_CUBE_RANGE_MAJOR && antenna + 4 <= cube->antenna_count &&
               (((uintptr_t)range_start & 7) | ((uintptr_t)chirps & 3)) == 0; antenna += 4) {
            subtract_four(range_start + antenna, stride,
                          means + antenna, chirps + antenna * FP2_DSS_ACTIVE_LOOPS);
        }
        for (; antenna < cube->antenna_count; ++antenna) {
            subtract_mean(range_start + antenna * antenna_step, stride,
                          means[antenna], chirps + antenna * FP2_DSS_ACTIVE_LOOPS);
        }
        return true;
    }
#else
    const bool banked = use_history && history->layout == FP2_DSS_HISTORY_RANGE_BANKS;
    const Fp2DssIq16 *mean_start = banked ? history_range(history, range, cube->antenna_count) : range_start;
    for (size_t antenna = 0; antenna < cube->antenna_count; ++antenna) {
        const size_t bin = antenna * cube->range_count + range;
        const Fp2DssIq16 *restrict row = range_start + antenna * antenna_step;
        const Fp2DssIq16 mean = banked ? gather_lanes(sample_mean(mean_start + antenna * FP2_DSS_CLUTTER_FRAMES, 1, 0, 3)) :
            use_history ? history_mean(history, bin) : sample_mean(row, stride, FP2_DSS_ACTIVE_LOOPS / 2, 6);
        subtract_mean(row, stride, mean, chirps);
        chirps += FP2_DSS_ACTIVE_LOOPS;
    }
    return true;
#endif
}

bool fp2_dss_clutter_commit(Fp2DssClutterHistory *history, const Fp2DssRadarCube *cube) {
    if (!history || !valid_cube(cube) || cube->loop_count < FP2_DSS_ACTIVE_LOOPS) {
        return false;
    }
    const size_t stride = (size_t)cube->antenna_count * cube->range_count;
    if (history->plane_samples != stride || history->oldest >= FP2_DSS_CLUTTER_FRAMES) {
        return false;
    }
    const bool banked = history->layout == FP2_DSS_HISTORY_RANGE_BANKS;
    Fp2DssIq16 *restrict plane = history->planes[history->oldest];
    // One scalar accumulator pair per antenna avoids repeatedly spilling 24 sums.
    // All antennas of a range share a 3 KB input footprint, retained in L1D.
    const size_t step = loop_stride(cube);
    const bool range_major = cube->layout == FP2_DSS_CUBE_RANGE_MAJOR;
    const size_t antenna_step = range_major ? 1 : cube->range_count;
    const size_t range_step = range_major ? (size_t)cube->loop_count * cube->antenna_count : 1;
    for (size_t range = 0; range < cube->range_count; ++range) {
        Fp2DssIq16 *output = banked ? history_range(history, range, cube->antenna_count) + history->oldest : plane + range;
        const size_t output_step = banked ? FP2_DSS_CLUTTER_FRAMES : cube->range_count;
        for (size_t antenna = 0; antenna < cube->antenna_count; ++antenna) {
            output[antenna * output_step] =
                sample_mean(cube->bins + range * range_step + antenna * antenna_step, step, 0, 6);
        }
    }
    history->oldest = (history->oldest + 1) % FP2_DSS_CLUTTER_FRAMES;
    return true;
}
