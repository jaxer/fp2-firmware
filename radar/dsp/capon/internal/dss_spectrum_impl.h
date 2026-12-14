#ifndef FP2_DSS_ANGLE_IMPLEMENTATION
#error "Private Capon implementation: compile dss_angle.c instead"
#endif

// Maintenance contract: compiled only through dss_angle.c in definition order.
// Keep the scalar fine-direction kernel separate from the batched coarse scan:
// their inlining/setup/register-pressure constraints differ on C674x. Preserve
// FUNC_* and loop pragmas with their functions; a new object/helper boundary
// needs a separate scheduling/budget review, not just a host speed comparison.
// Ordered power adds half_trace after six terms, finishes the other 60, then
// doubles before reciprocal refinement. Reassociation/FMA, a different diagonal
// reduction or removing the exceptional-value path changes rounded results.
// Lag folding is a coarse-manifold property, not a general fine-steering rule.

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(spectrum_term)
#endif
static inline float spectrum_term(Fp2DssComplexImRe coefficient, Fp2DssComplexImRe left,
                            Fp2DssComplexImRe right) {
    const float real = coefficient.imaginary * left.imaginary + coefficient.real * left.real;
    const float imaginary = coefficient.imaginary * left.real - coefficient.real * left.imaginary;
    return real * right.real - imaginary * right.imaginary;
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(covariance_half_trace, "--opt_for_speed=0")
#endif
static float covariance_half_trace(const Fp2DssComplexImRe *packed) {
    const size_t count = FP2_DSS_HEATMAP_ANTENNAS;
#if defined(__TI_COMPILER_VERSION__)
    // TI aligns automatic arrays to eight bytes. Direct zero stores avoid
    // a separate four-float initializer in nearly-full L2.
    float diagonal_lanes[4] __attribute__((aligned(8)));
    _amemd8(diagonal_lanes) = 0.0;
    _amemd8(diagonal_lanes + 2) = 0.0;
#else
    float diagonal_lanes[4] = {0};
#endif
    const Fp2DssComplexImRe *diagonal = packed;
    for (size_t row = 0; row < count; ++row) {
        diagonal_lanes[row % 4] += diagonal->real;
        diagonal += count - row;
    }
    return (((diagonal_lanes[0] + diagonal_lanes[1]) +
             diagonal_lanes[2]) + diagonal_lanes[3]) * 0.5f;
}

static float sleep_covariance_half_trace(const Fp2DssComplexImRe *packed) {
    float sum = 0.0f;
    for (size_t row = 0; row < FP2_DSS_HEATMAP_ANTENNAS; ++row) {
        sum += packed->real;
        packed += FP2_DSS_HEATMAP_ANTENNAS - row;
    }
    return sum * 0.5f;
}

// Load the packed index (7 bits) and both antennas (4 bits each) together.
// A second byte-table lookup raises the fine-angle loop from ii=12 to 13.
static const uint16_t angle_terms[66] = {
    0x0801, 0x1002, 0x1803, 0x2004, 0x2805, 0x3006, 0x3807, 0x4008,
    0x4809, 0x500a, 0x580b, 0x108d, 0x188e, 0x208f, 0x2890, 0x3091,
    0x3892, 0x4093, 0x4894, 0x5095, 0x5896, 0x1918, 0x2119, 0x291a,
    0x311b, 0x391c, 0x411d, 0x491e, 0x511f, 0x5920, 0x21a2, 0x29a3,
    0x31a4, 0x39a5, 0x41a6, 0x49a7, 0x51a8, 0x59a9, 0x2a2b, 0x322c,
    0x3a2d, 0x422e, 0x4a2f, 0x5230, 0x5a31, 0x32b3, 0x3ab4, 0x42b5,
    0x4ab6, 0x52b7, 0x5ab8, 0x3b3a, 0x433b, 0x4b3c, 0x533d, 0x5b3e,
    0x43c0, 0x4bc1, 0x53c2, 0x5bc3, 0x4c45, 0x5446, 0x5c47, 0x54c9,
    0x5cca, 0x5d4c,
};

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_CANNOT_INLINE(angle_power)
#pragma FUNCTION_OPTIONS(angle_power, "--opt_for_speed=0")
#endif
static float angle_power(const Fp2DssComplexImRe *restrict packed,
                         const Fp2DssComplexImRe *restrict steering,
                         float half_trace, bool inverted) {
    float sum = spectrum_term(packed[1], steering[0], steering[1]);
    for (size_t column = 2; column <= 6; ++column) {
        sum += spectrum_term(packed[column], steering[0], steering[column]);
    }
    sum += half_trace;
#if defined(__TI_COMPILER_VERSION__)
#pragma MUST_ITERATE(60, 60, 60)
#pragma UNROLL(1)
#endif
    for (unsigned i = 0; i < 60; ++i) {
        const unsigned indices = angle_terms[i + 6];
        const unsigned entry = indices & 127;
        const unsigned left = (indices >> 7) & 15;
        const unsigned right = indices >> 11;
#if defined(__TI_COMPILER_VERSION__)
        // Unaligned packed loads preserve support for ordinary complex arrays.
        const double coefficient = _memd8_const(packed + entry);
        const double a = _memd8_const(steering + left);
        const double b = _memd8_const(steering + right);
        const float real = _lof(coefficient) * _lof(a) + _hif(coefficient) * _hif(a);
        const float imaginary = _lof(coefficient) * _hif(a) - _hif(coefficient) * _lof(a);
        const float term = real * _hif(b) - imaginary * _lof(b);
#else
        const float term = spectrum_term(packed[entry], steering[left], steering[right]);
#endif
        sum += term;
    }
    const float quadratic = sum + sum;
    return inverted ? refined_reciprocal(quadratic) : quadratic;
}

#if defined(__TI_COMPILER_VERSION__) || !defined(__TMS320C6X__)
#if !defined(__TI_COMPILER_VERSION__)
static inline unsigned exceptional_complex(Fp2DssComplexImRe value) {
    union { float value; uint32_t bits; } real = {.value = value.real};
    union { float value; uint32_t bits; } imaginary = {.value = value.imaginary};
    return ((real.bits & 0x7f800000u) == 0x7f800000u) |
           ((imaginary.bits & 0x7f800000u) == 0x7f800000u);
}

#endif

// Keep exceptional inputs on the scalar path: compilers may choose different
// NaN payloads when scheduling independent products together.
static bool finite_complex(const Fp2DssComplexImRe *values, unsigned count) {
#if defined(__TI_COMPILER_VERSION__)
    // Steering (48), packed (78), and full-matrix (144) scan lengths are even.
    _nassert((count & 1u) == 0);
    unsigned even = 0, odd = 0;
#pragma UNROLL(1)
    for (unsigned i = 0; i < count; i += 2) {
        const unsigned a = _packh2(_ftoi(values[i].real), _ftoi(values[i].imaginary)) & 0x7f807f80u;
        const unsigned b = _packh2(_ftoi(values[i + 1].real), _ftoi(values[i + 1].imaginary)) & 0x7f807f80u;
        even = _max2(even, a);
        odd = _max2(odd, b);
    }
    return _cmpeq2(_max2(even, odd), 0x7f807f80u) == 0;
#else
    unsigned exceptional = 0;
    for (unsigned i = 0; i < count; ++i) {
        exceptional |= exceptional_complex(values[i]);
    }
    return exceptional == 0;
#endif
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_CANNOT_INLINE(finish_angle_power)
#pragma FUNCTION_OPTIONS(finish_angle_power, "--opt_for_speed=2")
#endif
// Read-only views may alias. Keeping the second quadratic load separate lets
// cl6x reload it near the second refinement instead of occupying .M with MVD.
static float finish_angle_power(const float *restrict sums, const float *restrict repeated, unsigned count, bool inverted,
                                 size_t stride, float *restrict output) {
    float peak = 0.0f;
    if (inverted) {
#if defined(__TI_COMPILER_VERSION__)
#pragma MUST_ITERATE(4, 203, 1)
#pragma UNROLL(1)
#endif
        for (unsigned angle = 0; angle < count; ++angle, ++sums, ++repeated, output += stride) {
            const float quadratic = *sums;
            float estimate = reciprocal_estimate(quadratic);
            estimate *= 2.0f - estimate * quadratic;
            const float value = estimate * (2.0f - estimate * *repeated);
            *output = value;
            if (value > peak) {
                peak = value;
            }
        }
    } else {
#if defined(__TI_COMPILER_VERSION__)
#pragma MUST_ITERATE(4, 203, 1)
#pragma UNROLL(1)
#endif
        for (unsigned angle = 0; angle < count; ++angle, ++sums, output += stride) {
            const float value = *sums;
            *output = value;
            if (value > peak) {
                peak = value;
            }
        }
    }
    return peak;
}

// Four independent ordered sums share each covariance load and index decode.
// This overlaps angles without reassociating any angle's float additions.
#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_CANNOT_INLINE(angle_power_four)
#pragma FUNCTION_OPTIONS(angle_power_four, "--opt_for_speed=0")
#endif
static void angle_power_four(const Fp2DssComplexImRe *restrict packed,
                             const Fp2DssComplexImRe *restrict steering,
                             float half_trace, bool inverted, bool finite_packed,
                             float *restrict power) {
    if (!finite_packed || !finite_complex(steering, 48)) {
        for (unsigned i = 0; i < 4; ++i) {
            power[i] = angle_power(packed, steering + i * 12, half_trace, inverted);
        }
        return;
    }
    const Fp2DssComplexImRe *s0 = steering;
    const Fp2DssComplexImRe *s1 = steering + 12;
    const Fp2DssComplexImRe *s2 = steering + 24;
    const Fp2DssComplexImRe *s3 = steering + 36;
    float a = spectrum_term(packed[1], s0[0], s0[1]);
    float b = spectrum_term(packed[1], s1[0], s1[1]);
    float c = spectrum_term(packed[1], s2[0], s2[1]);
    float d = spectrum_term(packed[1], s3[0], s3[1]);
    for (unsigned column = 2; column <= 6; ++column) {
        a += spectrum_term(packed[column], s0[0], s0[column]);
        b += spectrum_term(packed[column], s1[0], s1[column]);
        c += spectrum_term(packed[column], s2[0], s2[column]);
        d += spectrum_term(packed[column], s3[0], s3[column]);
    }
    a += half_trace;
    b += half_trace;
    c += half_trace;
    d += half_trace;
#if defined(__TI_COMPILER_VERSION__)
#pragma MUST_ITERATE(60, 60, 60)
#pragma UNROLL(1)
#endif
    for (unsigned i = 0; i < 60; ++i) {
        const unsigned indices = angle_terms[i + 6];
        const unsigned entry = indices & 127;
        const unsigned left = (indices >> 7) & 15;
        const unsigned right = indices >> 11;
        const Fp2DssComplexImRe coefficient = packed[entry];
        a += spectrum_term(coefficient, s0[left], s0[right]);
        b += spectrum_term(coefficient, s1[left], s1[right]);
        c += spectrum_term(coefficient, s2[left], s2[right]);
        d += spectrum_term(coefficient, s3[left], s3[right]);
    }
    const float sums[4] = {a + a, b + b, c + c, d + d};
    finish_angle_power(sums, sums, 4, inverted, 1, power);
}

#if !FP2_DSS_CAPON_LAGS
#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(load_steering)
#endif
static inline Fp2DssComplexImRe load_steering(const Fp2DssComplexImRe *value) {
#if defined(__TI_COMPILER_VERSION__)
    const double pair = _amemd8_const(value);
    return (Fp2DssComplexImRe){.real = _hif(pair), .imaginary = _lof(pair)};
#else
    return *value;
#endif
}

// Eleven six-term passes would have C prologs/epilogs that exceed L2.
// Twenty-two three-term passes fit the loop buffer without reordering sums.
#if defined(__TI_COMPILER_VERSION__)
// One call site: avoid saving/restoring registers on every coarse pass.
#pragma FUNC_ALWAYS_INLINE(angle_power_three)
#pragma FUNCTION_OPTIONS(angle_power_three, "--opt_for_speed=2")
#endif
static void angle_power_three(const Fp2DssComplexImRe *restrict packed,
                                const Fp2DssComplexImRe *restrict steering,
                                const uint16_t *restrict terms, unsigned angle_count,
                                bool first, bool trace, float half_trace,
                                float *restrict power, unsigned *restrict exceptional) {
    const unsigned indices0 = terms[0];
    const Fp2DssComplexImRe c0 = load_steering(packed + (indices0 & 127));
    const unsigned l0 = (indices0 >> 7) & 15, r0 = indices0 >> 11;
    const unsigned indices1 = terms[1];
    const Fp2DssComplexImRe c1 = load_steering(packed + (indices1 & 127));
    const unsigned l1 = (indices1 >> 7) & 15, r1 = indices1 >> 11;
    const unsigned indices2 = terms[2];
    const Fp2DssComplexImRe c2 = load_steering(packed + (indices2 & 127));
    const unsigned l2 = (indices2 >> 7) & 15, r2 = indices2 >> 11;
    unsigned flags = 0;
    // These three operand positions cover all twelve antennas across the 66
    // terms. Check bits in spare integer slots, then discard partials on NaNs.
#if defined(__TI_COMPILER_VERSION__)
#pragma MUST_ITERATE(8, 203, 1)
#pragma UNROLL(1)
#endif
    for (unsigned angle = 0; angle < angle_count; ++angle, steering += 12, ++power) {
        const Fp2DssComplexImRe a0 = load_steering(steering + l0), b0 = load_steering(steering + r0);
        const Fp2DssComplexImRe a1 = load_steering(steering + l1), b1 = load_steering(steering + r1);
        const Fp2DssComplexImRe a2 = load_steering(steering + l2), b2 = load_steering(steering + r2);
        float sum = spectrum_term(c0, a0, b0);
        if (!first) {
            sum = *power + sum;
        }
        sum += spectrum_term(c1, a1, b1);
        sum += spectrum_term(c2, a2, b2);
        if (trace) {
            sum += half_trace;
        }
        *power = sum;
#if defined(__TI_COMPILER_VERSION__)
        flags = _max2(flags, _packh2(_ftoi(a0.real), _ftoi(a0.imaginary)) & 0x7f807f80u);
#else
        flags |= exceptional_complex(a0);
#endif
#if defined(__TI_COMPILER_VERSION__)
        flags = _max2(flags, _packh2(_ftoi(b1.real), _ftoi(b1.imaginary)) & 0x7f807f80u);
#else
        flags |= exceptional_complex(b1);
#endif
#if defined(__TI_COMPILER_VERSION__)
        flags = _max2(flags, _packh2(_ftoi(b2.real), _ftoi(b2.imaginary)) & 0x7f807f80u);
#else
        flags |= exceptional_complex(b2);
#endif
    }
#if defined(__TI_COMPILER_VERSION__)
    *exceptional |= _cmpeq2(flags, 0x7f807f80u);
#else
    *exceptional |= flags;
#endif
}

#endif // !FP2_DSS_CAPON_LAGS
#endif

#if FP2_DSS_CAPON_LAGS && (defined(__TI_COMPILER_VERSION__) || !defined(__TMS320C6X__))
// Packed index, left, right, and conjugate flag, grouped by |x_right-x_left|.
// x = {-2,-2,-3,-3,0,0,-1,-1,-2,-2,-3,-3}; counts = {14,28,16,8}.
// Folding negative lags by conjugation uses Re(z) = Re(conj(z)); it does not
// assume a centrosymmetric aperture or a symmetric angle grid.
static const uint16_t lag_terms[66] = {
    0x0801, 0x4008, 0x4809, 0x4093, 0x4894, 0x1918, 0x511f, 0x5920,
    0x51a8, 0x59a9, 0x2a2b, 0x3b3a, 0x4c45, 0x5d4c,
    0x9002, 0x9803, 0x3006, 0x3807, 0xd00a, 0xd80b, 0x908d, 0x988e,
    0x3091, 0x3892, 0xd095, 0xd896, 0x411d, 0x491e, 0x41a6, 0x49a7,
    0xb22c, 0xba2d, 0xb2b3, 0xbab4, 0xc33b, 0xcb3c, 0xc3c0, 0xcbc1,
    0xd446, 0xdc47, 0xd4c9, 0xdcca,
    0x2004, 0x2805, 0x208f, 0x2890, 0x311b, 0x391c, 0x31a4, 0x39a5,
    0xc22e, 0xca2f, 0xc2b5, 0xcab6, 0xd33d, 0xdb3e, 0xd3c2, 0xdbc3,
    0x2119, 0x291a, 0x21a2, 0x29a3, 0xd230, 0xda31, 0xd2b7, 0xdab8,
};

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_CANNOT_INLINE(lag_coefficients)
#pragma FUNCTION_OPTIONS(lag_coefficients, "--opt_for_speed=2")
#endif
static float lag_coefficients(const Fp2DssComplexImRe *restrict packed,
                              const Fp2DssComplexImRe *restrict anchor,
                              Fp2DssComplexImRe *restrict folded) {
    unsigned begin = 0;
    float magnitude = 0.0f;
    for (unsigned lag = 0; lag < 4; ++lag) {
        const unsigned end = lag == 0 ? 14 : lag == 1 ? 42 : lag == 2 ? 58 : 66;
        float real = 0.0f, imaginary = 0.0f;
#if defined(__TI_COMPILER_VERSION__)
#pragma MUST_ITERATE(8, 28, 2)
#pragma UNROLL(1)
#endif
        for (unsigned term = begin; term < end; ++term) {
            const unsigned indices = lag_terms[term];
            const Fp2DssComplexImRe c = packed[indices & 127];
            const Fp2DssComplexImRe a = anchor[(indices >> 7) & 15];
            const Fp2DssComplexImRe b = anchor[(indices >> 11) & 15];
            // c * conj(a) * b: the real part is exactly spectrum_term's
            // expression tree before the cross-pair sums are regrouped.
            const float r = c.imaginary * a.imaginary + c.real * a.real;
            const float i = c.imaginary * a.real - c.real * a.imaginary;
            const float pair_real = r * b.real - i * b.imaginary;
            const float pair_imaginary = r * b.imaginary + i * b.real;
            magnitude += fp2_dss_absolute(pair_real) + fp2_dss_absolute(pair_imaginary);
            real += pair_real;
            imaginary += (indices & 0x8000u) ? -pair_imaginary : pair_imaginary;
        }
        folded[lag] = (Fp2DssComplexImRe){imaginary, real};
        begin = end;
    }
    return magnitude;
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_CANNOT_INLINE(lag_angle_power)
#pragma FUNCTION_OPTIONS(lag_angle_power, "--opt_for_speed=0")
#endif
static bool lag_angle_power(const Fp2DssComplexImRe *restrict packed,
                              const Fp2DssComplexImRe *restrict steering,
                              float half_trace, float *restrict sums) {
    // Use a near-broadside row as the calibration/elevation anchor. Antenna 6
    // is at x=-1. Its ratio to the anchor gives exp(+j*pi*(u-u_anchor)) on
    // this actual, asymmetric grid, without a new trigonometric table.
    const Fp2DssComplexImRe *anchor = steering + 101 * 12;
    const Fp2DssComplexImRe ref = anchor[6];
    const float norm = ref.real * ref.real + ref.imaginary * ref.imaginary;
    if (!(norm > 0x1p-32f && norm < 0x1p32f) || !finite_complex(anchor, 12)) {
        return false;
    }
    const float scale = refined_reciprocal(norm);
    const float rr = ref.real * scale, ri = ref.imaginary * scale;
    Fp2DssComplexImRe folded[4];
    const float magnitude = fp2_dss_absolute(half_trace) + lag_coefficients(packed, anchor, folded);
    const float base = half_trace + folded[0].real;
    // Guard cancellation-sensitive nulls. The manifold residual and float
    // regrouping are small in absolute units, but reciprocal magnifies them.
    const float floor = magnitude * 0x1p-12f;
    // Separate phase normalization keeps the polynomial's dependency depth
    // within the 48-cycle SPLOOP buffer at --opt_for_speed=0. The fused loop
    // needs expanded prologs/epilogs and exceeds the available L2 code budget.
    Fp2DssComplexImRe phase[FP2_DSS_AZIMUTH_BINS];
#if defined(__TI_COMPILER_VERSION__)
#pragma MUST_ITERATE(203, 203, 203)
#pragma UNROLL(1)
#endif
    for (unsigned angle = 0; angle < FP2_DSS_AZIMUTH_BINS; ++angle) {
        const Fp2DssComplexImRe value = steering[angle * 12 + 6];
        phase[angle].real = value.real * rr + value.imaginary * ri;
        phase[angle].imaginary = value.real * ri - value.imaginary * rr;
    }
    unsigned unsafe = 0;
#if defined(__TI_COMPILER_VERSION__)
#pragma MUST_ITERATE(203, 203, 203)
#pragma UNROLL(1)
#endif
    for (unsigned angle = 0; angle < FP2_DSS_AZIMUTH_BINS; ++angle) {
        // h = conj(a_ref(theta)/a_ref(anchor)).
        const float hr = phase[angle].real, hi = phase[angle].imaginary;
        const float h2r = hr * hr - hi * hi;
        const float h2i = (hr + hr) * hi;
        const float h3r = h2r * hr - h2i * hi;
        const float h3i = h2r * hi + h2i * hr;
        float sum = base + (folded[1].real * hr - folded[1].imaginary * hi);
        sum += folded[2].real * h2r - folded[2].imaginary * h2i;
        sum += folded[3].real * h3r - folded[3].imaginary * h3i;
        sums[angle] = sum + sum;
        unsafe |= 1u ^ ((unsigned)(sum > floor) & (unsigned)(sum < 0x1p126f));
    }
    return unsafe == 0;
}
#endif

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(fp2_dss_range_angle_spectrum, "--opt_for_speed=2")
#endif
float fp2_dss_range_angle_spectrum(const Fp2DssComplexImRe *restrict packed,
                                  const Fp2DssComplexImRe *restrict steering, uint16_t angle_count,
                                  bool inverted, size_t range_stride, float *restrict range_bin) {
    if (angle_count == 0) {
        return 0.0f;
    }

#if defined(__TMS320C6X__) && !defined(__TI_COMPILER_VERSION__)
    const float half_trace = covariance_half_trace(packed);
    float peak = 0.0f;
    for (size_t angle = 0; angle < angle_count; ++angle, steering += FP2_DSS_HEATMAP_ANTENNAS) {
        const float power = angle_power(packed, steering, half_trace, inverted);
        range_bin[angle * range_stride] = power;
        if (power > peak) {
            peak = power;
        }
    }
    return peak;
#else
    const float half_trace = covariance_half_trace(packed);
#if FP2_DSS_CAPON_LAGS
    if (angle_count == FP2_DSS_AZIMUTH_BINS && finite_complex(packed, 78) &&
        finite_complex(steering, FP2_DSS_AZIMUTH_BINS * 12)) {
        float partial[FP2_DSS_AZIMUTH_BINS];
        if (lag_angle_power(packed, steering, half_trace, partial)) {
            return finish_angle_power(partial, partial, angle_count, inverted, range_stride, range_bin);
        }
    }
#else
    if (angle_count >= 8 && angle_count <= FP2_DSS_AZIMUTH_BINS &&
        (((uintptr_t)packed | (uintptr_t)steering) & 7u) == 0 && finite_complex(packed, 78)) {
        // Keep repeated passes contiguous in the existing 4-KiB stack rather
        // than rewriting a column of the large L3 heatmap on every pass.
        float partial[FP2_DSS_AZIMUTH_BINS];
        unsigned exceptional = 0;
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
        for (unsigned pass = 0; pass < 22; ++pass) {
            angle_power_three(packed, steering, angle_terms + 3 * pass, angle_count,
                              pass == 0, pass == 1, half_trace, partial, &exceptional);
        }
        if (!exceptional) {
#if defined(__TI_COMPILER_VERSION__)
#pragma MUST_ITERATE(8, 203, 1)
#pragma UNROLL(1)
#endif
            for (unsigned angle = 0; angle < angle_count; ++angle) {
                partial[angle] += partial[angle];
            }
            return finish_angle_power(partial, partial, angle_count, inverted, range_stride, range_bin);
        }
    }
#endif
    float peak = 0.0f;
    for (unsigned angle = 0; angle < angle_count; ++angle, steering += 12) {
        const float value = angle_power(packed, steering, half_trace, inverted);
        range_bin[(size_t)angle * range_stride] = value;
        if (value > peak) {
            peak = value;
        }
    }
    return peak;
#endif
}

float fp2_dss_four_antenna_spectrum(const Fp2DssComplexImRe packed[10],
                                   const Fp2DssComplexImRe *steering, const uint8_t antenna_order[4],
                                   uint16_t angle_count, bool inverted, size_t range_stride, float *range_bin) {
    const float half_trace = (((packed[0].real + packed[4].real) + packed[7].real) + packed[9].real) * 0.5f;
    float peak = 0.0f;
    for (size_t angle = 0; angle < angle_count; ++angle, steering += FP2_DSS_HEATMAP_ANTENNAS) {
        const Fp2DssComplexImRe first = steering[antenna_order[0]];
        const Fp2DssComplexImRe second = steering[antenna_order[1]];
        const Fp2DssComplexImRe third = steering[antenna_order[2]];
        const Fp2DssComplexImRe fourth = steering[antenna_order[3]];
        float sum = spectrum_term(packed[1], first, second);
        sum += spectrum_term(packed[2], first, third);
        sum += spectrum_term(packed[3], first, fourth);
        sum += spectrum_term(packed[5], second, third);
        sum += spectrum_term(packed[6], second, fourth);
        sum += spectrum_term(packed[8], third, fourth);
        const float quadratic = 2.0f * (half_trace + sum);
        const float power = inverted ? refined_reciprocal(quadratic) : quadratic;
        range_bin[angle * range_stride] = power;
        if (power > peak) {
            peak = power;
        }
    }
    return peak;
}
