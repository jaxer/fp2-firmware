#ifndef FP2_DSS_ANGLE_IMPLEMENTATION
#error "Private Capon implementation: compile dss_angle.c instead"
#endif

typedef struct {
    int32_t imaginary;
    int32_t real;
} ComplexProduct;

#if !defined(__TI_COMPILER_VERSION__)
static inline ComplexProduct multiply_conjugated(Fp2DssIq16 left, Fp2DssIq16 right) {
    const int32_t imaginary = right.imaginary == INT16_MIN ? INT16_MAX : -right.imaginary;
    return (ComplexProduct){
        .imaginary = left.real * imaginary + left.imaginary * right.real,
        .real = left.real * right.real - left.imaginary * imaginary,
    };
}
#endif

static inline ComplexProduct sample_product(const Fp2DssIq16 *left, const Fp2DssIq16 *right) {
#if defined(__TI_COMPILER_VERSION__)
    // Load each IQ pair once. Conjugation saturates -INT16_MIN.
    const unsigned a = _mem4_const(left);
    const unsigned b = _mem4_const(right);
    const unsigned conjugate = _packhl2(b, _ssub2(0, b));
    // CMPY saturates only if all four input halfwords are INT16_MIN. The
    // conjugated imaginary halfword cannot be INT16_MIN, so this is exact.
    const long long product = _cmpy(a, conjugate);
    return (ComplexProduct){.imaginary = (int32_t)_loll(product), .real = (int32_t)_hill(product)};
#else
    return multiply_conjugated(*left, *right);
#endif
}

static inline float sum_products(int32_t first, int32_t second) {
    // The packed DSP loop adds each pair modulo 2^32 before INTSP.
    const uint32_t bits = (uint32_t)first + (uint32_t)second;
#if defined(__TI_COMPILER_VERSION__)
    // TI's unsigned-to-signed conversion preserves the low 32 bits.
    return (float)(int32_t)bits;
#else
    const int32_t sum = bits <= INT32_MAX ? (int32_t)bits : -1 - (int32_t)(UINT32_MAX - bits);
    return (float)sum;
#endif
}

static float diagonal_power(const Fp2DssIq16 *samples, uint16_t chirp_count) {
#if defined(__TI_COMPILER_VERSION__)
    // TI aligns automatic arrays to eight bytes. Direct zero stores avoid
    // a separate four-float initializer in nearly-full L2.
    float pairs[4] __attribute__((aligned(8)));
    _amemd8(pairs) = 0.0;
    _amemd8(pairs + 2) = 0.0;
#else
    float pairs[4] = {0};
#endif
    for (size_t chirp = 0; chirp < chirp_count; chirp += 8) {
        for (size_t pair = 0; pair < 4; ++pair) {
            const Fp2DssIq16 *first = samples + chirp + 2 * pair;
            const Fp2DssIq16 *second = first + 1;
            pairs[pair] += sum_products(sample_product(first, first).real,
                                        sample_product(second, second).real);
        }
    }
    return ((pairs[2] + pairs[0]) + pairs[1]) + pairs[3];
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(cross_covariance)
#endif
static inline Fp2DssComplexImRe cross_covariance(const Fp2DssIq16 *left, const Fp2DssIq16 *right,
                                         uint16_t chirp_count, float scale) {
    float real0 = 0.0f, real1 = 0.0f, imaginary0 = 0.0f, imaginary1 = 0.0f;
    // Two pairs per iteration, one per lane; the accumulation order fixes the rounding.
    for (size_t chirp = 0; chirp < chirp_count; chirp += 4) {
        const ComplexProduct a = sample_product(left + chirp, right + chirp);
        const ComplexProduct b = sample_product(left + chirp + 1, right + chirp + 1);
        const ComplexProduct c = sample_product(left + chirp + 2, right + chirp + 2);
        const ComplexProduct d = sample_product(left + chirp + 3, right + chirp + 3);
        real0 += sum_products(a.real, b.real);
        imaginary0 += sum_products(a.imaginary, b.imaginary);
        real1 += sum_products(c.real, d.real);
        imaginary1 += sum_products(c.imaginary, d.imaginary);
    }
    return (Fp2DssComplexImRe){
        .imaginary = (imaginary1 + imaginary0) * scale,
        .real = (real0 + real1) * scale,
    };
}

bool fp2_dss_estimate_covariance(const Fp2DssIq16 *restrict samples, const uint8_t *restrict antenna_order,
                                 const int8_t *restrict groups, uint8_t antenna_count,
                                 uint16_t chirp_count, Fp2DssComplexImRe *restrict matrix) {
    if (chirp_count != 48 && (chirp_count < 8 || (chirp_count & (chirp_count - 1)) != 0)) {
        return false;
    }
    const float scale = refined_reciprocal((float)chirp_count);
    for (size_t row = 0; row < antenna_count; ++row) {
        const Fp2DssIq16 *first = samples + (size_t)antenna_order[row] * chirp_count;
        matrix[row * antenna_count + row] = (Fp2DssComplexImRe){
            .real = diagonal_power(first, chirp_count) * scale,
        };
        for (size_t column = row + 1; column < antenna_count; ++column) {
            Fp2DssComplexImRe lower = {0};
            if (groups == NULL || groups[row] == groups[column]) {
                const Fp2DssIq16 *second = samples + (size_t)antenna_order[column] * chirp_count;
                lower = cross_covariance(first, second, chirp_count, scale);
            }
            matrix[column * antenna_count + row] = lower;
            matrix[row * antenna_count + column] = (Fp2DssComplexImRe){
                .imaginary = -lower.imaginary,
                .real = lower.real,
            };
        }
    }
    return true;
}
