#include "dss_sleep_spectrum.h"

void fp2_dss_sleep_spectrum_add(Fp2DssComplex *restrict sum, const Fp2DssComplex *restrict spectrum, size_t bins) {
    for (size_t bin = 0; bin < bins; ++bin) {
        sum[bin].real += spectrum[bin].real;
        sum[bin].imaginary += spectrum[bin].imaginary;
    }
}

void fp2_dss_sleep_spectrum_power(const Fp2DssComplex *restrict sum, float *restrict power, size_t bins) {
    const float scale = 0x1p-9f;
    for (size_t bin = 0; bin < bins; ++bin) {
        const float real = sum[bin].real;
        const float imaginary = sum[bin].imaginary;
        power[bin] = (real * real + imaginary * imaginary) * scale;
    }
}
