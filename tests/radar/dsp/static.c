/* Exercise the private in-place averaging kernel against an independent
   wide-accumulator reference; no deployed data or hardware is involved. */
#define FP2_DSS_STATIC_COHERENT_CHIRPS 8
#define FP2_DSS_STATIC_ELEVATION_GROUPS 1
#include "dss_frame.c"
#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

_Static_assert(offsetof(Fp2DssFrameScratch, doppler_power) ==
               offsetof(Fp2DssFrameScratch, beamformed), "reuse dead time samples");
_Static_assert(offsetof(Fp2DssFrameScratch, spectrum) >=
               offsetof(Fp2DssFrameScratch, doppler_power) +
               sizeof(((Fp2DssFrameScratch *)0)->doppler_power), "power must not alias FFT input");

int main(void) {
    uint32_t random = 0x6843;
    Fp2DssIq16 original[12 * 64], in_place[12 * 64], reference[12 * 8];
    for (unsigned trial = 0; trial < 10000; ++trial) {
        for (unsigned i = 0; i < 12 * 64; ++i) {
            random = random * 1664525u + 1013904223u;
            int16_t imaginary = (int16_t)(random >> 16);
            random = random * 1664525u + 1013904223u;
            int16_t real = (int16_t)(random >> 16);
            if (trial % 5 == 0) imaginary = real = 0;
            if (trial % 5 == 1) imaginary = real = INT16_MAX;
            if (trial % 5 == 2) imaginary = real = INT16_MIN;
            if (trial % 5 == 3) { imaginary = i & 1 ? INT16_MIN : INT16_MAX; real = -1; }
            original[i] = (Fp2DssIq16){.imaginary = imaginary, .real = real};
        }
        for (unsigned antenna = 0; antenna < 12; ++antenna) {
            for (unsigned block = 0; block < 8; ++block) {
                int64_t real = 0, imaginary = 0;
                for (unsigned j = 0; j < 8; ++j) {
                    const Fp2DssIq16 x = original[antenna * 64 + block * 8 + j];
                    real += x.real;
                    imaginary += x.imaginary;
                }
                reference[antenna * 8 + block] = (Fp2DssIq16){
                    .imaginary = (int16_t)(imaginary / 8), .real = (int16_t)(real / 8)};
            }
        }
        memcpy(in_place, original, sizeof(original));
        average_static(in_place);
        assert(!memcmp(reference, in_place, sizeof(reference)));
    }
    puts("Static in-place averaging: 10000 cases, zero mismatches");
}
