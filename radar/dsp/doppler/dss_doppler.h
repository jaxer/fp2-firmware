#ifndef FP2_RADAR_DSS_DOPPLER_H
#define FP2_RADAR_DSS_DOPPLER_H

#include "radar_array.h"

// Packed format consumed by the angle and Doppler arithmetic. The range
// cube uses the same storage type. Its gather swaps the halfwords.
typedef struct {
    int16_t imaginary;
    int16_t real;
} Fp2DssIq16;

typedef Fp2RadarComplexImRe Fp2DssComplexImRe;
typedef Fp2DssComplexImRe Fp2DssAntennaWeight;

// The DSP's Doppler FFT input and output put the real component first.
typedef struct {
    float real;
    float imaginary;
} Fp2DssComplex;

// Beamform one range bin and angle before the Doppler FFT. Samples are
// antenna-major with chirp_count consecutive samples per antenna. Weights
// contain one coefficient per antenna. Chirps must be even and nonzero.
// The output must be disjoint from the inputs.
bool fp2_dss_beamform_chirps(const Fp2DssIq16 *samples, const Fp2DssAntennaWeight *weights,
                             uint8_t antenna_count, uint16_t chirp_count,
                             Fp2DssComplex *chirps);

// Generate the native coefficient table for a power-of-two length of at
// least four. A buffer of bin_count complex entries always has room.
// Returns the entries written, or zero with no writes if the inputs are invalid.
size_t fp2_dss_doppler_twiddles(uint16_t bin_count, Fp2DssComplex *twiddles, size_t capacity);

// Forward mixed-radix FFT for a power-of-two length of at least eight.
// The transform overwrites chirps and writes spectrum in natural bin order.
// For each nonterminal stage of span S, twiddles contains cos and positive sin
// for 2*pi*j/S, 4*pi*j/S and 6*pi*j/S in that order, for each j from 0 to S/4-1.
// Tables are stored in descending span order. The transform consumes bin_count
// minus the terminal radix (two or four) complex entries.
// The three arrays must be disjoint.
bool fp2_dss_doppler_fft(Fp2DssComplex *chirps, uint16_t bin_count,
                         const Fp2DssComplex *twiddles, Fp2DssComplex *spectrum);

// Write the power spectrum and return the first bin with the largest power.
// Bins are in FFT order. An empty or all-zero spectrum returns bin zero.
// Provide bin_count entries in each of the disjoint arrays.
uint16_t fp2_dss_doppler_power(const Fp2DssComplex *spectrum, uint16_t bin_count, float *power);

#endif
