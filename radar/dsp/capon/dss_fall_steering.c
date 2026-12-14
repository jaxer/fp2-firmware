#include "dss_fall_steering.h"
#include "dss_math.h"

static double steering_sine(double radians) {
    return radians < 0.0 ? -fp2_dss_twiddle_sine(-radians) : fp2_dss_twiddle_sine(radians);
}

static double steering_cosine(double radians) {
    if (radians == 0.0) {
        return 1.0;
    }
    const double magnitude = radians < 0.0 ? -radians : radians;
    return fp2_dss_twiddle_sine(magnitude + 0x1.921fb54442d18p+0);
}

static Fp2DssFallSteering steering_pair(double sine, int8_t position) {
    // The setup routine uses the fixed mode 8 RF profile's wavelength.
    const double phase = ((sine * 0x1.921fb54442c46p+1) * (double)position) *
                         0x1.47ae147ae147bp-8 / 0x1.3e02c0p-8;
    return (Fp2DssFallSteering){
        (int16_t)(32767.0 * steering_cosine(phase)),
        (int16_t)(32767.0 * steering_sine(phase)),
    };
}

static int32_t calibration_word(float value) {
    const double scaled = (double)value * 2147483647.0;
    if (scaled > INT32_MAX) {
        return INT32_MAX;
    }
    if (scaled < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)scaled;
}

void fp2_dss_fall_steering(const Fp2RadarAntennaConfig *antenna,
                           Fp2DssFallSteeringTables *tables) {
    for (unsigned bin = 0; bin < FP2_DSS_FALL_ANGLE_BINS; ++bin) {
        const double radians = ((int)bin - 86) * 0x1.1df46a2529d39p-6;
        const double sine = steering_sine(radians);
        tables->direction[bin] = (Fp2RadarComplexImRe){(float)sine, (float)steering_cosine(radians)};
        for (unsigned index = 0; index < FP2_RADAR_ANTENNAS; ++index) {
            tables->azimuth[index][bin] = steering_pair(sine, antenna->geometry.azimuth[index]);
            tables->elevation[index][bin] = steering_pair(sine, antenna->geometry.elevation[index]);
        }
    }
    for (unsigned index = 0; index < FP2_RADAR_ANTENNAS; ++index) {
        const Fp2RadarComplexImRe phase = antenna->calibration.pairs[index];
        tables->calibration[index] = (Fp2DssFallQ31){
            calibration_word(phase.imaginary),
            calibration_word(phase.real),
        };
    }
}
