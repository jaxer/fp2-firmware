#include "mss_sleep_dpm_config.h"

#include "mss_sleep_acquisition.h"
#include "radar_sleep_points.h"

enum {
    RANGE_RESULT_OFFSET = 68,
    RANGE_CUBE_FORMAT = 2,
    ADC_COMPLEX16_IMRE = 0,
    ADC_RX_NON_INTERLEAVED = 0,
    ADC_16_BITS = 2,
    ADC_CHIRP_THRESHOLD = 1,
    FINE_MOTION_DOPPLER_CHIRPS = 24,
};

const Fp2MssSleepDpmRangeMemory fp2_mss_sleep_dpm_range_memory = {
    .cube_address = UINT32_C(0x51000000),
    .cube_bytes = 2 * sizeof(Fp2MssSleepRangeCube),
    .l3_bytes = 0x90000,
    .l3_used = 2 * sizeof(Fp2MssSleepRangeCube),
    .l2_bytes = 0x2000,
};

const Fp2RadarPhaseCalibration fp2_mss_sleep_dpm_default_phase = {
    .pairs = {{1, 0}, {-1, 0}, {1, 0}, {-1, 0}, {1, 0}, {-1, 0},
              {1, 0}, {-1, 0}, {1, 0}, {-1, 0}, {1, 0}, {-1, 0}},
};

static void put16(uint8_t *at, uint16_t value) {
    at[0] = (uint8_t)value;
    at[1] = (uint8_t)(value >> 8);
}

static void put32(uint8_t *at, uint32_t value) {
    put16(at, (uint16_t)value);
    put16(at + 2, (uint16_t)(value >> 16));
}

static void put_float(uint8_t *at, float value) {
    const union { float value; uint32_t bits; } word = { .value = value };
    put32(at, word.bits);
}

static void put_floats(uint8_t *at, const float *values, size_t count) {
    for (size_t i = 0; i < count; ++i) {
        put_float(at + 4 * i, values[i]);
    }
}

static void configure_range(uint8_t *data) {
    const unsigned receiver_stride = FP2_MSS_SLEEP_ADC_SAMPLES * sizeof(Fp2MssSleepAcquisitionSample);
    put32(data + 4, ADC_COMPLEX16_IMRE);
    put32(data + 8, ADC_RX_NON_INTERLEAVED);
    data[12] = ADC_CHIRP_THRESHOLD;
    data[13] = ADC_16_BITS;
    data[14] = FP2_MSS_SLEEP_RX_CHANNELS;
    put16(data + 16, FP2_MSS_SLEEP_ADC_SAMPLES);
    for (unsigned rx = 0; rx < FP2_MSS_SLEEP_RX_CHANNELS; ++rx) {
        put16(data + 18 + 2 * rx, (uint16_t)(rx * receiver_stride));
    }
    put32(data + 28, FP2_MSS_SLEEP_RX_CHANNELS * receiver_stride);
    put32(data + 32, FP2_MSS_SLEEP_ADC_BUFFER);
    data[36] = FP2_MSS_SLEEP_CHIRPS;
    data[37] = FP2_RADAR_ANTENNAS;
    put16(data + 38, FP2_MSS_SLEEP_RANGE_BINS);
    put16(data + 40, FP2_MSS_SLEEP_CHIRPS_PER_FRAME);
    put16(data + 42, FP2_MSS_SLEEP_LOOPS);
    data[44] = 1; // Fine motion enabled.
    put16(data + 46, FINE_MOTION_DOPPLER_CHIRPS);
    put16(data + 52, 2); // Range FFT output path.
    data[56] = RANGE_CUBE_FORMAT;
}

void fp2_mss_sleep_dpm_set_range_memory(Fp2MssSleepDpmConfig *config,
                                        const Fp2MssSleepDpmRangeMemory *memory) {
    uint8_t *result = config->range + RANGE_RESULT_OFFSET;
    put32(result, memory->cube_address);
    put32(result + 4, memory->cube_bytes);
    put32(result + 8, memory->l3_bytes);
    put32(result + 12, memory->l3_used);
    put32(result + 16, memory->l2_bytes);
    put32(result + 20, memory->l2_used);
    put32(result + 24, memory->heap_bytes);
    put32(result + 28, memory->heap_used);
    put32(result + 32, memory->heap_high_water);
}

static void configure_subframe(uint8_t *data, const Fp2RadarPhaseCalibration *phase) {
    const float range_step = 0x1.592488p-4f;
    const float velocity_step = 0x1.af3852p-2f;
    const float chirp_interval = 0x1.f75104p-14f;
    const float sampled_bandwidth = 0x1.a86ab6p+30f;
    const float center_frequency = 0x1.ccbe8ap+35f;
    put_float(data + 0x18, FP2_MSS_SLEEP_FRAME_MS);
    put16(data + 0x1c, FP2_MSS_SLEEP_ADC_SAMPLES);
    put16(data + 0x20, FP2_MSS_SLEEP_LOOPS);
    put16(data + 0x22, FP2_MSS_SLEEP_CHIRPS);
    put16(data + 0x24, FP2_RADAR_ANTENNAS);
    put16(data + 0x26, FP2_MSS_SLEEP_RX_CHANNELS);
    put16(data + 0x28, 2); // BPM with the middle chirp dedicated to TX1.
    put16(data + 0x2a, 0);
    put16(data + 0x2c, 2);
    put_float(data + 0x38, chirp_interval);
    put_float(data + 0x3c, sampled_bandwidth);
    put_float(data + 0x40, center_frequency);

    // Dynamic and static range-angle CFAR use their own windows and guards.
    put32(data + 0x4c, 5);
    put_float(data + 0x58, 5.0f);
    put_float(data + 0x5c, range_step);
    put_float(data + 0x60, velocity_step);
    put_float(data + 0x64, 8.0f);
    data[0x68] = 1;
    data[0x69] = 8;
    data[0x6a] = 4;
    data[0x6b] = 12;
    data[0x6c] = 12;
    data[0x70] = 3;
    data[0x71] = 4;
    data[0x72] = 2;
    data[0x73] = 2;
    put32(data + 0x8c, 5);
    put_float(data + 0x98, 8.0f);
    put_float(data + 0x9c, range_step);
    put_float(data + 0xa4, 15.0f);
    data[0xa9] = 8;
    data[0xaa] = 6;
    data[0xab] = 8;
    data[0xac] = 4;
    data[0xb0] = 6;
    data[0xb1] = 2;
    data[0xb2] = 2;
    data[0xb3] = 2;

    // Range-angle and fine direction estimation parameters from the sleep profile.
    put_float(data + 0xc8, 0.75f);
    put_float(data + 0xcc, 0.001f);
    data[0xd0] = 1;
    put_float(data + 0xd4, 1.5f);
    put_float(data + 0xd8, 0.03f);
    data[0xdc] = 1;
    data[0xde] = 1;
    put_float(data + 0xe0, 0.3f);
    put_float(data + 0xe4, 0.85f);
    put_float(data + 0xe8, 8.0f);
    data[0xed] = 8;
    data[0xee] = 8;
    data[0xfc] = 1;
    put16(data + 0xfe, FINE_MOTION_DOPPLER_CHIRPS);
    put16(data + 0x100, 10);

    // The sleep CLI skips the range bias and reverses the order within each pair.
    for (unsigned antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
        put_float(data + 0x118 + 8 * antenna, phase->pairs[antenna].real);
        put_float(data + 0x11c + 8 * antenna, phase->pairs[antenna].imaginary);
        data[0x178 + antenna] = (uint8_t)fp2_radar_normal_geometry.azimuth[antenna];
        data[0x184 + antenna] = (uint8_t)fp2_radar_normal_geometry.elevation[antenna];
        data[0x190 + antenna] = antenna % 2 == 0 ? (uint8_t)-1 : 1;
    }
    put_float(data + 0x19c, 70.0f);
    put_float(data + 0x1a0, 20.0f);
    put_float(data + 0x1b8, 0.4f);
    put_float(data + 0x1bc, 0.3f);
    put16(data + 0x1c0, FP2_RADAR_SLEEP_POINT_CAPACITY);
    put16(data + 0x1c4, FP2_MSS_SLEEP_RANGE_BINS);
    data[0x1d8] = RANGE_CUBE_FORMAT;
    fp2_sleep_dpm_set_subframe_memory(data);
}

static void configure_tracker(uint8_t *data) {
    static const float gating_limits[] = {3.0f, 2.0f, 2.0f, 3.0f, 4.0f};
    static const uint32_t phase_frames[] = {2, 50, 50, 900, 50, 9000};
    static const float sensor_position[] = {2.0f, 0.0f, 0.0f};
    static const float boundary[] = {-2.0f, 2.0f, 0.0f, 3.0f, -3.0f, 3.0f};
    static const float static_boundary[] = {-1.5f, 1.5f, 0.0f, 2.5f, -3.0f, 3.0f};
    static const float acceleration[] = {0.1f, 0.1f, 0.1f};

    put32(data, 1); // Enable tracking.
    put_float(data + 0x0c, sensor_position[0]);
    put_float(data + 0x10, 20.0f);
    put_float(data + 0x14, 100.0f);
    put_float(data + 0x18, 0.1f);
    put32(data + 0x1c, 10);
    put_float(data + 0x20, 0.5f);
    put_float(data + 0x24, 20.0f);
    put_floats(data + 0x28, gating_limits, 5);
    for (size_t i = 0; i < sizeof(phase_frames) / sizeof(*phase_frames); ++i) {
        put32(data + 0x3c + 4 * i, phase_frames[i]);
    }
    put_floats(data + 0x5c, sensor_position, 3);
    put32(data + 0x68, 1);
    put_floats(data + 0x6c, boundary, 6);
    put32(data + 0x9c, 1);
    put_floats(data + 0xa0, static_boundary, 6);
    put32(data + 0xd0, 3);
    put_float(data + 0xd4, 0.5f);
    put32(data + 0xd8, 10);
    put32(data + 0xdc, 1);
    put_floats(data + 0xe0, static_boundary, 6);
    put_floats(data + 0x110, acceleration, 3);
    put32(data + 0x11c, 2);
    put32(data + 0x120, 3); // Accelerating 3D state vector.
    put16(data + 0x128, 800);
    put16(data + 0x12a, 1);
    put_float(data + 0x130, 4.6f);
    put_floats(data + 0x138, acceleration, 3);
    put_float(data + 0x144, 0.07f);
}

void fp2_mss_sleep_dpm_configure(Fp2MssSleepDpmConfig *config, const Fp2RadarPhaseCalibration *phase) {
    *config = (Fp2MssSleepDpmConfig){0};
    configure_range(config->range);
    configure_subframe(config->dsp_subframe, phase == NULL ? &fp2_mss_sleep_dpm_default_phase : phase);
    configure_tracker(config->tracker);
}
