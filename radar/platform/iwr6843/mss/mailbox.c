#include "radar_antenna.h"

#define POINT_CLOUD_AVAILABLE UINT32_C(0xfeed0101)
#define POINT_CLOUD_ACK UINT32_C(0xfeed0001)
#define ANTENNA_GEOMETRY UINT32_C(0xfeed0003)
#define PHASE_CALIBRATION UINT32_C(0xfeed0004)
#define DETECTION_SENSITIVITY UINT32_C(0xfeed0006)

static uint32_t read_le32(const uint8_t *bytes) {
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 | (uint32_t)bytes[2] << 16 |
           (uint32_t)bytes[3] << 24;
}

static void write_le32(uint8_t *bytes, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) {
        bytes[i] = (uint8_t)(value >> (i * 8));
    }
}

static void init_message(uint8_t message[FP2_RADAR_MAILBOX_BYTES], uint32_t type) {
    write_le32(message, type);
    for (size_t i = 4; i < FP2_RADAR_MAILBOX_BYTES; ++i) {
        message[i] = 0;
    }
}

static float read_le_float(const uint8_t *bytes) {
    union {
        uint32_t word;
        float value;
    } bits = {.word = read_le32(bytes)};
    return bits.value;
}

static void write_le_float(uint8_t *bytes, float value) {
    union {
        uint32_t word;
        float value;
    } bits = {.value = value};
    write_le32(bytes, bits.word);
}

void fp2_radar_encode_geometry(uint8_t message[FP2_RADAR_MAILBOX_BYTES],
                               const Fp2RadarAntennaGeometry *geometry) {
    init_message(message, ANTENNA_GEOMETRY);
    for (unsigned i = 0; i < FP2_RADAR_ANTENNAS; ++i) {
        message[4 + i] = (uint8_t)geometry->azimuth[i];
        message[4 + FP2_RADAR_ANTENNAS + i] = (uint8_t)geometry->elevation[i];
    }
}

void fp2_radar_encode_calibration(uint8_t message[FP2_RADAR_MAILBOX_BYTES],
                                  const Fp2RadarPhaseCalibration *calibration) {
    init_message(message, PHASE_CALIBRATION);
    write_le_float(message + 4, calibration->range_bias);
    for (unsigned i = 0; i < FP2_RADAR_ANTENNAS; ++i) {
        write_le_float(message + 8 + 8 * i, calibration->pairs[i].imaginary);
        write_le_float(message + 12 + 8 * i, calibration->pairs[i].real);
    }
}

bool fp2_radar_apply_antenna_message(Fp2RadarAntennaConfig *config,
                                     const uint8_t *message, size_t size) {
    if (size != FP2_RADAR_MAILBOX_BYTES) {
        return false;
    }
    switch (read_le32(message)) {
    case ANTENNA_GEOMETRY:
        for (unsigned i = 0; i < FP2_RADAR_ANTENNAS; ++i) {
            config->geometry.azimuth[i] = (int8_t)message[4 + i];
            config->geometry.elevation[i] = (int8_t)message[4 + FP2_RADAR_ANTENNAS + i];
        }
        return true;
    case PHASE_CALIBRATION:
        config->calibration.range_bias = read_le_float(message + 4);
        for (unsigned i = 0; i < FP2_RADAR_ANTENNAS; ++i) {
            config->calibration.pairs[i].imaginary = read_le_float(message + 8 + 8 * i);
            config->calibration.pairs[i].real = read_le_float(message + 12 + 8 * i);
        }
        return true;
    default:
        return false;
    }
}

static Fp2RadarFrameDescriptor decode_cloud(const uint8_t *message) {
    return (Fp2RadarFrameDescriptor){
        .dss_address = read_le32(message + 4),
        .dynamic_count = read_le32(message + 8),
        .static_count = read_le32(message + 12),
        .frame_number = read_le32(message + 16),
    };
}

static void encode_cloud(uint8_t *message, const Fp2RadarFrameDescriptor *frame) {
    write_le32(message + 4, frame->dss_address);
    write_le32(message + 8, frame->dynamic_count);
    write_le32(message + 12, frame->static_count);
    write_le32(message + 16, frame->frame_number);
}

bool fp2_radar_decode_frame(const uint8_t *message, size_t size, Fp2RadarFrameDescriptor *frame) {
    if (size != FP2_RADAR_MAILBOX_BYTES || read_le32(message) != POINT_CLOUD_AVAILABLE) {
        return false;
    }
    *frame = decode_cloud(message);
    return true;
}

void fp2_radar_encode_frame(uint8_t message[FP2_RADAR_MAILBOX_BYTES],
                            const Fp2RadarFrameDescriptor *frame) {
    init_message(message, POINT_CLOUD_AVAILABLE);
    encode_cloud(message, frame);
}

void fp2_radar_encode_frame_ack(uint8_t message[FP2_RADAR_MAILBOX_BYTES]) {
    init_message(message, POINT_CLOUD_ACK);
}

bool fp2_radar_is_frame_ack(const uint8_t *message, size_t size) {
    return (size == FP2_RADAR_MAILBOX_BYTES || size == FP2_RADAR_FALL_MAILBOX_BYTES) &&
           read_le32(message) == POINT_CLOUD_ACK;
}

bool fp2_radar_decode_fall_frame(const uint8_t *message, size_t size, Fp2RadarFallFrameMessage *frame) {
    if (size != FP2_RADAR_FALL_MAILBOX_BYTES || read_le32(message) != POINT_CLOUD_AVAILABLE) {
        return false;
    }
    const uint16_t bins = (uint16_t)message[348] | (uint16_t)message[349] << 8;
    if (bins > FP2_RADAR_FALL_PRESENCE_BINS) {
        return false;
    }
    frame->cloud = decode_cloud(message);
    frame->fall_score = read_le_float(message + 20);
    frame->presence_level = read_le_float(message + 344);
    frame->presence_bin_count = bins;
    frame->process_presence = message[350];
    for (size_t i = 0; i < bins; ++i) {
        frame->presence_bins[i] = read_le_float(message + 24 + 4 * i);
    }
    return true;
}

bool fp2_radar_encode_fall_frame(uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES],
                                 const Fp2RadarFallFrameMessage *frame) {
    const uint16_t bins = frame->presence_bin_count;
    if (bins > FP2_RADAR_FALL_PRESENCE_BINS) {
        return false;
    }
    write_le32(message, POINT_CLOUD_AVAILABLE);
    encode_cloud(message, &frame->cloud);
    write_le_float(message + 20, frame->fall_score);
    for (size_t i = 0; i < bins; ++i) {
        write_le_float(message + 24 + 4 * i, frame->presence_bins[i]);
    }
    for (size_t i = 24 + 4 * bins; i < 344; ++i) {
        message[i] = 0;
    }
    write_le_float(message + 344, frame->presence_level);
    message[348] = (uint8_t)bins;
    message[349] = (uint8_t)(bins >> 8);
    message[350] = frame->process_presence;
    message[351] = 0;
    return true;
}

void fp2_radar_encode_fall_frame_ack(uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES]) {
    write_le32(message, POINT_CLOUD_ACK);
    for (size_t i = 4; i < FP2_RADAR_FALL_MAILBOX_BYTES; ++i) {
        message[i] = 0;
    }
}

void fp2_radar_encode_sensitivity(uint8_t message[FP2_RADAR_MAILBOX_BYTES], uint8_t level) {
    init_message(message, DETECTION_SENSITIVITY);
    message[4] = level;
}

bool fp2_radar_decode_sensitivity(const uint8_t *message, size_t size, uint8_t *level) {
    if (size != FP2_RADAR_MAILBOX_BYTES || read_le32(message) != DETECTION_SENSITIVITY) {
        return false;
    }
    *level = message[4];
    return true;
}

bool fp2_radar_dss_to_mss(uint32_t address, uint32_t bytes, uint32_t *translated) {
    // DSS-to-MSS address translation intervals.
    static const struct {
        uint32_t first;
        uint32_t last;
        uint32_t mss_first;
    } ranges[] = {
        {0x007e0000, 0x00ffffff, 0x577e0000},
        {0x02000000, 0x02ffffff, 0x50000000},
        {0x20000000, 0x22ffffff, 0x51000000},
        {0x40000000, 0x4fffffff, 0x00000000},
    };
    if ((address & 3u) != 0) {
        return false;
    }
    for (size_t i = 0; i < sizeof(ranges) / sizeof(ranges[0]); ++i) {
        if (address < ranges[i].first || address > ranges[i].last ||
            bytes > ranges[i].last - address + 1) {
            continue;
        }
        *translated = ranges[i].mss_first + (address - ranges[i].first);
        return true;
    }
    return false;
}

bool fp2_radar_point_span(const Fp2RadarFrameDescriptor *frame, Fp2RadarPointSpan *span) {
    const uint64_t count = (uint64_t)frame->dynamic_count + frame->static_count;
    if (count > UINT16_MAX) {
        return false;
    }
    uint32_t translated;
    if (!fp2_radar_dss_to_mss(frame->dss_address, (uint32_t)count * sizeof(Fp2RadarPoint), &translated)) {
        return false;
    }
    *span = (Fp2RadarPointSpan){.mss_address = translated, .point_count = (uint32_t)count};
    return true;
}
