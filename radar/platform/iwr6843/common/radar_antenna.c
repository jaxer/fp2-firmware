#include "radar_antenna.h"

const Fp2RadarAntennaGeometry fp2_radar_normal_geometry = {
    .azimuth = {-2, -2, -3, -3, 0, 0, -1, -1, -2, -2, -3, -3},
    .elevation = {-2, -3, -2, -3, 0, -1, 0, -1, 0, -1, 0, -1},
};

static const Fp2RadarComplexImRe fallback_phase[FP2_RADAR_ANTENNAS] = {
    {0x1p+0f, 0x0p+0f},
    {-0x1.f4cc26p-1f, -0x1.aa1166p-3f},
    {0x1.ffabfcp-1f, -0x1.255d1cp-5f},
    {-0x1.fc7e4ap-1f, -0x1.de9292p-4f},
    {0x1.df41aep-1f, -0x1.685166p-2f},
    {-0x1.fdde38p-1f, 0x1.75664ap-4f},
    {0x1.e7687cp-1f, -0x1.398b2ep-2f},
    {-0x1.ea5a8ap-1f, 0x1.269a0ap-2f},
    {0x1.a9fe22p-1f, -0x1.1c0832p-1f},
    {-0x1.db8348p-1f, 0x1.7ba3cap-2f},
    {0x1.baed9ap-1f, -0x1.00d2e6p-1f},
    {-0x1.b482bep-1f, 0x1.0b9628p-1f},
};

enum { PHASE_PAYLOAD_SIZE = FP2_RADAR_PHASE_RECORD_SIZE - 2 };

static uint16_t phase_checksum(const uint8_t *record) {
    uint16_t crc = UINT16_C(0xffff);
    for (size_t byte = 0; byte < PHASE_PAYLOAD_SIZE; ++byte) {
        crc ^= record[byte];
        for (unsigned bit = 0; bit < 8; ++bit) {
            const uint16_t polynomial = (crc & 1) ? UINT16_C(0xa001) : 0;
            crc = (crc >> 1) ^ polynomial;
        }
    }
    return crc;
}

static float phase_word(const uint8_t *bytes) {
    union {
        uint32_t bits;
        float value;
    } word = {.bits = (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 |
                      (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24};
    return word.value;
}

bool fp2_radar_load_phase_record(const uint8_t *record, size_t size,
                                 Fp2RadarPhaseCalibration *calibration) {
    const bool valid = record && size >= FP2_RADAR_PHASE_RECORD_SIZE &&
                       phase_checksum(record) ==
                           ((uint16_t)record[PHASE_PAYLOAD_SIZE] << 8 |
                            record[PHASE_PAYLOAD_SIZE + 1]);
    calibration->range_bias = 0.0f;
    for (unsigned antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
        if (valid) {
            calibration->pairs[antenna].imaginary = phase_word(record + 8 * antenna);
            calibration->pairs[antenna].real = phase_word(record + 8 * antenna + 4);
        } else {
            calibration->pairs[antenna] = fallback_phase[antenna];
        }
    }
    return valid;
}
