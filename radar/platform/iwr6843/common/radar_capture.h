#ifndef FP2_RADAR_CAPTURE_H
#define FP2_RADAR_CAPTURE_H

#ifndef FP2_RADAR_CAPTURE
#error Bench capture must not be compiled into a product image
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(FP2_RADAR_CAPTURE) && (defined(FP2_RADAR_FALL_APP) || defined(FP2_RADAR_SLEEP_APP))
#error Capture supports the normal application only
#endif

// Measurement sessions retain exact MSS inputs/state without holding the cube.
// Raw cubes require a separate, explicitly blocking session.
#ifndef FP2_RADAR_CAPTURE_RAW
#define FP2_RADAR_CAPTURE_RAW 0
#endif
_Static_assert(FP2_RADAR_CAPTURE_RAW == 0 || FP2_RADAR_CAPTURE_RAW == 1, "raw capture mode");
#define FP2_CAPTURE_TIMING_MAGIC UINT32_C(0x314d4954)
#define FP2_CAPTURE_BLOCKING_RAW UINT32_C(32)

#ifndef FP2_RADAR_CAPTURE_SPACING_SECONDS
#define FP2_RADAR_CAPTURE_SPACING_SECONDS 20
#endif
_Static_assert(FP2_RADAR_CAPTURE_SPACING_SECONDS>0 && FP2_RADAR_CAPTURE_SPACING_SECONDS<=86400,
               "capture spacing bounds");

// Bench format only. Every integer and float word is little endian. Addresses
// in the mailbox request are DSP addresses; the on-flash payload has no pointers.
#define FP2_CAPTURE_MAGIC UINT32_C(0x38504346)  // FCP8
#define FP2_CAPTURE_ACK UINT32_C(0x38414346)
#define FP2_CAPTURE_TRIGGER UINT32_C(0x38544346)
enum {
    FP2_CAPTURE_VERSION = 1,
    FP2_CAPTURE_CHANNEL = 6,
    FP2_CAPTURE_HEADER_BYTES = 512,
    FP2_CAPTURE_CUBE_BYTES = 212 * 72 * 12 * 4,
    FP2_CAPTURE_HISTORY_BYTES = 212 * 12 * 8 * 4,
    FP2_CAPTURE_CONDITIONED_BYTES = 12 * 64 * 4,
    FP2_CAPTURE_POINTS_BYTES = 130 * 20,
    FP2_CAPTURE_PAYLOAD_BYTES = FP2_CAPTURE_CUBE_BYTES + FP2_CAPTURE_HISTORY_BYTES +
                                FP2_CAPTURE_CONDITIONED_BYTES + FP2_CAPTURE_POINTS_BYTES,
    FP2_CAPTURE_RECORD_BYTES = FP2_CAPTURE_HEADER_BYTES + FP2_CAPTURE_PAYLOAD_BYTES,
    FP2_CAPTURE_SECTOR = 4096,
    FP2_CAPTURE_SLOT_BYTES = (FP2_CAPTURE_RECORD_BYTES + FP2_CAPTURE_SECTOR - 1) &
                             ~(FP2_CAPTURE_SECTOR - 1),
    FP2_CAPTURE_SNAPSHOT_BYTES = FP2_CAPTURE_RECORD_BYTES - FP2_CAPTURE_CUBE_BYTES,
    FP2_CAPTURE_IDLE = 1,
    FP2_CAPTURE_ACTIVITY = 2,
    FP2_CAPTURE_FOLLOWUP = 3,
    FP2_CAPTURE_MSS_EVENT = 4,
    FP2_CAPTURE_MORE = 1,
    FP2_CAPTURE_FULL = 2,
    FP2_CAPTURE_FAILED = 3,
};

typedef struct {
    uint32_t magic, version, header_bytes, record_bytes;
    uint32_t payload_crc32, header_crc32, frame_number, reason;
    uint32_t cube_bytes, history_bytes, conditioned_bytes, points_bytes;
    uint32_t ranges, loops, antennas, history_frames;
    uint32_t oldest, mode, dynamic_count, static_count;
    uint32_t index, clock_ms, waveform, flags;  // bit 0: phase read; bit 1: lag Capon
    uint8_t geometry[24];
    uint8_t calibration[100];  // Active range bias, then 12 imaginary/real pairs.
    uint8_t message[136];     // Exact ordinary DSS-to-MSS frame message.
    uint8_t phase_record[98]; // Phase record as read at MSS startup; flags bit 0 means read succeeded.
    uint8_t reserved[58];
} Fp2RadarCaptureHeader;

typedef struct {
    uint32_t magic, snapshot_address, frame_number, cube_address;
} Fp2RadarCaptureRequest;

typedef struct {
    uint32_t magic, frame_number, status, reserved;
} Fp2RadarCaptureAck;

_Static_assert(sizeof(Fp2RadarCaptureHeader) == FP2_CAPTURE_HEADER_BYTES, "capture header ABI");
_Static_assert(offsetof(Fp2RadarCaptureHeader, geometry) == 96, "capture geometry ABI");
_Static_assert(offsetof(Fp2RadarCaptureHeader, calibration) == 120, "capture calibration ABI");
_Static_assert(offsetof(Fp2RadarCaptureHeader, message) == 220, "capture message ABI");
_Static_assert(offsetof(Fp2RadarCaptureHeader, phase_record) == 356, "capture phase record ABI");

#endif
