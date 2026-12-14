#ifndef FP2_MSS_FLIGHT_H
#define FP2_MSS_FLIGHT_H
#include "host_link.h"
#include "posture.h"
#include "radar_capture.h"

// Capture-only ABI. Raw pre-frame MSS state is replayed by the matching ARM
// image, never cast to a host ABI. Undo words make the RAM log a rolling ring.
enum { FP2_FLIGHT_MAGIC = 0x31524c46, FP2_FLIGHT_SHADOW = 60 * 1024,
       FP2_FLIGHT_RING = 8 * 1024, FP2_FLIGHT_SIDECAR = 128 * 1024,
       FP2_FLIGHT_BASE = 0x770000, FP2_FLIGHT_SPANS = 8,
       FP2_CAPTURE_EVENT_BIRTH = 1, FP2_CAPTURE_EVENT_PRESENCE = 2,
       FP2_CAPTURE_EVENT_ZONE = 4, FP2_CAPTURE_EVENT_FALL = 8,
       FP2_CAPTURE_EVENT_BASELINE = 16, FP2_CAPTURE_EVENT_UNCONFIRMED = 32 };
typedef struct { uint32_t address, bytes; } Fp2FlightSpan;
typedef struct {
    uint32_t bytes, undo_bytes, frame, dynamic_count, static_count, clock_ms;
    uint32_t report, events, count, occupied, zones, active;
    uint8_t ids[16];
    // undo entries {uint16 offset, uint16 count, old bytes[count]}, followed
    // by exact input points and count packed Fp2RadarTrack records.
} Fp2FlightRow;
typedef struct {
    uint32_t magic, version, bytes, crc32, header_bytes, state_bytes, ring_bytes, frames;
    uint32_t first_frame, last_frame, event_frame, event_bits, replay_entry;
    uint32_t tracker, config, host, workspace, background, model, model_bytes;
    Fp2FlightSpan spans[FP2_FLIGHT_SPANS];
    uint32_t counters[8];
    uint8_t reserved[336];
} Fp2FlightHeader;
_Static_assert(sizeof(Fp2FlightHeader)==512,"flight header ABI");
_Static_assert(sizeof(Fp2FlightRow)==64,"flight row ABI");

typedef struct {
    Fp2RadarFrameTracker *tracker;
    Fp2RadarFrameConfig *config;
    Fp2RadarHostLink *host;
    Fp2RadarFrameWorkspace *workspace;
    const Fp2RadarBackgroundCell *background;
    const Fp2FlightRow *row;
    const Fp2RadarPoint *points;
    Fp2FlightRow *result;
    Fp2RadarTrack *tracks;
} Fp2FlightReplay;

void fp2_mss_flight_before(Fp2RadarFrameTracker *tracker, Fp2RadarFrameConfig *config,
    Fp2RadarHostLink *host, Fp2RadarFrameWorkspace *workspace,
    const Fp2RadarBackgroundCell *background, Fp2RadarPosture *posture,
    Fp2RadarPersonTrack *person, const Fp2RadarFrameDescriptor *frame,
    const Fp2RadarPoint *points, uint32_t clock_ms, bool report);
uint32_t fp2_mss_flight_after(bool processed);
void fp2_mss_flight_freeze(uint32_t event_frame, uint32_t events, const uint32_t counters[8]);
uint32_t fp2_mss_flight_bytes(void);
bool fp2_mss_flight_read(void *context, uint32_t offset, void *bytes, size_t count);
bool fp2_mss_flight_replay(const Fp2FlightReplay *replay);
#endif
