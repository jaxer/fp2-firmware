#ifndef FP2_RADAR_POINTS_H
#define FP2_RADAR_POINTS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FP2_RADAR_MASK_BYTES 40
#define FP2_RADAR_EXPANDED_MASK_BYTES 80
#define FP2_RADAR_TARGET_BYTES 14
#define FP2_RADAR_TRACK_DIMENSIONS 4
#define FP2_RADAR_TRACK_SLOTS 10
#define FP2_RADAR_MAX_ZONES 30
#define FP2_RADAR_MAILBOX_BYTES 136
#define FP2_RADAR_FALL_MAILBOX_BYTES 352
#include "dss_fall_profile.h"
#define FP2_RADAR_FRAME_POINTS 130
#define FP2_RADAR_TRACK_HISTORY_BYTES 250
#define FP2_RADAR_TRACK_HISTORY_WINDOWS 5
#define FP2_RADAR_BACKGROUND_CELLS (FP2_RADAR_MASK_BYTES * 8)

typedef struct {
    uint32_t dss_address;
    uint32_t dynamic_count;
    uint32_t static_count;
    uint32_t frame_number;
} Fp2RadarFrameDescriptor;

// The codec handles the fixed-size point-cloud notification and its reply.
bool fp2_radar_decode_frame(const uint8_t *message, size_t size, Fp2RadarFrameDescriptor *frame);
void fp2_radar_encode_frame(uint8_t message[FP2_RADAR_MAILBOX_BYTES],
                            const Fp2RadarFrameDescriptor *frame);
void fp2_radar_encode_frame_ack(uint8_t message[FP2_RADAR_MAILBOX_BYTES]);
bool fp2_radar_is_frame_ack(const uint8_t *message, size_t size);

typedef struct {
    Fp2RadarFrameDescriptor cloud;
    float fall_score;
    float presence_bins[FP2_RADAR_FALL_PRESENCE_BINS];
    float presence_level;
    uint16_t presence_bin_count;
    uint8_t process_presence;
} Fp2RadarFallFrameMessage;

// Zero the destination at startup: bins beyond the received count keep their
// previous values. The presence task runs for flag value 1.
bool fp2_radar_decode_fall_frame(const uint8_t *message, size_t size, Fp2RadarFallFrameMessage *frame);
bool fp2_radar_encode_fall_frame(uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES],
                                 const Fp2RadarFallFrameMessage *frame);
void fp2_radar_encode_fall_frame_ack(uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES]);

void fp2_radar_encode_sensitivity(uint8_t message[FP2_RADAR_MAILBOX_BYTES], uint8_t level);
bool fp2_radar_decode_sensitivity(const uint8_t *message, size_t size, uint8_t *level);

typedef struct {
    float range;
    float azimuth;
    float elevation;
    float radial_velocity;
    float snr;
} Fp2RadarPoint;

typedef struct {
    uint32_t mss_address;
    uint32_t point_count;
} Fp2RadarPointSpan;

// Map a word-aligned, contiguous DSS memory span into the MSS view.
bool fp2_radar_dss_to_mss(uint32_t address, uint32_t bytes, uint32_t *translated);

// Maps a word-aligned DSS point span into the MSS view and bounds the read
// within one translation range and the tracker's 16-bit index.
// The caller owns shared-buffer access and synchronization with the DSP.
bool fp2_radar_point_span(const Fp2RadarFrameDescriptor *frame, Fp2RadarPointSpan *span);

typedef struct {
    uint32_t mount;
    uint32_t scene;
    bool compensate_angle;
    float angle_degrees;
} Fp2RadarPointOrientation;

// Applies the initial tracker angle correction in place, to both dynamic and
// static points. Returns the angle offset in degrees.
float fp2_radar_orient_points(Fp2RadarPoint *points, size_t count,
                             const Fp2RadarPointOrientation *orientation);

typedef struct {
    float x;
    float y;
    float vx;
    float vy;
    float z;
    float vz;
} Fp2RadarCartesianPoint;

// Projects an oriented point after checking the tracker's height limit.
// The placement transform applies to position only. The static point path
// uses double-precision sine for elevation before rounding to float.
bool fp2_radar_project_point(const Fp2RadarPoint *point, bool is_static, float height_limit,
                            uint32_t placement, Fp2RadarCartesianPoint *cartesian);

// Accumulate the raw dynamic and static observations for the room survey.
void fp2_radar_survey_points(uint8_t hits[FP2_RADAR_BACKGROUND_CELLS],
                             const Fp2RadarPoint *points, size_t count,
                             const Fp2RadarPointOrientation *orientation, uint32_t placement);

typedef struct {
    float x;
    float y;
    float vx;
    float vy;
    float snr_statistic;
    uint8_t id;
    uint8_t status;
    uint8_t pose;
    uint8_t zone;
} Fp2RadarTrack;

// Returns the bytes of an 0117/tag 6 body. A zero count yields no report from
// the normal serializer. The separate empty-report sender has a {0} body.
// Zero also means the output buffer is too small or the count exceeds one byte.
size_t fp2_radar_target_body(uint8_t *body, size_t capacity, const Fp2RadarTrack *tracks,
                             size_t count, uint32_t scene_mode);

typedef struct {
    uint32_t passes;
    uint16_t previous_count;
} Fp2RadarReportClock;

// Runs once per tracker processing pass, including passes with reporting off.
// A selected zero-track pass resets the counter but emits no regular report.
bool fp2_radar_target_report_due(Fp2RadarReportClock *clock, bool enabled, uint16_t count);

// Raw masks use MSB-first bits. Expanded masks use four low-to-high 2-bit
// cells per byte: 3 inside the expanded area, 2 and 1 in the two outer bands.
bool fp2_radar_zone_contains(const uint8_t raw[FP2_RADAR_MASK_BYTES], uint32_t mount, float x,
                             float y);

enum {
    FP2_RADAR_TIMEOUT_ZONE_ENABLED = 101,
    FP2_RADAR_TIMEOUT_ZONE_LEARNED = 102,
    FP2_RADAR_TIMEOUT_ZONE_LEARNED_RESTRICTED = 103,
};

typedef struct {
    uint8_t confidence[FP2_RADAR_BACKGROUND_CELLS];
    uint8_t candidate[FP2_RADAR_MASK_BYTES];
    uint32_t last_publish_frame;
    uint8_t previous_mode;
    uint8_t pending_change;
} Fp2RadarTimeoutLearning;

typedef struct {
    float origin[2];
    float center[2];
    uint32_t age;
    bool moved;
} Fp2RadarTimeoutTrack;

// True requests publication and persistence of the new entry/exit mask.
bool fp2_radar_update_timeout_learning(Fp2RadarTimeoutLearning *state, Fp2RadarTimeoutTrack *track,
                                        uint8_t mask[FP2_RADAR_MASK_BYTES], uint8_t *mode,
                                        uint32_t mount, uint32_t frame, bool departing);
void fp2_radar_expand_zone(const uint8_t raw[FP2_RADAR_MASK_BYTES],
                           uint8_t expanded[FP2_RADAR_EXPANDED_MASK_BYTES], int expansion);
uint8_t fp2_radar_zone_class(const uint8_t expanded[FP2_RADAR_EXPANDED_MASK_BYTES], uint32_t mount,
                             float x, float y);

typedef struct {
    uint8_t id;
    bool suppress_close_away;
    bool occupied;
    uint8_t occupancy_hold;
    uint8_t track_class[FP2_RADAR_TRACK_SLOTS];
    uint8_t raw[FP2_RADAR_MASK_BYTES];
    uint8_t expanded[FP2_RADAR_EXPANDED_MASK_BYTES];
} Fp2RadarZone;

typedef struct {
    uint16_t strength;
    uint8_t counts;
    uint8_t reserved;
} Fp2RadarBackgroundCell;

typedef struct {
    Fp2RadarBackgroundCell background[FP2_RADAR_BACKGROUND_CELLS];
    Fp2RadarBackgroundCell reference[FP2_RADAR_BACKGROUND_CELLS];
    uint8_t visits[FP2_RADAR_BACKGROUND_CELLS];
    uint8_t learning_passes;
    bool learning;
    bool has_background;
} Fp2RadarPointHistory;

typedef struct {
    Fp2RadarPointOrientation orientation;
    float height_limit;
    float room_margin;
    uint32_t placement;
    // Bits set in the optional room mask exclude those cells.
    const uint8_t *room_mask;
    const Fp2RadarZone *zones;
    size_t zone_count;
} Fp2RadarPointConfig;

enum {
    FP2_RADAR_POINT_RESERVED = 250,
    FP2_RADAR_POINT_BACKGROUND = 252,
    FP2_RADAR_POINT_ROOM_BORDER = 254,
    FP2_RADAR_POINT_UNASSIGNED = 255,
};

enum { FP2_RADAR_TRACK_TAG_SAVED_STATE = 253 };

typedef struct Fp2RadarPreparedPoint {
    Fp2RadarCartesianPoint cartesian;
    Fp2RadarPoint polar;
    uint8_t classification;
    uint8_t zone;
} Fp2RadarPreparedPoint;

typedef struct {
    uint32_t dynamic_count;
    uint32_t static_count;
    float tilt_degrees;
    float birth_range_reference;
    bool background_completed;
} Fp2RadarPointPass;

void fp2_radar_begin_background_learning(Fp2RadarPointHistory *history);

// Filters one DSP frame. Dynamic points precede static points in both arrays.
// Provide output capacity for the whole input, and keep the arrays distinct.
// The optional saved background is loaded on DSP frame 1. If this call
// completes learning, the caller can persist history->background.
bool fp2_radar_prepare_points(Fp2RadarPointHistory *history, const Fp2RadarPointConfig *config,
                              const Fp2RadarFrameDescriptor *frame, const Fp2RadarPoint *points,
                              Fp2RadarPreparedPoint *output, size_t capacity,
                              const Fp2RadarBackgroundCell *saved_background,
                              Fp2RadarPointPass *result);

typedef struct {
    uint8_t cell[FP2_RADAR_BACKGROUND_CELLS];
    uint8_t point[FP2_RADAR_FRAME_POINTS];
} Fp2RadarPointGroups;

// Label the prepared points in input order. Zero means no group. IDs remain
// sparse after merges: a merged group keeps one of its labels.
bool fp2_radar_group_points(const Fp2RadarPreparedPoint *points, size_t count,
                             uint32_t placement, Fp2RadarPointGroups *groups);

// Return the group in the nearest eligible point's cell, or -1. Equal
// distances retain the first point and the search radius is exclusive.
int fp2_radar_nearest_group(const Fp2RadarPreparedPoint *points, size_t count,
                             uint32_t placement, const Fp2RadarPointGroups *groups,
                             float radius, float x, float y);

typedef struct {
    // Zero initialization describes the history after an empty processing pass.
    bool eligible[FP2_RADAR_TRACK_SLOTS];
    bool present[FP2_RADAR_TRACK_SLOTS];
    bool outside_zones;
} Fp2RadarZoneHistory;

// Copy the same validated list after a successful zone update. Output capacity
// must cover count; zone history owns the status-255 eligibility decision.
size_t fp2_radar_copy_eligible(const Fp2RadarZoneHistory *history,
                               const Fp2RadarTrack *tracks, size_t count, Fp2RadarTrack *output);

typedef void (*Fp2RadarEmitZoneEvent)(void *context, uint16_t attribute, uint16_t value);

bool fp2_radar_valid_tracks(const Fp2RadarTrack *tracks, size_t count);

// Runs the native eligibility filter and zone transitions for one tracking pass.
// Zones are supplied in classifier order. The callback receives op 5/tag 1 values
// in wire order and may be NULL. Invalid zone or track IDs are rejected before
// state changes. Populate expanded masks with fp2_radar_expand_zone().
bool fp2_radar_update_zones(Fp2RadarZoneHistory *history, Fp2RadarZone *zones, size_t zone_count,
                            const Fp2RadarTrack *tracks, size_t track_count, uint32_t mount,
                            Fp2RadarEmitZoneEvent emit, void *context);

// Adjust a fall target's room coordinates against its cached raw zone, then
// assign the first matching zone in configuration order.
void fp2_radar_resolve_fall_zone(const Fp2RadarZone *zones, size_t zone_count, uint32_t mount,
                                 Fp2RadarTrack *target, uint8_t *previous_zone, bool edge_adjustment);
void fp2_radar_update_fall_zones(Fp2RadarZoneHistory *history, Fp2RadarZone *zones, size_t zone_count,
                                 const Fp2RadarTrack *target, uint32_t mount,
                                 Fp2RadarEmitZoneEvent emit, void *context);

// Observations other than classes 1 and 2 have no vote. Ties resolve to 2.
uint8_t fp2_radar_vote_pose(const uint32_t *observations, size_t count);


#endif
