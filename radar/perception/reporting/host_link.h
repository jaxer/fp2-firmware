#ifndef FP2_RADAR_HOST_LINK_H
#define FP2_RADAR_HOST_LINK_H

#include "radar.h"
#include "mss_fall.h"
#include "radar_install_wire.h"
#include "radar_readback_wire.h"
#include "radar_retire_wire.h"
#include "radar_release_wire.h"
#include "wire_frame.h"

// Maintaining host_link.c: command decoding, report clocks, scene/settings
// mutation and deferred output share this caller-owned state. Preserve its ABI
// and callback lifetime; copied structs are also ARM flight-recorder snapshots.
// REPORT payloads defer without consuming sequence numbers. RESPONSE bypasses
// deferral with sequence 4. Flush detaches the buffer first, preserves FIFO and
// leaves it detached after overflow; callers explicitly start the next batch.
// Splitting handlers/codecs into other objects can change inlining, loaded-byte
// order and side-effect order; keep these handlers together.

// Each callback receives one complete frame. Copy it before returning if the
// transport queues output. Calls on a link run on the radar application task.
typedef void (*Fp2RadarHostWrite)(void *context, const uint8_t *frame, size_t size);

typedef struct {
    size_t size;
    uint8_t bytes[4096];
} Fp2RadarHostReportBuffer;

typedef enum {
    FP2_RADAR_SETTINGS_GENERAL,
    FP2_RADAR_SETTINGS_ZONES,
    FP2_RADAR_SETTINGS_TIMEOUT,
    FP2_RADAR_SETTINGS_INTERFERENCE,
    FP2_RADAR_SETTINGS_ROOM,
    FP2_RADAR_SETTINGS_FALL,
    FP2_RADAR_SETTINGS_BOOT_SELECTOR,
    FP2_RADAR_SETTINGS_RECORDS,
} Fp2RadarSettingsSlot;

enum {
    FP2_RADAR_SCENE_NORMAL = 3,
    FP2_RADAR_SCENE_FALL = 8,
    FP2_RADAR_SCENE_SLEEP = 9,
    FP2_RADAR_FALL_MASK_PRESENT = 1234,
    FP2_RADAR_SLEEP_BED_CALIBRATED = 0x5a,
};

typedef struct {
    uint32_t fall_sensitivity;
    uint32_t sleep_zone_mount;
    uint32_t sleep_zone_size;
    uint16_t fall_mask_marker;
    uint16_t fall_delay;
    uint16_t bed_height;
    uint16_t installation_height;
    uint16_t installation_height_state;
    uint16_t sleep_bed_threshold;
    uint8_t sleep_bed_marker;
    uint8_t fall_mask[FP2_RADAR_MASK_BYTES];
} Fp2RadarSceneSettings;

typedef struct {
    float position[FP2_RADAR_TRACK_SLOTS][2];
    uint32_t passes;
    uint32_t centimeters;
    uint8_t enabled;
} Fp2RadarWalkingDistance;

typedef struct {
    uint32_t realtime_passes;
    uint32_t peak_passes;
    uint16_t last_realtime;
    uint16_t last_room_peak;
    uint8_t enabled;
    uint8_t peaks[FP2_RADAR_MAX_ZONES + 1];
    uint8_t last_zone_peaks[FP2_RADAR_MAX_ZONES + 1];
} Fp2RadarMemberTracking;

typedef struct {
    uint32_t window_passes;
    uint32_t visit_report_passes;
    uint16_t pending_visits;
    uint8_t count_visits;
    uint8_t report_dwell;
    uint8_t previous_zones[FP2_RADAR_TRACK_SLOTS];
    uint16_t visits[FP2_RADAR_MAX_ZONES + 1];
    uint32_t dwell_passes[FP2_RADAR_MAX_ZONES + 1];
} Fp2RadarVisitStatistics;

typedef struct {
    uint16_t version;
    uint8_t next_sequence;
    uint8_t scene_mode;
    uint8_t requested_scene_mode;
    uint8_t mount;
    uint8_t expansion;
    uint8_t sensitivity;
    uint32_t monitoring_mode;
    uint32_t orientation_mount;
    uint32_t orientation_scene;
    float angle_degrees;
    bool compensate_angle;
    bool orientation_scene_updated;
    uint8_t sensitivity_lock;
    uint8_t saved_sensitivity;
    bool sleep_enabled;
    bool scene_change_requested;
    bool update_requested;
    bool targets_enabled;
    bool room_occupied;
    uint16_t receive_size;
    uint8_t zone_count;
    uint8_t settings_changes;
    uint8_t temperature_queries;
    uint8_t timeout_zone_mode;
    uint8_t posture_reporting;
    uint8_t last_posture[FP2_RADAR_TRACK_SLOTS];
    bool start_background_survey;
    bool start_fall_calibration;
    bool background_reset_pending;
    bool start_automatic_edge;
    bool configuring_bed;
    uint8_t bed_calibration_passes;
    Fp2RadarSceneSettings scene_settings;
    Fp2RadarZone zones[FP2_RADAR_MAX_ZONES];
    Fp2RadarTrackZoneRetention zone_retention[FP2_RADAR_MAX_ZONES + 1];
    uint8_t zone_close_away_suppressed[FP2_RADAR_MAX_ZONES + 1];
    uint8_t room_mask[FP2_RADAR_MASK_BYTES];
    uint8_t timeout_mask[FP2_RADAR_MASK_BYTES];
    uint8_t fallback_mask[FP2_RADAR_MASK_BYTES];
    Fp2RadarZoneHistory occupancy;
    Fp2RadarMemberTracking members;
    Fp2RadarVisitStatistics visit_statistics;
    Fp2RadarWalkingDistance walking_distance;
    union {
        Fp2RadarTrack fall_previous_target;
        // Applications are exclusive: normal reuses the fall snapshot storage.
        uint8_t normal_previous_zones[FP2_RADAR_TRACK_SLOTS];
    };
    uint8_t fall_previous_zone;
    bool fall_target_present;
    Fp2RadarReportClock report_clock;
    bool sent_motion;
    uint8_t receive[FP2_WIRE_MAX_FRAME];
    Fp2RadarHostReportBuffer *deferred_reports;
    void (*learn_background)(void *context);
    void *learn_background_context;
    Fp2RadarHostWrite write;
    void *write_context;
    bool (*release_control)(void *context, Fp2ReleaseMessage *message);
    void *release_control_context;
    bool (*install_control)(void *context, Fp2InstallMessage *message, const uint8_t *block);
    void *install_control_context;
    // Erase both release bank headers (return to the factory application). Release 1001+.
    bool (*retire_control)(void *context);
    void *retire_control_context;
} Fp2RadarHostLink;

typedef enum {
    FP2_RADAR_SLEEP_CALIBRATION_WAITING,
    FP2_RADAR_SLEEP_CALIBRATION_SAVE,
    FP2_RADAR_SLEEP_CALIBRATION_RESTART,
} Fp2RadarSleepCalibrationAction;

void fp2_radar_host_init(Fp2RadarHostLink *link, uint16_t version, Fp2RadarHostWrite write,
                         void *context);
void fp2_radar_host_feed(Fp2RadarHostLink *link, const uint8_t *data, size_t count);
void fp2_radar_host_heartbeat(Fp2RadarHostLink *link);
void fp2_radar_host_temperature(Fp2RadarHostLink *link, bool response, uint16_t value);
void fp2_radar_host_working_mode(Fp2RadarHostLink *link);
void fp2_radar_host_query_angle(Fp2RadarHostLink *link);
void fp2_radar_host_query_orientation(Fp2RadarHostLink *link);
void fp2_radar_host_flush_reports(Fp2RadarHostLink *link, Fp2RadarHostReportBuffer *reports);
#ifdef FP2_RADAR_CAPTURE
void fp2_radar_host_capture_report(Fp2RadarHostLink *link, uint16_t id, uint32_t value);
#endif
void fp2_radar_host_fall_calibration_complete(Fp2RadarHostLink *link);
uint16_t fp2_radar_host_sleep_bed_threshold(const Fp2RadarHostLink *link);
void fp2_radar_host_sleep_calibration_complete(Fp2RadarHostLink *link, uint16_t threshold);
// Advance once after a sleep frame and report any due settings write or reset.
Fp2RadarSleepCalibrationAction fp2_radar_host_sleep_calibration_tick(Fp2RadarHostLink *link);
void fp2_radar_host_sleep_emit(void *context, uint8_t operation, const uint8_t *payload, size_t size);
void fp2_radar_host_fall_release_track(Fp2RadarHostLink *link);
void fp2_radar_host_scene_ack(Fp2RadarHostLink *link, bool accepted);
void fp2_radar_host_update_ack(Fp2RadarHostLink *link, bool accepted);
void fp2_radar_host_sleep_status(Fp2RadarHostLink *link);
void fp2_radar_host_background_survey(Fp2RadarHostLink *link,
                                     const uint8_t hits[FP2_RADAR_BACKGROUND_CELLS]);
void fp2_radar_host_edge_candidate(Fp2RadarHostLink *link, const uint8_t mask[FP2_RADAR_MASK_BYTES]);
void fp2_radar_host_track_event(void *context, Fp2RadarTrackEvent event, uint8_t value);

// Publish projected tracks in native coordinates and advance report and zone
// timers by one frame. Reject invalid track IDs before sending.
bool fp2_radar_host_tracks(Fp2RadarHostLink *link, const Fp2RadarTrack *tracks, size_t count);
// Normal frame reports include the position-hold flag needed for zone
// boundary hysteresis before UART and eligibility consumers.
bool fp2_radar_host_frame_report(Fp2RadarHostLink *link, const Fp2RadarTrackReport *report);

// Publish mode 8 target and alarm reports after the host task's startup gate.
// Pass NULL when the tracker reports an empty slot. The target uses coordinates
// relative to the radar. Configured zones use coordinates relative to the room.
void fp2_radar_host_fall_frame(Fp2RadarHostLink *link, Fp2RadarFallStatus *reported_alarm,
                               const Fp2RadarFallReport *report, bool release_track);

typedef struct {
    uint64_t frames;
    Fp2RadarFallStatus reported_alarm;
} Fp2RadarFallHostClock;

// Advance the mode 8 application report clock after a DSP frame. The radar
// version heartbeat runs during warmup as well as after reports are enabled.
void fp2_radar_host_fall_tick(Fp2RadarHostLink *link, Fp2RadarFallHostClock *clock,
                              const Fp2RadarFallReport *report, bool release_track);

#endif
