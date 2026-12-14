#include "radar_antenna.h"
#include "radar_release_wire.h"
/* Host-only ownership and marshaling. All signal/tracker algorithms are firmware. */
#include "dss_frame.h"
#include "dss_range.h"
#include "mss_settings.h"
#include "mss_person_asset.h"
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { CUBE = 212 * 72 * 12, PLANE = 212 * 12 };
typedef struct {
    Fp2DssWorkspace dss;
    Fp2DssFrameScratch scratch;
    Fp2DssIq16 cube[CUBE], history[FP2_DSS_CLUTTER_FRAMES][PLANE];
    Fp2RadarAntennaConfig antenna;
    Fp2RadarFrameTracker tracker;
    Fp2RadarFrameConfig config;
    Fp2RadarFrameWorkspace mss;
    Fp2RadarZone zones[2];
    Fp2RadarZoneHistory zone_history;
    Fp2RadarHostLink host;
    Fp2MssBootSettings boot;
    Fp2RadarPersonModel model;
    Fp2RadarPersonTrack person[FP2_RADAR_TRACK_SLOTS];
    Fp2RadarPosture posture[FP2_RADAR_TRACK_SLOTS];
    bool configured, processed, occupied;
    uint8_t uart[8192], survey_scratch[FP2_RADAR_BACKGROUND_CELLS];
    size_t uart_size;
    unsigned survey_frames_left;
    bool uart_overflow;
    Fp2RadarTrack published[FP2_RADAR_TRACK_SLOTS];
    size_t published_count;
    Fp2DssIq16 twiddles[256];
    int16_t window[128];
} Bench;
void sim_geometry(int8_t *az, int8_t *el) {
    memcpy(az, fp2_radar_normal_geometry.azimuth, 12);
    memcpy(el, fp2_radar_normal_geometry.elevation, 12);
}
void *sim_create(const uint8_t *record) {
    Bench *b = calloc(1, sizeof(*b));
    if (!b) return NULL;
    b->dss.cube = (Fp2DssRadarCube){b->cube, CUBE, 212, 72, 12, FP2_DSS_CUBE_RANGE_MAJOR};
    b->dss.scratch = &b->scratch;
    Fp2DssIq16 *planes[FP2_DSS_CLUTTER_FRAMES];
    for (unsigned i = 0; i < FP2_DSS_CLUTTER_FRAMES; ++i) planes[i] = b->history[i];
    fp2_dss_clutter_init(&b->dss.history, &b->dss.cube, planes, PLANE);
    b->antenna.geometry = fp2_radar_normal_geometry;
    if (!fp2_radar_load_phase_record(record, 98, &b->antenna.calibration)) { free(b); return NULL; }
    fp2_dss_range_window_coefficients(256, b->window, 128);
    fp2_dss_range_twiddles(256, b->twiddles, 256);
    fp2_radar_default_frame_config(&b->config, 0.1f);
    b->config.finish.departure.near_range = 2;
    b->host.sensitivity = 3;
    b->host.targets_enabled = true;
    fp2_radar_init_frame_tracker(&b->tracker);
    /* Two halves of the native 16-column room grid, using native mask bit order. */
    for (int z = 0; z < 2; ++z) {
        b->zones[z].id = z + 1;
        for (int row = 0; row < 20; ++row)
            for (int col = z * 8; col < (z + 1) * 8; ++col) {
                int bit = row * 16 + col;
                b->zones[z].raw[bit / 8] |= 0x80u >> (bit % 8);
            }
        fp2_radar_expand_zone(b->zones[z].raw, b->zones[z].expanded, 1);
    }
    b->config.room.zones = b->zones;
    b->config.room.zone_count = 2;
    return b;
}
void sim_destroy(void *handle) { free(handle); }

typedef struct { const uint8_t *bytes; size_t size; } FlashInput;
static bool read_asset(void *context, uint32_t address, void *output, size_t size) {
    const FlashInput *flash = context;
    if (address > flash->size || size > flash->size - address) return false;
    memcpy(output, flash->bytes + address, size);
    return true;
}

static void collect_uart(void *context, const uint8_t *frame, size_t size) {
    Bench *b = context;
    if (size > UINT16_MAX || size + 2 > sizeof(b->uart) - b->uart_size) {
        b->uart_overflow = true;
        return;
    }
    b->uart[b->uart_size++] = (uint8_t)size;
    b->uart[b->uart_size++] = (uint8_t)(size >> 8);
    memcpy(b->uart + b->uart_size, frame, size);
    b->uart_size += size;
}

static void begin_learning(void *context) {
    Bench *b = context;
    b->config.room.placement = b->host.mount;
    b->config.finish.departure.directional_motion = b->host.monitoring_mode != 0;
    b->config.finish.departure.near_range = b->host.expansion;
    fp2_radar_flush_tracks(&b->tracker.tracks, &b->config.room, &b->config.finish.departure,
                           fp2_radar_host_track_event, &b->host);
    fp2_radar_begin_background_learning(&b->tracker.background);
    b->host.background_reset_pending = true;
}

int sim_mss_command(void *handle, const uint8_t *wire, size_t size) {
    Bench *b = handle;
    if (!b->configured) return -1;
    b->uart_size = 0;
    b->uart_overflow = false;
    fp2_radar_host_feed(&b->host, wire, size);
    return b->uart_overflow ? -4 : 0;
}

int sim_mss_uart(void *handle, uint8_t *output) {
    const Bench *b = handle;
    if (b->uart_overflow) return -4;
    memcpy(output, b->uart, b->uart_size);
    return (int)b->uart_size;
}

void sim_mss_learning(void *handle, uint32_t *fields, void *background, void *reference,
                       void *visits, void *mask) {
    const Bench *b = handle;
    fields[0] = b->tracker.background.learning;
    fields[1] = b->tracker.background.learning_passes;
    fields[2] = b->boot.has_background;
    fields[3] = b->survey_frames_left;
    fields[4] = b->host.settings_changes;
    memcpy(background, b->tracker.background.background, sizeof(b->tracker.background.background));
    memcpy(reference, b->tracker.background.reference, sizeof(b->tracker.background.reference));
    memcpy(visits, b->tracker.background.visits, sizeof(b->tracker.background.visits));
    memcpy(mask, b->host.fallback_mask, FP2_RADAR_MASK_BYTES);
}

int sim_mss_configure(void *handle, const uint8_t *flash, size_t size) {
    Bench *b = handle;
    if (b->processed || !flash || size < 0x38000) return -1;
    Fp2MssSettingsRecords records;
    memcpy(records.general, flash + FP2_MSS_SETTINGS_ADDRESS, sizeof(records.general));
    memcpy(records.zones, flash + FP2_MSS_ZONE_MASKS_ADDRESS, sizeof(records.zones));
    memcpy(records.room, flash + FP2_MSS_ROOM_MASK_ADDRESS, sizeof(records.room));
    memcpy(records.timeout, flash + FP2_MSS_TIMEOUT_MASK_ADDRESS, sizeof(records.timeout));
    memcpy(records.fallback, flash + FP2_MSS_FALLBACK_MASK_ADDRESS, sizeof(records.fallback));
    memcpy(records.fall, flash + FP2_MSS_FALL_MASK_ADDRESS, sizeof(records.fall));
    memcpy(records.boot_selector, flash + FP2_MSS_BOOT_SELECTOR_ADDRESS, sizeof(records.boot_selector));
    fp2_radar_host_init(&b->host, FP2_RADAR_FIRMWARE_VERSION, collect_uart, b);
    b->host.learn_background = begin_learning;
    b->host.learn_background_context = b;
    fp2_mss_restore_settings(&b->boot, &b->host, &b->config, &records);
    if (!b->boot.has_general) return -2;
    // Analysis observes target reports as if the MCU subscribed after boot.
    // This does not change eligibility, room presence or zone decisions.
    b->host.targets_enabled = true;
    const FlashInput input = {flash, size};
    const bool ready = fp2_mss_person_asset_load(&b->model, read_asset, (void *)&input);
    if (b->host.sensitivity_lock && !ready) return -3;
    b->config.posture = b->posture;
    b->config.classify_posture = b->host.posture_reporting == 1;
    b->config.person_tracks = b->person;
    b->config.person_model = ready ? &b->model : NULL;
    b->config.classify_person = ready && b->host.sensitivity_lock == 1;
    b->config.finish.departure.near_range = b->host.expansion;
    b->config.finish.departure.directional_motion = b->host.monitoring_mode != 0;
    memcpy(b->config.finish.retention.zones, b->host.zone_retention, sizeof(b->host.zone_retention));
    b->configured = true;
    return 0;
}

unsigned sim_mss_configuration(void *handle, uint32_t *fields, uint8_t *zones) {
    const Bench *b = handle;
    fields[0] = b->configured;
    fields[1] = b->config.room.placement;
    fields[2] = b->config.orientation.mount;
    fields[3] = b->config.orientation.scene;
    fields[4] = b->config.orientation.compensate_angle;
    memcpy(fields + 5, &b->config.orientation.angle_degrees, sizeof(float));
    fields[6] = b->host.sensitivity;
    fields[7] = b->config.classify_person;
    fields[8] = b->boot.has_background;
    fields[9] = b->config.classify_posture;
    for (size_t i = 0; i < b->config.room.zone_count; ++i) {
        zones[i * 41] = b->config.room.zones[i].id;
        memcpy(zones + i * 41 + 1, b->config.room.zones[i].raw, 40);
    }
    return (unsigned)b->config.room.zone_count;
}

int sim_mss_occupied(void *handle) { return ((const Bench *)handle)->occupied; }

void sim_mss_project_truth(void *handle, const float *xyz, size_t count, float *output) {
    const Bench *b = handle;
    for (size_t i = 0; i < count; ++i) {
        const float x = xyz[i * 3], y = xyz[i * 3 + 1], z = xyz[i * 3 + 2];
        const float ground = hypotf(x, y);
        Fp2RadarPoint point = {.range=hypotf(ground, z), .azimuth=atan2f(x, y), .elevation=atan2f(z, ground)};
        fp2_radar_orient_points(&point, 1, &b->config.orientation);
        Fp2RadarCartesianPoint projected;
        fp2_radar_project_point(&point, false, FLT_MAX, b->config.room.placement, &projected);
        output[i * 3] = projected.x; output[i * 3 + 1] = projected.y; output[i * 3 + 2] = projected.z;
    }
}

uint32_t sim_mss_truth_zones(void *handle, const float *xyz, size_t count) {
    const Bench *b = handle;
    uint32_t bits = 0;
    for (size_t j = 0; j < b->config.room.zone_count; ++j) {
        for (size_t i = 0; i < count; ++i) {
            if (fp2_radar_zone_contains(b->config.room.zones[j].raw, b->config.room.placement,
                                         xyz[i * 3], xyz[i * 3 + 1])) bits |= UINT32_C(1) << j;
        }
    }
    return bits;
}

/* Explicit pre-frame state for isolated real captures. Canonical history is
   [range][antenna][physical ring slot][Im/Re], in the gather lane order. */
void sim_dss_state(void *handle, Fp2DssIq16 *history, Fp2DssIq16 *conditioned,
                   Fp2RadarAntennaConfig *antenna, unsigned *oldest) {
    Bench *b = handle;
    for (unsigned r = 0; r < 212; ++r)
        for (unsigned a = 0; a < 12; ++a)
            for (unsigned f = 0; f < 8; ++f)
                history[(r * 12 + a) * 8 + f] = b->history[f][a * 212 + r];
    memcpy(conditioned, b->scratch.conditioned, sizeof b->scratch.conditioned);
    memcpy(antenna, &b->antenna, sizeof *antenna);
    *oldest = b->dss.history.oldest;
}
int sim_dss_restore(void *handle, const Fp2DssIq16 *history, const Fp2DssIq16 *conditioned,
                     const Fp2RadarAntennaConfig *antenna, unsigned oldest) {
    if (oldest >= 8) return -1;
    Bench *b = handle;
    for (unsigned r = 0; r < 212; ++r)
        for (unsigned a = 0; a < 12; ++a)
            for (unsigned f = 0; f < 8; ++f)
                b->history[f][a * 212 + r] = history[(r * 12 + a) * 8 + f];
    memcpy(b->scratch.conditioned, conditioned, sizeof b->scratch.conditioned);
    memcpy(&b->antenna, antenna, sizeof *antenna);
    b->dss.history.oldest = (uint8_t)oldest;
    return 0;
}
int sim_dss_replay(void *handle, const Fp2DssIq16 *cube, unsigned frame, unsigned mode,
                    unsigned point_base, Fp2RadarPoint *points, uint8_t *message) {
    Bench *b = handle;
    memcpy(b->cube, cube, sizeof b->cube);
    Fp2RadarFrameDescriptor descriptor;
    if (!fp2_dss_process_frame(&b->dss, &b->antenna, (Fp2DssClutterMode)mode,
                               frame, point_base, &descriptor)) return -1;
    memcpy(points, b->scratch.points.slots[frame & 1], sizeof b->scratch.points.slots[0]);
    fp2_radar_encode_frame(message, &descriptor);
    return 0;
}
void sim_dss_heatmap(void *handle, float *map, float *peaks) {
    Bench *b = handle;
    memcpy(map, b->scratch.heatmap, sizeof b->scratch.heatmap);
    memcpy(peaks, b->scratch.range_peaks, sizeof b->scratch.range_peaks);
}
int sim_range(void *handle, const Fp2DssIq16 *adc, Fp2DssIq16 *cube) {
    Bench *b = handle;
    for (unsigned loop = 0; loop < 72; ++loop) {
        for (unsigned antenna = 0; antenna < 12; ++antenna) {
            Fp2DssIq16 chirp[256], spectrum[256];
            memcpy(chirp, adc + (loop * 12 + antenna) * 256, sizeof chirp);
            if (!fp2_dss_window_range_chirp(chirp, 256, 256, b->window) ||
                !fp2_dss_range_fft(chirp, 256, b->twiddles, spectrum)) return -1;
            for (unsigned r = 0; r < 212; ++r) cube[r * 864 + loop * 12 + antenna] = spectrum[r];
        }
    }
    return 0;
}
/* Replay the exact same point stream into a separately owned production
   tracker. Host-only controlled-SNR experiments never change DSS decisions. */
int sim_track(void *handle, const Fp2RadarPoint *bank, unsigned dynamic_count,
               unsigned static_count, unsigned frame, float *tracks, unsigned *counts) {
    Bench *b = handle;
    Fp2RadarFrameDescriptor descriptor = {.dynamic_count=dynamic_count,
        .static_count=static_count, .frame_number=frame,
        .dss_address=0x007e1000u + (frame & 1u) * sizeof(b->scratch.points.slots[0])};
    counts[0] = dynamic_count;
    counts[1] = static_count;
    if (b->configured) {
        b->uart_size = 0;
        b->uart_overflow = false;
        b->config.room.zone_count = b->host.zone_count;
        b->config.room.placement = b->host.mount;
        b->config.finish.departure.near_range = b->host.expansion;
        b->config.classify_posture = b->host.posture_reporting == 1;
        b->config.classify_person = b->config.person_model && b->host.sensitivity_lock == 1;
        b->config.orientation = (Fp2RadarPointOrientation){b->host.orientation_mount,
            b->host.orientation_scene, b->host.compensate_angle, b->host.angle_degrees};
        memcpy(b->config.finish.retention.zones, b->host.zone_retention, sizeof(b->host.zone_retention));
        if (b->host.start_background_survey) {
            b->host.start_background_survey = false;
            b->survey_frames_left = 50;
            memset(b->survey_scratch, 0, sizeof(b->survey_scratch));
        }
    }
    const Fp2RadarBackgroundCell *background = b->configured && b->boot.has_background ? b->boot.background : NULL;
    if (!fp2_radar_process_frame(&b->tracker, &b->config, &descriptor, bank, background, &b->mss,
        b->configured ? fp2_radar_host_track_event : NULL, b->configured ? &b->host : NULL)) return -2;
    b->processed = true;
    Fp2RadarTrackReport *report = &b->mss.report;
    counts[2] = report->count;
    Fp2RadarZoneHistory *history = b->configured ? &b->host.occupancy : &b->zone_history;
    if (b->configured) {
        if (b->survey_frames_left == 0) {
            if (!fp2_radar_host_frame_report(&b->host, report)) return -3;
            b->published_count = fp2_radar_copy_eligible(history, report->tracks, report->count, b->published);
        }
        if (b->mss.point_pass.background_completed) {
            memcpy(b->boot.background, b->tracker.background.background, sizeof(b->boot.background));
            b->boot.has_background = true;
        }
        if (b->survey_frames_left != 0) {
            ++b->host.report_clock.passes;
            ++b->host.walking_distance.passes;
            fp2_radar_survey_points(b->survey_scratch, bank, dynamic_count + static_count,
                                    &b->config.orientation, b->config.room.placement);
            if (--b->survey_frames_left == 0) {
                fp2_radar_host_background_survey(&b->host, b->survey_scratch);
                fp2_radar_begin_background_learning(&b->tracker.background);
            }
        }
        if (b->uart_overflow) return -4;
    } else if (!fp2_radar_update_zones(history, b->zones, 2, report->tracks, report->count, 0, NULL, NULL)) return -3;
    Fp2RadarTrack eligible[FP2_RADAR_TRACK_SLOTS];
    if (b->configured) {
        counts[2] = (unsigned)b->published_count;
        memcpy(eligible, b->published, counts[2] * sizeof(*eligible));
    } else counts[2] = (unsigned)fp2_radar_copy_eligible(history, report->tracks, report->count, eligible);
    b->occupied = b->configured ? b->host.room_occupied : counts[2] != 0;
    counts[3] = 0;
    for (size_t i = 0; i < b->config.room.zone_count; ++i) counts[3] |= (uint32_t)b->config.room.zones[i].occupied << i;
    for (unsigned i = 0; i < counts[2]; ++i) {
        const Fp2RadarTrack *t = &eligible[i];
        float row[7] = {t->x, t->y, t->vx, t->vy, t->id, t->status, t->zone};
        memcpy(tracks + 7 * i, row, sizeof row);
    }
    return 0;
}

void sim_mss_diagnostic(void *handle, uint32_t *fields, float *active, float *prepared) {
    const Bench *b = handle;
    const Fp2RadarTrackPool *pool = &b->tracker.tracks;
    fields[0] = pool->active_count;
    fields[1] = b->mss.point_pass.dynamic_count;
    fields[2] = b->mss.point_pass.static_count;
    fields[3] = b->mss.report.count;
    for (size_t i = 0; i < pool->active_count; ++i) {
        const Fp2RadarTrackLifecycle *t = &pool->active[i];
        const Fp2RadarTrackEstimate *e = &pool->estimates[t->slot];
        const float row[26] = {t->state[0],t->state[1],t->state[2],t->state[3],t->slot,e->id,
            t->age,t->confirmed,t->counted,t->dynamic_support,t->static_support,t->missed_run,
            t->observed_passes,t->missed_passes,t->confirmation_hold,t->zone,e->point_support,
            e->retirement_reason,e->rejected_centroids,e->reference_window,t->occluded_passes,
            t->origin_x,t->origin_y,e->tag,e->recovery.mode,e->recovery.overlap_slot};
        memcpy(active + i*26, row, sizeof row);
    }
    const size_t total = fields[1] + fields[2];
    for (size_t i = 0; i < total; ++i) {
        const Fp2RadarPreparedPoint *p = &b->mss.points[i];
        const Fp2RadarPointAssociation *a = &b->mss.association.points[i];
        const float row[8] = {p->cartesian.x,p->cartesian.y,p->cartesian.z,
            i < fields[1],p->classification,a->owner,a->tag,a->replaced};
        memcpy(prepared + i*8, row, sizeof row);
    }
}

int sim_frame(void *handle, const Fp2DssIq16 *cube, unsigned frame, float *points,
              float *tracks, unsigned *counts) {
    Bench *b = handle;
    memcpy(b->cube, cube, sizeof b->cube);
    Fp2RadarFrameDescriptor descriptor;
    if (!fp2_dss_process_frame(&b->dss, &b->antenna, FP2_DSS_CLUTTER_PREVIOUS_EIGHT,
                              frame, 0x007e1000, &descriptor)) return -1;
    Fp2RadarPoint *bank = b->scratch.points.slots[frame & 1];
    counts[0] = descriptor.dynamic_count;
    counts[1] = descriptor.static_count;
    memcpy(points, bank, (counts[0] + counts[1]) * sizeof(*bank));
    return sim_track(handle, bank, counts[0], counts[1], frame, tracks, counts);
}

/* Diagnostic seam: production inversion/steering/Capon on a supplied covariance. */
int sim_capon(void *handle, const Fp2DssComplexImRe *covariance, float *spectrum) {
    Bench *b = handle;
    Fp2DssComplexImRe matrix[144], inverse[144], packed[78], steering[203 * 12];
    memcpy(matrix, covariance, sizeof matrix);
    if (!fp2_dss_pack_covariance(matrix, 12, .01f, inverse, packed)) return -1;
    fp2_dss_normal_azimuth(&b->antenna, steering);
    fp2_dss_range_angle_spectrum(packed, steering, 203, true, 1, spectrum);
    return 0;
}
/* Homogeneous SO-CFAR null test: production detector, isolated from angle-pass
   OR gates and range-dependent thresholds; interior cells only are scored. */
unsigned sim_cfar_null(const float *heatmap, unsigned *interior) {
    float thresholds[212], peaks[212] = {0};
    Fp2DssCfarHit hits[212 * 203];
    for (unsigned r = 0; r < 212; ++r) thresholds[r] = 5.f;
    Fp2DssCfarConfig config = {
        .range_count=212, .angle_count=203, .range_window=8, .range_guard=7,
        .range_skip_low=4, .range_skip_high=4, .angle_skip_low=2, .angle_skip_high=2,
        .angle_pass=false, .peak_filter=true, .sidelobe_fraction=0.f,
    };
    size_t count = fp2_dss_cfar(&config, heatmap, thresholds, peaks, hits, 212 * 203);
    *interior = 0;
    for (size_t i = 0; i < count; ++i)
        if (hits[i].range >= 24 && hits[i].range < 180) ++*interior;
    return (unsigned)count;
}
/* Actual calibrated rows, optionally with the coarse fixed-elevation rotation. */
void sim_steering(void *handle, unsigned rotated, Fp2DssComplexImRe *table) {
    Bench *b = handle;
    Fp2DssComplexImRe elevation[107 * 12];
    fp2_dss_normal_steering(&b->antenna, table, elevation);
    if (rotated) fp2_dss_rotate_steering(table, elevation + 53 * 12, 203);
}
