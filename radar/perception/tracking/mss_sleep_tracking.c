#include "mss_sleep_tracking.h"

#include "radar.h"

#include <math.h>
#include <string.h>

_Static_assert(sizeof(Fp2MssSleepPolarPoint) == 16, "mode 9 polar point stride");
_Static_assert(sizeof(Fp2MssSleepPointQuality) == 4, "mode 9 side information stride");

bool fp2_mss_sleep_inside_bed(const Fp2MssSleepBed *bed, float x, float y,
                              float lateral_padding, float length_padding) {
    if (fp2_mss_sleep_reverse_bed_x(bed)) {
        x = -x;
    }
    const float width = (float)bed->width_centimeters / 100.0f;
    if (bed->sleep_zone_mount == 1) {
        x += 0.25f * width;
    } else if (bed->sleep_zone_mount == 2) {
        x -= 0.25f * width;
    }
    const float half_width = 0.5f * width + lateral_padding;
    const float length = (float)bed->length_centimeters / 100.0f + length_padding;
    return x >= -half_width && x <= half_width && y > 0.0f && y <= length;
}

static void project_point(const Fp2MssSleepPolarPoint *point, Fp2RadarCartesianPoint *cartesian) {
    const Fp2RadarPoint polar = {
        .range = point->range,
        .azimuth = point->azimuth,
        .elevation = point->elevation,
        .radial_velocity = point->radial_velocity,
    };
    fp2_radar_project_point(&polar, false, INFINITY, 0, cartesian);
}

static void count_point(Fp2MssSleepTargetFeatures *features, float velocity, int16_t snr) {
    features->snr_sum += (float)snr;
    if (fabsf(velocity) >= 0.45f) {
        ++features->dynamic_points;
    } else {
        ++features->static_points;
    }
}

Fp2MssSleepTargetEvidence fp2_mss_sleep_target_evidence(const Fp2MssSleepBed *bed,
                                                       const Fp2MssSleepPolarPoint *points,
                                                       const Fp2MssSleepPointQuality *quality, size_t count,
                                                       uint32_t frame_number, float target_x, float target_y,
                                                       float near_half_width, float near_half_depth) {
    Fp2MssSleepTargetEvidence result = {.features = {.frame_number = frame_number, .x = target_x, .y = target_y}};
    for (size_t i = 0; i < count; ++i) {
        Fp2RadarCartesianPoint point;
        project_point(&points[i], &point);
        if (!fp2_mss_sleep_inside_bed(bed, point.x, point.y, 0.25f, 0.0f)) {
            ++result.outside_points;
            continue;
        }

        ++result.inside_points;
        const int16_t snr = quality[i].snr;
        if (snr > result.strongest_inside.snr) {
            result.strongest_inside = (Fp2MssSleepPointPeak){.x = point.x, .y = point.y, .snr = snr};
        }
        const float dx = target_x - point.x;
        const float dy = target_y - point.y;
        if (!(dy * dy + dx * dx <= 1.0f)) {
            continue;
        }

        count_point(&result.features, points[i].radial_velocity, snr);
        if (fabsf(dx) <= near_half_width && fabsf(dy) <= near_half_depth) {
            ++result.near_points;
            if (snr > result.strongest_near.snr) {
                result.strongest_near = (Fp2MssSleepPointPeak){.x = point.x, .y = point.y, .snr = snr};
            }
        }
    }
    return result;
}

static bool inside_tracking_area(float x, float y) {
    return x >= -2.0f && x <= 2.0f && y > 0.0f && y <= 2.75f;
}

bool fp2_mss_sleep_refresh_target(const Fp2MssSleepTargetEvidence *evidence) {
    return inside_tracking_area(evidence->features.x, evidence->features.y) &&
           (evidence->near_points >= 30 || evidence->inside_points >= 30 ||
            (evidence->outside_points >= 30 && evidence->outside_points > evidence->inside_points));
}

void fp2_mss_sleep_presence_init(Fp2MssSleepPresence *state) {
    memset(state, 0, sizeof(*state));
    state->bed_status = 1;
    state->near_half_width = state->near_half_depth = 0.5f;
}

Fp2MssSleepInitialEvidence fp2_mss_sleep_initial_evidence(const Fp2MssSleepBed *bed,
                                                         const Fp2MssSleepPolarPoint *points,
                                                         const Fp2MssSleepPointQuality *quality, size_t count,
                                                         uint32_t frame_number, float target_x, float target_y) {
    Fp2MssSleepInitialEvidence result = {.features = {.frame_number = frame_number, .x = target_x, .y = target_y}};
    for (size_t i = 0; i < count; ++i) {
        Fp2RadarCartesianPoint point;
        project_point(&points[i], &point);
        const float dx = target_x - point.x;
        const float dy = target_y - point.y;
        if (!(dy * dy + dx * dx <= 1.0f)) {
            continue;
        }
        count_point(&result.features, points[i].radial_velocity, quality[i].snr);
        if (fp2_mss_sleep_inside_bed(bed, point.x, point.y, 0.25f, 0.0f)) {
            ++result.nearby_in_bed;
        }
    }
    return result;
}

static void clear_acquired_timers(Fp2MssSleepPresence *state) {
    state->acquired_frames = state->acquired_near_frames = state->acquired_peak_points = 0;
}

static void release_retained_track(Fp2MssSleepPresence *state) {
    state->last_absence_frames = state->absence_frames;
    state->tracker_locked = 0;
    state->acquired = 0;
    state->absence_frames = 0;
    clear_acquired_timers(state);
}

static void begin_acquired_history(Fp2MssSleepPresence *state) {
    state->acquired = 1;
    state->last_absence_frames = 0;
    state->acquire_pending = 0;
    state->bed_status = 0;
    clear_acquired_timers(state);
    memset(state->absence, 0, sizeof(state->absence));
}

void fp2_mss_sleep_acquire_target(Fp2MssSleepPresence *state, const Fp2MssSleepBed *bed,
                                  const Fp2MssSleepInitialEvidence *evidence, bool has_target) {
    if (has_target && evidence->nearby_in_bed != 0) {
        state->absence_frames = 0;
    }
    if (!has_target || evidence->nearby_in_bed < 6 || !(evidence->features.snr_sum > 0.0f) ||
        !fp2_mss_sleep_inside_bed(bed, evidence->features.x, evidence->features.y, 0.25f, 0.0f)) {
        state->acquire_pending = 0;
        return;
    }
    if (state->acquire_pending != 0) {
        state->tracker_locked = 1;
        begin_acquired_history(state);
    } else if (evidence->nearby_in_bed >= 30) {
        state->acquire_pending = 1;
        state->peak_inside_points = evidence->nearby_in_bed;
        state->target_frames = 0;
    }
}

Fp2MssSleepRetainedTrack fp2_mss_sleep_update_retained(Fp2MssSleepPresence *state,
                                                     const Fp2MssSleepTargetEvidence *evidence,
                                                     bool position_stable) {
    Fp2MssSleepRetainedTrack result = {
        .x = evidence->features.x,
        .y = evidence->features.y,
        .inside_tracking_area = inside_tracking_area(evidence->features.x, evidence->features.y),
        .refresh_requested = fp2_mss_sleep_refresh_target(evidence),
    };
    ++state->absence_frames;
    ++state->target_frames;
    const uint32_t inside = evidence->inside_points;
    const uint32_t outside = evidence->outside_points;
    if (inside != 0 || outside != 0) {
        if (inside != 0) {
            state->absence_frames = 0;
        }
        if (inside > state->peak_inside_points) {
            state->peak_inside_points = inside;
        }
        if (outside < 30 && (inside >= 30 || evidence->near_points >= 30)) {
            const Fp2MssSleepPointPeak *peak = evidence->near_points >= 30 ? &evidence->strongest_near
                                                                          : &evidence->strongest_inside;
            result.x = peak->x;
            result.y = peak->y;
        }
        if (inside >= 30) {
            state->acquired = 1;
            clear_acquired_timers(state);
            memset(state->absence, 0, sizeof(state->absence));
        }
        if (state->acquired == 1 && state->absence_frames == 0) {
            ++state->acquired_near_frames;
        }
        if (inside > state->acquired_peak_points) {
            state->acquired_peak_points = inside;
        }
    }
    if (state->departure_evidence < 3) {
        if (state->acquired == 1 && outside >= 30 && !position_stable) {
            ++state->departure_evidence;
        } else {
            state->departure_evidence = 0;
        }
    }
    return result;
}

void fp2_mss_sleep_limit_tracker_jump(const Fp2MssSleepTargetEvidence *evidence, float previous_x,
                                      float previous_y, float *candidate_x, float *candidate_y) {
    if (evidence->near_points < 30 && evidence->inside_points < 30 &&
        (fabsf(*candidate_x - previous_x) > 0.5f || fabsf(*candidate_y - previous_y) > 0.5f)) {
        *candidate_x = previous_x;
        *candidate_y = previous_y;
    }
}

void fp2_mss_sleep_update_bed(Fp2MssSleepPresence *state, const Fp2MssSleepBed *bed,
                              float target_x, float target_y, uint8_t reporting_mode) {
    if (state->departure_evidence == 3 && !fp2_mss_sleep_inside_bed(bed, target_x, target_y, 0.25f, 0.0f)) {
        if (state->bed_status == 0) {
            state->bed_status = 1;
        }
        if (state->tracker_locked != 1) {
            state->departure_evidence = 0;
        } else if (reporting_mode == 1) {
            release_retained_track(state);
            state->departure_evidence = 0;
        }
    }
    if (state->bed_status == 1 && fp2_mss_sleep_inside_bed(bed, target_x, target_y, 0.0f, 0.0f)) {
        state->bed_status = 0;
        state->departure_evidence = 0;
    }
}

bool fp2_mss_sleep_update_area_presence(Fp2MssSleepPresence *state, uint8_t area_presence) {
    state->presence = area_presence == 1 ? state->tracker_locked : 0;
    if (state->presence == 1 && state->previous_presence == 0) {
        begin_acquired_history(state);
        state->target_frames = 0;
    } else if (state->presence == 0 && state->previous_presence == 1) {
        release_retained_track(state);
        state->bed_status = 1;
        state->departure_evidence = 0;
    }
    state->previous_presence = state->presence;
    return state->presence != 0;
}

void fp2_mss_sleep_update_tracking_timeout(Fp2MssSleepPresence *state, const Fp2MssSleepBed *bed,
                                           float target_x, float target_y, uint8_t reporting_mode,
                                           bool checked_tracking_area) {
    if (checked_tracking_area) {
        state->near_half_width = state->acquired == 1 && state->acquired_frames <= 450 ? 0.6f : 0.3f;
        state->near_half_depth = 0.7f;
    }
    const bool inside_bed = fp2_mss_sleep_inside_bed(bed, target_x, target_y, 0.0f, 0.0f);
    if (state->tracker_locked != 1 || (state->acquired == 1 && ++state->acquired_frames > 2700)) {
        state->acquired = 0;
        clear_acquired_timers(state);
    }
    const uint32_t limit = reporting_mode == 3 ? 2400 : (reporting_mode == 2 ? 1600 : 800);
    if (state->tracker_locked == 1 && state->absence_frames >= limit && (!inside_bed || reporting_mode == 3)) {
        release_retained_track(state);
    }

    memmove(state->absence, state->absence + 1, sizeof(state->absence) - 1);
    state->absence[sizeof(state->absence) - 1] = state->absence_frames != 0;
    if (reporting_mode == 2 && state->acquired == 1) {
        if (state->absence_frames >= 450) {
            release_retained_track(state);
        } else if (state->acquired_frames > 450 && state->departure_evidence == 3 && inside_bed) {
            state->departure_evidence = 0;
        }
    }
    if (state->absence_frames > state->last_absence_frames) {
        state->last_absence_frames = state->absence_frames;
    }
}

bool fp2_mss_sleep_observe_range(Fp2MssSleepRangeHistory *history, float target_x, float target_y,
                                 float *distance) {
    const float current = (float)sqrt((double)(target_y * target_y + target_x * target_x));
    if (current < 2.0f) {
        history->distances[history->next] = current;
        history->next = (history->next + 1) % FP2_MSS_SLEEP_RANGE_HISTORY;
    }
    float sum = 0.0f;
    for (unsigned i = 0; i < FP2_MSS_SLEEP_RANGE_HISTORY; ++i) {
        sum += history->distances[i];
    }
    const float average = sum / FP2_MSS_SLEEP_RANGE_HISTORY;
    for (unsigned i = 0; i < FP2_MSS_SLEEP_RANGE_HISTORY; ++i) {
        const float sample = history->distances[i];
        if (sample < 0.2f || fabsf(sample - average) > 0.2f) {
            return false;
        }
    }
    if (!(fabs((double)(average - history->stable_distance)) < 0.2)) {
        history->stable_distance = average;
    }
    *distance = history->stable_distance;
    return true;
}
