#include "mss_sleep_scene.h"
#include "radar_points.h"

#include "mss_sleep_cloud.h"

#include <string.h>

_Static_assert(FP2_RADAR_SLEEP_POINT_CAPACITY <= (int)FP2_MSS_SLEEP_GTRACK_POINTS, "Tracker point capacity");
_Static_assert(sizeof(Fp2RadarSleepPointBuffer) == FP2_DSS_SLEEP_POINT_RESULT_BYTES, "DPM point length");
_Static_assert(sizeof(Fp2RadarSleepStatsBuffer) == FP2_DSS_SLEEP_STATS_RESULT_BYTES, "DPM stats length");

bool fp2_mss_sleep_scene_init(Fp2MssSleepScene *state, uint16_t saved_bed_threshold) {
    memset(state, 0, sizeof(*state));
    fp2_mss_sleep_area_angles(&state->angles);
    fp2_mss_sleep_area_init(&state->area, &state->calibration, saved_bed_threshold);
    state->area_departure_limit = state->area.departure_limit;
    fp2_mss_sleep_presence_init(&state->presence);
    fp2_mss_sleep_process_init(&state->processing);
    return fp2_mss_sleep_gtrack_init(&state->tracker);
}

static Fp2MssSleepTargetFeatures acquire_target(Fp2MssSleepScene *state, const Fp2MssSleepBed *bed,
                                                 size_t count, uint32_t frame_number) {
    const Fp2MssSleepGtrackReport *report = fp2_mss_sleep_gtrack_step(&state->tracker, state->cloud,
                                                                     state->quality, count);
    Fp2MssSleepInitialEvidence evidence = {.features = {
        .frame_number = frame_number, .x = state->previous_x, .y = state->previous_y,
    }};
    const bool found = count != 0 && report->target_count != 0;
    if (found) {
        state->ever_acquired_target = true;
        state->retained_bank = report->bank;
        state->retained_x = report->target.position[0];
        state->retained_y = report->target.position[1];
        evidence = fp2_mss_sleep_initial_evidence(bed, state->cloud, state->quality, count, frame_number,
                                                   state->retained_x, state->retained_y);
    }
    fp2_mss_sleep_acquire_target(&state->presence, bed, &evidence, found);
    return evidence.features;
}

static Fp2MssSleepTargetFeatures follow_target(Fp2MssSleepScene *state, const Fp2MssSleepSceneSettings *settings,
                                                size_t count, uint32_t frame_number) {
    Fp2MssSleepTargetEvidence evidence = fp2_mss_sleep_target_evidence(
        &settings->bed, state->cloud, state->quality, count, frame_number, state->retained_x, state->retained_y,
        state->presence.near_half_width, state->presence.near_half_depth);
    const Fp2MssSleepRetainedTrack retained = fp2_mss_sleep_update_retained(
        &state->presence, &evidence, fp2_mss_sleep_positions_stable(&state->processing, 0.5f));
    state->retained_x = retained.x;
    state->retained_y = retained.y;

    if (retained.refresh_requested) {
        state->tracker.next_bank = state->retained_bank;
        const Fp2MssSleepGtrackReport *report = fp2_mss_sleep_gtrack_step(&state->tracker, state->cloud,
                                                                         state->quality, count);
        if (report->target_count != 0) {
            state->retained_bank = report->bank;
            state->retained_x = report->target.position[0];
            state->retained_y = report->target.position[1];
        }
        fp2_mss_sleep_limit_tracker_jump(&evidence, state->previous_x, state->previous_y,
                                         &state->retained_x, &state->retained_y);
    }
#if defined(FP2_SLEEP_BENCH_PAIR) && defined(FP2_RADAR_BENCH)
    state->gate.inside = evidence.inside_points;
    state->gate.outside = evidence.outside_points;
    state->gate.near_points = evidence.near_points;
    state->gate.absence = state->presence.absence_frames;
    state->gate.acquired_frames = state->presence.acquired_frames;
    state->gate.departure_evidence = state->presence.departure_evidence;
#endif
    if (retained.inside_tracking_area) {
        evidence.features.x = state->retained_x;
        evidence.features.y = state->retained_y;
        fp2_mss_sleep_update_bed(&state->presence, &settings->bed, evidence.features.x, evidence.features.y,
                                  settings->reporting_mode);
    }
#if defined(FP2_SLEEP_BENCH_PAIR) && defined(FP2_RADAR_BENCH)
    state->gate.after_bed = state->presence.tracker_locked;
#endif
    fp2_mss_sleep_update_tracking_timeout(&state->presence, &settings->bed, evidence.features.x, evidence.features.y,
                                           settings->reporting_mode, retained.inside_tracking_area);
    return evidence.features;
}

Fp2MssSleepSceneResult fp2_mss_sleep_scene_frame(Fp2MssSleepScene *state,
                                                 const Fp2MssSleepSceneSettings *settings,
                                                 const Fp2MssSleepSceneFrame *frame,
                                                 const Fp2MssSleepScenePort *port) {
    const float energy = fp2_mss_sleep_area_energy(&state->angles, &settings->bed, frame->heatmap);
#if defined(FP2_SLEEP_BENCH_PAIR) && defined(FP2_RADAR_BENCH)
    memset(&state->gate, 0, sizeof(state->gate));
    state->gate.before = state->area;
    state->gate.before.pending_energy = energy;
    state->gate.before.acquired = state->area_acquired;
    state->gate.before.departure_limit = state->area_departure_limit;
    state->gate.locked = state->presence.tracker_locked;
    state->gate.present = state->presence.presence;
#endif
    Fp2MssSleepSceneResult result = {.area = fp2_mss_sleep_update_area(
        &state->area, &state->calibration, energy, state->area_acquired, state->area_departure_limit,
        settings->reports.configuring_bed)};
    if (result.area.save_threshold) {
        port->calibrated_bed(port->context, result.area.threshold_to_save);
    }

    const float pitch = settings->pitch_compensation == 1
        ? 0x1.921fb6p+1f * ((90.0f - settings->mounting_angle_degrees) / 180.0f) : 0.0f;
    float mean_velocity;
    const size_t count = fp2_mss_sleep_prepare_cloud(&settings->bed, pitch, frame->points, frame->quality,
                                                      frame->point_count, state->cloud, state->quality, &mean_velocity);
    const Fp2MssSleepTargetFeatures target = state->presence.tracker_locked
        ? follow_target(state, settings, count, frame->frame_number)
        : acquire_target(state, &settings->bed, count, frame->frame_number);

#if defined(FP2_SLEEP_BENCH_PAIR) && defined(FP2_RADAR_BENCH)
    state->gate.after_timeout = state->presence.tracker_locked;
#endif
    if (!state->ever_acquired_target) {
        // Before the first acquisition only the area estimator updates the
        // departure limit. Keep its recalibration for the next frame.
        state->area_departure_limit = state->area.departure_limit;
        const Fp2MssSleepReportFrame report = {.in_bed = state->presence.bed_status};
        fp2_mss_sleep_report_frame(&state->processing.reports, &settings->reports, &report,
                                    port->report, port->context);
        return result;
    }

    state->previous_x = target.x;
    state->previous_y = target.y;
    state->area_acquired = state->presence.acquired != 0;
    state->area_departure_limit = state->presence.bed_status == 1 ? 15 : 30;
    const bool present = fp2_mss_sleep_update_area_presence(&state->presence, state->area.presence);
    result.range_changed = fp2_mss_sleep_observe_range(&state->range, target.x, target.y, &result.target_range);

    const Fp2MssSleepProcessFrame process_frame = {
        .target = target,
        .presence = present,
        .in_bed = state->presence.bed_status,
        .inside_padded_bed = fp2_mss_sleep_inside_bed(&settings->bed, target.x, target.y, 0.25f, 0.0f),
    };
#if defined(FP2_SLEEP_BENCH_VITALS) || defined(FP2_SLEEP_BENCH_PAIR)
    result.vital_input = process_frame;
#endif
    result.processed_target = fp2_mss_sleep_process_frame(&state->processing, &settings->reports, &process_frame,
                                                            frame->vitals, sizeof(*frame->vitals),
                                                            port->report, port->context);
    result.measurement_gate = state->processing.dsp_measurement_gate;
    result.sleep_stage = state->processing.dsp_sleep_stage;
    return result;
}

bool fp2_mss_sleep_scene_view(const Fp2DssSleepResult *result, Fp2MssSleepSceneFrame *frame) {
    uint32_t cloud_address, stats_address, vitals_address;
    if (!fp2_radar_dss_to_mss(result->points, sizeof(Fp2RadarSleepPointBuffer), &cloud_address) ||
        !fp2_radar_dss_to_mss(result->stats, sizeof(Fp2RadarSleepStatsBuffer), &stats_address) ||
        !fp2_radar_dss_to_mss(result->vitals, sizeof(Fp2MssSleepDspVitals), &vitals_address)) {
        return false;
    }

    const Fp2RadarSleepPointBuffer *cloud = (const Fp2RadarSleepPointBuffer *)(uintptr_t)cloud_address;
    uint32_t heatmap_address;
    if (cloud->subframe != 0 || cloud->cloud.count > FP2_RADAR_SLEEP_POINT_CAPACITY ||
        !fp2_radar_dss_to_mss(cloud->heatmap_address, sizeof(Fp2RadarSleepHeatmapBuffer), &heatmap_address)) {
        return false;
    }

    const Fp2RadarSleepStatsBuffer *stats = (const Fp2RadarSleepStatsBuffer *)(uintptr_t)stats_address;
    const Fp2RadarSleepHeatmapBuffer *heatmap = (const Fp2RadarSleepHeatmapBuffer *)(uintptr_t)heatmap_address;
    *frame = (Fp2MssSleepSceneFrame){
        .heatmap = heatmap->power,
        .points = cloud->cloud.points,
        .quality = cloud->cloud.quality,
        .vitals = (const Fp2MssSleepDspVitals *)(uintptr_t)vitals_address,
        .frame_number = stats->frame_number,
        .point_count = cloud->cloud.count,
    };
    return true;
}
