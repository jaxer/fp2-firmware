#include "radar_antenna.h"
/* Host seams for the production mode 8 frame and mode 9 cloud/vital workers.
   No capture, physical addresses, mailbox I/O, or replacement DSP kernels. */
#include "dss_fall_frame.h"
#include "dss_sleep_cloud.h"
#include "dss_sleep_vitals.h"
#include <stdlib.h>
#include <string.h>

typedef struct {
    Fp2DssFallFrame frame;
    Fp2DssPointBanks banks;
} Fall;

typedef struct {
    Fp2DssSleepCloud cloud;
    Fp2DssSleepCloudProfile profile;
    Fp2DssSleepCube cube[2];
    Fp2RadarSleepHeatmapBuffer heatmap;
    Fp2RadarSleepPoints points;
    Fp2DssSleepVitalState vitals;
    Fp2RadarSleepDspVitals record;
} Sleep;

void *sim_modes_fall_create(const Fp2DssFallModel *model, const uint8_t *record) {
    Fall *state = calloc(1, sizeof(*state));
    Fp2RadarAntennaConfig antenna = {.geometry = fp2_radar_normal_geometry};
    if (state == NULL || !fp2_dss_fall_frame_init(&state->frame) ||
        !fp2_radar_load_phase_record(record, FP2_RADAR_PHASE_RECORD_SIZE, &antenna.calibration)) {
        free(state);
        return NULL;
    }
    if (model != NULL) { *state->frame.model = *model; }
    else { memset(state->frame.model, 0, sizeof(*state->frame.model)); }
    fp2_dss_fall_frame_set_antenna(&antenna);
    return state;
}

int sim_modes_fall_step(Fall *state, const Fp2DssIq16 *cube, unsigned number,
                         Fp2RadarPoint *points, unsigned counts[2], float metrics[82]) {
    memcpy(state->frame.cube.bins, cube, state->frame.cube.capacity * sizeof(*cube));
    Fp2RadarFallFrameMessage result = {0};
    if (!fp2_dss_fall_frame_process(&state->frame, &state->banks, 0x7e1000, number, &result)) {
        return -1;
    }
    counts[0] = result.cloud.dynamic_count;
    counts[1] = result.cloud.static_count;
    memcpy(points, state->banks.slots[number & 1], (counts[0] + counts[1]) * sizeof(*points));
    metrics[0] = result.fall_score;
    metrics[1] = result.presence_level;
    memcpy(metrics + 2, result.presence_bins, sizeof(result.presence_bins));
    return 0;
}

void *sim_modes_sleep_create(const Fp2DssSleepCloudProfile *profile, const uint8_t *record) {
    Sleep *state = calloc(1, sizeof(*state));
    Fp2RadarPhaseCalibration phase;
    if (state == NULL || !fp2_radar_load_phase_record(record, FP2_RADAR_PHASE_RECORD_SIZE, &phase) ||
        !fp2_dss_sleep_cloud_init(&state->cloud, &phase) || !fp2_dss_sleep_vitals_init(&state->vitals)) {
        free(state);
        return NULL;
    }
    state->profile = *profile;
    return state;
}

unsigned sim_modes_sleep_step(Sleep *state, const Fp2DssSleepCube cube[2],
                               Fp2RadarSleepPolarPoint *points, Fp2RadarSleepPointQuality *quality,
                               Fp2RadarSleepHeatmapBuffer *heatmap) {
    Fp2RadarSleepBenchmarks timing = {0};
    memcpy(state->cube, cube, sizeof(state->cube));
    fp2_dss_sleep_cloud(&state->cloud, &state->profile, state->cube, &state->heatmap, &state->points, &timing);
    memcpy(points, state->points.points, state->points.count * sizeof(*points));
    memcpy(quality, state->points.quality, state->points.count * sizeof(*quality));
    *heatmap = state->heatmap;
    return state->points.count;
}

void sim_modes_sleep_vitals(Sleep *state, const Fp2DssComplexImRe *iq,
                             float activity, unsigned qualifier, void *record) {
    fp2_dss_sleep_measure_vitals(&state->vitals, iq, activity, (uint8_t)qualifier, &state->record);
    memcpy(record, &state->record, sizeof(state->record));
}

void sim_modes_destroy(void *state) { free(state); }
