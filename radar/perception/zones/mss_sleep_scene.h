#ifndef FP2_RADAR_MSS_SLEEP_SCENE_H
#define FP2_RADAR_MSS_SLEEP_SCENE_H

#include "mss_sleep_area.h"
#include "mss_sleep_gtrack.h"
#include "radar_sleep_result.h"

typedef struct {
    Fp2MssSleepBed bed;
    Fp2MssSleepReportSettings reports;
    float mounting_angle_degrees;
    uint8_t pitch_compensation;
    uint8_t reporting_mode;
} Fp2MssSleepSceneSettings;

typedef struct {
    const float (*heatmap)[FP2_MSS_SLEEP_AREA_RANGE_STRIDE];
    const Fp2MssSleepPolarPoint *points;
    const Fp2MssSleepPointQuality *quality;
    const Fp2MssSleepDspVitals *vitals;
    uint32_t frame_number;
    size_t point_count;
} Fp2MssSleepSceneFrame;

typedef struct {
    Fp2MssSleepAreaResult area;
    float target_range;
    float measurement_gate;
    float sleep_stage;
    bool range_changed;
    bool processed_target;
#if defined(FP2_SLEEP_BENCH_VITALS) || defined(FP2_SLEEP_BENCH_PAIR)
    Fp2MssSleepProcessFrame vital_input;
#endif
} Fp2MssSleepSceneResult;

typedef struct {
    Fp2MssSleepReportEmit report;
    void (*calibrated_bed)(void *context, uint16_t threshold);
    void *context;
} Fp2MssSleepScenePort;

typedef struct {
    Fp2MssSleepAreaAngles angles;
    Fp2MssSleepArea area;
    Fp2MssSleepAreaCalibration calibration;
    Fp2MssSleepPresence presence;
    Fp2MssSleepRangeHistory range;
    Fp2MssSleepProcessState processing;
    Fp2MssSleepGtrack tracker;
    Fp2MssSleepPolarPoint cloud[FP2_MSS_SLEEP_GTRACK_POINTS];
    Fp2MssSleepPointQuality quality[FP2_MSS_SLEEP_GTRACK_POINTS];
    float retained_x;
    float retained_y;
    float previous_x;
    float previous_y;
    uint8_t retained_bank;
    bool ever_acquired_target;
    bool area_acquired;
    uint16_t area_departure_limit;
#if defined(FP2_SLEEP_BENCH_PAIR) && defined(FP2_RADAR_BENCH)
    // Capture inputs before the area calculation shifts out its oldest
    // energy and before any exit branch clears the retained counters.
    struct {
        Fp2MssSleepArea before;
        uint16_t absence, acquired_frames, inside, outside, near_points;
        uint8_t locked, present, departure_evidence, after_bed, after_timeout;
    } gate;
#endif
} Fp2MssSleepScene;

// Initialize in place because the tracker allocates from the scene's arena.
bool fp2_mss_sleep_scene_init(Fp2MssSleepScene *state, uint16_t saved_bed_threshold);

// Consume one translated DPM result before reusing its shared buffers. The
// result carries DSP feedback writes for the application.
Fp2MssSleepSceneResult fp2_mss_sleep_scene_frame(Fp2MssSleepScene *state,
                                                 const Fp2MssSleepSceneSettings *settings,
                                                 const Fp2MssSleepSceneFrame *frame,
                                                 const Fp2MssSleepScenePort *port);

// Translate and validate the buffers of a cooperative DPM result. Use the view
// before sending the next range descriptor to the DSP.
bool fp2_mss_sleep_scene_view(const Fp2DssSleepResult *result, Fp2MssSleepSceneFrame *frame);

#endif
