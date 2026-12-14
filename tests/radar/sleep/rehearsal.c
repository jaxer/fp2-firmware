/* Native application rehearsal, not a product source or a hardware emulator.
 * Ordering follows dss_sleep_app/process_frame and mss_app/take_sleep_frame.
 * Input is HWA-output IQ16. Use the completed-frame MSS ring producer.
 */
#include "dss_fall_angle.h"
#include "dss_sleep_cloud.h"
#include "dss_sleep_history.h"
#include "dss_sleep_vitals.h"
#include "mss_sleep_dpm_config.h"
#include "mss_sleep_projection.h"
#include "mss_sleep_dma.h"
#include "mss_sleep_scene.h"
#include "radar_sleep_runtime.h"
#include "wire_frame.h"
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef void (*Report)(unsigned frame, const uint8_t *, size_t);
typedef struct {
    Fp2DssSleepCube cube[2];
    Fp2DssSleepCloud cloud;
    Fp2DssSleepCloudProfile profile;
    Fp2DssSleepSchedule schedule;
    Fp2DssSleepHistory history;
    Fp2DssSleepRangeTracker range;
    Fp2DssSleepWideRangeTracker wide;
    Fp2MssSleepHistoryProjection projection;
    Fp2MssSleepUniformHistory uniform;
    Fp2DssIq16 packed[FP2_DSS_SLEEP_HISTORY_STORAGE];
    Fp2DssIq16 chronological[FP2_DSS_SLEEP_HISTORY_STORAGE];
    Fp2DssSleepVitalState cardiac;
    Fp2RadarSleepDspVitals pulse;
    Fp2DssSleepVitalState vital;
    Fp2RadarSleepDspVitals record;
    Fp2RadarSleepHeatmapBuffer heatmap;
    Fp2RadarSleepPoints points;
    Fp2MssSleepScene scene;
    Fp2MssSleepSceneSettings settings;
    Fp2RadarSleepRuntime runtime;
    unsigned frame;
    uint8_t sequence;
    Report report;
} Rehearsal;

static void emit(void *context, uint8_t operation, const uint8_t *payload, size_t length) {
    Rehearsal *state = context;
    uint8_t wire[FP2_WIRE_MAX_FRAME];
    const size_t size = fp2_wire_encode(wire, sizeof(wire), state->sequence++, operation, payload, length);
    assert(size != 0 && fp2_wire_candidate(wire, size) == (int)size);
    state->report(state->frame, wire, size);
}
static void calibrated(void *context, uint16_t threshold) {
    (void)context; (void)threshold;
    assert(!"rehearsal must not initiate bed calibration");
}
static float get_float(const uint8_t *data) {
    float result; memcpy(&result, data, sizeof(result)); return result;
}
void *sleep_rehearsal_create(Report report, float *parameters) {
    Rehearsal *state = calloc(1, sizeof(*state));
    if (!state) return NULL;
    Fp2MssSleepDpmConfig config;
    fp2_mss_sleep_dpm_configure(&config, NULL);
    state->profile = (Fp2DssSleepCloudProfile){
        get_float(config.dsp_subframe + 0x5c) * (96.0f / 128.0f),
        get_float(config.dsp_subframe + 0x60) * (FP2_DSS_SLEEP_CAPON_LOOPS / (float)FP2_DSS_SLEEP_DOPPLER_BINS), 2, 0, 2,
    };
    state->settings.bed = (Fp2MssSleepBed){.width_centimeters=200, .length_centimeters=200};
    state->settings.reports = (Fp2MssSleepReportSettings){.bed_width_centimeters=200, .target_reports=true};
    state->settings.mounting_angle_degrees = 90;
    state->settings.reporting_mode = 3;  // Desk unit, general settings byte 0xb4.
    fp2_mss_sleep_runtime_init(&state->runtime);
#ifdef FP2_SLEEP_REHEARSAL_UNIFORM
    state->runtime.range_control[1]=FP2_SLEEP_UNIFORM_HISTORY;
    state->runtime.history_frames=0;
#elif defined(FP2_SLEEP_REHEARSAL_CARDIAC)
    state->runtime.range_control[1]=FP2_SLEEP_CARDIAC_HISTORY;
    state->runtime.history_frames=0;
#else
    state->runtime.range_control[1]=FP2_SLEEP_DSS_HISTORY;
#endif
    state->report = report;
    if (!fp2_dss_sleep_cloud_init(&state->cloud, &fp2_mss_sleep_dpm_default_phase) ||
        !fp2_dss_sleep_vitals_init(&state->cardiac) ||
        !fp2_dss_sleep_vitals_init(&state->vital) || !fp2_mss_sleep_scene_init(&state->scene, 0)) {
        free(state); return NULL;
    }
    parameters[0] = state->profile.range_step;
    parameters[1] = state->profile.velocity_step;
    parameters[2] = get_float(config.dsp_subframe + 0x40);
    return state;
}
void sleep_rehearsal_destroy(void *handle) { free(handle); }

/* status fields are documented by Python's STATUS; float storage is only the
 * host observation ABI. No state or packet is modified for observation. */
void sleep_rehearsal_step(void *handle, const Fp2DssIq16 *input, float *status) {
    Rehearsal *s = handle;
    memcpy(s->cube[0], input, sizeof(s->cube[0]));
    _Static_assert(sizeof(Fp2DssSleepCube) == sizeof(Fp2MssSleepRangeCube), "Sleep bank size");
    fp2_mss_sleep_store_fine_history((volatile uint32_t *)(void *)s->cube, s->frame);
    const bool uniform=s->runtime.range_control[1]==FP2_SLEEP_UNIFORM_HISTORY;
    const bool due = fp2_dss_sleep_vital_due(&s->schedule, s->frame==0, s->runtime.vital_interval);
    Fp2DssComplexImRe *scratch=(Fp2DssComplexImRe *)(void *)s->cube[0];
    const bool cardiac=s->runtime.range_control[1]==FP2_SLEEP_CARDIAC_HISTORY;
    if (cardiac) {
        const bool projected=fp2_mss_sleep_uniform_history(&s->projection,&s->uniform,
            s->chronological,scratch,&s->runtime);
        assert(projected==due);
        if (due) {
            fp2_dss_sleep_cardiac(&s->cardiac,scratch,s->runtime.history_frames,
                s->runtime.measurement_gate,(uint8_t)s->runtime.sleep_stage,&s->pulse);
            fp2_dss_sleep_project_packed(s->packed,scratch);
        }
    } else if (uniform) {
        const bool projected=fp2_mss_sleep_uniform_history(&s->projection,&s->uniform,
            s->packed,scratch,&s->runtime);
        assert(projected == due);
    } else if (due) {
        fp2_dss_sleep_project_packed(s->packed,scratch);
    }
    if (due) {
        if (uniform) {
            if (s->runtime.history_frames==300)
                fp2_dss_sleep_measure_uniform_vitals(&s->vital,(const Fp2DssComplexImRe *)(const void *)s->cube[0],
                    s->runtime.measurement_gate,(uint8_t)s->runtime.sleep_stage,&s->record);
            else {
                s->record.heart_rate=s->record.breath_rate=s->record.heart_deviation=s->record.breath_deviation=0;
                s->vital.breathing.samples=s->vital.heartbeat.bin_count=0;
            }
        } else fp2_dss_sleep_measure_vitals(&s->vital,(const Fp2DssComplexImRe *)(const void *)s->cube[0],
            s->runtime.measurement_gate,(uint8_t)s->runtime.sleep_stage,&s->record);
        if (cardiac) {
            s->record.heart_rate=s->pulse.heart_rate;
            s->record.heart_deviation=s->pulse.heart_deviation;
        }
    } else {
        const float x=s->runtime.azimuth[0], y=s->runtime.range[0], z=s->runtime.elevation[0];
        const float distance=fp2_dss_fall_angle_score((x*x+y*y)+z*z);
        const int16_t range=cardiac ?
            fp2_dss_sleep_track_wide_range(&s->wide,s->cube[0][0],s->profile.range_step,distance,
                s->runtime.manual_range!=0,s->runtime.range_bin[0]) :
            uniform ? fp2_dss_sleep_track_uniform_range(&s->range,s->cube[0][0],
            s->profile.range_step,distance,s->runtime.manual_range!=0,s->runtime.range_bin[0]) :
            fp2_dss_sleep_track_range(&s->range,s->cube[0][0],s->profile.range_step,distance,
                s->runtime.manual_range!=0,s->runtime.range_bin[0]);
        if (!s->history.deposits) s->record.target_id = fp2_dss_sleep_vital_header(s->runtime.target_id);
        s->record.range_bin = range;
        if (uniform) {
            if (s->runtime.history_frames<300 || s->runtime.range_bin[1]!=(uint16_t)range) {
                s->record.heart_rate=s->record.breath_rate=s->record.heart_deviation=s->record.breath_deviation=0;
                s->vital.breathing.samples=s->vital.heartbeat.bin_count=0;
            }
        } else {
            assert(fp2_dss_sleep_deposit_history(&s->history,s->runtime.vital_interval,
                s->packed,s->cube[0][0],range));
        }
        if (cardiac && (s->runtime.history_frames<300 || s->runtime.range_bin[1]!=(uint16_t)range)) {
            s->cardiac.heartbeat.bin_count=0;
            s->record.heart_rate=s->record.heart_deviation=0;
        }
        s->runtime.range_bin[1]=(uint16_t)range;
        Fp2RadarSleepBenchmarks benchmarks = {0};
        fp2_dss_sleep_cloud(&s->cloud, &s->profile, s->cube, &s->heatmap, &s->points, &benchmarks);
    }
    ++s->frame;
    const Fp2MssSleepSceneFrame frame = {.heatmap=s->heatmap.power, .points=s->points.points,
        .quality=s->points.quality, .vitals=&s->record, .frame_number=s->frame, .point_count=s->points.count};
    const Fp2MssSleepScenePort port = {.report=emit, .calibrated_bed=calibrated, .context=s};
    const Fp2MssSleepSceneResult result = fp2_mss_sleep_scene_frame(&s->scene, &s->settings, &frame, &port);
    if (result.range_changed) fp2_mss_sleep_runtime_target_range(&s->runtime, result.target_range);
    if (result.processed_target) {
        s->runtime.measurement_gate=result.measurement_gate; s->runtime.sleep_stage=result.sleep_stage;
    }
    const float values[] = {s->frame, due, s->points.count, s->record.range_bin,
        s->record.heart_rate, s->record.breath_rate, s->record.heart_deviation, s->record.breath_deviation,
        s->runtime.measurement_gate, s->runtime.sleep_stage, s->scene.ever_acquired_target,
        s->scene.presence.acquired, s->scene.presence.tracker_locked, s->scene.area.presence,
        s->scene.retained_x, s->scene.retained_y, s->scene.area.variation,
        s->scene.processing.last_vitals.motion, s->vital.breathing.activity_held};
    memcpy(status, values, sizeof(values));
}

/* Diagnostic control only: bypass acquisition/history timing/MSS admission to
 * isolate the estimator on uniformly sampled float IQ. Never used by step(). */
void sleep_rehearsal_uniform_control(void *handle, const Fp2DssComplexImRe *iq, float *rates) {
    Rehearsal *s = handle;
    fp2_dss_sleep_measure_vitals(&s->vital, iq, 0, 2, &s->record);
    rates[0]=s->record.heart_rate; rates[1]=s->record.breath_rate;
    rates[2]=s->record.heart_deviation; rates[3]=s->record.breath_deviation;
}

/* Read-only native-observation port. Never linked into a product. */
const void *sleep_rehearsal_component(void *handle, unsigned component) {
    Rehearsal *s=handle;
    switch (component) {
    case 0:return &s->projection;
    case 1:return s->packed;
    case 2:return &s->schedule;
    case 3:return &s->history;
    case 4:return &s->record;
    case 5:return &s->vital;
    case 6:return &s->points;
    case 7:return &s->scene;
    case 8:return &s->runtime;
    case 12:return s->cube[0];
    case 13:return &s->heatmap;
    case 14:return &s->scene.presence;
    case 15:return &s->scene.area;
    case 16:return s->scene.cloud;
    case 17:return s->scene.quality;
    case 18:return &fp2_mss_sleep_dpm_default_phase;
    case 19:return s->cube[1];
    default:return NULL;
    }
}

void sleep_rehearsal_corrected_control(void *handle, const Fp2DssComplexImRe *iq, float activity, float *rates) {
    Rehearsal *s=handle;
    fp2_dss_sleep_measure_uniform_vitals(&s->vital,iq,activity,2,&s->record);
    rates[0]=s->record.heart_rate;rates[1]=s->record.breath_rate;
    rates[2]=s->record.heart_deviation;rates[3]=s->record.breath_deviation;
}

/* Vital-chain seam: a known selected range, not a bypass disguised as a scene.
 * Raw input has five rows of the first three physical chirps (5*3*4 IQ16).
 * Acquisition/point/GTRACK admission is covered separately by full-cube cases. */
bool sleep_rehearsal_uniform_stream(void *handle, const Fp2DssIq16 *raw, unsigned center, float *rates) {
    Rehearsal *s=handle;
    assert(center>=2 && center<126);
    for (unsigned r=0;r<5;++r)
        memcpy(s->cube[0][center-2+r],raw+r*12,12*sizeof(*raw));
    s->runtime.range_bin[1]=(uint16_t)center;
    const bool due=fp2_mss_sleep_uniform_history(&s->projection,&s->uniform,s->packed,
        (Fp2DssComplexImRe *)(void *)s->cube[0],&s->runtime);
    ++s->frame;
    if (!due) return false;
    if (s->runtime.history_frames==300)
        fp2_dss_sleep_measure_uniform_vitals(&s->vital,
            (const Fp2DssComplexImRe *)(const void *)s->cube[0],0,2,&s->record);
    else {
        s->record.heart_rate=s->record.breath_rate=s->record.heart_deviation=s->record.breath_deviation=0;
        s->vital.breathing.samples=s->vital.heartbeat.bin_count=0;
    }
    rates[0]=s->record.heart_rate;rates[1]=s->record.breath_rate;
    rates[2]=s->record.heart_deviation;rates[3]=s->record.breath_deviation;
    rates[4]=s->runtime.history_frames;
    return true;
}
void sleep_rehearsal_bed_length(void *handle,unsigned centimeters) {
    ((Rehearsal *)handle)->settings.bed.length_centimeters=(uint16_t)centimeters;
}

// Both estimators consume the same completed chirps. Preserve all compatible
// estimator state so the comparison includes warm-up and rate smoothing.
void sleep_rehearsal_cardiac_grid(void *handle, const Fp2DssIq16 *raw, unsigned center,
                                   unsigned frames, float *results) {
    Rehearsal *s=handle;
    s->runtime.range_bin[1]=(uint16_t)center;
    Fp2DssComplexImRe *iq=(Fp2DssComplexImRe *)(void *)s->cube[0];
    for (unsigned i=0;i<frames;++i) {
        for (unsigned r=0;r<5;++r)
            memcpy(s->cube[0][center-2+r],raw+60*i+r*12,12*sizeof(*raw));
        if (!fp2_mss_sleep_uniform_history(&s->projection,&s->uniform,s->chronological,iq,&s->runtime)) {
            assert(fp2_dss_sleep_deposit_history(&s->history,15,s->packed,s->cube[0][0],center));
            continue;
        }
        fp2_dss_sleep_cardiac(&s->cardiac,iq,s->runtime.history_frames,0,2,&s->pulse);
        fp2_dss_sleep_project_packed(s->packed,iq);
        fp2_dss_sleep_measure_vitals(&s->vital,iq,0,2,&s->record);
        *results++=s->pulse.heart_rate;
        *results++=s->pulse.heart_deviation;
        *results++=s->record.heart_rate;
        *results++=s->record.heart_deviation;
        *results++=s->record.breath_rate;
        *results++=s->record.breath_deviation;
    }
}

/* Isolate the pre-acquisition scene update with steady bed energy and no
 * exported points. The area detector learns its own limit after 1800
 * stable updates. Expose the stored limit after each scene step. */
unsigned sleep_rehearsal_quiet_area_step(void *handle) {
    Rehearsal *s = handle;
    s->heatmap.power[FP2_MSS_SLEEP_AREA_ANGLES / 2][11] = 1.0f;
    const Fp2MssSleepSceneFrame frame = {
        .heatmap=s->heatmap.power, .points=s->points.points, .quality=s->points.quality,
        .vitals=&s->record, .frame_number=++s->frame,
    };
    const Fp2MssSleepScenePort port = {.report=emit, .calibrated_bed=calibrated, .context=s};
    fp2_mss_sleep_scene_frame(&s->scene, &s->settings, &frame, &port);
    assert(!s->scene.ever_acquired_target);
    return s->scene.area.departure_limit;
}

// Replay the uniform history from the recorded pre-projection gather input.
// An intervening range change clears confidence even before the next projection.
void sleep_rehearsal_recorded_step(void *handle, const Fp2DssIq16 *raw, unsigned center,
                                   unsigned next, float activity, unsigned qualifier) {
    Rehearsal *s=handle;
    assert(center>=2 && center<126);
    for (unsigned r=0;r<5;++r)
        memcpy(s->cube[0][center-2+r],raw+r*12,12*sizeof(*raw));
    s->runtime.range_bin[1]=(uint16_t)center;
    const bool due=fp2_mss_sleep_uniform_history(&s->projection,&s->uniform,s->packed,
        (Fp2DssComplexImRe *)(void *)s->cube[0],&s->runtime);
    ++s->frame;
    s->record.range_bin=(uint16_t)next;
    if (s->runtime.history_frames<300 || center!=next) {
        s->record.heart_rate=s->record.breath_rate=0;
        s->record.heart_deviation=s->record.breath_deviation=0;
        s->vital.breathing.samples=s->vital.heartbeat.bin_count=0;
    } else if (due) {
        fp2_dss_sleep_measure_uniform_vitals(&s->vital,
            (const Fp2DssComplexImRe *)(const void *)s->cube[0],activity,(uint8_t)qualifier,&s->record);
    }
}

#ifdef FP2_SLEEP_BENCH_PAIR
#include "dss_sleep_pair.h"
#include "mss_sleep_pair.h"

// Use the exact paired timing workers with recorded center choices and
// tracker inputs. No unrecorded cube cells or target features are consumed.
const Fp2RadarSleepDspVitals *sleep_rehearsal_pair_step(void *handle, const Fp2DssIq16 *raw,
        unsigned center, const Fp2MssSleepProcessFrame *process, const Fp2RadarSleepDspVitals *uniform) {
    static Fp2SleepReference reference;
    Rehearsal *s=handle;
    if (!s->frame) assert(reference_init(&reference,s->packed));
    if (++s->frame%16) {
        for (unsigned r=0;r<5;++r)
            memcpy(s->cube[0][center-2+r],raw+r*12,12*sizeof(*raw));
        assert(reference_deposit(&reference,s->packed,s->cube[0][0],(int16_t)center));
    } else {
        const unsigned feedback=s->runtime.reference_feedback;
        reference_measure(&reference,s->packed,(Fp2DssComplexImRe *)(void *)s->cube[0],
                          (float)(feedback&255u),(uint8_t)(feedback>>8));
    }
    memcpy(&s->record,uniform,sizeof(s->record));
    reference_header(&reference,&s->record);
    Fp2MssSleepSceneFrame frame={.frame_number=s->frame,.vitals=&s->record};
    Fp2MssSleepScenePort port={.report=emit,.context=s};
    Fp2MssSleepSceneResult output={0};
    pair_begin(&frame,&port);
    assert(pair.valid);
    Fp2MssSleepProcessState *state=&s->scene.processing;
    if (process) {
        output.vital_input=*process;
        s->scene.presence.presence=process->presence;
        s->scene.presence.bed_status=process->in_bed;
        output.processed_target=fp2_mss_sleep_process_frame(state,&s->settings.reports,process,
            frame.vitals,sizeof(*frame.vitals),port.report,s);
        output.measurement_gate=state->dsp_measurement_gate;
        output.sleep_stage=state->dsp_sleep_stage;
    } else {
        const Fp2MssSleepReportFrame idle={.in_bed=1};
        fp2_mss_sleep_report_frame(&state->reports,&s->settings.reports,&idle,port.report,s);
    }
    pair_finish(&frame,&s->record,&output,&s->settings,&port,&s->scene,&s->runtime);
    return &reference.result;
}
#endif
