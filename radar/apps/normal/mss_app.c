#include "mss_clock.h"
#include "mss_flash.h"
#include "mss_release_port.h"
#include "mss_scia.h"
#include "mss_bench.h"
#include "mss_sensor.h"
#include "mss_soc.h"
#include "posture.h"
#if !defined(FP2_RADAR_FALL_APP) && !defined(FP2_RADAR_SLEEP_APP)
#include "mss_person_asset.h"
#endif
#ifdef FP2_RADAR_CAPTURE
#include "mss_capture.h"
#endif

#ifdef FP2_RADAR_PERSON_MODEL_FILE
extern const Fp2RadarPersonModel fp2_radar_person_model;
#endif

#ifdef FP2_RADAR_SLEEP_APP
#include "mss_sleep_scene.h"
#ifdef FP2_SLEEP_BENCH_VITALS
#include "sleep_vital_capture.h"
#elif defined(FP2_SLEEP_BENCH_PAIR)
#include "mss_sleep_pair.h"
#endif
#include "mss_sleep_sensor.h"
#include "radar_sleep_runtime.h"
#endif

enum {
    SOFTWARE_VERSION = FP2_RADAR_FIRMWARE_VERSION,
    INSTALL_IDLE_MS = 30000,
    INSTALL_INTERBYTE_MS = 20,
    HEARTBEAT_FRAMES = 8,
    NORMAL_TEMPERATURE_FRAMES = 240,
    NORMAL_STARTUP_ANGLE_MS = 1155,
    NORMAL_STARTUP_QUERY_GAP_MS = 25,
    FALL_TEMPERATURE_FRAMES = 300,
    SURVEY_FRAMES = 50,
    AUTOMATIC_EDGE_FRAMES = 181,
    EDGE_SCRATCH_OFFSET = 160,
    SETTINGS_WRITE_ATTEMPTS = 4,
    SCENE_RESET_DELAY_MS = 10,
};

static const Fp2RadarSettingsSlot scene_writes[] = {
    FP2_RADAR_SETTINGS_GENERAL,
    FP2_RADAR_SETTINGS_BOOT_SELECTOR,
    FP2_RADAR_SETTINGS_ZONES,
    FP2_RADAR_SETTINGS_TIMEOUT,
    FP2_RADAR_SETTINGS_INTERFERENCE,
    FP2_RADAR_SETTINGS_ROOM,
};

enum { SCENE_RESTART = 1 + sizeof(scene_writes) / sizeof(scene_writes[0]) };

typedef struct {
    Fp2MssSciA uart;
    Fp2RadarHostLink host;
#ifdef FP2_RADAR_SLEEP_APP
    Fp2MssSleepSensor sensor;
#else
    Fp2MssSensor sensor;
#endif
    Fp2MssBootSettings settings;
    Fp2MssSettingsSchedule settings_schedule;
    Fp2MssFlashWrite flash_write;
    Fp2RadarInstall install;
    uint32_t last_install_ms;
    uint32_t last_install_rx_ms;
    uint32_t release_generation;
    uint32_t release_challenge;
    uint32_t processed_frames;
    Fp2RadarSettingsSlot writing_slot;
    unsigned write_attempts;
    bool writing_update_selector;
    unsigned scene_step;
    uint32_t scene_ack_ms;
    bool temperature_response;
#if !defined(FP2_RADAR_SLEEP_APP)
    unsigned temperature_frames_left;
    bool temperature_report_pending;
#endif
    Fp2RadarFrameConfig frame_config;
#ifdef FP2_RADAR_FALL_APP
    Fp2RadarFallTracker fall_tracker;
    Fp2RadarFallPresence fall_presence;
    Fp2RadarFallHostClock fall_clock;
    bool fall_boot_queries_sent;
    bool fall_boot_queries_drained;
    bool fall_calibrating;
#elif defined(FP2_RADAR_SLEEP_APP)
    Fp2MssSleepScene sleep;
    bool sleep_restart;
    uint32_t sleep_restart_ms;
#else
    Fp2RadarFrameTracker tracker;
    Fp2RadarFrameWorkspace workspace;
    Fp2RadarPosture posture[FP2_RADAR_TRACK_SLOTS];
    Fp2RadarPersonTrack person_tracks[FP2_RADAR_TRACK_SLOTS];
#ifndef FP2_RADAR_PERSON_MODEL_FILE
    Fp2RadarPersonModel person_model_storage;
#endif
    const Fp2RadarPersonModel *person_model;
    Fp2RadarHostReportBuffer normal_reports;
    unsigned boot_orientation_step;
    uint32_t boot_orientation_ms;
    bool orientation_query_pending;
    unsigned heartbeat_frames;
    unsigned survey_frames_left;
    unsigned edge_frames_left;
    int edge_track_id;
    uint8_t learning_scratch[FP2_RADAR_BACKGROUND_CELLS];
#endif
} Fp2MssApp;

static Fp2MssApp app;
static Fp2MssSettingsRecords saved_records;

#if !defined(FP2_RADAR_SLEEP_APP)
static bool tick_temperature(Fp2MssApp *mss, unsigned period) {
    if (--mss->temperature_frames_left != 0) {
        return false;
    }
    mss->temperature_frames_left = period;
    mss->temperature_report_pending = true;
    return true;
}
#endif

#if !defined(FP2_RADAR_FALL_APP) && !defined(FP2_RADAR_SLEEP_APP)
static void finish_normal_reports(Fp2MssApp *mss) {
    mss->orientation_query_pending = false;
    fp2_radar_host_query_orientation(&mss->host);
    fp2_radar_host_flush_reports(&mss->host, &mss->normal_reports);
}
#endif

static void service_temperature(Fp2MssApp *mss, uint32_t now_ms) {
    Fp2MssRf *rf = &mss->sensor.rf;
    uint16_t temperature;
    if (fp2_mss_rf_take_temperature(rf, &temperature)) {
        fp2_radar_host_temperature(&mss->host, mss->temperature_response, temperature);
    }
#if !defined(FP2_RADAR_FALL_APP) && !defined(FP2_RADAR_SLEEP_APP)
    if (mss->orientation_query_pending && !mss->temperature_report_pending &&
        !rf->temperature_busy) {
        finish_normal_reports(mss);
    }
#endif
    if (mss->host.temperature_queries != 0) {
        if (fp2_mss_rf_request_temperature(rf, now_ms)) {
            --mss->host.temperature_queries;
            mss->temperature_response = true;
        }
    }
#if !defined(FP2_RADAR_SLEEP_APP)
    else if (mss->temperature_report_pending && fp2_mss_rf_request_temperature(rf, now_ms)) {
        mss->temperature_response = false;
        mss->temperature_report_pending = false;
    }
#endif
}

static volatile uint32_t *rti(unsigned offset) {
    return fp2_radar_rti(offset);
}

static bool clear_update_selector(void) {
    if (!fp2_mss_flash_read_boot_selector(&saved_records)) {
        return false;
    }
    if (saved_records.boot_selector[1] == 0 && saved_records.boot_selector[5] == 0) {
        return true;
    }

    // The updater replaces the selector sector with its 16-byte boot header.
    // The application clears both flags and restores the complete record CRC.
    fp2_mss_encode_update_selector(&saved_records, false);
    const Fp2MssSettingsRecord record =
        fp2_mss_settings_record(&saved_records, FP2_RADAR_SETTINGS_BOOT_SELECTOR);
    for (unsigned attempt = 0; attempt < SETTINGS_WRITE_ATTEMPTS; ++attempt) {
        if (!fp2_mss_flash_start_write(&app.flash_write, record, *rti(RTIFRC0))) {
            continue;
        }
        Fp2MssFlashWriteResult result;
        do {
            result = fp2_mss_flash_poll_write(&app.flash_write, *rti(RTIFRC0));
        } while (result == FP2_MSS_FLASH_BUSY);
        if (result == FP2_MSS_FLASH_WRITTEN) {
            return true;
        }
    }
    return false;
}

#ifdef FP2_RADAR_FALL_APP
static Fp2RadarFallFrameConfig fall_config(const Fp2RadarHostLink *host) {
    const Fp2RadarSceneSettings *settings = &host->scene_settings;
    return (Fp2RadarFallFrameConfig){
        .calibration = {
            .installation_height = settings->installation_height / 100.0f,
            .bed_height_cm = settings->bed_height,
            .calibration_samples = settings->installation_height_state,
        },
        .sensitivity = settings->fall_sensitivity,
        .delay_seconds = settings->fall_delay,
        .mount = host->mount,
        .room_mask = host->room_mask,
    };
}

static void take_fall_frame(void *context, const Fp2RadarFallFrameMessage *frame,
                            const Fp2RadarPoint *points) {
    Fp2MssApp *mss = context;
    tick_temperature(mss, FALL_TEMPERATURE_FRAMES);
    Fp2RadarHostLink *host = &mss->host;
    if (fp2_radar_fall_presence_step(&mss->fall_presence, frame, mss->fall_calibrating,
                                      &mss->settings.fall_presence_baseline)) {
        mss->fall_calibrating = false;
        mss->settings.has_fall_presence_baseline = true;
        fp2_radar_host_fall_calibration_complete(host);
        fp2_mss_schedule_settings(&mss->settings_schedule, 1u << FP2_RADAR_SETTINGS_GENERAL);
    }

    const Fp2RadarFallSignals signals = {
        .fall_score = frame->fall_score,
        .process_on = frame->process_presence,
        .motion = mss->fall_presence.motion,
        .presence = mss->fall_presence.presence,
        .reported_alarm = mss->fall_clock.reported_alarm,
    };
    const Fp2RadarFallFrameConfig config = fall_config(host);
    const Fp2RadarFallReportResult result = fp2_radar_fall_process_frame(
        &mss->fall_tracker, &config, &signals, &frame->cloud, points);
    const Fp2RadarFallReport *report =
        result == FP2_RADAR_FALL_REPORT_TARGET ? &mss->fall_tracker.output.report : NULL;
    fp2_radar_host_fall_tick(host, &mss->fall_clock, report, result == FP2_RADAR_FALL_REPORT_RELEASE_TRACK);
    ++mss->processed_frames;
    fp2_mss_tick_settings(&mss->settings_schedule);
}

static void start_fall_calibration(Fp2MssApp *mss) {
    mss->host.start_fall_calibration = false;
    mss->fall_calibrating = true;
    mss->fall_tracker.active = false;
    mss->fall_tracker.output.presence_held = false;
    mss->fall_tracker.output.classifier_initialized = false;
    fp2_radar_host_fall_release_track(&mss->host);
}
#elif defined(FP2_RADAR_SLEEP_APP)
static void sleep_bed_calibrated(void *context, uint16_t threshold) {
    fp2_radar_host_sleep_calibration_complete(context, threshold);
}

static void take_sleep_frame(void *context, const Fp2DssSleepResult *result) {
    Fp2MssApp *mss = context;
    Fp2MssSleepSceneFrame frame;
    if (!fp2_mss_sleep_scene_view(result, &frame)) {
        return;
    }

    Fp2RadarHostLink *host = &mss->host;
    const uint16_t width = host->scene_settings.sleep_zone_size >> 16;
    const Fp2MssSleepSceneSettings settings = {
        .bed = {
            .installation_orientation = host->orientation_mount,
            .room_placement = host->orientation_scene,
            .sleep_zone_mount = host->scene_settings.sleep_zone_mount,
            .width_centimeters = width,
            .length_centimeters = (uint16_t)host->scene_settings.sleep_zone_size,
        },
        .reports = {
            .installation_orientation = host->orientation_mount,
            .room_placement = host->orientation_scene,
            .sleep_zone_mount = host->scene_settings.sleep_zone_mount,
            .bed_width_centimeters = width,
            .software_version = host->version,
            .target_reports = host->targets_enabled,
            .configuring_bed = host->configuring_bed,
        },
        .mounting_angle_degrees = host->angle_degrees,
        .pitch_compensation = host->compensate_angle,
        .reporting_mode = host->sensitivity,
    };
    Fp2MssSleepScenePort port = {
        .report = fp2_radar_host_sleep_emit,
        .calibrated_bed = sleep_bed_calibrated,
        .context = host,
    };
#ifdef FP2_SLEEP_BENCH_PAIR
    const Fp2MssSleepDspVitals *const current=frame.vitals;
    pair_begin(&frame,&port);
#endif
    const Fp2MssSleepSceneResult output = fp2_mss_sleep_scene_frame(&mss->sleep, &settings, &frame, &port);
#ifndef FP2_SLEEP_BENCH_PAIR
    if (!mss->sleep.ever_acquired_target && frame.frame_number % 15 == 0)
        fp2_mss_sleep_report_unacquired(fp2_radar_host_sleep_emit, host, host->targets_enabled);
#endif
#ifdef FP2_RADAR_BENCH
    const volatile Fp2RadarSleepRuntime *const observed=(const volatile Fp2RadarSleepRuntime *)(uintptr_t)FP2_MSS_SLEEP_RUNTIME_ADDRESS;
#ifdef FP2_SLEEP_BENCH_VITALS
    fp2_sleep_vital_result(&frame,&output,&mss->sleep.processing.last_vitals,observed);
#endif
    fp2_mss_sleep_bench_observe((uint32_t)frame.point_count,
        mss->sleep.tracker.report[mss->sleep.tracker.next_bank^1u].target_count,
        mss->sleep.ever_acquired_target,mss->sleep.presence.acquired,mss->sleep.presence.tracker_locked,
        mss->sleep.processing.dsp_measurement_gate,observed->history_frames,output.area.energy,observed->range_bin[1]);
#endif
    ++mss->processed_frames;
    volatile Fp2RadarSleepRuntime *const runtime = (volatile Fp2RadarSleepRuntime *)(uintptr_t)FP2_MSS_SLEEP_RUNTIME_ADDRESS;
    if (output.range_changed) {
        fp2_mss_sleep_runtime_target_range(runtime, output.target_range);
    }
    if (output.processed_target) {
        runtime->measurement_gate = output.measurement_gate;
        runtime->sleep_stage = output.sleep_stage;
    }
#ifdef FP2_SLEEP_BENCH_PAIR
    pair_finish(&frame,current,&output,&settings,&port,&mss->sleep,runtime);
#endif
    fp2_mss_tick_settings(&mss->settings_schedule);
    if (fp2_mss_tick_sleep_calibration(&mss->settings_schedule, host)) {
        mss->sleep_restart = true;
        mss->sleep_restart_ms = *rti(RTIFRC0);
    }
}
#else
#ifndef FP2_RADAR_CAPTURE
static bool recover_normal_settings(Fp2MssApp *mss, Fp2MssSettingsRecords *records) {
    if (!fp2_mss_default_normal_records(records)) return true;
    const Fp2RadarSettingsSlot slots[] = {FP2_RADAR_SETTINGS_GENERAL, FP2_RADAR_SETTINGS_ZONES,
        FP2_RADAR_SETTINGS_ROOM, FP2_RADAR_SETTINGS_TIMEOUT, FP2_RADAR_SETTINGS_INTERFERENCE,
        FP2_RADAR_SETTINGS_FALL};
    // Repair these records synchronously before acquisition rather than
    // deferring the writes to processed-frame ticks.
    for (size_t i = 0; i < sizeof(slots) / sizeof(slots[0]); ++i) {
        bool written = false;
        for (unsigned attempt = 0; attempt < SETTINGS_WRITE_ATTEMPTS && !written; ++attempt) {
            if (!fp2_mss_flash_start_write(&mss->flash_write, fp2_mss_settings_record(records, slots[i]),
                                            *rti(RTIFRC0))) return false;
            Fp2MssFlashWriteResult result;
            do {
                result = fp2_mss_flash_poll_write(&mss->flash_write, *rti(RTIFRC0));
            } while (result == FP2_MSS_FLASH_BUSY);
            written = result == FP2_MSS_FLASH_WRITTEN;
        }
        if (!written) return false;
    }
    return true;
}
#endif

static void start_background_learning(void *context) {
    Fp2MssApp *mss = context;
    Fp2RadarHostLink *host = &mss->host;
    Fp2RadarFrameConfig *config = &mss->frame_config;
    config->room.placement = host->mount;
    config->finish.departure.directional_motion = host->monitoring_mode != 0;
    config->finish.departure.near_range = host->expansion;
    fp2_radar_flush_tracks(&mss->tracker.tracks, &config->room, &config->finish.departure,
                           fp2_radar_host_track_event, host);
    fp2_radar_begin_background_learning(&mss->tracker.background);
    host->background_reset_pending = true;
}

static void learn_room_edge(Fp2MssApp *mss, const Fp2RadarTrackReport *report) {
    uint8_t *visited = mss->learning_scratch + EDGE_SCRATCH_OFFSET;
    if (report->count != 0 &&
        fp2_radar_record_edge_track(visited, mss->host.mount, &report->tracks[0])) {
        const uint8_t id = report->tracks[0].id;
        if (mss->edge_track_id >= 0 && mss->edge_track_id != id) {
            fp2_radar_reset_track_queue(&mss->tracker.tracks);
            mss->edge_track_id = -1;
        } else {
            mss->edge_track_id = id;
        }
    }
    if (--mss->edge_frames_left == 0) {
        uint8_t mask[FP2_RADAR_MASK_BYTES];
        fp2_radar_edge_candidate(visited, mask);
        memset(mss->learning_scratch, 0, sizeof(mss->learning_scratch));
        fp2_radar_host_edge_candidate(&mss->host, mask);
    }
}

#ifndef FP2_RADAR_PERSON_MODEL_FILE
static bool read_person_asset(void *context, uint32_t address, void *output, size_t size) {
    (void)context;
    fp2_mss_flash_read_mapped(address, output, size);
    return true;
}
#endif

static void take_points(void *context, const Fp2RadarFrameDescriptor *frame,
                        const Fp2RadarPoint *points) {
    Fp2MssApp *mss = context;
    Fp2RadarHostLink *host = &mss->host;
    // Keep the telemetry order with a healthy RadarSS while allowing the DSP
    // to reclaim this cloud. A slow temperature read can hold just one batch.
    if (mss->orientation_query_pending) {
        finish_normal_reports(mss);
    }
    if (++mss->heartbeat_frames == HEARTBEAT_FRAMES) {
        fp2_radar_host_heartbeat(host);
        mss->heartbeat_frames = 0;
    }
    if (tick_temperature(mss, NORMAL_TEMPERATURE_FRAMES)) {
        mss->orientation_query_pending = true;
        host->deferred_reports = &mss->normal_reports;
    }
    Fp2RadarFrameConfig *config = &mss->frame_config;
    config->room.zone_count = host->zone_count;
    config->room.placement = host->mount;
    config->finish.departure.near_range = host->expansion;
    config->posture = mss->posture;
    config->classify_posture = host->posture_reporting == 1;
    config->person_tracks = mss->person_tracks;
    config->person_model = mss->person_model;
    config->classify_person = mss->person_model && host->sensitivity_lock == 1;
    config->orientation = (Fp2RadarPointOrientation){
        .mount = host->orientation_mount,
        .scene = host->orientation_scene,
        .compensate_angle = host->compensate_angle,
        .angle_degrees = host->angle_degrees,
    };
    memcpy(config->finish.retention.zones, host->zone_retention, sizeof(host->zone_retention));

    if (host->start_background_survey) {
        host->start_background_survey = false;
        mss->survey_frames_left = SURVEY_FRAMES;
        memset(mss->learning_scratch, 0, sizeof(mss->learning_scratch));
    }
    if (host->start_automatic_edge) {
        host->start_automatic_edge = false;
        mss->edge_frames_left = AUTOMATIC_EDGE_FRAMES;
        mss->edge_track_id = -1;
        memset(mss->learning_scratch, 0, sizeof(mss->learning_scratch));
        fp2_radar_reset_track_queue(&mss->tracker.tracks);
    }
    const Fp2RadarBackgroundCell *background =
        mss->settings.has_background ? mss->settings.background : NULL;
#ifdef FP2_RADAR_CAPTURE
    fp2_mss_capture_begin_frame(*rti(RTIFRC0));
    fp2_mss_flight_before(&mss->tracker, config, host, &mss->workspace, background,
        mss->posture, mss->person_tracks, frame, points, *rti(RTIFRC0),
        mss->survey_frames_left == 0);
#endif
#ifdef FP2_RADAR_CAPTURE
    const bool processed = fp2_radar_process_frame(&mss->tracker, config, frame, points, background,
                                  &mss->workspace, fp2_radar_host_track_event, host);
    if (processed) {
#else
    if (fp2_radar_process_frame(&mss->tracker, config, frame, points, background,
                                  &mss->workspace, fp2_radar_host_track_event, host)) {
#endif
        ++mss->processed_frames;
        const Fp2RadarTrackReport *report = &mss->workspace.report;
        if (mss->survey_frames_left == 0) {
            if (mss->edge_frames_left != 0) {
                learn_room_edge(mss, report);
            }
            fp2_radar_host_frame_report(host, report);
        }
        if (mss->workspace.point_pass.background_completed) {
            memcpy(mss->settings.background, mss->tracker.background.background,
                   sizeof(mss->settings.background));
            mss->settings.has_background = true;
            fp2_mss_schedule_settings(&mss->settings_schedule, 1u << FP2_RADAR_SETTINGS_GENERAL);
        }
    }
    if (mss->survey_frames_left != 0) {
        ++host->report_clock.passes;
        ++host->walking_distance.passes;
        fp2_radar_survey_points(mss->learning_scratch, points, frame->dynamic_count + frame->static_count,
                                &config->orientation, config->room.placement);
        if (--mss->survey_frames_left == 0) {
            fp2_radar_host_background_survey(host, mss->learning_scratch);
            fp2_radar_begin_background_learning(&mss->tracker.background);
        }
    }
#ifdef FP2_RADAR_CAPTURE
    const uint32_t capture_events = fp2_mss_flight_after(processed);
    fp2_mss_capture_observe(frame->dynamic_count + frame->static_count, *rti(RTIFRC0));
    fp2_mss_capture_events(frame->frame_number, processed ? capture_events : 0);
#endif
    fp2_mss_tick_settings(&mss->settings_schedule);
    host->deferred_reports = NULL;
}

static void service_normal_startup(Fp2MssApp *mss, Fp2MssSensorStatus sensor, uint32_t now_ms) {
    if (sensor != FP2_MSS_SENSOR_STOPPED) {
        return;
    }
    const uint32_t elapsed = now_ms - mss->boot_orientation_ms;
    switch (mss->boot_orientation_step) {
        case 0:
            if (elapsed < NORMAL_STARTUP_ANGLE_MS) {
                return;
            }
            fp2_radar_host_query_angle(&mss->host);
            break;
        case 1:
            if (elapsed < NORMAL_STARTUP_QUERY_GAP_MS) {
                return;
            }
            fp2_radar_host_query_orientation(&mss->host);
            break;
        case 2:
            if (elapsed < NORMAL_STARTUP_QUERY_GAP_MS || !fp2_mss_scia_tx_idle(&mss->uart)) {
                return;
            }
#ifdef FP2_RADAR_CAPTURE
            if(mss->flash_write.record.bytes)return;
            fp2_mss_capture_measurement();
#endif
            fp2_mss_sensor_request_run(&mss->sensor, true);
            break;
        default:
            return;
    }
    mss->boot_orientation_ms = now_ms;
    ++mss->boot_orientation_step;
}
#endif

static void begin_scene_change(Fp2MssApp *mss) {
    Fp2RadarHostLink *host = &mss->host;
    const uint8_t requested = host->requested_scene_mode;
    host->scene_change_requested = false;
    if (!fp2_mss_flash_read_boot_selector(&saved_records)) {
        fp2_radar_host_scene_ack(host, false);
        return;
    }
    if (requested == host->scene_mode && requested == saved_records.boot_selector[FP2_MSS_BOOT_SELECTOR_SCENE]) {
        fp2_radar_host_scene_ack(host, true);
        return;
    }
    if ((requested == FP2_RADAR_SCENE_NORMAL || requested == 5) && host->sleep_enabled) {
        host->sleep_enabled = false;
        fp2_radar_host_sleep_status(host);
    }
    host->scene_mode = requested;
    mss->scene_step = 1;
}

static void finish_setting(Fp2MssApp *mss, bool written, uint32_t now_ms) {
    mss->writing_slot = FP2_RADAR_SETTINGS_RECORDS;
    if (mss->writing_update_selector) {
        mss->writing_update_selector = false;
        fp2_radar_host_update_ack(&mss->host, written);
        return;
    }
    if (mss->scene_step == 0) {
        return;
    }
    if (!written) {
        mss->scene_step = 0;
        fp2_radar_host_scene_ack(&mss->host, false);
    } else if (++mss->scene_step == SCENE_RESTART) {
#ifdef FP2_RADAR_FALL_APP
        fp2_radar_host_fall_release_track(&mss->host);
#elif !defined(FP2_RADAR_SLEEP_APP)
        fp2_radar_flush_tracks(&mss->tracker.tracks, &mss->frame_config.room,
                               &mss->frame_config.finish.departure,
                               fp2_radar_host_track_event, &mss->host);
#endif
        fp2_radar_host_scene_ack(&mss->host, true);
        mss->scene_ack_ms = now_ms;
    }
}

static void service_settings(Fp2MssApp *mss, uint32_t now_ms) {
    Fp2RadarHostLink *host = &mss->host;
    if (host->settings_changes != 0) {
        fp2_mss_schedule_settings(&mss->settings_schedule, host->settings_changes);
        host->settings_changes = 0;
    }
    if (mss->flash_write.record.bytes) {
        const Fp2MssFlashWriteResult result = fp2_mss_flash_poll_write(&mss->flash_write, now_ms);
        if (result == FP2_MSS_FLASH_BUSY) {
            return;
        }
        if (result == FP2_MSS_FLASH_WRITTEN || mss->write_attempts >= SETTINGS_WRITE_ATTEMPTS) {
            finish_setting(mss, result == FP2_MSS_FLASH_WRITTEN, now_ms);
            if (mss->scene_step == SCENE_RESTART) {
                return;
            }
        }
    }
#ifdef FP2_RADAR_CAPTURE
    if (fp2_mss_capture_busy()) {
        return;
    }
#endif
    if (mss->writing_slot == FP2_RADAR_SETTINGS_RECORDS) {
        if (mss->scene_step == 0 && host->update_requested) {
            host->update_requested = false;
            if (!fp2_mss_flash_read_boot_selector(&saved_records)) {
                fp2_radar_host_update_ack(host, false);
                return;
            }
            mss->writing_update_selector = true;
            mss->writing_slot = FP2_RADAR_SETTINGS_BOOT_SELECTOR;
        } else if (host->scene_change_requested) {
            begin_scene_change(mss);
        }
        if (mss->writing_update_selector) {
            fp2_mss_encode_update_selector(&saved_records, true);
        } else if (mss->scene_step != 0) {
            mss->writing_slot = scene_writes[mss->scene_step - 1];
            mss->settings_schedule.pending &= (uint8_t)~(1u << mss->writing_slot);
        } else {
            mss->writing_slot = fp2_mss_take_ready_settings(&mss->settings_schedule);
        }
        if (mss->writing_slot == FP2_RADAR_SETTINGS_RECORDS) {
            return;
        }
        if (!mss->writing_update_selector) {
            fp2_mss_encode_settings(&saved_records, mss->writing_slot, host, &mss->settings,
                                    &mss->frame_config);
        }
        mss->write_attempts = 0;
    }
    const Fp2MssSettingsRecord record = fp2_mss_settings_record(&saved_records, mss->writing_slot);
    ++mss->write_attempts;
    if (!fp2_mss_flash_start_write(&mss->flash_write, record, now_ms) &&
        mss->write_attempts >= SETTINGS_WRITE_ATTEMPTS) {
        finish_setting(mss, false, now_ms);
    }
}

static bool read_release_flash(void *context, uint32_t address, void *data, size_t size) {
    if (!*(bool *)context) {
        return false;
    }
    fp2_mss_flash_read_mapped(address, data, size);
    return true;
}

static bool write_confirmation(void *context, uint32_t address) {
    return fp2_mss_flash_program_erased_zero(address, context);
}

static bool install_busy(const Fp2MssApp *mss) {
    return mss->install.release.generation && !mss->install.failed && !mss->install.armed;
}

static bool install_control(void *context, Fp2InstallMessage *message, const uint8_t *block) {
    Fp2MssApp *mss = context;
#ifdef FP2_RADAR_CAPTURE
    // The bench reserves flash for recordings. Do not let an installer reclaim
    // it between captures. Product builds retain the ordinary installer.
    (void)mss;
    (void)block;
    message->value = 0;
    return false;
#endif
    if (mss->flash_write.record.bytes || mss->scene_step || mss->host.scene_change_requested ||
        mss->host.update_requested) {
        message->value = mss->install.next;
        return false;
    }
    const bool accepted = fp2_mss_install_request(&mss->install, mss->release_generation, false, message, block);
    if (accepted) {
        mss->last_install_ms = *rti(RTIFRC0);
    }
    return accepted;
}

static bool release_control(void *context, Fp2ReleaseMessage *message) {
    Fp2MssApp *mss = context;
#ifdef FP2_RADAR_CAPTURE
    if (fp2_mss_capture_busy()) {
        return false;
    }
#endif
    if (message->command == FP2_RELEASE_STATUS) {
        mss->release_challenge = message->challenge;
    } else {
        if (message->challenge != mss->release_challenge ||
            message->generation != mss->release_generation || mss->processed_frames < 2 ||
            mss->flash_write.record.bytes || install_busy(mss)) {
            return false;
        }
        bool readable = fp2_mss_flash_map_read();
        if (!fp2_radar_confirm_release(read_release_flash, write_confirmation, &readable,
                                       mss->release_generation)) {
            return false;
        }
    }
    message->generation = mss->release_generation;
    message->frames = mss->processed_frames;
    return true;
}

static bool retire_control(void *context) {
    Fp2MssApp *mss = context;
#ifdef FP2_RADAR_CAPTURE
    (void)mss;
    return false;
#else
    if (mss->processed_frames < 2 || mss->flash_write.record.bytes || install_busy(mss)) {
        return false;
    }
    // Installs erase these sectors too; the application runs from RAM.
    bool readable = fp2_mss_flash_map_read();
    if (!fp2_mss_flash_erase_sector(FP2_RADAR_RELEASE_BANK_A, &readable) ||
        !fp2_mss_flash_erase_sector(FP2_RADAR_RELEASE_BANK_B, &readable)) {
        return false;
    }
    Fp2RadarReleases releases;
    return fp2_radar_find_releases(read_release_flash, &readable, &releases) &&
           releases.confirmed[0].generation == 0 && releases.confirmed[1].generation == 0 &&
           releases.trial.generation == 0;
#endif
}

void fp2_mss_main(void) {
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
    fp2_mss_sleep_bench_stack_init();
#endif
#ifdef FP2_RADAR_CAPTURE
    // TI SDK xWR68xx TOPRCM SYSRSTCAUSE (+0x24). Keep the raw application-entry
    // observation: the preceding ROM/loader stage may have changed its meaning.
    fp2_mss_capture_boot(*(const volatile uint32_t *)(uintptr_t)UINT32_C(0xffffe124));
#endif
    fp2_radar_start_clock();
    if (!clear_update_selector()) {
        return;
    }
    fp2_mss_scia_init(&app.uart);
    fp2_radar_host_init(&app.host, SOFTWARE_VERSION, fp2_mss_scia_queue, &app.uart);
    const uint32_t generation = __fp2_boot_receipt[1];
    if (__fp2_boot_receipt[0] == FP2_RADAR_BOOT_RECEIPT_MAGIC && __fp2_boot_receipt[2] == ~generation &&
        generation <= FP2_RADAR_RELEASE_MAX) {
        app.release_generation = generation;
        app.host.release_control = release_control;
        app.host.release_control_context = &app;
        app.host.install_control = install_control;
        app.host.install_control_context = &app;
        app.host.retire_control = retire_control;
        app.host.retire_control_context = &app;
    }
    __fp2_boot_receipt[0] = 0;
#ifdef FP2_RADAR_CAPTURE
    fp2_mss_capture_set_generation(app.release_generation);
#endif
    fp2_radar_default_frame_config(&app.frame_config, FP2_MSS_NORMAL_FRAME_MS / 1000.0f);
#if !defined(FP2_RADAR_FALL_APP) && !defined(FP2_RADAR_SLEEP_APP)
    fp2_radar_init_frame_tracker(&app.tracker);
#endif
    const bool settings_read = fp2_mss_flash_read_settings(&saved_records);
#if !defined(FP2_RADAR_FALL_APP) && !defined(FP2_RADAR_SLEEP_APP) && !defined(FP2_RADAR_CAPTURE)
    if (settings_read && !recover_normal_settings(&app, &saved_records)) return;
#endif
    fp2_mss_restore_settings(&app.settings, &app.host, &app.frame_config,
                              settings_read ? &saved_records : NULL);
    app.writing_slot = FP2_RADAR_SETTINGS_RECORDS;

#ifdef FP2_RADAR_FALL_APP
    app.temperature_frames_left = FALL_TEMPERATURE_FRAMES;
    app.host.scene_mode = FP2_RADAR_SCENE_FALL;
    app.host.sleep_enabled = false;
    const Fp2RadarFallFrameConfig config = fall_config(&app.host);
    fp2_radar_fall_tracker_init(&app.fall_tracker, FP2_MSS_NORMAL_FRAME_MS / 1000.0f, &config);
    fp2_radar_fall_presence_init(&app.fall_presence, app.settings.has_fall_presence_baseline ?
                                 &app.settings.fall_presence_baseline : NULL);
    fp2_mss_sensor_init_fall(&app.sensor, app.host.sensitivity, app.settings.has_general,
                             take_fall_frame, &app, *rti(RTIFRC0));
#elif defined(FP2_RADAR_SLEEP_APP)
    app.host.scene_mode = FP2_RADAR_SCENE_SLEEP;
    const bool sleep_ready = fp2_mss_sleep_scene_init(&app.sleep, fp2_radar_host_sleep_bed_threshold(&app.host));
    if (sleep_ready) {
        fp2_mss_sleep_sensor_init(&app.sensor, take_sleep_frame, &app, *rti(RTIFRC0));
    }
    fp2_radar_host_heartbeat(&app.host);
    fp2_radar_host_working_mode(&app.host);
#else
    app.temperature_frames_left = HEARTBEAT_FRAMES;
#ifdef FP2_RADAR_PERSON_MODEL_FILE
    app.person_model = &fp2_radar_person_model;
#else
    if (fp2_mss_flash_map_read() && fp2_mss_person_asset_load(&app.person_model_storage, read_person_asset, NULL)) {
        app.person_model = &app.person_model_storage;
    }
#endif
    app.host.learn_background = start_background_learning;
    app.host.learn_background_context = &app;
    uint8_t phase[FP2_RADAR_PHASE_RECORD_SIZE];
    const bool phase_read = fp2_mss_flash_read_phase(phase);
#ifdef FP2_RADAR_CAPTURE
    fp2_mss_capture_set_phase(phase, phase_read);
#endif
    fp2_mss_sensor_init(&app.sensor, phase_read ? phase : NULL, phase_read ? sizeof(phase) : 0,
                        app.host.sensitivity, take_points, &app, *rti(RTIFRC0));
    fp2_mss_sensor_request_run(&app.sensor, false);
    app.boot_orientation_ms = *rti(RTIFRC0);

    fp2_radar_host_heartbeat(&app.host);
    fp2_radar_host_working_mode(&app.host);
#endif
    for (;;) {
        const bool changing_scene = !install_busy(&app) &&
                                    (app.scene_step != 0 || app.host.scene_change_requested);
        const uint16_t buffered = app.host.receive_size;
        fp2_mss_scia_poll(&app.uart, changing_scene ? NULL : &app.host);
        const uint32_t now_ms = *rti(RTIFRC0);
        if (install_busy(&app)) {
            if (now_ms - app.last_install_ms >= INSTALL_IDLE_MS) {
                app.install = (Fp2RadarInstall){0};
            } else if (app.host.receive_size) {
                // Give an incoming block a continuous UART polling window.
                // A truncated frame must also give the radar task back its time.
                if (buffered != app.host.receive_size) {
                    app.last_install_rx_ms = now_ms;
                }
                if (now_ms - app.last_install_rx_ms < INSTALL_INTERBYTE_MS) {
                    continue;
                }
                app.host.receive_size = 0;
            }
        }
        if (app.scene_step == SCENE_RESTART) {
            if (now_ms - app.scene_ack_ms >= SCENE_RESET_DELAY_MS && fp2_mss_scia_tx_idle(&app.uart)) {
                fp2_mss_soc_warm_reset();
            }
            continue;
        }
#ifdef FP2_RADAR_FALL_APP
        if (app.host.start_fall_calibration) {
            start_fall_calibration(&app);
        }
        if (app.fall_boot_queries_sent && !app.fall_boot_queries_drained) {
            app.fall_boot_queries_drained = fp2_mss_scia_tx_idle(&app.uart);
            if (!app.fall_boot_queries_drained) {
                continue;
            }
        }
#endif
#ifdef FP2_RADAR_SLEEP_APP
        if (sleep_ready) {
            fp2_mss_sleep_sensor_poll(&app.sensor, now_ms);
        }
        if (app.sleep_restart && now_ms - app.sleep_restart_ms >= SCENE_RESET_DELAY_MS &&
            !app.flash_write.record.bytes && fp2_mss_scia_tx_idle(&app.uart)) {
            fp2_mss_soc_warm_reset();
        }
#else
#ifndef FP2_RADAR_FALL_APP
        app.frame_config.finish.departure.directional_motion = app.host.monitoring_mode != 0;
#endif
        fp2_mss_sensor_set_sensitivity(&app.sensor, app.host.sensitivity);
#ifdef FP2_RADAR_FALL_APP
        fp2_mss_sensor_poll(&app.sensor, now_ms);
#else
        service_normal_startup(&app, fp2_mss_sensor_poll(&app.sensor, now_ms), now_ms);
#endif
#endif
#ifdef FP2_RADAR_FALL_APP
        if (!app.fall_boot_queries_sent && fp2_mss_sensor_fall_setup_sent(&app.sensor)) {
            fp2_radar_host_query_angle(&app.host);
            fp2_radar_host_query_orientation(&app.host);
            app.fall_boot_queries_sent = true;
        }
        // The fall model and settings writes share the QSPI controller.
        if (!app.fall_boot_queries_drained) {
            continue;
        }
#endif
#ifdef FP2_RADAR_BENCH
#ifdef FP2_RADAR_SLEEP_APP
        if (app.sensor.range_configured) fp2_mss_bench_report(&app.uart, now_ms, app.processed_frames);
#else
        fp2_mss_bench_report(&app.uart, now_ms, app.processed_frames);
#endif
#ifdef FP2_RADAR_SLEEP_APP
        fp2_mss_sleep_bench_sensor(&app.uart,now_ms,&app.sensor);
        fp2_mss_sleep_bench_path(&app.uart,now_ms,&app.sensor);
        // DPM range configuration follows the DSS power/sync handshake.
        // Never poll cross-core IQ memory while that core is held in reset.
        if (app.sensor.range_configured) fp2_mss_sleep_bench_detail(&app.uart,now_ms);
#endif
#endif
        service_temperature(&app, now_ms);
        if (!install_busy(&app)) {
            service_settings(&app, now_ms);
        }
#ifdef FP2_RADAR_CAPTURE
        fp2_mss_capture_poll(&app.sensor.dsp, &app.host, *rti(RTIFRC0),
                              app.flash_write.record.bytes != NULL || install_busy(&app));
#endif
    }
}
