#include "dss_control.h"
#include "radar_antenna.h"
#include "dss_bench.h"
#ifdef FP2_RADAR_FALL_APP
#include "dss_fall_frame.h"
#else
#include "dss_frame.h"
#endif
#include "mailbox_port.h"
#ifdef FP2_RADAR_CAPTURE
#include "dss_capture.h"
#endif

enum { DMA_POLL_LIMIT = 100000 };

#define TOP_RCM_SPARE1 UINT32_C(0x05ffe1f0)
#define MMWAVE_DSS_READY (UINT32_C(1) << 17)

typedef enum {
    RF_CLOSED,
    RF_OPEN,
    RF_CONFIGURED,
    RF_RUNNING,
    RF_STOPPED,
} RfState;

typedef struct {
#ifdef FP2_RADAR_FALL_APP
    Fp2DssFallFrame frame;
    Fp2DssPointBanks points;
    Fp2RadarFallFrameMessage pending;
#else
    Fp2DssWorkspace workspace;
    Fp2RadarAntennaConfig configured_antenna;
    Fp2RadarFrameDescriptor pending;
    uint8_t sensitivity;
#endif
    Fp2RadarMailbox mailbox;
    Fp2RadarAntennaConfig antenna;
    uint32_t frame_number;
    RfState radio;
    uint8_t published_slot;
    bool queued;
} DssApp;

#ifdef FP2_RADAR_CAPTURE
#ifdef __TI_COMPILER_VERSION__
#pragma DATA_SECTION(app, ".dss_l3")
#endif
static DssApp app;
#endif

#ifdef FP2_RADAR_BENCH
volatile uint32_t fp2_dss_bench[FP2_BENCH_WORDS];
#endif

static bool configure_capture(DssApp *app) {
#ifdef FP2_RADAR_FALL_APP
    return fp2_dss_adc_init(app->frame.adc, &app->frame.cube);
#else
    return fp2_dss_adc_init(&app->workspace.scratch->adc, &app->workspace.cube);
#endif
}

static bool configure_frame(DssApp *app) {
#ifdef FP2_RADAR_FALL_APP
    if (!fp2_dss_fall_frame_init(&app->frame)) {
        return false;
    }
    fp2_dss_fall_frame_set_antenna(&app->antenna);
    return true;
#else
    // Both records stay in L2. Copy by field to keep this freestanding.
    app->configured_antenna.geometry = app->antenna.geometry;
    app->configured_antenna.calibration.range_bias = app->antenna.calibration.range_bias;
    for (size_t i = 0; i < FP2_RADAR_ANTENNAS; ++i) {
        app->configured_antenna.calibration.pairs[i] = app->antenna.calibration.pairs[i];
    }
    return fp2_dss_normal_workspace_init(&app->workspace);
#endif
}

static void control_capture(DssApp *app, Fp2DssControl command) {
#ifdef FP2_RADAR_CAPTURE
    // Reconfiguration would overwrite memory being copied by the MSS.
    if (fp2_dss_capture_held()) {
        return;
    }
#endif
    switch (command) {
    case FP2_DSS_CONTROL_OPEN:
        if (app->radio == RF_CLOSED) {
            app->radio = RF_OPEN;
        }
        break;
    case FP2_DSS_CONTROL_CONFIGURE:
        if (app->radio != RF_CLOSED && app->radio != RF_RUNNING) {
            app->radio = configure_frame(app) &&
                         configure_capture(app) ? RF_CONFIGURED : RF_OPEN;
        }
        break;
    case FP2_DSS_CONTROL_START:
        if (app->radio == RF_CONFIGURED || (app->radio == RF_STOPPED && configure_capture(app))) {
            app->frame_number = 0;
            app->radio = RF_RUNNING;
        }
        break;
    case FP2_DSS_CONTROL_STOP:
        if (app->radio == RF_RUNNING) {
            app->radio = RF_STOPPED;
        }
        app->queued = false;
        break;
    case FP2_DSS_CONTROL_CLOSE:
        app->radio = RF_CLOSED;
        app->queued = false;
        break;
    case FP2_DSS_CONTROL_UNSUPPORTED:
        if (app->radio != RF_CLOSED) {
            app->radio = RF_OPEN;
        }
        app->queued = false;
        break;
    case FP2_DSS_CONTROL_IGNORE:
        break;
    }
}

static void receive_mailbox(DssApp *app) {
    uint8_t channel;
    if (!fp2_radar_mailbox_next_channel(&app->mailbox, &channel)) {
        return;
    }
#ifdef FP2_RADAR_FALL_APP
    uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES];
#else
    uint8_t message[FP2_DSS_CONTROL_BYTES];
#endif
#ifdef FP2_RADAR_CAPTURE
    if (channel == FP2_CAPTURE_CHANNEL) {
        Fp2RadarCaptureAck ack;
        if (fp2_radar_mailbox_receive(&app->mailbox, (uint8_t *)&ack, sizeof(ack)) &&
            fp2_dss_capture_ack(&ack)) {
            fp2_dss_adc_resume(&app->workspace.scratch->adc);
        }
        return;
    }
#endif
    if (channel == FP2_DSS_CONTROL_CHANNEL) {
        if (fp2_radar_mailbox_receive(&app->mailbox, message, FP2_DSS_CONTROL_BYTES)) {
            control_capture(app, fp2_dss_decode_control(message, FP2_DSS_CONTROL_BYTES));
        }
    } else if (channel == FP2_RADAR_POINT_CHANNEL) {
#ifdef FP2_RADAR_FALL_APP
        // The fall image's sensitivity command returns without changing its
        // fixed dynamic clutter mode. Geometry and phase still take effect.
        if (fp2_radar_mailbox_receive(&app->mailbox, message, FP2_RADAR_FALL_MAILBOX_BYTES) &&
            fp2_radar_apply_antenna_message(&app->antenna, message, FP2_RADAR_MAILBOX_BYTES) &&
            (app->radio == RF_CONFIGURED || app->radio == RF_RUNNING || app->radio == RF_STOPPED)) {
            fp2_dss_fall_frame_set_antenna(&app->antenna);
        }
#else
        if (fp2_radar_mailbox_receive(&app->mailbox, message, FP2_RADAR_MAILBOX_BYTES) &&
            !fp2_radar_apply_antenna_message(&app->antenna, message, FP2_RADAR_MAILBOX_BYTES)) {
            uint8_t requested;
            if (fp2_radar_decode_sensitivity(message, FP2_RADAR_MAILBOX_BYTES, &requested) &&
                requested <= FP2_DSS_CLUTTER_FRAME_HISTORY) {
                app->sensitivity = requested;
            }
        }
#endif
    } else {
        fp2_radar_mailbox_receive(&app->mailbox, message, 1);
    }
}

static void process_capture(DssApp *app) {
    const uint32_t frame_number = ++app->frame_number;
    const unsigned slot = frame_number & 1;
    if (app->queued || (app->mailbox.frame_pending && slot == app->published_slot)) {
        FP2_BENCH_COUNT(FP2_BENCH_SKIPPED);
        // Keep capture and clutter history current if the MSS holds both banks.
#ifdef FP2_RADAR_FALL_APP
        Fp2RadarFallFrameMessage discarded;
        discarded.cloud.frame_number = frame_number;
        fp2_dss_fall_frame_measure(&app->frame, &discarded);
#else
        fp2_dss_clutter_commit(&app->workspace.history, &app->workspace.cube);
#endif
        return;
    }
#ifdef FP2_RADAR_FALL_APP
    const uint32_t banks = (uint32_t)(uintptr_t)&app->points;
    app->queued = fp2_dss_fall_frame_process(&app->frame, &app->points, banks, frame_number, &app->pending);
#ifdef FP2_RADAR_BENCH
    if (!app->queued) FP2_BENCH_FAULT(8);
#endif
#else
    const uint32_t banks = (uint32_t)(uintptr_t)&app->workspace.scratch->points;
#ifdef FP2_RADAR_CAPTURE
    fp2_dss_capture_before(&app->workspace);
#endif
    app->queued = fp2_dss_process_frame(&app->workspace, &app->configured_antenna,
                                       app->sensitivity, frame_number, banks, &app->pending);
#ifdef FP2_RADAR_CAPTURE
    if (fp2_dss_capture_held()) {
        fp2_dss_adc_capture_writeback();
    }
#endif
#endif
}

static void publish_frame(DssApp *app) {
    if (!app->queued) {
        return;
    }
#ifdef FP2_RADAR_FALL_APP
    if (fp2_radar_mailbox_publish_fall_frame(&app->mailbox, &app->pending)) {
        app->published_slot = app->pending.cloud.frame_number & 1;
        app->queued = false;
    }
#else
    if (fp2_radar_mailbox_publish_frame(&app->mailbox, &app->pending)) {
        app->published_slot = app->pending.frame_number & 1;
        app->queued = false;
    }
#endif
}

void fp2_dss_main(void) {
#ifndef FP2_RADAR_CAPTURE
    static DssApp app;
#else
    // Capture data uses spare L3; the loader still keeps all instructions in L2.
    // .dss_l3 is outside the startup zero span, so initialize explicitly.
    for(size_t i=0;i<sizeof(app);++i)((volatile uint8_t *)&app)[i]=0;
#endif
    app.antenna.geometry = fp2_radar_normal_geometry;
    fp2_radar_load_phase_record(NULL, 0, &app.antenna.calibration);
#ifdef FP2_RADAR_BENCH
    FP2_BENCH_START_CLOCK();
    fp2_dss_bench[FP2_BENCH_MAGIC] = FP2_RADAR_BENCH_EXPECTED_MAGIC;
#endif
#ifdef FP2_RADAR_CAPTURE
    fp2_dss_capture_clock_start();
#endif
    fp2_radar_mailbox_init(&app.mailbox, FP2_RADAR_DSS);
    // The MSS waits for this bit before sending the RF configuration.
    *(volatile uint32_t *)(uintptr_t)TOP_RCM_SPARE1 |= MMWAVE_DSS_READY;
    for (;;) {
#ifdef FP2_RADAR_CAPTURE
        fp2_dss_capture_clock_poll();
#endif
        receive_mailbox(&app);
        publish_frame(&app);
#ifdef FP2_RADAR_CAPTURE
        if (fp2_dss_capture_held()) {
            if (!app.queued) {
                fp2_dss_capture_publish(&app.mailbox);
            }
            continue;
        }
#endif
        if (app.radio == RF_RUNNING) {
#ifdef FP2_RADAR_FALL_APP
            Fp2DssAdc *adc = app.frame.adc;
#else
            Fp2DssAdc *adc = &app.workspace.scratch->adc;
#endif
            switch (fp2_dss_adc_poll(adc, DMA_POLL_LIMIT)) {
            case FP2_DSS_ADC_FRAME_READY: {
#ifdef FP2_RADAR_BENCH
#ifdef FP2_RADAR_FALL_APP
                fp2_dss_mode_begin(FP2_MODE_FALL, FP2_BENCH_FALL_BUDGET_CYCLES);
#else
                ++fp2_dss_bench[FP2_BENCH_SEQUENCE];
                for (unsigned i = FP2_BENCH_CONDITION; i <= FP2_BENCH_EXTRA_POINTS; ++i) fp2_dss_bench[i] = 0;
                fp2_dss_bench[FP2_BENCH_DYNAMIC_POINTS] = fp2_dss_bench[FP2_BENCH_STATIC_POINTS] = 0;
                fp2_dss_bench[FP2_BENCH_TOTAL] = 0;
                fp2_dss_bench[FP2_BENCH_SENSITIVITY] = app.sensitivity;
#endif
                fp2_dss_adc_capture_writeback();
#endif
                FP2_BENCH_BEGIN(frame);
                process_capture(&app);
                FP2_BENCH_END(frame, FP2_BENCH_TOTAL);
#ifdef FP2_RADAR_BENCH
#ifdef FP2_RADAR_FALL_APP
                fp2_dss_mode_finish(app.frame_number, bench_started_frame);
#else
                fp2_dss_bench[FP2_BENCH_FRAME] = app.frame_number;
                // Publish data while the shared sequence is odd, then commit it.
                fp2_dss_adc_capture_writeback();
                ++fp2_dss_bench[FP2_BENCH_SEQUENCE];
                fp2_dss_adc_capture_writeback();
#endif
#endif
                fp2_dss_adc_resume(adc);
                break;
            }
            case FP2_DSS_ADC_FAULT:
                app.radio = RF_OPEN;
                break;
            case FP2_DSS_ADC_PENDING:
                break;
            }
        }
    }
}
