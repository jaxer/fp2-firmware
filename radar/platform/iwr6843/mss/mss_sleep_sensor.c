#include "mss_sleep_sensor.h"

#include "dss_sleep_history.h"
#include "mss_sleep_completion.h"
#include "mss_sleep_dma.h"
#include "mss_soc.h"
#include "radar_sleep_runtime.h"

#include <string.h>

enum {
    WAIT_RADIO_CLOCK,
    WAIT_DSP_POWER,
    BOOT_RADIO,
    OPEN_RADIO,
    CONFIGURE_RADIO,
    CONFIGURE_DPM,
    START_RADIO,
    STREAMING,
    STOP_RADIO,
    STOP_DPM,
    STOPPED,
    FAILED,
    CONTROL_TIMEOUT_MS = 5000,
};

// The vitals bench stream needs the pre-projection uniform gather.
#ifdef FP2_SLEEP_BENCH_VITALS
#define SLEEP_HISTORY_MODE FP2_SLEEP_UNIFORM_HISTORY
#else
#define SLEEP_HISTORY_MODE FP2_SLEEP_CARDIAC_HISTORY
#endif

#define MSS_SHARED_CUBE UINT32_C(0x51000000)
// Reserve the MSS-owned IQ history in the linker, without adding bytes to the
// release image or changing startup's explicit clear. DSS reads its bus alias.
#if defined(__arm__) && defined(FP2_RADAR_SLEEP_APP)
static Fp2DssIq16 sleep_history_reservation[FP2_DSS_SLEEP_HISTORY_STORAGE]
    __attribute__((section(".sleep_history"), used, aligned(8)));
#endif

#define MSS_PACKED_HISTORY UINT32_C(0x0004e000)
#define MSS_TCMA_BUS_OFFSET UINT32_C(0x40000000)
_Static_assert(FP2_DSS_SLEEP_HISTORY_ADDRESS - MSS_TCMA_BUS_OFFSET == MSS_PACKED_HISTORY,
               "Sleep history uses the MSS TCMA bus alias");

static volatile uint32_t *reg(uint32_t address) {
    return (volatile uint32_t *)(uintptr_t)address;
}

static void enter(Fp2MssSleepSensor *sensor, unsigned step, uint32_t now_ms) {
    sensor->step = step;
    sensor->step_started_ms = now_ms;
}

void fp2_mss_sleep_sensor_init(Fp2MssSleepSensor *sensor, Fp2MssSleepFrameReceiver receive,
                               void *context, uint32_t now_ms) {
    memset(sensor, 0, sizeof(*sensor));
    sensor->receive = receive;
    sensor->receive_context = context;
    sensor->run_requested = true;
    enter(sensor, WAIT_RADIO_CLOCK, now_ms);
    fp2_mss_sleep_dpm_configure(&sensor->config, NULL);
    fp2_radar_mailbox_init(&sensor->dsp, FP2_RADAR_MSS);
    fp2_mss_soc_release_bss();
}

static void configure_range(Fp2MssSleepSensor *sensor) {
    fp2_mss_sleep_open_range_hwa(reg(FP2_MSS_SLEEP_ADC_REGISTERS),
        reg(FP2_MSS_SLEEP_HWA_REGISTERS),reg(FP2_MSS_SLEEP_HWA_PARAMETERS));
    fp2_mss_sleep_open_adcbuf(reg(FP2_MSS_SLEEP_ADC_REGISTERS));
    fp2_mss_sleep_configure_adcbuf(reg(FP2_MSS_SLEEP_ADC_REGISTERS));
    fp2_mss_sleep_configure_range_hwa(reg(FP2_MSS_SLEEP_HWA_REGISTERS), reg(FP2_MSS_SLEEP_HWA_PARAMETERS),
                                      reg(FP2_MSS_SLEEP_HWA_WINDOW_RAM));
    const uint32_t signature_address = MSS_TCMA_BUS_OFFSET + (uintptr_t)fp2_mss_sleep_dma_signatures;
    // The fine-motion history is not chained in EDMA; it is copied at frame completion.
    fp2_mss_sleep_configure_range_edma(reg(FP2_MSS_SLEEP_EDMA_CC), FP2_MSS_SLEEP_EDMA_RANGE_CUBE,
                                      signature_address);
    fp2_mss_sleep_dpm_set_range_memory(&sensor->config, &fp2_mss_sleep_dpm_range_memory);
    sensor->range_configured = true;
}

static void send_control(Fp2MssSleepSensor *sensor) {
    const uint8_t *payload = NULL;
    size_t size = 0;
    switch (sensor->dpm.stage) {
    case FP2_MSS_SLEEP_DPM_MSS_RANGE:
        if (!sensor->range_configured) {
            configure_range(sensor);
        }
        payload = sensor->config.range;
        size = sizeof(sensor->config.range);
        break;
    case FP2_MSS_SLEEP_DPM_DSS_SUBFRAME:
        payload = sensor->config.dsp_subframe;
        size = sizeof(sensor->config.dsp_subframe);
        break;
    case FP2_MSS_SLEEP_DPM_MSS_TRACKER:
        payload = sensor->config.tracker;
        size = sizeof(sensor->config.tracker);
        break;
    default:
        break;
    }
    fp2_mss_sleep_dpm_send(&sensor->dpm, &sensor->dsp, payload, size, 0);
}

static void receive_message(Fp2MssSleepSensor *sensor) {
    uint8_t channel;
    if (!fp2_radar_mailbox_next_channel(&sensor->dsp, &channel)) {
        return;
    }
    uint8_t payload[FP2_SLEEP_DPM_RESPONSE_BYTES];
    if (!fp2_radar_mailbox_receive(&sensor->dsp, payload, channel == FP2_SLEEP_DPM_CHANNEL ? sizeof(payload) : 1) ||
        channel != FP2_SLEEP_DPM_CHANNEL) {
        return;
    }

    Fp2DssSleepResult result;
    if (fp2_mss_sleep_decode_result(&result, payload, sizeof(payload))) {
        if (sensor->frame_outstanding) {
            sensor->receive(sensor->receive_context, &result);
            sensor->frame_outstanding = false;
        }
    } else {
        fp2_mss_sleep_dpm_accept(&sensor->dpm, payload, sizeof(payload));
    }
}

static void start_acquisition(Fp2MssSleepSensor *sensor) {
    fp2_mss_sleep_runtime_init((volatile Fp2RadarSleepRuntime *)(uintptr_t)FP2_MSS_SLEEP_RUNTIME_ADDRESS);
    memset((void *)(uintptr_t)MSS_PACKED_HISTORY, 0, FP2_DSS_SLEEP_HISTORY_STORAGE * sizeof(Fp2DssIq16));
    sensor->acquisition = (Fp2MssSleepRangeFrame){0};
    volatile Fp2RadarSleepRuntime *const runtime=(volatile Fp2RadarSleepRuntime *)(uintptr_t)FP2_MSS_SLEEP_RUNTIME_ADDRESS;
    runtime->range_control[1]=SLEEP_HISTORY_MODE;
    if (SLEEP_HISTORY_MODE==FP2_SLEEP_UNIFORM_HISTORY || SLEEP_HISTORY_MODE==FP2_SLEEP_CARDIAC_HISTORY) runtime->history_frames=0;
    sensor->frame_outstanding = false;
    fp2_mss_sleep_poll_range_completion(reg(FP2_MSS_SLEEP_EDMA_CC), reg(FP2_MSS_SLEEP_VIM_RANGE_PENDING));
    if (fp2_mss_sleep_prepare_output_edma(reg(FP2_MSS_SLEEP_EDMA_CC)))
        fp2_mss_sleep_arm_range_hwa(reg(FP2_MSS_SLEEP_HWA_REGISTERS), reg(FP2_MSS_SLEEP_VIM_RANGE_ENABLE));
}

static void poll_acquisition(Fp2MssSleepSensor *sensor) {
    const Fp2MssSleepRangePhase phase = sensor->acquisition.phase;
    if (phase == FP2_MSS_SLEEP_RANGE_ACQUIRING && sensor->frame_outstanding) {
        return;
    }
    const Fp2MssSleepRangePort port = {
        .mailbox = &sensor->dsp,
        .edma = reg(FP2_MSS_SLEEP_EDMA_CC),
        .hwa = reg(FP2_MSS_SLEEP_HWA_REGISTERS),
        .vim_done_enable = reg(FP2_MSS_SLEEP_VIM_RANGE_ENABLE),
        .vim_done_disable = reg(FP2_MSS_SLEEP_VIM_RANGE_DISABLE),
        .packed_history = (Fp2DssIq16 *)(uintptr_t)MSS_PACKED_HISTORY,
        .shared_history = (Fp2DssComplexImRe *)(uintptr_t)MSS_SHARED_CUBE,
        .runtime = (volatile Fp2RadarSleepRuntime *)(uintptr_t)FP2_MSS_SLEEP_RUNTIME_ADDRESS,
        .mss_cube_address = MSS_SHARED_CUBE,
        .mss_cube_bytes = fp2_mss_sleep_dpm_range_memory.cube_bytes,
        .copy_fine_history = true,
    };
    const unsigned completed = fp2_mss_sleep_poll_range_completion(reg(FP2_MSS_SLEEP_EDMA_CC),
                                                                   reg(FP2_MSS_SLEEP_VIM_RANGE_PENDING));
    const bool rearmed = fp2_mss_sleep_poll_range_frame(&sensor->acquisition, &port, completed);
    if (phase != FP2_MSS_SLEEP_RANGE_MAILBOX_PENDING &&
        (rearmed || sensor->acquisition.phase == FP2_MSS_SLEEP_RANGE_MAILBOX_PENDING)) {
        sensor->frame_outstanding = true;
    }
}

Fp2MssSensorStatus fp2_mss_sleep_sensor_poll(Fp2MssSleepSensor *sensor, uint32_t now_ms) {
    const unsigned step = sensor->step;
    if (step == FAILED || fp2_mss_sleep_stride_faults) {
        if (fp2_mss_sleep_stride_faults) sensor->dpm.status=FP2_MSS_SLEEP_DMA_STRIDE_ERROR;
        if (step!=FAILED) enter(sensor,FAILED,now_ms);
        return FP2_MSS_SENSOR_FAILED;
    }
    Fp2MssRfStatus rf = FP2_MSS_RF_BOOTING;
    if (step >= BOOT_RADIO) {
        rf = fp2_mss_rf_poll(&sensor->rf, now_ms);
        receive_message(sensor);
        if (rf == FP2_MSS_RF_FAILED || sensor->dpm.stage == FP2_MSS_SLEEP_DPM_FAILED) {
            enter(sensor, FAILED, now_ms);
            return FP2_MSS_SENSOR_FAILED;
        }
    }

    switch (step) {
    case WAIT_RADIO_CLOCK:
        if (fp2_mss_soc_radio_clock_ready()) {
            fp2_mss_soc_release_dss();
            enter(sensor, WAIT_DSP_POWER, now_ms);
        }
        break;
    case WAIT_DSP_POWER:
        if (fp2_mss_soc_finish_dss_release()) {
            fp2_mss_rf_init_sleep(&sensor->rf, now_ms);
            fp2_sleep_dpm_signal(reg(FP2_SLEEP_DPM_MSS_SPARE1), FP2_RADAR_MSS);
            enter(sensor, BOOT_RADIO, now_ms);
        }
        break;
    case BOOT_RADIO:
        if (rf == FP2_MSS_RF_READY && fp2_mss_sleep_dpm_sync(&sensor->dpm, reg(FP2_SLEEP_DPM_MSS_SPARE1))) {
            fp2_mss_rf_open(&sensor->rf, now_ms);
            enter(sensor, OPEN_RADIO, now_ms);
        }
        break;
    case OPEN_RADIO:
        if (rf == FP2_MSS_RF_OPEN) {
            fp2_mss_rf_configure(&sensor->rf, now_ms);
            enter(sensor, CONFIGURE_RADIO, now_ms);
        }
        break;
    case CONFIGURE_RADIO:
        if (rf == FP2_MSS_RF_CONFIGURED) {
            enter(sensor, CONFIGURE_DPM, now_ms);
        }
        break;
    case CONFIGURE_DPM:
        if (fp2_mss_sleep_dpm_start(&sensor->dpm)) {
            start_acquisition(sensor);
        }
        if (sensor->dpm.stage == FP2_MSS_SLEEP_DPM_RUNNING) {
            fp2_mss_rf_start(&sensor->rf, now_ms);
            enter(sensor, START_RADIO, now_ms);
        } else {
            send_control(sensor);
        }
        break;
    case START_RADIO:
        poll_acquisition(sensor);
        if (rf == FP2_MSS_RF_RUNNING) {
            enter(sensor, STREAMING, now_ms);
        }
        break;
    case STREAMING:
        if (sensor->run_requested) {
            poll_acquisition(sensor);
            return FP2_MSS_SENSOR_RUNNING;
        }
        if (fp2_mss_rf_stop(&sensor->rf, now_ms)) {
            enter(sensor, STOP_RADIO, now_ms);
        }
        break;
    case STOP_RADIO:
        if (rf == FP2_MSS_RF_CONFIGURED && sensor->rf.frame_ended && !sensor->frame_outstanding) {
            fp2_mss_sleep_disarm_range_hwa(reg(FP2_MSS_SLEEP_HWA_REGISTERS), reg(FP2_MSS_SLEEP_VIM_RANGE_DISABLE));
            fp2_mss_sleep_dpm_stop(&sensor->dpm);
            enter(sensor, STOP_DPM, now_ms);
        }
        break;
    case STOP_DPM:
        if (sensor->dpm.stage == FP2_MSS_SLEEP_DPM_STOPPED) {
            enter(sensor, STOPPED, now_ms);
        } else {
            send_control(sensor);
        }
        break;
    case STOPPED:
        if (!sensor->run_requested) {
            return FP2_MSS_SENSOR_STOPPED;
        }
        enter(sensor, CONFIGURE_DPM, now_ms);
        break;
    default:
        break;
    }

    if (sensor->step == step && now_ms - sensor->step_started_ms >= CONTROL_TIMEOUT_MS) {
        enter(sensor, FAILED, now_ms);
        return FP2_MSS_SENSOR_FAILED;
    }
    return sensor->step >= STOP_RADIO && sensor->step < STOPPED ? FP2_MSS_SENSOR_STOPPING : FP2_MSS_SENSOR_STARTING;
}
