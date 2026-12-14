#include "mss_rf.h"
#include "mss_sleep_rf.h"
#include "mss_soc.h"

#include <string.h>

#define LE16(value) (uint8_t)(value), (uint8_t)((value) >> 8)
#define LE32(value) LE16(value), LE16((value) >> 16)

static const uint8_t hsi_clock[] = {LE16(1), LE16(1), LE32(0)};
static const uint8_t frequency_limits[] = {LE16(600), LE16(640), LE32(0), LE32(0)};
static const uint8_t initial_calibration[] = {LE32(0x1ff0), LE32(0), LE32(0)};
static const uint8_t channels[] = {LE16(15), LE16(7), LE16(0), LE16(0)};
static const uint8_t adc_format[] = {LE16(2), LE16(1), LE32(0)};
static const uint8_t power_mode[4] = {0};
static const uint8_t async_config[12] = {0};

// Normal FP2 profile. The time fields use 10 ns units, and the sample
// rate is in ksps. Frequency and slope use the radar link's fixed-point units.
static const uint8_t profile[] = {
    LE16(0), LE16(0),                          // Profile ID and flags.
    LE32(0x58e38e38), LE32(1400), LE32(630),   // Start frequency, idle and ADC start.
    LE32(6600), LE32(0x030303), LE32(0),      // Ramp end, TX backoff and TX phase.
    LE16(1414), LE16(0),                       // Slope and TX start.
    LE16(256), LE16(4364),                     // ADC samples and sample rate.
    0, 0, LE16(0), LE16(30), LE16(0),         // HPF controls, TX calibration, RX gain.
};

#define CHIRP(index, tx) \
    {LE16(index), LE16(index), LE16(0), LE16(0), LE32(0), LE16(0), LE16(0), LE16(0), LE16(tx)}
static const uint8_t chirps[][20] = {CHIRP(0, 1), CHIRP(1, 2), CHIRP(2, 4)};
static const uint8_t frame[] = {
    LE16(0), LE16(0), LE16(2), LE16(72),       // Reserved, first and last chirp, loops.
    LE16(0), LE16(0), LE32(FP2_MSS_NORMAL_FRAME_MS * 200000), // Continuous frames, 5 ns units.
    LE16(1), LE16(0), LE32(0),                // Software trigger, reserved, delay.
};
static const uint8_t runtime_calibration[] = {
    LE32(0x710), LE32(0x710), LE32(10), 1, 0, 0, 0, LE32(0),
};
static const uint8_t bpm_common[16] = {0};
static const uint8_t sleep_frame_summary[] = {LE32(FP2_MSS_SLEEP_CHIRPS * FP2_MSS_SLEEP_LOOPS), LE32(0)};
static const uint8_t frame_start[] = {LE32(1)};
static const uint8_t frame_stop[] = {LE32(0)};

#undef CHIRP
#undef LE16
#undef LE32

_Static_assert(sizeof(profile) == 44 && sizeof(frame) == 24, "BSS payload sizes");

typedef struct {
    uint16_t message;
    uint8_t subblock;
    uint8_t size;
    const uint8_t *data;
} Command;

enum {
    RF_STATIC = 4,
    RF_INIT = 6,
    RF_DYNAMIC = 8,
    RF_SENSOR = 10,
    RF_STATUS = 0x11,
    RF_MISC_GET = 0x17,
    RF_TEMPERATURE = 10,
    RF_BPM = 12,
    RF_FRAME_SUMMARY = 0x206,
    RF_ASYNC = 0x80,
    INITIAL_CALIBRATION_REPORT = RF_ASYNC << 5 | 4,
    FRAME_END_REPORT = RF_ASYNC << 5 | 15,
    MONITOR_TIMING_FAILURE = RF_ASYNC << 5 | 17,
    RUNTIME_CALIBRATION_REPORT = RF_ASYNC << 5 | 18,
    FRAME_ALREADY_ENDED = 21,
    RADIO_BOOT_WAIT_MS = 5000,
    ACK_WAIT_MS = 1000,
    CALIBRATION_WAIT_MS = 5000,
    MAX_SEND_ATTEMPTS = 4, // One initial transmission and up to three retries.
};

enum {
    VERSION,
    HSI_CLOCK,
    INITIALIZE = 8,
    PROFILE,
    FIRST_CHIRP,
    LAST_CHIRP = FIRST_CHIRP + 2,
    BPM_COMMON,
    BPM_CHIRPS,
    FRAME,
    FRAME_SUMMARY,
    CALIBRATE,
    START,
    STOP,
    TEMPERATURE,
};

#define COMMAND(message, subblock, payload) {message, subblock, sizeof(payload), payload}
static const Command commands[] = {
    [VERSION] = {RF_STATUS, 0, 0, NULL},
    [HSI_CLOCK] = COMMAND(RF_DYNAMIC, 9, hsi_clock),
    COMMAND(RF_STATIC, 8, frequency_limits),
    COMMAND(RF_STATIC, 9, initial_calibration),
    COMMAND(RF_STATIC, 0, channels),
    COMMAND(RF_STATIC, 2, adc_format),
    COMMAND(RF_STATIC, 3, power_mode),
    COMMAND(RF_STATIC, 6, async_config),
    [INITIALIZE] = {RF_INIT, 0, 0, NULL},
    [PROFILE] = COMMAND(RF_DYNAMIC, 0, profile),
    [FIRST_CHIRP] = COMMAND(RF_DYNAMIC, 1, chirps[0]),
    COMMAND(RF_DYNAMIC, 1, chirps[1]),
    COMMAND(RF_DYNAMIC, 1, chirps[2]),
    [BPM_COMMON] = COMMAND(RF_BPM, 0, bpm_common),
    [FRAME] = COMMAND(RF_DYNAMIC, 2, frame),
    [FRAME_SUMMARY] = COMMAND(RF_FRAME_SUMMARY, 0, sleep_frame_summary),
    [CALIBRATE] = COMMAND(RF_DYNAMIC, 10, runtime_calibration),
    [START] = COMMAND(RF_SENSOR, 0, frame_start),
    [STOP] = COMMAND(RF_SENSOR, 0, frame_stop),
    [TEMPERATURE] = {RF_MISC_GET, RF_TEMPERATURE, 0, NULL},
};
#undef COMMAND

static void select_command(Fp2MssRf *rf, unsigned command, uint32_t now_ms) {
    rf->command = command;
    rf->step_started_ms = now_ms;
    rf->attempts = 0;
    rf->acknowledged = false;
    rf->calibration_complete = false;
    rf->retry_reason = FP2_BSS_RX_PENDING;
}

void fp2_mss_rf_init(Fp2MssRf *rf, uint32_t now_ms) {
    fp2_mss_bss_init(&rf->radio);
    rf->status = FP2_MSS_RF_BOOTING;
    rf->sleep_waveform = false;
    rf->frame_ended = false;
    rf->temperature_busy = false;
    rf->temperature_ready = false;
    select_command(rf, VERSION, now_ms);
}

void fp2_mss_rf_init_sleep(Fp2MssRf *rf, uint32_t now_ms) {
    fp2_mss_rf_init(rf, now_ms);
    rf->sleep_waveform = true;
}

bool fp2_mss_rf_open(Fp2MssRf *rf, uint32_t now_ms) {
    if (rf->status != FP2_MSS_RF_READY) {
        return false;
    }
    rf->status = FP2_MSS_RF_OPENING;
    select_command(rf, HSI_CLOCK, now_ms);
    return true;
}

bool fp2_mss_rf_configure(Fp2MssRf *rf, uint32_t now_ms) {
    if (rf->status != FP2_MSS_RF_OPEN) {
        return false;
    }
    rf->status = FP2_MSS_RF_CONFIGURING;
    select_command(rf, PROFILE, now_ms);
    return true;
}

bool fp2_mss_rf_start(Fp2MssRf *rf, uint32_t now_ms) {
    if (rf->status != FP2_MSS_RF_CONFIGURED) {
        return false;
    }
    rf->status = FP2_MSS_RF_STARTING;
    rf->frame_ended = false;
    select_command(rf, CALIBRATE, now_ms);
    return true;
}

bool fp2_mss_rf_stop(Fp2MssRf *rf, uint32_t now_ms) {
    if (rf->status != FP2_MSS_RF_RUNNING || rf->temperature_busy) {
        return false;
    }
    rf->status = FP2_MSS_RF_STOPPING;
    select_command(rf, STOP, now_ms);
    return true;
}

bool fp2_mss_rf_request_temperature(Fp2MssRf *rf, uint32_t now_ms) {
    if (rf->status != FP2_MSS_RF_RUNNING || rf->temperature_busy || rf->temperature_ready) {
        return false;
    }
    rf->temperature_busy = true;
    select_command(rf, TEMPERATURE, now_ms);
    return true;
}

bool fp2_mss_rf_take_temperature(Fp2MssRf *rf, uint16_t *value) {
    if (!rf->temperature_ready) {
        return false;
    }
    *value = rf->temperature_word;
    rf->temperature_ready = false;
    return true;
}

static void handle_event(Fp2MssRf *rf, Fp2BssMessage *message) {
    if (message->id != RF_ASYNC) {
        return;
    }
    Fp2BssSubblock block;
    while (fp2_mss_bss_next_subblock(message, &block)) {
        if (rf->sleep_waveform && block.id == FRAME_END_REPORT) {
            rf->frame_ended = true;
        } else if (rf->attempts == 0) {
            continue;
        } else if (rf->command == INITIALIZE && block.id == INITIAL_CALIBRATION_REPORT && block.size >= 4) {
            const unsigned mask = block.data[0] | (unsigned)block.data[1] << 8;
            if ((mask & 0x1ffe) == 0) {
                rf->status = FP2_MSS_RF_FAILED;
            }
            rf->calibration_complete = true;
        } else if (rf->command == CALIBRATE && block.id == MONITOR_TIMING_FAILURE) {
            rf->status = FP2_MSS_RF_FAILED;
        } else if (rf->command == CALIBRATE && block.id == RUNTIME_CALIBRATION_REPORT) {
            rf->calibration_complete = true;
        }
    }
}

static void advance(Fp2MssRf *rf, uint32_t now_ms) {
#ifdef FP2_RADAR_SLEEP_APP
    // The device-side frame configuration ends with the RF frame ACK. The
    // external-host frame summary targets MSS, not BSS.
    if (rf->command == FRAME) {
        rf->status = FP2_MSS_RF_CONFIGURED;
        return;
    }
#endif
    if (rf->command == VERSION) {
        rf->status = FP2_MSS_RF_READY;
    } else if (rf->command == INITIALIZE) {
        rf->status = FP2_MSS_RF_OPEN;
    } else if (rf->command == FRAME_SUMMARY || rf->command == STOP ||
               (rf->command == FRAME && !rf->sleep_waveform)) {
        rf->status = FP2_MSS_RF_CONFIGURED;
    } else if (rf->command == START) {
        rf->status = FP2_MSS_RF_RUNNING;
    } else if (rf->command == TEMPERATURE) {
        rf->temperature_busy = false;
        rf->temperature_ready = true;
    } else {
        const unsigned next = rf->command == LAST_CHIRP && !rf->sleep_waveform ? FRAME : rf->command + 1;
        select_command(rf, next, now_ms);
    }
}

static bool send_rf_command(Fp2MssRf *rf) {
    const unsigned step = rf->command;
    if (step == BPM_CHIRPS) {
        const Fp2BssSubblock blocks[] = {
            {RF_BPM << 5 | 1, fp2_mss_sleep_waveform.bpm_chirps[0], sizeof(fp2_mss_sleep_waveform.bpm_chirps[0])},
            {RF_BPM << 5 | 1, fp2_mss_sleep_waveform.bpm_chirps[1], sizeof(fp2_mss_sleep_waveform.bpm_chirps[1])},
        };
        return fp2_mss_bss_send_blocks(&rf->radio, RF_BPM, blocks, sizeof(blocks) / sizeof(blocks[0]));
    }
    const Command *command = &commands[step];
    const uint8_t *data = command->data;
    if (rf->sleep_waveform) {
        if (step == PROFILE) {
            data = fp2_mss_sleep_waveform.profile;
        } else if (step >= FIRST_CHIRP && step <= LAST_CHIRP) {
            data = fp2_mss_sleep_waveform.chirps[step - FIRST_CHIRP];
        } else if (step == FRAME) {
            data = fp2_mss_sleep_waveform.frame;
        }
    }
    return fp2_mss_bss_send(&rf->radio, command->message, command->subblock, data, command->size);
}

static bool command_in_progress(Fp2MssRfStatus status) {
    return status == FP2_MSS_RF_BOOTING || status == FP2_MSS_RF_OPENING ||
           status == FP2_MSS_RF_CONFIGURING || status == FP2_MSS_RF_STARTING || status == FP2_MSS_RF_STOPPING;
}

static void put32(uint8_t *destination, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) {
        destination[i] = (uint8_t)(value >> (8 * i));
    }
}

size_t fp2_mss_rf_dss_control(uint8_t message[FP2_DSS_CONTROL_BYTES], Fp2DssControl control) {
    enum { HEADER = 8, OPEN_BYTES = 40, START_BYTES = 8, CONFIG_BYTES = 204, FRAME_OFFSET = 20 };
    const uint32_t normal_mode = UINT32_C(0xa0000000);
    uint8_t *const payload = message + HEADER;
    uint32_t opcode;
    size_t size;
    switch (control) {
    case FP2_DSS_CONTROL_OPEN:
        opcode = UINT32_C(0xabcd1235);
        size = OPEN_BYTES;
        memset(payload, 0, size);
        memcpy(payload, frequency_limits, 4);
        memcpy(payload + 4, channels, sizeof(channels));
        memcpy(payload + 12, power_mode, sizeof(power_mode));
        memcpy(payload + 16, adc_format, sizeof(adc_format));
        payload[36] = hsi_clock[0];
        break;
    case FP2_DSS_CONTROL_CONFIGURE:
        opcode = UINT32_C(0xabcd1234);
        size = FP2_DSS_CONTROL_BYTES - HEADER;
        memset(payload, 0, size);
        put32(payload, normal_mode);
        put32(payload + 4, 1);  // One nonzero profile handle precedes the attached profile data.
        memcpy(payload + FRAME_OFFSET, frame, sizeof(frame));
        memcpy(payload + CONFIG_BYTES, profile, sizeof(profile));
        put32(payload + CONFIG_BYTES + sizeof(profile), sizeof(chirps) / sizeof(chirps[0]));
        memcpy(payload + CONFIG_BYTES + sizeof(profile) + 4, chirps, sizeof(chirps));
        break;
    case FP2_DSS_CONTROL_START:
        opcode = UINT32_C(0xabcd1237);
        size = START_BYTES;
        put32(payload, normal_mode);
        put32(payload + 4, UINT32_C(0x000a0101));
        break;
    case FP2_DSS_CONTROL_STOP:
        opcode = UINT32_C(0xabcd1238);
        size = 0;
        break;
    default:
        return 0;
    }
    put32(message, opcode);
    put32(message + 4, (uint32_t)size);
    return HEADER + size;
}

static bool reported_version(Fp2BssMessage *message) {
    Fp2BssSubblock block;
    return fp2_mss_bss_next_subblock(message, &block) && block.id == RF_STATUS << 5 && block.size == 16;
}

static int16_t temperature_sample(const uint8_t *sample) {
    return (int16_t)(sample[0] | (uint16_t)sample[1] << 8);
}

static bool reported_temperature(Fp2BssMessage *message, uint16_t *temperature) {
    Fp2BssSubblock block;
    if (!fp2_mss_bss_next_subblock(message, &block) ||
        block.id != (RF_MISC_GET << 5 | RF_TEMPERATURE) || block.size != 24) {
        return false;
    }
    const uint8_t *samples = block.data + 4;  // After the radio timestamp.
    const int16_t first = temperature_sample(samples);
    const int16_t second = temperature_sample(samples + 2);
    // The first pair is compared as signed; the winner is then widened to
    // uint16_t for the remaining eight comparisons.
    uint16_t highest = (uint16_t)(first > second ? first : second);
    for (size_t i = 4; i < 20; i += 2) {
        const int16_t sample = temperature_sample(samples + i);
        if ((int32_t)sample > (int32_t)highest) {
            highest = (uint16_t)sample;
        }
    }
    *temperature = highest;
    return true;
}

static void fail_command(Fp2MssRf *rf) {
    if (rf->temperature_busy) {
        fp2_mss_bss_cancel(&rf->radio);
        rf->temperature_busy = false;
    } else {
        rf->status = FP2_MSS_RF_FAILED;
    }
}

#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
Fp2MssSleepRfTrace fp2_mss_sleep_rf_trace;

static uint32_t trace_word(const uint8_t *data, size_t size) {
    uint32_t value = 0;
    for (size_t i = 0; i < size && i < 4; ++i) value |= (uint32_t)data[i] << (8 * i);
    return value;
}

static void trace_radio(const Fp2MssRf *rf, Fp2BssResult result, Fp2BssMessage message) {
    Fp2MssSleepRfTrace *trace = &fp2_mss_sleep_rf_trace;
    if (rf->radio.tx_size >= 20) {
        trace->tx_message = rf->radio.message_id;
        trace->tx_subblock = trace_word(rf->radio.tx + 16, 2);
    }
    if (result == FP2_BSS_RX_PENDING) return;
    trace->rx_result = result;
    if (result != FP2_BSS_RX_RESPONSE && result != FP2_BSS_RX_ERROR && result != FP2_BSS_RX_EVENT) return;
    trace->rx_message = message.id;
    trace->rx_subblock = trace->rx_status0 = trace->rx_status1 = 0;
    Fp2BssSubblock block;
    // Iterate a copy, leaving the command/event handler's cursor untouched.
    while (fp2_mss_bss_next_subblock(&message, &block)) {
        Fp2MssSleepRfEvent event = {message.id, block.id, trace_word(block.data, block.size),
            block.size > 4 ? trace_word(block.data + 4, block.size - 4) : 0};
        trace->rx_subblock = event.subblock;
        trace->rx_status0 = event.status0;
        trace->rx_status1 = event.status1;
        if (result == FP2_BSS_RX_ERROR) {
            trace->error = event;
            ++trace->errors;
        } else if (result == FP2_BSS_RX_EVENT) {
            trace->events[trace->async_count++ % 4] = event;
            if (block.id == INITIAL_CALIBRATION_REPORT) trace->initial_calibration = event.status0;
            if (block.id == RUNTIME_CALIBRATION_REPORT) trace->runtime_calibration = event.status0;
        }
    }
}
#endif

Fp2MssRfStatus fp2_mss_rf_poll(Fp2MssRf *rf, uint32_t now_ms) {
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
    Fp2BssMessage message = {0};
#else
    Fp2BssMessage message;
#endif
    const Fp2BssResult result = fp2_mss_bss_poll(&rf->radio, &message);
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
    trace_radio(rf, result, message);
#endif
    if (!command_in_progress(rf->status) && !rf->temperature_busy) {
        if (rf->sleep_waveform && result == FP2_BSS_RX_EVENT) {
            handle_event(rf, &message);
        }
        return rf->status;
    }

    switch (result) {
    case FP2_BSS_RX_RESPONSE:
        if ((rf->command == VERSION && !reported_version(&message)) ||
            (rf->temperature_busy && !reported_temperature(&message, &rf->temperature_word))) {
            fail_command(rf);
            return rf->status;
        }
        rf->acknowledged = true;
        rf->step_started_ms = now_ms;
        break;
    case FP2_BSS_RX_NACK:
    case FP2_BSS_RX_BAD_CRC:
        rf->retry_reason = result;
        break;
    case FP2_BSS_RX_EVENT:
        handle_event(rf, &message);
        break;
    case FP2_BSS_RX_ERROR: {
        // The radio reports an already completed stop as a command error.
        Fp2BssSubblock error;
        if (rf->command == STOP && fp2_mss_bss_next_subblock(&message, &error) &&
            error.id == 0 && error.size >= 2 && error.data[0] == FRAME_ALREADY_ENDED && error.data[1] == 0) {
            rf->frame_ended = true;
            advance(rf, now_ms);
        } else {
            fail_command(rf);
            return rf->status;
        }
        break;
    }
    default:
        break;
    }
    if (rf->status == FP2_MSS_RF_FAILED) {
        return rf->status;
    }

    const uint32_t elapsed = now_ms - rf->step_started_ms;
    if (rf->acknowledged) {
        const bool wait_for_calibration = rf->command == INITIALIZE || rf->command == CALIBRATE;
        if (!wait_for_calibration || rf->calibration_complete) {
            advance(rf, now_ms);
        } else if (elapsed >= CALIBRATION_WAIT_MS) {
            fail_command(rf);
        }
    } else if (rf->attempts == 0) {
        if (rf->command == VERSION && !fp2_mss_soc_radio_booted()) {
            if (elapsed >= RADIO_BOOT_WAIT_MS) {
                fail_command(rf);
            }
        } else if (send_rf_command(rf)) {
            rf->attempts = 1;
            rf->step_started_ms = now_ms;
        } else if (elapsed >= ACK_WAIT_MS) {
            fail_command(rf);
        }
    } else if (rf->retry_reason != FP2_BSS_RX_PENDING || elapsed >= ACK_WAIT_MS) {
        if (rf->attempts == MAX_SEND_ATTEMPTS) {
            fail_command(rf);
        } else if (fp2_mss_bss_retry(&rf->radio, rf->retry_reason != FP2_BSS_RX_NACK)) {
            ++rf->attempts;
            rf->retry_reason = FP2_BSS_RX_PENDING;
            rf->step_started_ms = now_ms;
        } else if (elapsed >= 2 * ACK_WAIT_MS) {
            fail_command(rf);
        }
    }
    return rf->status;
}
