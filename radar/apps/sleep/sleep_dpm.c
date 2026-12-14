#include "mailbox_port.h"
#include "sleep_dpm.h"

enum {
    DPM_ORIGINATED = 1,
    DPM_RELAY = 2,
    DPM_RESPONSE = 9,
    DPM_IOCTL_HEADER_BYTES = 8,
    DPM_RESPONSE_HEADER_BYTES = 32,
    DPM_MSS_READY = 1u << 18,
    DPM_DSS_READY = 1u << 19,
};

static const uint32_t mss_instance = UINT32_C(0xfeedfeed);
static const uint32_t dss_instance = UINT32_C(0xdeeddeed);

void fp2_sleep_dpm_signal(volatile uint32_t *spare1, Fp2RadarCore core) {
    *spare1 |= core == FP2_RADAR_MSS ? DPM_MSS_READY : DPM_DSS_READY;
}

bool fp2_sleep_dpm_peer_ready(const volatile uint32_t *spare1, Fp2RadarCore core) {
    return (*spare1 & (core == FP2_RADAR_MSS ? DPM_DSS_READY : DPM_MSS_READY)) != 0;
}

static void put32(uint8_t *bytes, uint32_t value) {
    for (unsigned byte = 0; byte < 4; ++byte) {
        bytes[byte] = (uint8_t)(value >> (8 * byte));
    }
}

static uint32_t get32(const uint8_t *bytes) {
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 |
           (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
}

static bool valid_request(const Fp2SleepDpmRequest *request) {
    if (request->operation == FP2_SLEEP_DPM_START || request->operation == FP2_SLEEP_DPM_STOP) {
        return request->command == 0 && request->size == 0;
    }
    if (request->operation != FP2_SLEEP_DPM_IOCTL || request->data == 0) {
        return false;
    }
    switch (request->command) {
        case FP2_SLEEP_DPM_DSS_COMMON:
        case FP2_SLEEP_DPM_MSS_COMMON:
            return request->size == 1 && request->data[0] == 1;
        case FP2_SLEEP_DPM_DSS_SUBFRAME:
            return request->size == FP2_SLEEP_DPM_DSS_SUBFRAME_BYTES;
        case FP2_SLEEP_DPM_MSS_RANGE:
            return request->size == FP2_SLEEP_DPM_MSS_RANGE_BYTES;
        case FP2_SLEEP_DPM_MSS_TRACKER:
            return request->size == FP2_SLEEP_DPM_MSS_TRACKER_BYTES;
    }
    return false;
}

static void encode_header(uint8_t *packet, uint32_t operation, uint32_t type,
                          uint32_t instance, size_t body_size) {
    put32(packet, operation);
    put32(packet + 4, type);
    put32(packet + 8, instance);
    put32(packet + 12, (uint32_t)body_size);
}

static void encode_ioctl(uint8_t *body, const Fp2SleepDpmRequest *request) {
    put32(body, request->command);
    put32(body + 4, (uint32_t)request->size);
    for (size_t byte = 0; byte < request->size; ++byte) {
        body[DPM_IOCTL_HEADER_BYTES + byte] = request->data[byte];
    }
}

static bool decode_ioctl(Fp2SleepDpmRequest *request, const uint8_t *body, size_t size) {
    if (size < DPM_IOCTL_HEADER_BYTES) {
        return false;
    }
    request->command = (Fp2SleepDpmIoctl)get32(body);
    request->size = get32(body + 4);
    request->data = body + DPM_IOCTL_HEADER_BYTES;
    return request->size <= size - DPM_IOCTL_HEADER_BYTES;
}

size_t fp2_sleep_dpm_encode_request(uint8_t packet[FP2_SLEEP_DPM_RESPONSE_BYTES],
                                   const Fp2SleepDpmRequest *request) {
    if (!valid_request(request)) {
        return 0;
    }
    size_t body_size = 0;
    if (request->operation == FP2_SLEEP_DPM_IOCTL) {
        body_size = DPM_IOCTL_HEADER_BYTES + request->size;
        encode_ioctl(packet + FP2_SLEEP_DPM_HEADER_BYTES, request);
    }
    encode_header(packet, request->operation, DPM_RELAY, mss_instance, body_size);
    return FP2_SLEEP_DPM_HEADER_BYTES + body_size;
}

bool fp2_sleep_dpm_decode_request(Fp2SleepDpmRequest *request, const uint8_t *packet, size_t size) {
    if (size < FP2_SLEEP_DPM_HEADER_BYTES || get32(packet + 4) != DPM_RELAY ||
        get32(packet + 8) != mss_instance || get32(packet + 12) != size - FP2_SLEEP_DPM_HEADER_BYTES) {
        return false;
    }
    Fp2SleepDpmRequest decoded = { .operation = (Fp2SleepDpmOperation)get32(packet) };
    if (size > FP2_SLEEP_DPM_HEADER_BYTES) {
        const size_t body_size = size - FP2_SLEEP_DPM_HEADER_BYTES;
        if (decoded.operation != FP2_SLEEP_DPM_IOCTL ||
            !decode_ioctl(&decoded, packet + FP2_SLEEP_DPM_HEADER_BYTES, body_size) ||
            decoded.size + DPM_IOCTL_HEADER_BYTES != body_size) {
            return false;
        }
    }
    if (!valid_request(&decoded)) {
        return false;
    }
    *request = decoded;
    return true;
}

bool fp2_sleep_dpm_encode_response(uint8_t packet[FP2_SLEEP_DPM_RESPONSE_BYTES],
                                    const Fp2SleepDpmResponse *response) {
    const Fp2SleepDpmRequest *const request = &response->request;
    if ((response->core != FP2_RADAR_MSS && response->core != FP2_RADAR_DSS) ||
        !valid_request(request)) {
        return false;
    }
    const uint32_t instance = response->core == FP2_RADAR_MSS ? mss_instance : dss_instance;
    encode_header(packet, DPM_RESPONSE, DPM_ORIGINATED, instance,
                  FP2_SLEEP_DPM_RESPONSE_BYTES - FP2_SLEEP_DPM_HEADER_BYTES);
    put32(packet + 16, request->operation);
    put32(packet + 20, (uint32_t)response->status);
    put32(packet + 24, request->command);
    put32(packet + 28, 0);
    size_t used = DPM_RESPONSE_HEADER_BYTES;
    if (request->operation == FP2_SLEEP_DPM_IOCTL) {
        encode_ioctl(packet + used, request);
        used += DPM_IOCTL_HEADER_BYTES + request->size;
    }
    for (size_t byte = used; byte < FP2_SLEEP_DPM_RESPONSE_BYTES; ++byte) {
        packet[byte] = 0;
    }
    return true;
}

bool fp2_sleep_dpm_decode_response(Fp2SleepDpmResponse *response, const uint8_t *packet, size_t size) {
    if (size != FP2_SLEEP_DPM_RESPONSE_BYTES || get32(packet) != DPM_RESPONSE ||
        get32(packet + 4) != DPM_ORIGINATED || get32(packet + 12) != size - FP2_SLEEP_DPM_HEADER_BYTES ||
        get32(packet + 28) != 0) {
        return false;
    }
    const uint32_t instance = get32(packet + 8);
    if (instance != mss_instance && instance != dss_instance) {
        return false;
    }
    Fp2SleepDpmResponse decoded = {
        .request.operation = (Fp2SleepDpmOperation)get32(packet + 16),
        .core = instance == mss_instance ? FP2_RADAR_MSS : FP2_RADAR_DSS,
        .status = (int32_t)get32(packet + 20),
    };
    if (decoded.request.operation == FP2_SLEEP_DPM_IOCTL &&
        !decode_ioctl(&decoded.request, packet + DPM_RESPONSE_HEADER_BYTES,
                      size - DPM_RESPONSE_HEADER_BYTES)) {
        return false;
    }
    if (!valid_request(&decoded.request) || decoded.request.command != get32(packet + 24)) {
        return false;
    }
    *response = decoded;
    return true;
}

bool fp2_dss_sleep_dpm_reply(Fp2RadarMailbox *mailbox, const Fp2SleepDpmRequest *request,
                             int32_t status) {
    if (request->operation == FP2_SLEEP_DPM_IOCTL &&
        request->command != FP2_SLEEP_DPM_DSS_COMMON && request->command != FP2_SLEEP_DPM_DSS_SUBFRAME) {
        return false;
    }
    uint8_t packet[FP2_SLEEP_DPM_RESPONSE_BYTES];
    const Fp2SleepDpmResponse response = { .request = *request, .core = FP2_RADAR_DSS, .status = status };
    return fp2_sleep_dpm_encode_response(packet, &response) &&
           fp2_radar_mailbox_send(mailbox, FP2_SLEEP_DPM_CHANNEL, packet, sizeof(packet));
}

static void subframe_memory(uint32_t words[6], const uint8_t *data) {
    const uint32_t cube = 0x20000000;
    const uint32_t arena_bytes = 0x90000;
    const uint32_t cube_bytes = data[0xfc] ? arena_bytes : arena_bytes / 2;
    words[0] = 0; // Single subframe.
    words[1] = 1; // Shared buffers.
    words[2] = cube + cube_bytes;
    words[3] = arena_bytes - cube_bytes;
    words[4] = cube;
    words[5] = cube_bytes;
}

void fp2_sleep_dpm_set_subframe_memory(uint8_t data[FP2_SLEEP_DPM_DSS_SUBFRAME_BYTES]) {
    uint32_t words[6];
    subframe_memory(words, data);
    for (size_t word = 0; word < sizeof(words) / sizeof(*words); ++word) {
        put32(data + 4 * word, words[word]);
    }
}

bool fp2_sleep_dpm_has_subframe_memory(const uint8_t data[FP2_SLEEP_DPM_DSS_SUBFRAME_BYTES]) {
    uint32_t words[6];
    subframe_memory(words, data);
    for (size_t word = 0; word < sizeof(words) / sizeof(*words); ++word) {
        if (get32(data + 4 * word) != words[word]) {
            return false;
        }
    }
    return true;
}

static void enter_stage(Fp2MssSleepDpm *state, Fp2MssSleepDpmStage stage) {
    state->stage = stage;
    state->local_response_sent = false;
    state->relay_sent = false;
}

bool fp2_mss_sleep_dpm_sync(Fp2MssSleepDpm *state, const volatile uint32_t *spare1) {
    if (state->stage != FP2_MSS_SLEEP_DPM_SYNC || !fp2_sleep_dpm_peer_ready(spare1, FP2_RADAR_MSS)) {
        return false;
    }
    enter_stage(state, FP2_MSS_SLEEP_DPM_DSS_COMMON);
    return true;
}

bool fp2_mss_sleep_dpm_start(Fp2MssSleepDpm *state) {
    if (state->stage != FP2_MSS_SLEEP_DPM_CONFIGURED && state->stage != FP2_MSS_SLEEP_DPM_STOPPED) {
        return false;
    }
    enter_stage(state, FP2_MSS_SLEEP_DPM_STARTING);
    return true;
}

bool fp2_mss_sleep_dpm_stop(Fp2MssSleepDpm *state) {
    if (state->stage != FP2_MSS_SLEEP_DPM_RUNNING) {
        return false;
    }
    enter_stage(state, FP2_MSS_SLEEP_DPM_STOPPING);
    return true;
}

static const struct {
    Fp2SleepDpmOperation operation;
    Fp2SleepDpmIoctl command;
    Fp2MssSleepDpmStage next;
    bool local_response;
    bool dsp_response;
} stages[] = {
    [FP2_MSS_SLEEP_DPM_DSS_COMMON] = {
        FP2_SLEEP_DPM_IOCTL, FP2_SLEEP_DPM_DSS_COMMON, FP2_MSS_SLEEP_DPM_MSS_COMMON, false, true,
    },
    [FP2_MSS_SLEEP_DPM_MSS_COMMON] = {
        FP2_SLEEP_DPM_IOCTL, FP2_SLEEP_DPM_MSS_COMMON, FP2_MSS_SLEEP_DPM_MSS_RANGE, true, false,
    },
    [FP2_MSS_SLEEP_DPM_MSS_RANGE] = {
        FP2_SLEEP_DPM_IOCTL, FP2_SLEEP_DPM_MSS_RANGE, FP2_MSS_SLEEP_DPM_DSS_SUBFRAME, true, false,
    },
    [FP2_MSS_SLEEP_DPM_DSS_SUBFRAME] = {
        FP2_SLEEP_DPM_IOCTL, FP2_SLEEP_DPM_DSS_SUBFRAME, FP2_MSS_SLEEP_DPM_MSS_TRACKER, false, true,
    },
    [FP2_MSS_SLEEP_DPM_MSS_TRACKER] = {
        FP2_SLEEP_DPM_IOCTL, FP2_SLEEP_DPM_MSS_TRACKER, FP2_MSS_SLEEP_DPM_CONFIGURED, true, false,
    },
    [FP2_MSS_SLEEP_DPM_STARTING] = {
        FP2_SLEEP_DPM_START, 0, FP2_MSS_SLEEP_DPM_RUNNING, true, true,
    },
    [FP2_MSS_SLEEP_DPM_STOPPING] = {
        FP2_SLEEP_DPM_STOP, 0, FP2_MSS_SLEEP_DPM_STOPPED, true, true,
    },
};

bool fp2_mss_sleep_dpm_send(Fp2MssSleepDpm *state, Fp2RadarMailbox *mailbox,
                            const uint8_t *payload, size_t size, int32_t local_status) {
    const unsigned stage = state->stage;
    if (stage >= sizeof(stages) / sizeof(*stages) || stages[stage].operation == 0 || state->relay_sent) {
        return false;
    }
    const uint8_t subframes = 1;
    Fp2SleepDpmRequest request = { stages[stage].operation, stages[stage].command, payload, size };
    if (request.command == FP2_SLEEP_DPM_DSS_COMMON || request.command == FP2_SLEEP_DPM_MSS_COMMON) {
        if (size != 0) {
            return false;
        }
        request.data = &subframes;
        request.size = sizeof(subframes);
    }

    uint8_t packet[FP2_SLEEP_DPM_RESPONSE_BYTES];
    if (stages[stage].local_response && !state->local_response_sent) {
        const Fp2SleepDpmResponse response = { request, FP2_RADAR_MSS, local_status };
        if (!fp2_sleep_dpm_encode_response(packet, &response) ||
            !fp2_radar_mailbox_send(mailbox, FP2_SLEEP_DPM_CHANNEL, packet, sizeof(packet))) {
            return false;
        }
        state->status = local_status;
        state->local_response_sent = true;
        return true;
    }

    const size_t packet_size = fp2_sleep_dpm_encode_request(packet, &request);
    if (packet_size == 0 || !fp2_radar_mailbox_send(mailbox, FP2_SLEEP_DPM_CHANNEL, packet, packet_size)) {
        return false;
    }
    state->relay_sent = true;
    if (state->status != 0) {
        enter_stage(state, FP2_MSS_SLEEP_DPM_FAILED);
    } else if (!stages[stage].dsp_response) {
        enter_stage(state, stages[stage].next);
    }
    return true;
}

bool fp2_mss_sleep_dpm_accept(Fp2MssSleepDpm *state, const uint8_t *packet, size_t size) {
    const unsigned stage = state->stage;
    Fp2SleepDpmResponse response;
    if (stage >= sizeof(stages) / sizeof(*stages) || !stages[stage].dsp_response || !state->relay_sent ||
        !fp2_sleep_dpm_decode_response(&response, packet, size) || response.core != FP2_RADAR_DSS ||
        response.request.operation != stages[stage].operation || response.request.command != stages[stage].command) {
        return false;
    }
    state->status = response.status;
    enter_stage(state, response.status == 0 ? stages[stage].next : FP2_MSS_SLEEP_DPM_FAILED);
    return true;
}
