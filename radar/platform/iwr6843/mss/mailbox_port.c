#include "mailbox_port.h"

enum {
    INT_ACK = 0x20,
    INT_TRIG = 0x28,
    INT_STS_RAW = 0x38,
    MAILBOX_FULL = 1u,
    MAILBOX_EMPTY = 2u,
    CHANNEL_MASK = 7u,
};

static volatile uint32_t *reg(uint32_t address) {
    return (volatile uint32_t *)(uintptr_t)address;
}

static void synchronize_mailbox(void) {
#if defined(__arm__)
    __asm__ volatile ("dsb sy" ::: "memory");
#endif
}

void fp2_radar_mailbox_init(Fp2RadarMailbox *mailbox, Fp2RadarCore core) {
    if (core == FP2_RADAR_DSS) {
        *mailbox = (Fp2RadarMailbox){
            .tx_registers = UINT32_C(0x04608300),
            .rx_registers = UINT32_C(0x04608400),
            .tx_memory = UINT32_C(0x50605000),
            .rx_memory = UINT32_C(0x50604000),
        };
    } else if (core == FP2_RADAR_MSS_TO_BSS) {
        *mailbox = (Fp2RadarMailbox){
            .tx_registers = UINT32_C(0xf0608000),
            .rx_registers = UINT32_C(0xf0608600),
            .tx_memory = UINT32_C(0xf0602000),
            .rx_memory = UINT32_C(0xf0601000),
            .raw = true,
        };
    } else {
        *mailbox = (Fp2RadarMailbox){
            .tx_registers = UINT32_C(0xf0608400),
            .rx_registers = UINT32_C(0xf0608300),
            .tx_memory = UINT32_C(0xf0604000),
            .rx_memory = UINT32_C(0xf0605000),
        };
    }
}

bool fp2_radar_mailbox_send(Fp2RadarMailbox *mailbox, uint8_t channel,
                           const uint8_t *payload, size_t size) {
    if (channel > CHANNEL_MASK || (mailbox->raw && channel != 0) ||
        size == 0 || size > FP2_RADAR_MAILBOX_CAPACITY) {
        return false;
    }
    const uint32_t events = *reg(mailbox->rx_registers + INT_STS_RAW);
    if (mailbox->transmit_pending && (events & MAILBOX_EMPTY) == 0) {
        return false;
    }
    if ((events & MAILBOX_EMPTY) != 0) {
        *reg(mailbox->rx_registers + INT_ACK) = MAILBOX_EMPTY;
    }

    uint32_t destination = mailbox->tx_memory;
    if (!mailbox->raw) {
        *reg(destination) = channel;
        destination += 4;
    }
    volatile uint8_t *const memory = (volatile uint8_t *)(uintptr_t)destination;
    for (size_t i = 0; i < size; ++i) {
        memory[i] = payload[i];
    }
    synchronize_mailbox();
    mailbox->transmit_pending = true;
    *reg(mailbox->tx_registers + INT_TRIG) = MAILBOX_FULL;
    return true;
}

bool fp2_radar_mailbox_sent(const Fp2RadarMailbox *mailbox) {
    return !mailbox->transmit_pending || (*reg(mailbox->rx_registers + INT_STS_RAW) & MAILBOX_EMPTY) != 0;
}

bool fp2_radar_mailbox_next_channel(const Fp2RadarMailbox *mailbox, uint8_t *channel) {
    if ((*reg(mailbox->rx_registers + INT_STS_RAW) & MAILBOX_FULL) == 0) {
        return false;
    }
    *channel = mailbox->raw ? 0 : (uint8_t)(*reg(mailbox->rx_memory) & CHANNEL_MASK);
    return true;
}

bool fp2_radar_mailbox_receive(Fp2RadarMailbox *mailbox, uint8_t *payload, size_t size) {
    uint8_t channel;
    if (size == 0 || size > FP2_RADAR_MAILBOX_CAPACITY ||
        !fp2_radar_mailbox_next_channel(mailbox, &channel)) {
        return false;
    }
    *reg(mailbox->rx_registers + INT_ACK) = MAILBOX_FULL;
    const uint32_t source = mailbox->rx_memory + (mailbox->raw ? 0 : 4);
    const volatile uint8_t *const memory = (const volatile uint8_t *)(uintptr_t)source;
    for (size_t i = 0; i < size; ++i) {
        payload[i] = memory[i];
    }
    synchronize_mailbox();
    *reg(mailbox->tx_registers + INT_TRIG) = MAILBOX_EMPTY;
    if (!mailbox->raw && channel == FP2_RADAR_POINT_CHANNEL && fp2_radar_is_frame_ack(payload, size)) {
        mailbox->frame_pending = false;
    }
    return true;
}

bool fp2_radar_mailbox_publish_frame(Fp2RadarMailbox *mailbox,
                                    const Fp2RadarFrameDescriptor *frame) {
    if (mailbox->frame_pending) {
        return false;
    }
    uint8_t message[FP2_RADAR_MAILBOX_BYTES];
    fp2_radar_encode_frame(message, frame);
    if (!fp2_radar_mailbox_send(mailbox, FP2_RADAR_POINT_CHANNEL, message, sizeof(message))) {
        return false;
    }
    mailbox->frame_pending = true;
    return true;
}

bool fp2_radar_mailbox_publish_fall_frame(Fp2RadarMailbox *mailbox,
                                         const Fp2RadarFallFrameMessage *frame) {
    uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES];
    if (mailbox->frame_pending || !fp2_radar_encode_fall_frame(message, frame) ||
        !fp2_radar_mailbox_send(mailbox, FP2_RADAR_POINT_CHANNEL, message, sizeof(message))) {
        return false;
    }
    mailbox->frame_pending = true;
    return true;
}

bool fp2_radar_mailbox_acknowledge_frame(Fp2RadarMailbox *mailbox) {
    uint8_t message[FP2_RADAR_MAILBOX_BYTES];
    fp2_radar_encode_frame_ack(message);
    return fp2_radar_mailbox_send(mailbox, FP2_RADAR_POINT_CHANNEL, message, sizeof(message));
}

bool fp2_radar_mailbox_acknowledge_fall_frame(Fp2RadarMailbox *mailbox) {
    uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES];
    fp2_radar_encode_fall_frame_ack(message);
    return fp2_radar_mailbox_send(mailbox, FP2_RADAR_POINT_CHANNEL, message, sizeof(message));
}
