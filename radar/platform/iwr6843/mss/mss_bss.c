#include "mss_bss.h"

#define HOST_SYNC UINT32_C(0x43211234)
#define DEVICE_SYNC UINT32_C(0xabcddcba)
#define CRC_BASE UINT32_C(0xfe000000)

enum {
    SYNC_BYTES = 4,
    HEADER_BYTES = 12,
    SUBBLOCK_HEADER_BYTES = 4,
    CRC_BYTES = 2,
    CRC_MODE_MASK = 0x0f00,
    NO_CRC = 0x0300,
    RETRY_FLAG = 3,
    SEQUENCE_MASK = 15,
    MSS_TO_BSS = 8,
    BSS_TO_MSS = 7,
    RESPONSE = 1,
    NACK = 2,
    EVENT = 3,
};

static volatile uint32_t *crc_reg(unsigned offset) {
    return (volatile uint32_t *)(uintptr_t)(CRC_BASE + offset);
}

static uint16_t get16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[1] << 8 | p[0]);
}

static void put16(uint8_t *p, uint16_t word) {
    p[0] = (uint8_t)word;
    p[1] = (uint8_t)(word >> 8);
}

static uint16_t header_checksum(const uint8_t *header) {
    uint32_t sum = 0;
    for (size_t i = 0; i < HEADER_BYTES - sizeof(uint16_t); i += sizeof(uint16_t)) {
        sum += get16(header + i);
    }
    while (sum >> 16) {
        sum = (sum & UINT16_MAX) + (sum >> 16);
    }
    return (uint16_t)~sum;
}

static uint16_t packet_crc(const uint8_t *data, const uint8_t *end) {
    volatile uint32_t *const control = crc_reg(0x00);
    volatile uint16_t *const signature = (volatile uint16_t *)(uintptr_t)(CRC_BASE + 0x60);
    *control |= UINT32_C(1);
    *control &= ~UINT32_C(1);
    while (data != end) {
        *signature = get16(data);
        data += sizeof(uint16_t);
    }
    return *signature;
}

void fp2_mss_bss_init(Fp2MssBss *radio) {
    fp2_radar_mailbox_init(&radio->mailbox, FP2_RADAR_MSS_TO_BSS);
    radio->sequence = 0;
    radio->waiting = false;
    // CRC channel 1 in full-CPU mode, 16-bit CCITT, MSB first, byte swapping enabled.
    volatile uint32_t *const control = crc_reg(0x00);
    *control |= UINT32_C(1);
    *crc_reg(0x40) = 0;  // Pattern count.
    *crc_reg(0x44) = 0;  // Sector count.
    *crc_reg(0x4c) = 0;  // Watchdog preload.
    *crc_reg(0x50) = 0;  // Block timeout preload.
    *crc_reg(0x68) = 0;
    *crc_reg(0x6c) = 0;
    *crc_reg(0x10) |= UINT32_C(3);
    *control = (*control & ~UINT32_C(0x7f)) | UINT32_C(0x4b);
    *control &= ~UINT32_C(1);
}

static bool send_packet(Fp2MssBss *radio, bool retry) {
    uint8_t *header = radio->tx + SYNC_BYTES;
    uint8_t *crc = radio->tx + radio->tx_size - CRC_BYTES;
    put16(header + 4, (uint16_t)((uint16_t)radio->sequence << 12 | (retry ? RETRY_FLAG : 0)));
    put16(header + 10, header_checksum(header));
    put16(crc, packet_crc(header, crc));
    return fp2_radar_mailbox_send(&radio->mailbox, 0, radio->tx, radio->tx_size);
}

bool fp2_mss_bss_send(Fp2MssBss *radio, uint16_t message_id, unsigned subblock,
                      const uint8_t *data, size_t size) {
    if (message_id > 0x3ff || subblock > 31 || size > FP2_BSS_COMMAND_DATA_BYTES) {
        return false;
    }
    const Fp2BssSubblock block = {(uint16_t)(message_id << 5 | subblock), data, (uint16_t)size};
    return fp2_mss_bss_send_blocks(radio, message_id, &block, 1);
}

bool fp2_mss_bss_send_blocks(Fp2MssBss *radio, uint16_t message_id,
                             const Fp2BssSubblock *blocks, size_t count) {
    const size_t max_block_bytes = FP2_BSS_COMMAND_DATA_BYTES + SUBBLOCK_HEADER_BYTES;
    if (radio->waiting || message_id == 0 || message_id > 0x3ff || blocks == NULL ||
        count == 0 || count > max_block_bytes / SUBBLOCK_HEADER_BYTES) {
        return false;
    }
    size_t block_bytes = 0;
    for (size_t i = 0; i < count; ++i) {
        const Fp2BssSubblock *subblock = &blocks[i];
        const size_t bytes = SUBBLOCK_HEADER_BYTES + (size_t)subblock->size;
        if ((subblock->id >> 5) != message_id || bytes > max_block_bytes - block_bytes ||
            (subblock->size && subblock->data == NULL)) {
            return false;
        }
        block_bytes += bytes;
    }
    const size_t padded_size = (block_bytes + 3u) & ~(size_t)3u;
    uint8_t *header = radio->tx + SYNC_BYTES;
    uint8_t *block = header + HEADER_BYTES;
    put16(radio->tx, (uint16_t)HOST_SYNC);
    put16(radio->tx + 2, (uint16_t)(HOST_SYNC >> 16));
    put16(header, (uint16_t)(message_id << 6 | MSS_TO_BSS));
    put16(header + 2, (uint16_t)(HEADER_BYTES + padded_size + CRC_BYTES));
    put16(header + 6, 0);   // Remaining chunks.
    put16(header + 8, (uint16_t)count);
    for (size_t i = 0; i < count; ++i) {
        const Fp2BssSubblock *subblock = &blocks[i];
        put16(block, subblock->id);
        put16(block + 2, (uint16_t)(SUBBLOCK_HEADER_BYTES + subblock->size));
        block += SUBBLOCK_HEADER_BYTES;
        for (size_t byte = 0; byte < subblock->size; ++byte) {
            *block++ = subblock->data[byte];
        }
    }
    for (size_t i = block_bytes; i < padded_size; ++i) {
        *block++ = 0xff;
    }
    radio->message_id = message_id;
    radio->tx_size = (uint16_t)(SYNC_BYTES + HEADER_BYTES + padded_size + CRC_BYTES);
    radio->waiting = send_packet(radio, false);
    return radio->waiting;
}

bool fp2_mss_bss_retry(Fp2MssBss *radio, bool reuse_sequence) {
    return radio->waiting && send_packet(radio, reuse_sequence);
}

void fp2_mss_bss_cancel(Fp2MssBss *radio) {
    if (radio->waiting) {
        radio->waiting = false;
        radio->sequence = (uint8_t)((radio->sequence + 1) & SEQUENCE_MASK);
    }
}

static Fp2BssResult decode_packet(Fp2MssBss *radio, Fp2BssMessage *message) {
    const uint8_t *data = radio->rx;
    const uint32_t sync = (uint32_t)get16(data + 2) << 16 | get16(data);
    const uint8_t *header = data + SYNC_BYTES;
    const uint16_t length = get16(header + 2);
    const uint16_t mode = get16(header + 4) & CRC_MODE_MASK;
    const unsigned crc_bytes = mode == NO_CRC ? 0 : CRC_BYTES;
    if ((sync != HOST_SYNC && sync != DEVICE_SYNC) || (get16(header) & 15) != BSS_TO_MSS ||
        (mode != 0 && mode != NO_CRC) || length < HEADER_BYTES + crc_bytes ||
        length > FP2_BSS_PACKET_BYTES - SYNC_BYTES || (length & 1u) != 0 ||
        get16(header + 6) != 0 || get16(header + 10) != header_checksum(header)) {
        return FP2_BSS_RX_INVALID;
    }
    const uint8_t *end = header + length - crc_bytes;
    if (crc_bytes && get16(end) != packet_crc(header, end)) {
        return FP2_BSS_RX_BAD_CRC;
    }
    const uint8_t *block = header + HEADER_BYTES;
    const uint16_t count = get16(header + 8);
    for (unsigned i = 0; i < count; ++i) {
        if (end - block < SUBBLOCK_HEADER_BYTES) {
            return FP2_BSS_RX_INVALID;
        }
        const uint16_t size = get16(block + 2);
        if (size < SUBBLOCK_HEADER_BYTES || end - block < size) {
            return FP2_BSS_RX_INVALID;
        }
        block += size;
    }
    if (end - block > 3) {
        return FP2_BSS_RX_INVALID;
    }
    *message = (Fp2BssMessage){get16(header) >> 6, count, header + HEADER_BYTES};
    return FP2_BSS_RX_RESPONSE;
}

Fp2BssResult fp2_mss_bss_poll(Fp2MssBss *radio, Fp2BssMessage *message) {
    if (!fp2_radar_mailbox_receive(&radio->mailbox, radio->rx, sizeof(radio->rx))) {
        return FP2_BSS_RX_PENDING;
    }
    Fp2BssMessage response;
    const Fp2BssResult decoded = decode_packet(radio, &response);
    const uint16_t opcode = get16(radio->rx + SYNC_BYTES);
    const unsigned type = opcode >> 4 & 3;
    const unsigned sequence = get16(radio->rx + SYNC_BYTES + 4) >> 12;
    const unsigned id = opcode >> 6;
    const bool expected = radio->waiting && sequence == radio->sequence &&
                          (id == radio->message_id || id == 0) && (type == RESPONSE || type == NACK);
    if (decoded != FP2_BSS_RX_RESPONSE) {
        return expected ? decoded : FP2_BSS_RX_INVALID;
    }
    if (type == EVENT) {
        *message = response;
        return FP2_BSS_RX_EVENT;
    }
    if (!expected) {
        return FP2_BSS_RX_INVALID;
    }
    radio->sequence = (uint8_t)((radio->sequence + 1) & SEQUENCE_MASK);
    if (type == NACK) {
        return FP2_BSS_RX_NACK;
    }
    radio->waiting = false;
    *message = response;
    return response.id == 0 ? FP2_BSS_RX_ERROR : FP2_BSS_RX_RESPONSE;
}

bool fp2_mss_bss_next_subblock(Fp2BssMessage *message, Fp2BssSubblock *subblock) {
    if (message->subblock_count == 0) {
        return false;
    }
    const uint8_t *const header = message->subblocks;
    const uint16_t size = get16(header + 2);
    *subblock = (Fp2BssSubblock){get16(header), header + SUBBLOCK_HEADER_BYTES,
                                (uint16_t)(size - SUBBLOCK_HEADER_BYTES)};
    message->subblocks += size;
    --message->subblock_count;
    return true;
}
