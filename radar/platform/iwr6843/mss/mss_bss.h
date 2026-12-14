#ifndef FP2_RADAR_MSS_BSS_H
#define FP2_RADAR_MSS_BSS_H

#include "mailbox_port.h"

enum { FP2_BSS_PACKET_BYTES = 256, FP2_BSS_COMMAND_DATA_BYTES = 232 };

typedef struct {
    uint16_t id;
    const uint8_t *data;
    uint16_t size;
} Fp2BssSubblock;

typedef struct {
    uint16_t id;
    uint16_t subblock_count;
    const uint8_t *subblocks;
} Fp2BssMessage;

typedef enum {
    FP2_BSS_RX_PENDING,
    FP2_BSS_RX_RESPONSE,
    FP2_BSS_RX_NACK,
    FP2_BSS_RX_BAD_CRC,
    FP2_BSS_RX_ERROR,
    FP2_BSS_RX_EVENT,
    FP2_BSS_RX_INVALID,
} Fp2BssResult;

typedef struct {
    Fp2RadarMailbox mailbox;
    uint8_t tx[FP2_BSS_PACKET_BYTES];
    uint8_t rx[FP2_BSS_PACKET_BYTES];
    uint16_t tx_size;
    uint16_t message_id;
    uint8_t sequence;
    bool waiting;
} Fp2MssBss;

// One MSS task owns the raw radio mailbox and CRC channel 1.
void fp2_mss_bss_init(Fp2MssBss *radio);

// Send an acknowledged command with one subblock. The transport retains its
// bytes for retransmission. An empty subblock is valid for commands like RF_INIT.
bool fp2_mss_bss_send(Fp2MssBss *radio, uint16_t message_id, unsigned subblock,
                      const uint8_t *data, size_t size);

// Send multiple consecutive subblocks in one command with one acknowledgment.
// Each block ID contains the message ID in its upper bits, as on receive.
bool fp2_mss_bss_send_blocks(Fp2MssBss *radio, uint16_t message_id,
                             const Fp2BssSubblock *blocks, size_t count);

// Reuse the last command. A timeout or bad CRC keeps the sequence and sets
// the retry flag. Polling a NACK advances the sequence and leaves it clear.
bool fp2_mss_bss_retry(Fp2MssBss *radio, bool reuse_sequence);

// Drop a timed-out transaction so its late reply cannot be accepted next.
void fp2_mss_bss_cancel(Fp2MssBss *radio);

// Drain one mailbox message. A successful response, error, or asynchronous
// event exposes validated subblocks until the next receive on this radio.
Fp2BssResult fp2_mss_bss_poll(Fp2MssBss *radio, Fp2BssMessage *message);
bool fp2_mss_bss_next_subblock(Fp2BssMessage *message, Fp2BssSubblock *subblock);

#endif
