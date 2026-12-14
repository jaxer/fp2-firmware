#ifndef FP2_RADAR_MAILBOX_PORT_H
#define FP2_RADAR_MAILBOX_PORT_H

#include "radar.h"
#include "radar_core.h"

#define FP2_RADAR_POINT_CHANNEL 0
#define FP2_RADAR_MAILBOX_CAPACITY 2044

struct Fp2RadarMailbox {
    uint32_t tx_registers;
    uint32_t rx_registers;
    uint32_t tx_memory;
    uint32_t rx_memory;
    bool transmit_pending;
    bool frame_pending;
    bool raw;
};

// Each core initializes its dedicated port once, after the hardware reset.
// The same application task must own all accesses to this mailbox on a core.
void fp2_radar_mailbox_init(Fp2RadarMailbox *mailbox, Fp2RadarCore core);

// The BSS uses a raw mailbox and requires channel zero here.
// Polls the hardware empty event before attempting the write. A pending
// hardware transmission must finish before any channel can send again.
bool fp2_radar_mailbox_send(Fp2RadarMailbox *mailbox, uint8_t channel,
                           const uint8_t *payload, size_t size);

// Test whether the peer has copied the last transmission. The next send
// clears the hardware empty event when it takes ownership of that slot.
bool fp2_radar_mailbox_sent(const Fp2RadarMailbox *mailbox);

// Invoked after the full event. The channel determines the payload length
// known by the caller. Reading a message releases the hardware receive slot.
bool fp2_radar_mailbox_next_channel(const Fp2RadarMailbox *mailbox, uint8_t *channel);
bool fp2_radar_mailbox_receive(Fp2RadarMailbox *mailbox, uint8_t *payload, size_t size);

// The shared point memory must be coherent before publish. Keep it available
// until a channel-zero application acknowledgment clears frame_pending.
bool fp2_radar_mailbox_publish_frame(Fp2RadarMailbox *mailbox,
                                    const Fp2RadarFrameDescriptor *frame);
bool fp2_radar_mailbox_publish_fall_frame(Fp2RadarMailbox *mailbox,
                                         const Fp2RadarFallFrameMessage *frame);

// Send after the receiver has finished reading the shared points. Retry on
// a later poll if the hardware transmit slot is still in use.
bool fp2_radar_mailbox_acknowledge_frame(Fp2RadarMailbox *mailbox);
bool fp2_radar_mailbox_acknowledge_fall_frame(Fp2RadarMailbox *mailbox);

#endif
