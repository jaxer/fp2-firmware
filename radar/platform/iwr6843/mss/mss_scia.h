#ifndef FP2_RADAR_MSS_SCIA_H
#define FP2_RADAR_MSS_SCIA_H

#include "host_link.h"

#define FP2_SCIA_TX_BYTES 4096

typedef struct {
    uint16_t tx_read;
    uint16_t tx_write;
    bool transmit_overflow;
    uint8_t tx[FP2_SCIA_TX_BYTES];
} Fp2MssSciA;

#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
extern uint32_t fp2_mss_sleep_uart_rx_bytes;
extern uint32_t fp2_mss_sleep_uart_rx_errors;
extern uint32_t fp2_mss_sleep_uart_last_errors;
extern uint32_t fp2_mss_sleep_control_ms, fp2_mss_sleep_control_acks;
extern uint32_t fp2_mss_sleep_control_mask, fp2_mss_sleep_control_last;
static inline bool fp2_mss_sleep_control_quiet(uint32_t now_ms) {
    return fp2_mss_sleep_control_acks && now_ms-fp2_mss_sleep_control_ms<1500u;
}
#endif

// The caller must bring up the MSS peripheral clock before configuring SCIA.
void fp2_mss_scia_init(Fp2MssSciA *port);
// Fp2RadarHostWrite callback. The application polls on the same task as the link.
void fp2_mss_scia_queue(void *context, const uint8_t *frame, size_t size);
bool fp2_mss_scia_read(uint8_t *byte);
void fp2_mss_scia_poll_transmit(Fp2MssSciA *port);
// A null link services transmit only.
void fp2_mss_scia_poll(Fp2MssSciA *port, Fp2RadarHostLink *link);
bool fp2_mss_scia_tx_idle(const Fp2MssSciA *port);

#endif
