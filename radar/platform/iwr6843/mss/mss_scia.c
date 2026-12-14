#include "mss_scia.h"

#define SCIA_BASE UINT32_C(0xfff7e500)
#define IOMUX_BASE UINT32_C(0xffffea00)
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
#include "normal_attributes.h"
uint32_t fp2_mss_sleep_control_ms, fp2_mss_sleep_control_acks;
uint32_t fp2_mss_sleep_control_mask, fp2_mss_sleep_control_last;
#endif

static inline volatile uint32_t *reg(uint32_t address) {
    return (volatile uint32_t *)(uintptr_t)address;
}

static inline volatile uint32_t *sci(unsigned offset) { return reg(SCIA_BASE + offset); }

enum {
    SCIGCR0 = 0x00,
    SCIGCR1 = 0x04,
    SCICLEARINT = 0x10,
    SCICLEARINTLVL = 0x18,
    SCIFLR = 0x1c,
    SCIFORMAT = 0x28,
    BRS = 0x2c,
    SCIRD = 0x34,
    SCITD = 0x38,
    SCIPIO0 = 0x3c,
    SCIPIO1 = 0x40,
    SCIPIO3 = 0x48,
    SCIPIO6 = 0x54,
    SCIPIO7 = 0x58,
    SCIPIO8 = 0x5c,
    SCI_RX_READY = 1u << 9,
    SCI_TX_READY = 1u << 8,
    SCI_TX_EMPTY = 1u << 11,
    SCI_ERROR_FLAGS = 7u << 24,
    SCI_RELEASE_RESET = 1u << 7,
    SCI_ASYNC = (1u << 25) | (1u << 24) | (1u << 5) | (1u << 1),
    QUEUE_MASK = FP2_SCIA_TX_BYTES - 1,
};

static void configure_host_pads(void) {
    volatile uint32_t *const kick0 = reg(IOMUX_BASE + 0x1f8);
    volatile uint32_t *const kick1 = reg(IOMUX_BASE + 0x1fc);
    volatile uint32_t *const rx = reg(IOMUX_BASE + 0x74);
    volatile uint32_t *const tx = reg(IOMUX_BASE + 0x78);
    *kick0 = UINT32_C(0x83e70b13);
    *kick1 = UINT32_C(0x95a4f1e0);
    // Use the peripheral's input/output enables and preserve other pad settings.
    *rx = (*rx & ~UINT32_C(0x5f)) | 2;
    *tx = (*tx & ~UINT32_C(0x5f)) | 5;
    *kick1 = 0;
    *kick0 = 0;
}

void fp2_mss_scia_init(Fp2MssSciA *port) {
    port->tx_read = 0;
    port->tx_write = 0;
    port->transmit_overflow = false;
    configure_host_pads();
    *sci(SCIGCR0) = 0;
    *sci(SCIGCR0) = 1;
    *sci(SCIGCR1) = 0;
    *sci(SCICLEARINT) = UINT32_MAX;
    *sci(SCICLEARINTLVL) = UINT32_MAX;
    *sci(SCIGCR1) = SCI_ASYNC;
    *sci(BRS) = 13;
    *sci(SCIFORMAT) = 7;
    *sci(SCIPIO0) = 6;
    *sci(SCIPIO3) = 0;
    *sci(SCIPIO1) = 0;
    *sci(SCIPIO6) = 0;
    *sci(SCIPIO7) = 0;
    *sci(SCIPIO8) = 6;
    *sci(SCIFLR) = SCI_ERROR_FLAGS;
    *sci(SCIGCR1) = SCI_ASYNC | SCI_RELEASE_RESET;
}

void fp2_mss_scia_queue(void *context, const uint8_t *frame, size_t size) {
    Fp2MssSciA *port = context;
    const size_t available = ((unsigned)port->tx_read - port->tx_write - 1u) & QUEUE_MASK;
    if (size > available) {
        port->transmit_overflow = true;
        return;
    }
    for (size_t i = 0; i < size; ++i) {
        port->tx[port->tx_write] = frame[i];
        port->tx_write = (uint16_t)((port->tx_write + 1u) & QUEUE_MASK);
    }
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
    // ACKs are single INFO log records on the installed ESP32. Drain the
    // diagnostic flood around a control transaction so that losing one log
    // cannot consume the session's entire readiness deadline.
    if (size==14 && frame[4]==FP2_WIRE_ACK && frame[8]==1 && frame[10]==0 && frame[11]==0) {
#ifdef FP2_SLEEP_BENCH_PAIR
        // At PAIRED the driver reasserts the first preset value after the
        // full preset. No flash write or reboot. ACK retries are idempotent.
        if (fp2_mss_sleep_control_mask==0x7f &&
            ((frame[8]<<8)|frame[9])==FP2_ATTR_INSTALLATION_ORIENTATION) {
            extern void fp2_sleep_quiet_arm(void);
            fp2_sleep_quiet_arm();
        }
#endif
        switch ((uint16_t)((frame[8]<<8)|frame[9])) {
        case FP2_ATTR_INSTALLATION_ORIENTATION: fp2_mss_sleep_control_mask|=1u<<0; break;
        case FP2_ATTR_SENSOR_ORIENTATION: fp2_mss_sleep_control_mask|=1u<<1; break;
        case FP2_ATTR_INSTALLATION_ANGLE: fp2_mss_sleep_control_mask|=1u<<2; break;
        case FP2_ATTR_SLEEP_ZONE_MOUNT: fp2_mss_sleep_control_mask|=1u<<3; break;
        case FP2_ATTR_SLEEP_ZONE_SIZE: fp2_mss_sleep_control_mask|=1u<<4; break;
        case FP2_ATTR_ROOM_PLACEMENT: fp2_mss_sleep_control_mask|=1u<<5; break;
        case FP2_ATTR_TARGETS_ENABLED: fp2_mss_sleep_control_mask|=1u<<6; break;
        default: return;
        }
        fp2_mss_sleep_control_ms=*reg(UINT32_C(0xfffffc10));
        fp2_mss_sleep_control_last=frame[9];
        ++fp2_mss_sleep_control_acks;
    }
#endif
}

#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
uint32_t fp2_mss_sleep_uart_rx_bytes;
uint32_t fp2_mss_sleep_uart_rx_errors;
uint32_t fp2_mss_sleep_uart_last_errors;
#endif

static bool read_byte(uint32_t status, uint8_t *byte) {
    if (byte && (status & SCI_RX_READY) != 0) {
        *byte = (uint8_t)*sci(SCIRD);
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
        ++fp2_mss_sleep_uart_rx_bytes;
#endif
        if ((status & SCI_ERROR_FLAGS) == 0) {
            return true;
        }
    }
    if ((status & SCI_ERROR_FLAGS) != 0) {
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
        ++fp2_mss_sleep_uart_rx_errors;
        fp2_mss_sleep_uart_last_errors = status & SCI_ERROR_FLAGS;
#endif
        *sci(SCIFLR) = status & SCI_ERROR_FLAGS;
    }
    return false;
}

bool fp2_mss_scia_read(uint8_t *byte) {
    return read_byte(*sci(SCIFLR), byte);
}

static void transmit(Fp2MssSciA *port, uint32_t status) {
    if ((status & SCI_TX_READY) != 0 && port->tx_read != port->tx_write) {
        *sci(SCITD) = port->tx[port->tx_read];
        port->tx_read = (uint16_t)((port->tx_read + 1u) & QUEUE_MASK);
    }
}

void fp2_mss_scia_poll_transmit(Fp2MssSciA *port) {
    transmit(port, *sci(SCIFLR));
}

void fp2_mss_scia_poll(Fp2MssSciA *port, Fp2RadarHostLink *link) {
    const uint32_t status = *sci(SCIFLR);
    uint8_t byte;
    if (read_byte(status, link ? &byte : NULL)) {
        fp2_radar_host_feed(link, &byte, 1);
    }
    transmit(port, status);
}

bool fp2_mss_scia_tx_idle(const Fp2MssSciA *port) {
    const uint32_t status = *sci(SCIFLR);
    return port->tx_read == port->tx_write && (status & SCI_TX_EMPTY) != 0;
}
