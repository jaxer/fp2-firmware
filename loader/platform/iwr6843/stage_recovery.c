#include "stage_recovery.h"

#include "mss_clock.h"
#include "mss_release_port.h"
#include "mss_scia.h"

enum { RECOVERY_WINDOW_MS = 350 };

void fp2_radar_stage_recovery(bool boot_window) {
    Fp2RadarInstall install = {0};
    Fp2MssSciA uart;
    uint8_t bytes[FP2_WIRE_FRAME_OVERHEAD + FP2_INSTALL_MAX_PAYLOAD];
    size_t size = 0;
    bool held = false;
    fp2_mss_scia_init(&uart);
    fp2_radar_start_clock();
    while (!boot_window || held || *fp2_radar_rti(RTIFRC0) < RECOVERY_WINDOW_MS) {
        fp2_mss_scia_poll_transmit(&uart);
        uint8_t byte;
        if (!fp2_mss_scia_read(&byte)) {
            continue;
        }
        if (size == sizeof(bytes)) {
            size = 0;
        }
        bytes[size++] = byte;
        const Fp2WireScan scan = fp2_wire_scan(bytes, size);
        if (scan.length) {
            const uint8_t *frame = bytes + scan.offset;
            const uint8_t *payload = frame + FP2_WIRE_HEADER_SIZE;
            Fp2InstallMessage message;
            if (frame[4] == FP2_RELEASE_WRITE &&
                fp2_install_decode(&message, payload, scan.length - FP2_WIRE_FRAME_OVERHEAD, false) &&
                (held || message.command == FP2_INSTALL_RECOVERY_PROBE)) {
                bool accepted;
                if (message.command == FP2_INSTALL_RECOVERY_PROBE) {
                    held = true;
                    accepted = true;
                } else {
                    accepted = fp2_mss_install_request(&install, 0, true, &message,
                                                       payload + FP2_INSTALL_HEADER);
                }
                uint8_t reply[FP2_INSTALL_REPLY];
                fp2_install_encode(reply, sizeof(reply), message);
                reply[FP2_INSTALL_HEADER] = accepted ? 0 : 1;
                uint8_t encoded[FP2_WIRE_FRAME_OVERHEAD + sizeof(reply)];
                const size_t count = fp2_wire_encode(encoded, sizeof(encoded), frame[3],
                                                    FP2_RELEASE_RESPONSE, reply, sizeof(reply));
                fp2_mss_scia_queue(&uart, encoded, count);
            }
        }
        const size_t consumed = scan.offset + scan.length;
        if (consumed) {
            size -= consumed;
            memmove(bytes, bytes + consumed, size);
        }
    }
}
