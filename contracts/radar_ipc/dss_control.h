#ifndef FP2_RADAR_DSS_CONTROL_H
#define FP2_RADAR_DSS_CONTROL_H

#include <stddef.h>
#include <stdint.h>

enum {
    FP2_DSS_CONTROL_CHANNEL = 7,
    FP2_DSS_CONTROL_BYTES = 324,
};

typedef enum {
    FP2_DSS_CONTROL_IGNORE,
    FP2_DSS_CONTROL_OPEN,
    FP2_DSS_CONTROL_CONFIGURE,
    FP2_DSS_CONTROL_START,
    FP2_DSS_CONTROL_STOP,
    FP2_DSS_CONTROL_CLOSE,
    FP2_DSS_CONTROL_UNSUPPORTED,
} Fp2DssControl;

// Decode an SDK cooperative-mode envelope received on channel 7.
// available may exceed the announced payload length because the mailbox
// always exposes the full receive window. Validate the normal RF profile
// before arming ADCBUF with the matching fixed capture dimensions.
Fp2DssControl fp2_dss_decode_control(const uint8_t *message, size_t available);

#endif
