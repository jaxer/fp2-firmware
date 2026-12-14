#ifndef FP2_RADAR_CAPTURE_EVENTS_H
#define FP2_RADAR_CAPTURE_EVENTS_H

#include "radar_capture.h"

// Link-time observer port, present only in capture images. Drivers report these
// events without knowing application workspaces, host links or recorder state.
// Implemented by normal/diagnostics on the same core/task; no retained pointers.
void fp2_dss_capture_frame_started(void);
void fp2_mss_capture_receive(const Fp2RadarCaptureRequest *request);

#endif
