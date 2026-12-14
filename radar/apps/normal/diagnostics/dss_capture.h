#ifndef FP2_RADAR_DSS_CAPTURE_H
#define FP2_RADAR_DSS_CAPTURE_H

#include "dss_frame.h"
#include "dss_control.h"
#include "mailbox_port.h"
#include "radar_capture.h"

_Static_assert((int)FP2_CAPTURE_CHANNEL != (int)FP2_DSS_CONTROL_CHANNEL &&
               (int)FP2_CAPTURE_CHANNEL != (int)FP2_RADAR_POINT_CHANNEL,
               "capture must not shadow RF control or point messages");

#if defined(FP2_RADAR_CAPTURE) && (defined(FP2_RADAR_FALL_APP) || defined(FP2_RADAR_SLEEP_APP))
#error Capture supports the normal application only
#endif

// Only serviced FRAME_START events count; discarded frames are visible as gaps.
// Poll the 600 MHz clock on every main-loop iteration, including held frames.
void fp2_dss_capture_clock_start(void);
void fp2_dss_capture_clock_poll(void);
void fp2_dss_capture_frame_started(void);

// Save the input to mode zero before frame processing changes it. ADC DMA has
// drained; its input/spectrum buffers are dead until the next acquisition.
#if FP2_RADAR_CAPTURE_RAW
void fp2_dss_capture_before(Fp2DssWorkspace *workspace);
#else
static inline void fp2_dss_capture_before(Fp2DssWorkspace *workspace) {(void)workspace;}
#endif
// Every frame publishes metadata for the MSS decision. Raw mode additionally
// snapshots the eight prior frames before clutter commit and holds the cube;
// continuous mode holds only until the MSS copies the small metadata header.
void fp2_dss_capture_after(Fp2DssWorkspace *workspace, const Fp2RadarAntennaConfig *antenna,
                          Fp2DssClutterMode mode, const Fp2RadarFrameDescriptor *frame);
bool fp2_dss_capture_held(void);
void fp2_dss_capture_publish(Fp2RadarMailbox *mailbox);
bool fp2_dss_capture_ack(const Fp2RadarCaptureAck *ack);

#endif
