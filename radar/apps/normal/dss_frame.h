#ifndef FP2_RADAR_DSS_FRAME_H
#define FP2_RADAR_DSS_FRAME_H

#include "dss_workspace.h"

// Supplemental static view. Zero disables it and the three options below.
#ifndef FP2_DSS_WEAK_STATIC
#define FP2_DSS_WEAK_STATIC 1
#endif

// Supplemental static scan with elevation-grouped covariance.
// The primary scan schedule and detections come first; fine direction always
// uses the full covariance. No additional frame storage.
#ifndef FP2_DSS_STATIC_ELEVATION_GROUPS
#define FP2_DSS_STATIC_ELEVATION_GROUPS FP2_DSS_WEAK_STATIC
#endif

// Adjacent-chirp coherent averaging in the supplemental static view.
// Eight groups of eight snapshots retain fine-direction data in the cube.
#ifndef FP2_DSS_STATIC_COHERENT_CHIRPS
#define FP2_DSS_STATIC_COHERENT_CHIRPS (FP2_DSS_WEAK_STATIC ? 8 : 1)
#endif
#if FP2_DSS_STATIC_COHERENT_CHIRPS != 1 && FP2_DSS_STATIC_COHERENT_CHIRPS != 8
#error "static coherent averaging supports 1 or 8 chirps"
#endif

// Bound the supplemental view to four fine attempts and one new DC point.
// Zero leaves the supplemental view unbounded.
#ifndef FP2_DSS_STATIC_PROPOSAL_FILTER
#define FP2_DSS_STATIC_PROPOSAL_FILTER FP2_DSS_WEAK_STATIC
#endif

// Consume one complete normal-profile cube and advance the clutter history.
// frame_number is the radar frame counter. point_address is the DSS bus
// address of workspace->scratch->points. The caller must own the parity
// slot and retain it until the mailbox acknowledgment. If publication must
// be retried, reuse the returned descriptor without processing the cube again.
bool fp2_dss_process_frame(Fp2DssWorkspace *workspace, const Fp2RadarAntennaConfig *antenna,
                            Fp2DssClutterMode sensitivity, uint32_t frame_number,
                            uint32_t point_address, Fp2RadarFrameDescriptor *frame);

#endif
