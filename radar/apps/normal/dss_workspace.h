#ifndef FP2_RADAR_DSS_WORKSPACE_H
#define FP2_RADAR_DSS_WORKSPACE_H

#include "dss_adc.h"
#include "dss_cfar.h"
#include "dss_points.h"
#include "dss_steering.h"

enum { FP2_DSS_NORMAL_RANGES = 212 };

typedef struct {
    Fp2DssAdc adc;
    float heatmap[FP2_DSS_AZIMUTH_BINS * FP2_DSS_NORMAL_RANGES];
    float range_peaks[FP2_DSS_NORMAL_RANGES];
    Fp2DssComplexImRe azimuth[FP2_DSS_AZIMUTH_BINS * FP2_RADAR_ANTENNAS];
    Fp2DssComplexImRe elevation[FP2_DSS_ELEVATION_BINS * FP2_RADAR_ANTENNAS];
    Fp2DssIq16 conditioned[FP2_RADAR_ANTENNAS * FP2_DSS_ACTIVE_LOOPS];
    // Covariance is consumed by packing before direction/beamforming/Doppler.
    // Neither time-domain nor frequency-domain Doppler data survives the next
    // range_inverse call, so these two later buffers share its 1,152 bytes.
    union {
        Fp2DssComplexImRe covariance[FP2_RADAR_ANTENNAS * FP2_RADAR_ANTENNAS];
        struct {
            Fp2DssComplex beamformed[FP2_DSS_ACTIVE_LOOPS];
            Fp2DssComplex spectrum[FP2_DSS_ACTIVE_LOOPS];
        };
        // Fine power is consumed before beamforming. Doppler power then reads
        // only spectrum (the second 512 bytes), so its output reuses the first.
        float fine_peaks[FP2_DSS_ELEVATION_BINS];
        float doppler_power[FP2_DSS_ACTIVE_LOOPS];
    };
    Fp2DssComplexImRe packed[FP2_RADAR_ANTENNAS * (FP2_RADAR_ANTENNAS + 1) / 2];
    Fp2DssCfarHit hits[FP2_DSS_FRAME_POINTS];
    Fp2DssAntennaWeight weights[FP2_RADAR_ANTENNAS];
    Fp2DssComplex twiddles[FP2_DSS_ACTIVE_LOOPS];
    Fp2DssPointBanks points;
} Fp2DssFrameScratch;

typedef struct {
    Fp2DssRadarCube cube;
    Fp2DssClutterHistory history;
    Fp2DssFrameScratch *scratch;
} Fp2DssWorkspace;

// Use once at DSP startup after the system has made L2, L3 and HSRAM accessible.
// The workspace belongs to the single frame task. Capture supplies the cube
// before any processing reads it. The capture adapter maintains DMA/cache
// coherence. History uses two [range][antenna][frame] banks in L3 and HSRAM.
bool fp2_dss_normal_workspace_init(Fp2DssWorkspace *workspace);

#endif
