/* Optional host-only observation. Rename definitions in their own translation
   units; the firmware callers and all algorithm bodies remain unchanged. */
#include "dss_angle.h"
#include "dss_cfar.h"
#include "dss_points.h"
#include <assert.h>
#include <string.h>

enum { SIM_MAX_DIRECTIONS = 390, SIM_FINE_ANGLES = 107, SIM_MAX_SPECTRA = 636 };
typedef struct {
    unsigned coarse, count, inverted, accepted;
    Fp2DssDirectionGrid grid;
    Fp2DssComplexImRe packed[78], azimuth[12], elevation[SIM_FINE_ANGLES][12];
    Fp2DssDirection direction;
    Fp2DssAntennaWeight weights[12];
    float spectrum[SIM_FINE_ANGLES];
} SimDirectionProbe;
static SimDirectionProbe directions[SIM_MAX_DIRECTIONS];
static unsigned direction_count, direction_dropped;
typedef struct { unsigned pass, coarse; Fp2RadarPoint point; } SimPointProbe;
static SimPointProbe formatted[390];
static unsigned formatted_count, last_coarse;

static float spectra[SIM_MAX_SPECTRA][203];
static unsigned hits[2048][3], spectrum_count, hit_count, pass;
void sim_probe_reset(void) { spectrum_count = hit_count = pass = direction_count = direction_dropped = formatted_count = 0; }
void sim_probe_counts(unsigned *counts) { counts[0] = spectrum_count; counts[1] = hit_count; }
const float *sim_probe_spectra(void) { return &spectra[0][0]; }
const unsigned *sim_probe_hits(void) { return &hits[0][0]; }
const void *sim_probe_formatted(void) { return formatted; }
unsigned sim_probe_formatted_count(void) { return formatted_count; }
const void *sim_probe_directions(void) { return directions; }
unsigned sim_probe_direction_count(void) { return direction_count; }
unsigned sim_probe_direction_dropped(void) { return direction_dropped; }
unsigned sim_probe_direction_size(void) { return sizeof(SimDirectionProbe); }

bool sim_native_direction(const Fp2DssDirectionGrid *, uint16_t, const Fp2DssComplexImRe *,
                          const Fp2DssComplexImRe *, const Fp2DssComplexImRe *, uint16_t,
                          bool, float *, Fp2DssAntennaWeight *, Fp2DssDirection *);
bool fp2_dss_estimate_direction(const Fp2DssDirectionGrid *grid, uint16_t coarse,
                                const Fp2DssComplexImRe *packed, const Fp2DssComplexImRe *azimuth,
                                const Fp2DssComplexImRe *elevation, uint16_t count, bool inverted,
                                float *spectrum, Fp2DssAntennaWeight *weights,
                                Fp2DssDirection *direction) {
    last_coarse = coarse;
    if (count < 2) return sim_native_direction(grid, coarse, packed, azimuth, elevation,
                                              count, inverted, spectrum, weights, direction);
    if (direction_count >= SIM_MAX_DIRECTIONS || count > SIM_FINE_ANGLES) {
        ++direction_dropped;
        return sim_native_direction(grid, coarse, packed, azimuth, elevation, count,
                                    inverted, spectrum, weights, direction);
    }
    SimDirectionProbe *record = &directions[direction_count++];
    memset(record, 0, sizeof(*record));
    record->coarse = coarse;
    record->count = count;
    record->inverted = inverted;
    record->grid = *grid;
    memcpy(record->packed, packed, sizeof(record->packed));
    memcpy(record->azimuth, azimuth, sizeof(record->azimuth));
    memcpy(record->elevation, elevation, count * sizeof(record->elevation[0]));
    const bool accepted = sim_native_direction(grid, coarse, packed, azimuth, elevation,
                                               count, inverted, spectrum, weights, direction);
    record->accepted = accepted;
    if (count >= 2) {
        memcpy(record->weights, weights, sizeof(record->weights));
        memcpy(record->spectrum, spectrum, count * sizeof(float));
        /* Rejected projection leaves azimuth/peak unwritten. Only elevation
           is defined in that case; avoid observing indeterminate objects. */
        record->direction.elevation = direction->elevation;
        if (accepted) record->direction = *direction;
    }
    return accepted;
}

float sim_native_spectrum(const Fp2DssComplexImRe *, const Fp2DssComplexImRe *, uint16_t,
                           bool, size_t, float *);
float fp2_dss_range_angle_spectrum(const Fp2DssComplexImRe *packed,
                                   const Fp2DssComplexImRe *steering, uint16_t count,
                                   bool inverted, size_t stride, float *out) {
    const float peak = sim_native_spectrum(packed, steering, count, inverted, stride, out);
    if (count == 203) {
        assert(spectrum_count < SIM_MAX_SPECTRA);
        for (unsigned i = 0; i < count; ++i) spectra[spectrum_count][i] = out[i * stride];
        ++spectrum_count;
    }
    return peak;
}
size_t sim_native_cfar(const Fp2DssCfarConfig *, const float *, const float *, const float *,
                       Fp2DssCfarHit *, size_t);
size_t fp2_dss_cfar(const Fp2DssCfarConfig *config, const float *heatmap, const float *thresholds,
                     const float *peaks, Fp2DssCfarHit *out, size_t capacity) {
    const size_t count = sim_native_cfar(config, heatmap, thresholds, peaks, out, capacity);
    assert(hit_count + count <= 2048);
    for (size_t i = 0; i < count; ++i) {
        hits[hit_count][0] = pass;
        hits[hit_count][1] = out[i].range;
        hits[hit_count++][2] = out[i].angle;
    }
    ++pass;
    return count;
}

void sim_native_format_point(const Fp2DssPointScale *, const Fp2DssDetection *, Fp2RadarPoint *);
void fp2_dss_format_point(const Fp2DssPointScale *scale, const Fp2DssDetection *detection,
                           Fp2RadarPoint *point) {
    sim_native_format_point(scale, detection, point);
    assert(formatted_count < 390);
    formatted[formatted_count++] = (SimPointProbe){pass - 1, last_coarse, *point};
}
