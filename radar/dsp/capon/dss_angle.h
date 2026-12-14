#ifndef FP2_RADAR_DSS_ANGLE_H
#define FP2_RADAR_DSS_ANGLE_H

#include "dss_doppler.h"

// Public build selection, also recorded in bench capture metadata.
#ifndef FP2_DSS_CAPON_LAGS
#define FP2_DSS_CAPON_LAGS 1
#endif

// Estimate the full covariance matrix for one range bin before diagonal
// loading and inversion. Each input antenna has chirp_count contiguous
// samples. antenna_order selects and orders antenna_count input rows.
// Optional group IDs follow that output order. Cross-group entries are zero.
// Write antenna_count squared entries in row-major order. The output must
// be disjoint from the inputs. Supports powers of two starting at 8 and
// the sleep profile's 48 chirps.
bool fp2_dss_estimate_covariance(const Fp2DssIq16 *samples, const uint8_t *antenna_order,
                                 const int8_t *groups, uint8_t antenna_count,
                                 uint16_t chirp_count, Fp2DssComplexImRe *matrix);

// Pack the upper triangle of a full covariance matrix in row order. With
// inverse_workspace, first load the diagonal by loading * mean(diagonal),
// overwrite matrix with the Cholesky factors and compute the full inverse
// in that workspace in the Capon beamformer's complex convention. This path
// requires an even antenna count of at least four.
// Both square buffers contain antenna_count squared entries and the packed
// buffer has antenna_count * (antenna_count + 1) / 2. Keep them disjoint.
bool fp2_dss_pack_covariance(Fp2DssComplexImRe *matrix, uint8_t antenna_count,
                             float loading, Fp2DssComplexImRe *inverse_workspace,
                             Fp2DssComplexImRe *packed);

enum { FP2_DSS_HEATMAP_ANTENNAS = FP2_RADAR_ANTENNAS };

// Evaluate one range bin of the 12-antenna Capon grid. packed holds the
// upper triangle in row order. Each angle has 12 consecutive unit-magnitude
// steering entries. When inverted, evaluate the reciprocal quadratic form.
// Write angles at range_bin[angle * range_stride] and return the largest
// positive value, or zero. Pass stride one to write a contiguous spectrum.
// Keep the output disjoint from both inputs.
float fp2_dss_range_angle_spectrum(const Fp2DssComplexImRe *packed,
                                  const Fp2DssComplexImRe *steering, uint16_t angle_count,
                                  bool inverted, size_t range_stride, float *range_bin);

// Four-antenna Capon kernel. The matrix has ten packed entries and each
// steering row has 12 entries. antenna_order selects four of those entries.
float fp2_dss_four_antenna_spectrum(const Fp2DssComplexImRe packed[10],
                                   const Fp2DssComplexImRe *steering, const uint8_t antenna_order[4],
                                   uint16_t angle_count, bool inverted, size_t range_stride, float *range_bin);

// Generate the Doppler beamforming weights for a selected angle. The inverse
// covariance is stored as the upper triangle of a Hermitian matrix, diagonal
// included, with each row contiguous. All other arrays have antenna_count
// entries. Keep the two output arrays disjoint from each other and the inputs.
void fp2_dss_capon_weights(const Fp2DssComplexImRe *inverse_covariance,
                           const Fp2DssComplexImRe *azimuth_steering,
                           const Fp2DssComplexImRe *elevation_steering, uint8_t antenna_count,
                           Fp2DssComplexImRe *steering, Fp2DssAntennaWeight *weights);

typedef struct {
    float elevation_origin;
    float elevation_step;
    float azimuth_origin;
    float azimuth_step;
} Fp2DssDirectionGrid;

typedef struct {
    float azimuth;
    float elevation;
    float peak;
} Fp2DssDirection;

// Convert a selected elevation spectrum peak and coarse azimuth index to radians.
// Grid origins and steps are in direction-cosine coordinates. Only the winning
// score and its neighbors are read. A rejected azimuth
// leaves azimuth and peak untouched while returning the computed elevation.
bool fp2_dss_project_fine_peak(const Fp2DssDirectionGrid *grid, uint16_t coarse_angle,
                               const float *power, uint16_t count, uint16_t peak,
                               Fp2DssDirection *direction);

// Evaluate at least two fine elevation rows for one coarse azimuth. Each
// steering row contains 12 entries. The caller supplies the coarse azimuth row
// and its grid index. Write every elevation score and the 12 Doppler weights
// for the winning bin, even when projection rejects that bin.
bool fp2_dss_estimate_direction(const Fp2DssDirectionGrid *grid, uint16_t coarse_angle,
                               const Fp2DssComplexImRe *packed,
                               const Fp2DssComplexImRe *azimuth,
                               const Fp2DssComplexImRe *elevation, uint16_t elevation_count,
                               bool inverted, float *spectrum, Fp2DssAntennaWeight *weights,
                               Fp2DssDirection *direction);

// Mode 9 uses the same fine search with sequential diagonal accumulation
// and the inverted covariance matrix.
bool fp2_dss_estimate_sleep_direction(const Fp2DssDirectionGrid *grid, uint16_t coarse_angle,
                                     const Fp2DssComplexImRe *packed, const Fp2DssComplexImRe *azimuth,
                                     const Fp2DssComplexImRe *elevation, uint16_t elevation_count,
                                     float *spectrum, Fp2DssAntennaWeight *weights,
                                     Fp2DssDirection *direction);

#endif
