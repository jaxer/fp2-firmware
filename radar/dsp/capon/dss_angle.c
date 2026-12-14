#include "dss_angle.h"
#include "dss_math.h"
#include "dss_steering.h"

// Calibrated normal-azimuth lag fold. Select the ordered 66-pair reference
// with -DFP2_DSS_CAPON_LAGS=0; the fine direction path is the same either
// way. The fold models the normal 12-antenna azimuth manifold with a fixed
// elevation rotation, not the sleep grid or arbitrary antenna geometry.
// The three parts below share one TI scheduling/inline context.
#define FP2_DSS_ANGLE_IMPLEMENTATION
#include "internal/dss_covariance_impl.h"
#include "internal/dss_inverse_impl.h"
#include "internal/dss_spectrum_impl.h"
#include "internal/dss_direction_impl.h"
#undef FP2_DSS_ANGLE_IMPLEMENTATION
