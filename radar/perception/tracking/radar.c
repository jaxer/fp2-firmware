#include "radar.h"
#include "posture.h"
#include "normal_attributes.h"

#include <float.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(Fp2RadarPoint) == 20, "DSS point stride must be 20 bytes");
_Static_assert(FP2_RADAR_PERSON_PEERS + 1 == FP2_RADAR_TRACK_SLOTS, "Unexpected FP2 person group capacity");

// Private partitions preserve definition order and optimizer visibility.
#define FP2_RADAR_IMPLEMENTATION
#include "internal/radar_points_impl.h"
#include "internal/radar_estimation_impl.h"
#include "internal/radar_lifecycle_impl.h"
#include "internal/radar_association_birth_impl.h"
#include "internal/radar_pool_retirement_impl.h"
#include "internal/radar_track_updates_impl.h"
enum {
    ZONE_EVENT = FP2_ATTR_ZONE_TRANSITION,
    ZONE_OCCUPANCY = FP2_ATTR_ZONE_OCCUPANCY,
    ZONE_ENTERED = 1,
    ZONE_LEFT = 2,
    ZONE_ACTIVE = 4,
    ZONE_CLEAR = 8,
    ZONE_CLOSE = 16,
    ZONE_AWAY = 32,
    ZONE_HOLD_PASSES = 8,
    FALL_ZONE_HOLD_PASSES = 10,
};

#include "internal/radar_projection_impl.h"
#include "internal/radar_frame_impl.h"
#include "internal/radar_zone_updates_impl.h"
#undef FP2_RADAR_IMPLEMENTATION
