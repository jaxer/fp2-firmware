#include "mss_sleep_gtrack.h"
#include "mss_sleep_gtrack_ti.h"

_Static_assert(sizeof(GTRACK_measurementPoint) == 20, "GTRACK polar measurement ABI");
_Static_assert(sizeof(GTRACK_targetDesc) == 148, "GTRACK 3DA target ABI");
_Static_assert(sizeof(Fp2MssSleepGtrackTarget) == 112, "FP2 tracking report ABI");

// The TI allocator hook is used only while gtrack_create runs. Its persistent
// allocations live with the tracker and are released together on reset.
static Fp2MssSleepGtrack *creating_tracker;

void *gtrack_alloc(uint32_t elements, uint32_t element_size) {
    Fp2MssSleepGtrack *state = creating_tracker;
    if (state == NULL || element_size == 0) {
        return NULL;
    }
    const size_t alignment = _Alignof(max_align_t);
    const size_t aligned = (state->arena_used + alignment - 1) & ~(alignment - 1);
    if (aligned > sizeof(state->arena) || elements > (sizeof(state->arena) - aligned) / element_size) {
        return NULL;
    }
    const size_t size = (size_t)elements * element_size;
    void *memory = state->arena + aligned;
    memset(memory, 0, size);
    state->arena_used = aligned + size;
    return memory;
}

void gtrack_free(void *memory, uint32_t size) {
    (void)memory;
    (void)size;
}

void gtrack_assert(int condition) {
    if (!condition) {
        __builtin_trap();
    }
}

void gtrack_log(GTRACK_VERBOSE_TYPE level, const char *format, ...) {
    (void)level;
    (void)format;
}

/*
 * The range reduction and polynomial match the single-precision Sun/FreeBSD
 * atan implementation. Conversion to float by Ian Lance Taylor.
 * Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
 * Developed at SunPro, a Sun Microsystems, Inc. business.
 * Permission to use, copy, modify, and distribute this
 * software is freely granted, provided that this notice
 * is preserved.
 */
float fp2_mss_sleep_gtrack_atanf(float value) {
    static const float region_angle[] = {0x1.dac67p-2f, 0x1.921fb4p-1f, 0x1.f730bcp-1f, 0x1.921fb4p+0f};
    static const float region_tail[] = {0x1.586ed2p-28f, 0x1.4442dp-25f, 0x1.281f68p-25f, 0x1.4442dp-24f};
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    const uint32_t magnitude = bits & UINT32_C(0x7fffffff);
    const bool negative = bits >> 31;
    if (magnitude < UINT32_C(0x39800000)) {
        return value;
    }
    if (magnitude >= UINT32_C(0x4c800000)) {
        if (magnitude > UINT32_C(0x7f800000)) {
            return value + value;
        }
        return negative ? -region_angle[3] - region_tail[3] : region_angle[3] + region_tail[3];
    }

    float reduced = value;
    int region = -1;
    if (magnitude >= UINT32_C(0x3ee00000)) {
        const float x = fabsf(value);
        if (x < 0.6875f) {
            region = 0;
            reduced = ((x + x) - 1.0f) / (2.0f + x);
        } else if (x < 1.1875f) {
            region = 1;
            reduced = (x - 1.0f) / (1.0f + x);
        } else if (x < 2.4375f) {
            region = 2;
            reduced = (x - 1.5f) / (1.0f + 1.5f * x);
        } else {
            region = 3;
            reduced = -1.0f / x;
        }
    }

    const float square = reduced * reduced;
    const float fourth = square * square;
    const float odd = square * (0x1.555552p-2f + fourth * (0x1.23ea1ap-3f + fourth * 0x1.f9584ap-5f));
    const float even = fourth * (-0x1.99953p-3f - fourth * 0x1.b4248ep-4f);
    if (region < 0) {
        return reduced - reduced * (even + odd);
    }
    const float angle = region_angle[region] - ((reduced * (even + odd) - region_tail[region]) - reduced);
    return negative ? -angle : angle;
}

bool fp2_mss_sleep_gtrack_init(Fp2MssSleepGtrack *state) {
    GTRACK_gatingParams gating = {.gain = 3.0f, .limits = {.depth = 2.0f, .width = 2.0f, .height = 3.0f, .vel = 4.0f}};
    GTRACK_allocationParams allocation = {.snrThre = 20.0f, .snrThreObscured = 100.0f, .velocityThre = 0.1f,
                                         .pointsThre = 10, .maxDistanceThre = 0.5f, .maxVelThre = 20.0f};
    // The FP2 wrapper copies twelve bytes from the six 32-bit CLI values.
    GTRACK_stateParams thresholds = {.det2actThre = 2, .active2freeThre = 50, .exit2freeThre = 50};
    GTRACK_sceneryParams scenery = {
        .sensorPosition = {.z = 2.0f},
        .numBoundaryBoxes = 1, .boundaryBox = {{-2.0f, 2.0f, 0.0f, 3.0f, -3.0f, 3.0f}},
        .numStaticBoxes = 1, .staticBox = {{-1.5f, 1.5f, 0.0f, 2.5f, -3.0f, 3.0f}},
    };
    // The presence CLI writes a 32-bit on2off field. The library reads the
    // box count inside its upper halfword, which is zero in the boot profile.
    GTRACK_presenceParams presence = {.pointsThre = 3, .velocityThre = 0.5f, .on2offThre = 10};
    GTRACK_advancedParameters parameters = {
        .gatingParams = &gating, .allocationParams = &allocation, .stateParams = &thresholds,
        .sceneryParams = &scenery, .presenceParams = &presence,
    };
    GTRACK_moduleConfig config = {
        .stateVectorType = GTRACK_STATE_VECTORS_3DA, .maxNumPoints = FP2_MSS_SLEEP_GTRACK_POINTS,
        .maxNumTracks = 1, .maxRadialVelocity = 4.6f, .maxAcceleration = {0.1f, 0.1f, 0.1f},
        .deltaT = 0.07f, .advParams = &parameters,
    };
    state->next_bank = 0;
    state->arena_used = 0;
    memset(state->report, 0, sizeof(state->report));
    creating_tracker = state;
    int32_t error;
    state->handle = gtrack_create(&config, &error);
    creating_tracker = NULL;
    return state->handle != NULL;
}

const Fp2MssSleepGtrackReport *fp2_mss_sleep_gtrack_step(Fp2MssSleepGtrack *state,
                                                       const Fp2MssSleepPolarPoint *points,
                                                       const Fp2MssSleepPointQuality *quality, size_t count) {
    if (state->handle == NULL) {
        return NULL;
    }
    if (count > FP2_MSS_SLEEP_GTRACK_POINTS) {
        count = FP2_MSS_SLEEP_GTRACK_POINTS;
    }
    for (size_t i = 0; i < count; ++i) {
        state->measurements[i] = (GTRACK_measurementPoint){
            .array = {points[i].range, points[i].azimuth, points[i].elevation, points[i].radial_velocity},
            .snr = (float)quality[i].snr,
        };
    }
    const uint8_t bank = state->next_bank;
    Fp2MssSleepGtrackReport *report = &state->report[bank];
    state->next_bank ^= 1;
    report->bank = bank;
    GTRACK_targetDesc target;
    uint16_t targets;
    uint8_t presence;
    gtrack_step(state->handle, state->measurements, NULL, (uint16_t)count, &target, &targets,
                report->point_index, NULL, &presence, NULL);
    if (targets && target.S[0] >= -2.0f && target.S[0] <= 2.0f && target.S[1] > 0.0f && target.S[1] <= 2.75f) {
        report->target.id = target.uid;
        memcpy(report->target.position, target.S, sizeof(report->target.position));
        memcpy(report->target.velocity, target.S + 3, sizeof(report->target.velocity));
        memcpy(report->target.acceleration, target.S + 6, sizeof(report->target.acceleration));
        memcpy(report->target.covariance, target.EC, sizeof(report->target.covariance));
        report->target.gain = target.G;
        report->target.confidence = target.confidenceLevel;
        report->target_count = targets;
        report->point_count = (uint16_t)count;
        report->presence = presence;
    } else {
        report->target_count = 0;
        report->point_count = 0;
        report->presence = 0;
    }
    return report;
}
