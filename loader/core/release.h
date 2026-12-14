#ifndef FP2_RADAR_RELEASE_H
#define FP2_RADAR_RELEASE_H

#include "stage.h"

#include "release_format.h"

typedef struct {
    uint32_t generation;
    uint32_t bank;
} Fp2RadarRelease;

typedef struct {
    Fp2RadarRelease trial;
    Fp2RadarRelease confirmed[2];
} Fp2RadarReleases;

// Read the append-only journal and both bank headers. A read failure
// suppresses journal boot and leaves the caller's factory fallback available.
bool fp2_radar_find_releases(Fp2RadarBootRead read, void *context, Fp2RadarReleases *releases);
bool fp2_radar_validate_release_bank(Fp2RadarBootRead read, void *context, uint32_t bank);

uint32_t fp2_radar_release_record(uint32_t generation);

// Confirm only the armed, fully attempted release still bound to its bank.
// Repeating a confirmation succeeds only after reading its persisted marker.
bool fp2_radar_confirm_release(Fp2RadarBootRead read, Fp2RadarBootAttempt program,
                              void *context, uint32_t generation);

#define FP2_RADAR_BOOT_RECEIPT_MAGIC UINT32_C(0x46503254)
extern volatile uint32_t __fp2_boot_receipt[4];

#endif
