#ifndef FP2_RADAR_STAGE_H
#define FP2_RADAR_STAGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { FP2_RADAR_BOOT_SECTIONS = 64 };

typedef bool (*Fp2RadarBootRead)(void *context, uint32_t offset, void *data, size_t size);
typedef bool (*Fp2RadarBootAttempt)(void *context, uint32_t offset);

typedef struct {
    uint32_t flash_offset;
    uint32_t load_address;
    uint32_t copy_size;
} Fp2RadarBootSection;

typedef struct {
    uint32_t package_offset;
    uint32_t mss_entry;
    size_t section_count;
    Fp2RadarBootSection sections[FP2_RADAR_BOOT_SECTIONS];
    uint32_t generation;
} Fp2RadarBootPlan;

// Select and validate an application or its factory fallback. All access
// through the port is read-only. Failure returns an empty plan.
bool fp2_radar_plan_stage_boot(Fp2RadarBootRead read, void *context, Fp2RadarBootPlan *plan);

// Use an armed trial only after writing and reading back its attempt marker.
// The callback programs eight erased bytes to zero, without erasing any data.
bool fp2_radar_plan_recoverable_boot(Fp2RadarBootRead read, Fp2RadarBootAttempt mark_attempt,
                                    void *context, Fp2RadarBootPlan *plan);

#endif
