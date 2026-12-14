#include "dss_sleep_filter.h"

#include <stddef.h>

typedef struct {
    float gain;
    float feedback_recent;
    float feedback_older;
} Section;

static const Section breathing_sections[FP2_DSS_SLEEP_BREATHING_SECTIONS] = {
    {0x1.8fc504p-4f, -0x1.f29a92p+0f, 0x1.e64f76p-1f},
    {0x1.8fc504p-4f, -0x1.bd029ap+0f, 0x1.90dd62p-1f},
};

static const Section heartbeat_sections[FP2_DSS_SLEEP_HEARTBEAT_SECTIONS] = {
    {0x1.2369bap-1f, -0x1.ceaf68p+0f, 0x1.c78ee2p-1f},
    {0x1.2369bap-1f, 0x1.402f30p-3f, 0x1.5626f6p-1f},
    {0x1.f56a38p-2f, -0x1.99288cp+0f, 0x1.5f54d2p-1f},
    {0x1.f56a38p-2f, 0x1.8b71b8p-9f, 0x1.0cf56ep-2f},
    {0x1.d390cap-2f, -0x1.5d07c8p+0f, 0x1.e98b72p-2f},
    {0x1.d390cap-2f, -0x1.b0691ep-3f, 0x1.c20b3ep-5f},
};

static float cascade(const Section sections[], Fp2DssSleepFilterDelay delays[],
                     size_t count, float sample) {
    for (size_t section = 0; section < count; ++section) {
        const Section coefficients = sections[section];
        const Fp2DssSleepFilterDelay delay = delays[section];
        const float recent = (sample * coefficients.gain - delay.recent * coefficients.feedback_recent) -
                             delay.older * coefficients.feedback_older;
        // All sections use feedforward coefficients +1, +0, -1.
        sample = (recent + delay.recent * 0.0f) - delay.older;
        delays[section] = (Fp2DssSleepFilterDelay){recent, delay.recent};
    }
    return sample;
}

void fp2_dss_sleep_filter_reset(Fp2DssSleepFilters *filters) {
    for (size_t section = 0; section < FP2_DSS_SLEEP_BREATHING_SECTIONS; ++section) {
        filters->breathing[section] = (Fp2DssSleepFilterDelay){0};
    }
    for (size_t section = 0; section < FP2_DSS_SLEEP_HEARTBEAT_SECTIONS; ++section) {
        filters->heartbeat[section] = (Fp2DssSleepFilterDelay){0};
    }
}

void fp2_dss_sleep_filter_begin_bin(Fp2DssSleepFilters *filters) {
    filters->breathing[0] = (Fp2DssSleepFilterDelay){0};
    filters->heartbeat[0] = (Fp2DssSleepFilterDelay){0};
    filters->heartbeat[1] = (Fp2DssSleepFilterDelay){0};
}

void fp2_dss_sleep_filter(Fp2DssSleepFilters *filters, float phase_difference,
                          float *breathing, float *heartbeat) {
    *breathing = cascade(breathing_sections, filters->breathing, FP2_DSS_SLEEP_BREATHING_SECTIONS,
                         phase_difference);
    *heartbeat = cascade(heartbeat_sections, filters->heartbeat, FP2_DSS_SLEEP_HEARTBEAT_SECTIONS,
                          phase_difference);
}
