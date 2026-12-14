// Compare complete ordered hit bytes of the detector with its scalar reference build.
#include "dss_cfar.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

size_t reference_fp2_dss_cfar(const Fp2DssCfarConfig *, const float *, const float *,
                       const float *, Fp2DssCfarHit *, size_t);
size_t reference_fp2_dss_sleep_cfar(const float *, const float *, Fp2DssCfarHit *, size_t);
static unsigned random_state = 0xcfa6843;
static unsigned random_word(void) {
    random_state ^= random_state << 13;
    random_state ^= random_state >> 17;
    random_state ^= random_state << 5;
    return random_state;
}
static float from_bits(unsigned bits) {
    float value;
    memcpy(&value, &bits, sizeof value);
    return value;
}
static float value(unsigned mode, unsigned cell) {
    const unsigned r = random_word();
    switch (mode % 14) {
        case 0: return r % 251 ? 0.5f + (r % 1024) * 0x1p-10f : 20.0f + r % 100;
        case 1: return from_bits(r & 0x80000000u);
        case 2: return 1.0f;
        case 3: return -(float)(1 + r % 4096) * 0x1p-8f;
        case 4: return from_bits((r & 0x807fffffu) | ((r % 255) << 23));
        case 5: return from_bits(r & 0x807fffffu);
        case 6: return from_bits((r & 0x807fffffu) | 0x7e800000u);
        case 7: return cell % 137 ? 1.0f : from_bits(0x7fc00000u | (r & 0x803fffffu));
        case 8: return cell % 139 ? 1.0f : from_bits((r & 0x80000000u) | 0x7f800000u);
        case 9: return cell & 1 ? 1000.0f : 0.0f;
        case 10: return (float)(cell % 7);
        case 11: return from_bits((r & 0x007fffffu) | ((r % 255) << 23));
        case 12: return cell % 139 ? 1.0f : from_bits(0x7f800000u);
        case 13: return cell % 97 ? 1.0f : from_bits(0x00000001u);
        default: return from_bits((r & 0x007fffffu) | ((r % 255) << 23));
    }
}

static float heatmap[300 * 220], thresholds[300], peaks[300];
static Fp2DssCfarHit actual[300 * 220], expected[300 * 220];
static unsigned cases;
static void compare(const Fp2DssCfarConfig *config, size_t capacity, bool sleep) {
    memset(actual, 0xa5, sizeof actual);
    memset(expected, 0xa5, sizeof expected);
    const size_t reference_count = sleep ? reference_fp2_dss_sleep_cfar(heatmap, peaks, expected, capacity) :
        reference_fp2_dss_cfar(config, heatmap, thresholds, peaks, expected, capacity);
    const size_t count = sleep ? fp2_dss_sleep_cfar(heatmap, peaks, actual, capacity) :
        fp2_dss_cfar(config, heatmap, thresholds, peaks, actual, capacity);
    if (count != reference_count || memcmp(actual, expected, sizeof actual)) {
        fprintf(stderr, "CFAR mismatch case %u, %u x %u, capacity %zu, sleep %d, counts %zu/%zu\n",
                cases, config->range_count, config->angle_count, capacity, sleep, count, reference_count);
        for (size_t i = 0; i < (count > reference_count ? count : reference_count); ++i) {
            if (memcmp(&actual[i], &expected[i], sizeof actual[i])) {
                fprintf(stderr, "first hit mismatch %zu, (%u,%u)/(%u,%u)\n", i,
                        actual[i].range, actual[i].angle, expected[i].range, expected[i].angle);
                break;
            }
        }
        assert(0);
    }
    ++cases;
}

int main(void) {
    static const Fp2DssCfarConfig normal = {
        .range_count = 212, .angle_count = 203, .range_window = 8, .range_guard = 7,
        .angle_window = 12, .angle_guard = 12, .range_skip_low = 4, .range_skip_high = 4,
        .angle_skip_low = 2, .angle_skip_high = 2, .angle_pass = true, .peak_filter = true,
        .difference_snr = true, .angle_threshold = 8.0f, .sidelobe_fraction = 0.4f,
    };
    for (unsigned trial = 0; trial < 6000; ++trial) {
        Fp2DssCfarConfig config = normal;
        if (trial % 4) {
            config.range_count = 34 + random_word() % 267;
            config.angle_count = 60 + random_word() % 161;
            config.range_window = 1 + random_word() % 10;
            config.range_guard = random_word() % 8;
            config.angle_window = 1 + random_word() % 15;
            config.angle_guard = random_word() % 12;
            config.range_skip_low = random_word() % 5;
            config.range_skip_high = random_word() % 5;
            config.angle_skip_low = random_word() % (config.angle_guard + 1);
            config.angle_skip_high = random_word() % 5;
            config.angle_pass = (trial & 4) != 0;
            config.peak_filter = (trial & 8) != 0;
            config.difference_snr = (trial & 16) != 0;
            config.angle_threshold = trial % 13 ? 1.0f + random_word() % 12 : value(trial, 0);
            config.sidelobe_fraction = trial % 17 ? 0.4f : value(trial, 1);
        }
        for (unsigned i = 0; i < config.range_count * config.angle_count; ++i) heatmap[i] = value(trial, i);
        for (unsigned r = 0; r < config.range_count; ++r) {
            peaks[r] = 0.0f;
            thresholds[r] = trial % 7 ? (r < 180 ? 5.0f : 0.0f) : value(trial + 1, r);
            for (unsigned a = 0; a < config.angle_count; ++a) {
                float power = heatmap[a * config.range_count + r];
                if (power > peaks[r]) peaks[r] = power;
            }
        }
        const size_t capacities[] = {0, 1, 7, 130, 300 * 220};
        compare(&config, capacities[trial % 5], false);
        // Preserve strict comparisons at all four edges,
        // block boundaries, wrap boundaries and angle-specific gain boundaries.
        if (trial % 24 == 0) {
            for (unsigned a = 0; a < config.angle_count; ++a) {
                for (unsigned r = 0; r < config.range_count; ++r) heatmap[a * config.range_count + r] = 1.0f;
            }
            for (unsigned r = 0; r < config.range_count; ++r) { thresholds[r] = 1.0f; peaks[r] = 1.0f; }
            for (unsigned a = 0; a < config.angle_count; ++a) {
                unsigned r = a % config.range_count;
                heatmap[a * config.range_count + r] = a & 1 ? 3.0f : 0x1.000002p+0f;
                peaks[r] = 3.0f;
            }
            compare(&config, 300 * 220, false);
            config.angle_threshold = 0.0f;
            compare(&config, 300 * 220, false);
            config.angle_threshold = from_bits(0x7fc12345);
            compare(&config, 1, false);
        }
        if (trial % 10 == 0) {
            for (unsigned i = 0; i < 128 * 187; ++i) heatmap[i] = value(trial / 10, i);
            for (unsigned r = 0; r < 128; ++r) peaks[r] = value(trial, r);
            compare(&config, capacities[(trial / 10) % 5], true);
        }
    }
    // Keep almost every row positive so the conservative prefix path runs.
    // A negative term outside its four-term prefix must disable rejection for
    // the whole affected training window, including the first/last scanned bin.
    for (unsigned trial = 0; trial < 2000; ++trial) {
        Fp2DssCfarConfig config = normal;
        config.peak_filter = (trial & 1) != 0;
        config.difference_snr = (trial & 2) != 0;
        const float base = trial % 7 == 0 ? from_bits(1) : trial % 7 == 1 ? 1e30f : 1.0f;
        for (unsigned i = 0; i < 212 * 203; ++i) heatmap[i] = base;
        for (unsigned r = 0; r < 212; ++r) { thresholds[r] = 0.0f; peaks[r] = base; }
        const unsigned angle = 26 + trial % 150;
        const unsigned range = trial % 3 == 0 ? 4 : trial % 3 == 1 ? 207 : 4 + random_word() % 204;
        const float exceptional[] = {
            -base * 32.0f, from_bits(0xff800000), from_bits(0x7f800000),
            from_bits(0x7fc12345), from_bits(0xffc54321), from_bits(0x80000000),
            from_bits(0x00000001), from_bits(0x7f7fffff),
        };
        heatmap[(angle - 16) * 212 + range] = exceptional[trial % 8];
        heatmap[angle * 212 + range] = trial % 5 ? base : base * 2.0f;
        const float scales[] = {8.0f, 0.0f, -1.0f, from_bits(0x7f800000), from_bits(0x7fc12345)};
        if (trial % 19 == 0) config.angle_threshold = scales[(trial / 19) % 5];
        compare(&config, trial % 3 == 0 ? 1 : trial % 3 == 1 ? 130 : 300 * 220, false);
    }
    printf("CFAR: %u differential maps, zero count/order/byte mismatches\n", cases);
}
