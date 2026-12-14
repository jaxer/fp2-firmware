#include "dss_cfar.h"

// The GNU C674x backend cannot schedule the staged DP loop reliably.
// Keep its scalar fallback; host checks and the TI product use the staged path.
#if defined(__TMS320C6X__) && !defined(__TI_COMPILER_VERSION__)
#define FP2_CFAR_PIPELINED 0
#else
#define FP2_CFAR_PIPELINED 1
#endif

#if !defined(FP2_DSS_SLEEP_CFAR_SCALAR) && (defined(FP2_RADAR_SLEEP_APP) || !defined(__TMS320C6X__))
#define FP2_SLEEP_BLOCK_CFAR 1
#else
#define FP2_SLEEP_BLOCK_CFAR 0
#endif

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_CANNOT_INLINE(refined_reciprocal)
#endif
#include "dss_math.h"

#if defined(__TI_COMPILER_VERSION__)
#include <c6x.h>
#pragma FUNCTION_OPTIONS(initial_range_sum, "--opt_for_speed=0")
#pragma FUNC_ALWAYS_INLINE(initial_range_sum)
#pragma FUNCTION_OPTIONS(angle_sum, "--opt_for_speed=4")
#pragma FUNCTION_OPTIONS(angle_threshold, "--opt_for_speed=0")
#pragma FUNC_ALWAYS_INLINE(angle_threshold)
#pragma FUNC_ALWAYS_INLINE(accepts)
#pragma FUNC_ALWAYS_INLINE(peak_accepts)
#pragma FUNCTION_OPTIONS(range_candidates, "--opt_for_speed=2")
#pragma FUNC_ALWAYS_INLINE(store_hit)
#pragma FUNCTION_OPTIONS(store_hit, "--opt_for_speed=0")
#pragma FUNCTION_OPTIONS(fp2_dss_cfar, "--opt_for_speed=0")
#endif

static double initial_range_sum(const float *row, int start, int window) {
#if defined(__TI_COMPILER_VERSION__)
    _nassert(window > 0 && window <= UINT8_MAX);
#endif
    double even = 0.0;
    double odd = 0.0;
    for (int i = 0; i < window; i += 2) {
        even += row[start + i];
        odd += row[start + i + 1];
    }
    const double sum = even + odd;
    return window & 1 ? sum - row[start + window] : sum;
}

#if defined(__TI_COMPILER_VERSION__)
// Only range-gate survivors call this loop; share its seven call sites to save L2.
#pragma FUNC_CANNOT_INLINE(angle_sum)
#endif
static float angle_sum(const float *heatmap, int stride, int range,
                       int first, int count, float sum) {
    for (int angle = first; angle < first + count; ++angle) {
        sum += heatmap[(size_t)angle * stride + range];
    }

    return sum;
}

static float angle_threshold(const Fp2DssCfarConfig *config, const float *heatmap,
                             int angle, int range, float scale, bool sleep) {
    const int stride = config->range_count;
    const int angles = config->angle_count;
    const int guard = config->angle_guard;
    const int window = config->angle_window;
    if (angle < guard + window) {
        float left = angle_sum(heatmap, stride, range, angles + angle - guard - window,
                               window - angle + config->angle_skip_low, 0.0f);
        left = angle_sum(heatmap, stride, range, 0, angle - guard, left);
        const float right = angle_sum(heatmap, stride, range, angle + guard + 1, window, 0.0f);
        const float threshold = (left < right ? left : right) * scale;
        return sleep ? threshold : threshold * 3.0f;
    }

    const bool wraps_right = angle >= angles - guard - window;
    const int left_start = angle - window - (wraps_right ? 0 : guard);
    float noise = angle_sum(heatmap, stride, range, left_start, window, 0.0f);
    if (wraps_right) {
        float right = angle_sum(heatmap, stride, range, 0,
                                angle + window + 2 * guard - angles + 1, 0.0f);
        right = angle_sum(heatmap, stride, range, angle + guard + 1, angles - guard - angle - 1, right);
        if (right < noise) {
            noise = right;
        }
    } else if (sleep) {
        const float right = angle_sum(heatmap, stride, range, angle + guard + 1, window, 0.0f);
        if (right < noise) {
            noise = right;
        }
    }

    const float threshold = noise * scale;
    if (sleep) {
        return threshold;
    }
    if (angle >= 156 && angle <= 180) {
        if (angle >= 161 && angle <= 170) {
            return threshold * 0.5f;
        }
        return (float)((double)threshold * (angle <= 160 ? 0.6 : 0.4));
    }
    return threshold;
}

static bool peak_accepts(const Fp2DssCfarConfig *config, const float *heatmap,
                         const float *range_peaks, int angle, int range, float power, bool sleep) {
    if (!config->peak_filter || (!sleep && config->angle_pass && range <= 10)) {
        return false;
    }
    const int stride = config->range_count;
    if (angle == 0 || angle + 1 == config->angle_count) {
        return false;
    }
    return power > heatmap[(size_t)(angle - 1) * stride + range] &&
           power > heatmap[(size_t)(angle + 1) * stride + range] &&
           power > config->sidelobe_fraction * range_peaks[range];
}

static bool accepts(const Fp2DssCfarConfig *config, const float *heatmap,
                    const float *range_peaks, int angle, int range,
                    float power, float scale, bool sleep) {
    if (config->angle_pass && power > angle_threshold(config, heatmap, angle, range, scale, sleep)) {
        return true;
    }
    return peak_accepts(config, heatmap, range_peaks, angle, range, power, sleep);
}

static uint32_t sleep_cfar_cycles(void) {
#if defined(FP2_DSS_SLEEP_TEST_CLOCK)
    extern uint32_t fp2_dss_sleep_test_cycles(void);
    return fp2_dss_sleep_test_cycles();
#elif defined(__TI_COMPILER_VERSION__)
    return TSCL;
#elif defined(__TMS320C6X__)
    uint32_t value;
    __asm__ volatile ("mvc .S2 TSCL,%0" : "=b"(value));
    return value;
#else
    return 0;
#endif
}

#if !FP2_CFAR_PIPELINED || !FP2_SLEEP_BLOCK_CFAR
#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(scalar_range_angle_cfar, "--opt_for_speed=0")
#endif
static size_t scalar_range_angle_cfar(const Fp2DssCfarConfig *config, const float *heatmap,
                               const float *range_thresholds, const float *range_peaks,
                               Fp2DssCfarHit *hits, size_t capacity, bool sleep,
                               uint32_t started, uint32_t budget, bool *exhausted) {
    const int range_low = config->range_skip_low;
    const int range_high = config->range_count - config->range_skip_high - 1;
    const int angle_low = config->angle_skip_low;
    const int angle_end = config->angle_count - config->angle_skip_high;
    const int window = config->range_window;
    const int guard = config->range_guard;
    const int span = window + guard;
    if (!capacity || !window || range_high - range_low + 1 <= 2 * span ||
        range_high - span + 1 < config->range_skip_high || angle_low >= angle_end) {
        return 0;
    }
    float angular_scale = 0.0f;
    if (config->angle_pass) {
        if (!config->angle_window || angle_low > config->angle_guard ||
            config->angle_count <= 2 * (config->angle_window + config->angle_guard)) {
            return 0;
        }
        angular_scale = refined_reciprocal(config->angle_window) * config->angle_threshold;
    }

    const float range_scale = refined_reciprocal(window);
    size_t count = 0;
    for (int angle = angle_low; angle < angle_end; ++angle) {
        if (budget && (uint32_t)(sleep_cfar_cycles() - started) >= budget) {
            if (exhausted) *exhausted = true;
            break;
        }
        const float *row = heatmap + (size_t)angle * config->range_count;
        double left = initial_range_sum(row, range_low + guard, window);
        double right = (left - row[range_low + guard]) + row[range_low + span];
        for (int range = range_low; range <= range_high; ++range) {
            const float power = row[range];
            const float noise = (float)(left < right ? left : right) * range_scale;
            const float range_threshold = sleep ? 5.0f : range_thresholds[range];
            if (power > noise * range_threshold &&
                accepts(config, heatmap, range_peaks, angle, range, power, angular_scale, sleep)) {
                const float snr = config->difference_snr ? (power - noise) * 6.0f :
                                  power * refined_reciprocal(noise);
                hits[count++] = (Fp2DssCfarHit){.range = range, .angle = angle, .noise = noise, .snr = snr};
                if (count == capacity) {
                    return count;
                }
            }
            if (range == range_high) {
                break;
            }

            // The first and last training windows reflect back into the scanned ranges.
            const int left_remove = range < range_low + span ? range + guard : range - span;
            const int left_add = range < range_low + guard ? range + span : range - guard;
            const int right_remove = range < range_high - guard ? range + guard + 1 :
                                     range + 1 - window - config->range_skip_high;
            const int right_add = range < range_high - span ? range + span + 1 :
                                  range + 1 - config->range_skip_high;
            // Mode 9 updates the two sides in opposite orders within each native loop.
            if (sleep && range >= range_low + span) {
                left = (left + row[left_add]) - row[left_remove];
            } else {
                left = (left - row[left_remove]) + row[left_add];
            }
            if (sleep && range < range_low + span) {
                right = (right + row[right_add]) - row[right_remove];
            } else {
                right = (right - row[right_remove]) + row[right_add];
            }
        }
    }
    return count;
}
#endif

#if FP2_CFAR_PIPELINED
// This block size keeps immediate offsets and stack references compact on TI.
enum { RANGE_BLOCK = 31 };
_Static_assert(RANGE_BLOCK <= 32, "candidate mask must cover the block");

// A hit must pass this exact range comparison before either acceptance test.
// The double updates and float rounding are part of the result: a zero flag
// rejects exactly what the scalar range gate rejects, including unordered NaNs.
typedef struct {
    double left, right;
    float scale;
    int next;
    const float *prefix;
    float bound_scale, bound_gain;
    bool nonnegative;
} RangeWindow;

static uint32_t range_candidates(const Fp2DssCfarConfig *config, const float *restrict row,
                                 const float *restrict thresholds, float *restrict noise_out,
                                 int first, RangeWindow *restrict window) {
    double left = window->left, right = window->right;
    const int low = config->range_skip_low;
    const int high = config->range_count - config->range_skip_high - 1;
    const int guard = config->range_guard, training = config->range_window;
    const int span = training + guard;
    // Validation orders these reflected-window boundaries. Stop at the next
    // boundary so all four source pointers advance linearly inside the loop.
    const bool low_guard = first < low + guard, low_span = first < low + span;
    const bool high_span = first < high - span, high_guard = first < high - guard;
    const int boundary = low_guard ? low + guard : low_span ? low + span :
                         high_span ? high - span : high_guard ? high - guard : high + 1;
    const int end = first + RANGE_BLOCK < boundary ? first + RANGE_BLOCK : boundary;
    const int count = end - first;
    const int updates = count - (end == high + 1);
    const float *left_remove = row + (low_span ? first + guard : first - span);
    const float *left_add = row + (low_guard ? first + span : first - guard);
    const float *right_remove = row + (high_guard ? first + guard + 1 :
                                      first + 1 - training - config->range_skip_high);
    const float *right_add = row + (high_span ? first + span + 1 :
                                   first + 1 - config->range_skip_high);
    uint32_t candidates = 0;
    for (int i = 0; i < updates; ++i) {
        const float noise = (float)(left < right ? left : right) * window->scale;
        noise_out[i] = noise;
        left = (left - left_remove[i]) + left_add[i];
        right = (right - right_remove[i]) + right_add[i];
    }
    if (updates != count) {
        const float noise = (float)(left < right ? left : right) * window->scale;
        noise_out[updates] = noise;
    }
    window->left = left;
    window->right = right;
    window->next = end;
    bool nonnegative = window->nonnegative;
    for (int i = 0; i < count; ++i) {
        const float power = row[first + i];
        nonnegative &= power >= 0.0f;
        candidates |= (uint32_t)(power > noise_out[i] * thresholds[first + i]) << i;
    }
    window->nonnegative = nonnegative;
    if (candidates && window->prefix) {
        const int stride = config->range_count;
        const float *p = window->prefix + first;
        const float scale = window->bound_scale, gain = window->bound_gain;
        const bool peak_filter = config->peak_filter;
        // Known nonnegative training rows make this four-term prefix a lower
        // bound. Nonnegative scale and gain <= the exact interior gain preserve
        // it. Reject only on <= (never NaN) and failure of necessary peak comparisons.
        for (int i = 0; i < count; ++i) {
            float bound = 0.0f;
            bound += p[i]; bound += p[stride + i];
            bound += p[2 * stride + i]; bound += p[3 * stride + i];
            bound = (bound * scale) * gain;
            const int range = first + i;
            const float power = row[range];
            const bool peak = peak_filter & (power > row[range - stride]) &
                              (power > row[range + stride]);
            candidates &= ~((uint32_t)(power <= bound && !peak) << i);
        }
    }
    return candidates;
}

static inline unsigned first_candidate(uint32_t mask) {
#if defined(__TI_COMPILER_VERSION__)
    return _lmbd(1, _bitr(mask));
#else
    unsigned bit = 0;
    for (; !(mask & 1); mask >>= 1) {
        ++bit;
    }
    return bit;
#endif
}

static void store_hit(const Fp2DssCfarConfig *config, Fp2DssCfarHit *hit,
                       int range, int angle, float power, float noise) {
    const float snr = config->difference_snr ? (power - noise) * 6.0f :
                      power * refined_reciprocal(noise);
#if defined(__TI_COMPILER_VERSION__)
    _Static_assert(sizeof(Fp2DssCfarHit) == 12 && offsetof(Fp2DssCfarHit, noise) == 4 &&
                   offsetof(Fp2DssCfarHit, snr) == 8, "packed hit store layout");
    union { float value; uint32_t bits; } noise_word = {.value = noise};
    _mem8(&hit->range) = _itoll(noise_word.bits, (unsigned)range | ((unsigned)angle << 16));
    hit->snr = snr;
#else
    *hit = (Fp2DssCfarHit){.range = range, .angle = angle, .noise = noise, .snr = snr};
#endif
}

#endif

size_t fp2_dss_cfar(const Fp2DssCfarConfig *restrict config, const float *restrict heatmap,
                   const float *restrict range_thresholds, const float *restrict range_peaks,
                   Fp2DssCfarHit *restrict hits, size_t capacity) {
#if !FP2_CFAR_PIPELINED
    return scalar_range_angle_cfar(config, heatmap, range_thresholds, range_peaks, hits, capacity, false, 0, 0, NULL);
#else
    const int range_low = config->range_skip_low;
    const int range_high = config->range_count - config->range_skip_high - 1;
    const int angle_low = config->angle_skip_low;
    const int angle_end = config->angle_count - config->angle_skip_high;
    const int window = config->range_window;
    const int guard = config->range_guard;
    const int span = window + guard;
    if (!capacity || !window || range_high - range_low + 1 <= 2 * span ||
        range_high - span + 1 < config->range_skip_high || angle_low >= angle_end) {
        return 0;
    }
    float angular_scale = 0.0f;
    if (config->angle_pass) {
        if (!config->angle_window || angle_low > config->angle_guard ||
            config->angle_count <= 2 * (config->angle_window + config->angle_guard)) {
            return 0;
        }
        angular_scale = refined_reciprocal(config->angle_window) * config->angle_threshold;
    }
    const float range_scale = refined_reciprocal(window);
    float noises[RANGE_BLOCK];
    RangeWindow running;
    running.scale = range_scale;
    const bool prefix_enabled = config->angle_pass && config->angle_window == 12 &&
                                config->angle_guard == 12 && angular_scale >= 0.0f;
    uint32_t positive_rows = 0;
    size_t count = 0;
    for (int angle = angle_low; angle < angle_end; ++angle) {
        const float *row = heatmap + (size_t)angle * config->range_count;
        // Bit k certifies the scanned cells of row angle-1-k. Bits 12..23
        // cover the interior training window; unknown/negative/NaN rows clear it.
        const bool bounded = prefix_enabled && angle >= 24 && angle < config->angle_count - 24 &&
                             (positive_rows & 0x00fff000u) == 0x00fff000u;
        running.prefix = bounded ? row - 24u * config->range_count : NULL;
        running.bound_scale = angular_scale;
        // 3/8 is exact in SP and below all three interior gain bands (0.4/0.5/0.6).
        running.bound_gain = angle >= 156 && angle <= 180 ? 0.375f : 1.0f;
        running.nonnegative = true;
        running.left = initial_range_sum(row, range_low + guard, window);
        running.right = (running.left - row[range_low + guard]) + row[range_low + span];
        for (int first = range_low; first <= range_high; first = running.next) {
            uint32_t candidates = range_candidates(config, row, range_thresholds, noises, first, &running);
            while (candidates) {
                const unsigned i = first_candidate(candidates);
                candidates &= candidates - 1;
                const int range = first + (int)i;
                const float power = row[range];
                if (accepts(config, heatmap, range_peaks, angle, range, power, angular_scale, false)) {
                    store_hit(config, hits + count++, range, angle, power, noises[i]);
                    if (count == capacity) return count;
                }
            }
        }
        positive_rows = (positive_rows << 1) | running.nonnegative;
    }
    return count;
#endif
}

#if FP2_SLEEP_BLOCK_CFAR
// Sleep's two double accumulators update in opposite orders on either side
// of range15. Partition at those boundaries and defer angular calls until
// after each block: the recurrence and every float rounding stay unchanged.
#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(sleep_range_block, "--opt_for_speed=4")
#pragma FUNC_CANNOT_INLINE(sleep_range_block)
#endif
static uint32_t sleep_range_block(const float *restrict row,float *restrict noises,
                                  int first,int *next,double *restrict sums) {
    enum { LOW=3,HIGH=123,GUARD=4,WINDOW=8,SPAN=12,BLOCK=31 };
    const bool low_guard=first<LOW+GUARD,early=first<LOW+SPAN;
    const bool high_span=first<HIGH-SPAN,high_guard=first<HIGH-GUARD;
    const int boundary=low_guard ? LOW+GUARD : early ? LOW+SPAN :
                       high_span ? HIGH-SPAN : high_guard ? HIGH-GUARD : HIGH+1;
    const int end=first+BLOCK<boundary ? first+BLOCK : boundary;
    const int count=end-first,updates=count-(end==HIGH+1);
    const float *restrict left_remove=row+(early ? first+GUARD : first-SPAN);
    const float *restrict left_add=row+(low_guard ? first+SPAN : first-GUARD);
    const float *restrict right_remove=row+(high_guard ? first+GUARD+1 : first+1-WINDOW-4);
    const float *restrict right_add=row+(high_span ? first+SPAN+1 : first+1-4);
    double left=sums[0],right=sums[1];
    if (early) {
        for (int i=0;i<updates;++i) {
            noises[i]=(float)(left<right ? left : right)*0.125f;
            left=(left-left_remove[i])+left_add[i];
            right=(right+right_add[i])-right_remove[i];
        }
    } else {
        for (int i=0;i<updates;++i) {
            noises[i]=(float)(left<right ? left : right)*0.125f;
            left=(left+left_add[i])-left_remove[i];
            right=(right-right_remove[i])+right_add[i];
        }
    }
    if (updates!=count) noises[updates]=(float)(left<right ? left : right)*0.125f;
    sums[0]=left;sums[1]=right;*next=end;
    uint32_t candidates=0;
    for (int i=0;i<count;++i) candidates|=(uint32_t)(row[first+i]>noises[i]*5.0f)<<i;
    return candidates;
}

static size_t sleep_block_cfar(const Fp2DssCfarConfig *config,const float *heatmap,const float *peaks,
    Fp2DssCfarHit *hits,size_t capacity,uint32_t started,uint32_t budget,bool *exhausted,Fp2DssSleepCfarProbe *probe) {
    const float angular_scale=refined_reciprocal(12)*8.0f;
    size_t count=0;
    if (!capacity) return 0;
    for (int angle=2;angle<185;++angle) {
        if (budget && (uint32_t)(sleep_cfar_cycles()-started)>=budget) {
            if (exhausted) *exhausted=true;
            break;
        }
        const float *row=heatmap+(size_t)angle*128;
        double sums[2];sums[0]=initial_range_sum(row,7,8);
        sums[1]=(sums[0]-row[7])+row[15];
        float noises[31];
        for (int first=3,next;first<=123;first=next) {
            uint32_t candidates=sleep_range_block(row,noises,first,&next,sums);
            if (probe) {
                probe->cells+=(unsigned)(next-first);
                const int selected=(int)probe->selected_range;
                if (selected>=first && selected<next)
                    probe->noise[angle]=noises[selected-first];
            }
            while (candidates) {
                unsigned i=0;
                for (uint32_t mask=candidates;!(mask&1);mask>>=1) ++i;
                candidates&=candidates-1;
                const int range=first+(int)i;
                const float power=row[range];
                bool accepted;
                if (probe) {
                    ++probe->range_passes;
                    const bool angular=power>angle_threshold(config,heatmap,angle,range,angular_scale,true);
                    const bool peak=!angular && peak_accepts(config,heatmap,peaks,angle,range,power,true);
                    probe->angle_passes+=angular;
                    probe->peak_passes+=peak;
                    if (power>probe->candidate_power) {
                        probe->candidate_power=power;
                        probe->candidate_noise=noises[i];
                        probe->candidate_range=(unsigned)range;
                        probe->candidate_angle=(unsigned)angle;
                    }
                    accepted=angular || peak;
                } else
                accepted=accepts(config,heatmap,peaks,angle,range,power,angular_scale,true);
                if (accepted) {
                    hits[count++]=(Fp2DssCfarHit){.range=range,.angle=angle,.noise=noises[i],
                        .snr=power*refined_reciprocal(noises[i])};
                    if (count==capacity) return count;
                }
            }
        }
        if (probe) ++probe->angles_done;
    }
    return count;
}
#endif

#if FP2_SLEEP_BLOCK_CFAR
static size_t sleep_cfar_core(const float *heatmap,const float *range_peaks,
    Fp2DssCfarHit *hits,size_t capacity,uint32_t started,uint32_t budget,bool *exhausted,Fp2DssSleepCfarProbe *probe) {
#else
size_t fp2_dss_sleep_cfar_bounded(const float *heatmap, const float *range_peaks,
                         Fp2DssCfarHit *hits, size_t capacity, uint32_t started,
                         uint32_t budget, bool *exhausted) {
#endif
    static const Fp2DssCfarConfig config = {
        .range_count = FP2_DSS_SLEEP_CFAR_RANGES,
        .angle_count = FP2_DSS_SLEEP_CFAR_ANGLES,
        .range_window = 8,
        .range_guard = 4,
        .angle_window = 12,
        .angle_guard = 12,
        .range_skip_low = 3,
        .range_skip_high = 4,
        .angle_skip_low = 2,
        .angle_skip_high = 2,
        .angle_pass = true,
        .peak_filter = true,
        .angle_threshold = 8.0f,
        .sidelobe_fraction = 0.4f,
    };
    if (capacity > FP2_DSS_SLEEP_CFAR_MAX_HITS) {
        capacity = FP2_DSS_SLEEP_CFAR_MAX_HITS;
    }
    if (exhausted) *exhausted = false;
#if FP2_SLEEP_BLOCK_CFAR
    return sleep_block_cfar(&config,heatmap,range_peaks,hits,capacity,started,budget,exhausted,probe);
#else
    return scalar_range_angle_cfar(&config, heatmap, NULL, range_peaks, hits, capacity, true,
                                   started, budget, exhausted);
#endif
}

#if FP2_SLEEP_BLOCK_CFAR
size_t fp2_dss_sleep_cfar_bounded(const float *heatmap,const float *peaks,
    Fp2DssCfarHit *hits,size_t capacity,uint32_t started,uint32_t budget,bool *exhausted) {
    return sleep_cfar_core(heatmap,peaks,hits,capacity,started,budget,exhausted,NULL);
}
size_t fp2_dss_sleep_cfar_observe(const float *heatmap,const float *peaks,
    Fp2DssCfarHit *hits,size_t capacity,uint32_t started,uint32_t budget,bool *exhausted,Fp2DssSleepCfarProbe *probe) {
    return sleep_cfar_core(heatmap,peaks,hits,capacity,started,budget,exhausted,probe);
}
#endif


size_t fp2_dss_sleep_cfar(const float *heatmap, const float *range_peaks,
                         Fp2DssCfarHit *hits, size_t capacity) {
    return fp2_dss_sleep_cfar_bounded(heatmap, range_peaks, hits, capacity, 0, 0, NULL);
}
