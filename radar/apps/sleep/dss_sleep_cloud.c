#include "dss_sleep_cloud.h"

#include "dss_doppler.h"
#include "dss_bench.h"
#if defined(__TI_COMPILER_VERSION__)
#include <c6x.h>
#endif

enum {
    FIRST_RANGE = 3,
    RANGE_LIMIT = FP2_RADAR_SLEEP_HEATMAP_RANGES - 4,
};

_Static_assert(FP2_DSS_SLEEP_AZIMUTH_BINS == (int)FP2_RADAR_SLEEP_HEATMAP_ANGLES, "Mode 9 angle grid");
_Static_assert(FP2_DSS_SLEEP_CFAR_RANGES == (int)FP2_RADAR_SLEEP_HEATMAP_RANGES, "Mode 9 range grid");

static uint32_t dsp_cycles(void) {
#if defined(FP2_DSS_SLEEP_TEST_CLOCK)
    extern uint32_t fp2_dss_sleep_test_cycles(void);
    return fp2_dss_sleep_test_cycles();
#elif defined(__TMS320C6X__)
#if defined(__TI_COMPILER_VERSION__)
    return TSCL;
#else
    uint32_t cycles;
    __asm__ volatile ("mvc .S2 TSCL,%0" : "=b"(cycles));
    return cycles;
#endif
#else
    return 0;
#endif
}

#ifdef FP2_RADAR_BENCH
#include "dss_math.h"
#define OBS (fp2_dss_bench + FP2_BENCH_WORDS)
#ifdef FP2_SLEEP_EMPTY_ROOM_CHECK
enum { OBS_REF_RANGE = 11, OBS_REF_TAG = OBS_REF_RANGE << 16 }; // 0.695 m, the unattended acquisition under investigation
#else
enum { OBS_REF_RANGE = 19, OBS_REF_TAG = 0 }; // 1.201 m, seated desk
#endif
#ifdef FP2_RADAR_SLEEP_APP
static uint32_t detail_lanes[12],detail_calibration[24];
static Fp2DssSleepCfarProbe detail_probe;
static float detail_noise[FP2_DSS_SLEEP_CFAR_ANGLES];
#endif
static uint32_t observe_bits(float value) {
    union { float value; uint32_t bits; } word = {.value=value};
    return word.bits;
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(observe_occupancy, "--opt_for_speed=4")
#endif
static void observe_occupancy(const Fp2DssIq16 *restrict raw) {
    // A selected virtual antenna can be empty while another lane or bin 0
    // contains RF data. Count the whole first cube before conditioning it.
    unsigned full_nonzero=0,antennas=0;
    uint32_t ranges[4]={0};
#ifdef FP2_RADAR_SLEEP_APP
    for (unsigned a=0;a<12;++a) detail_lanes[a]=0;
#endif
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
    for (unsigned r=0;r<128;++r) {
        unsigned present_in_range=0;
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
        for (unsigned a=0;a<12;++a) {
            unsigned nonzero_in_lane=0;
#if defined(__TI_COMPILER_VERSION__)
#pragma MUST_ITERATE(48,48,1)
#pragma UNROLL(1)
#endif
            for (unsigned c=0;c<48;++c) {
#if defined(__TI_COMPILER_VERSION__)
                const unsigned present=_amem4_const(raw+r*48*12+c*12+a)!=0;
#else
                const Fp2DssIq16 v=raw[r*48*12+c*12+a];
                const unsigned present=(v.real!=0)|(v.imaginary!=0);
#endif
                nonzero_in_lane+=present;
            }
            full_nonzero+=nonzero_in_lane;
#ifdef FP2_RADAR_SLEEP_APP
            detail_lanes[a]+=nonzero_in_lane;
#endif
            antennas|=(nonzero_in_lane!=0)<<a;
            present_in_range|=nonzero_in_lane;
        }
        if (present_in_range) ranges[r/32]|=1u<<(r%32);
    }
    OBS[FP2_SLEEP_OBS_CUBE_NONZERO]=full_nonzero;
    OBS[FP2_SLEEP_OBS_CUBE_ANTENNAS]=antennas;
    for (unsigned i=0;i<4;++i) OBS[FP2_SLEEP_OBS_CUBE_RANGES0+i]=ranges[i];
}

static void observe_raw(const Fp2DssIq16 *raw, uint32_t frame) {
    static float phase_i, phase_q;
    static unsigned phase_frames, phase_valid;
    ++OBS[FP2_SLEEP_OBS_SEQUENCE];
    OBS[FP2_SLEEP_OBS_MAGIC]=FP2_SLEEP_OBS_MAGIC_VALUE;
    OBS[FP2_SLEEP_OBS_FRAME]=frame;
    float peak=0, ref_power=0, ref_i=0, ref_q=0;
    unsigned peak_bin=0, nonzero=0, saturated=0;
    // Raw TX1/RX0 (virtual antenna4), before BPM decode or mean removal.
    // A fixed reference independent of tracking. The upper half of the
    // phase count selects the bin (a zero tag means bin 19).
    for (unsigned range=3;range<FP2_RADAR_SLEEP_HEATMAP_RANGES-4;++range) {
        float power=0, sum_i=0, sum_q=0;
        for (unsigned chirp=0;chirp<FP2_DSS_SLEEP_CAPON_LOOPS;++chirp) {
            const Fp2DssIq16 x=raw[range*FP2_DSS_SLEEP_CAPON_SAMPLES+chirp*FP2_RADAR_ANTENNAS+4];
            const float i=(float)x.real, q=(float)x.imaginary;
            power += i*i+q*q;
            sum_i += i; sum_q += q;
            nonzero += x.real!=0 || x.imaginary!=0;
            saturated += x.real==INT16_MIN || x.real==INT16_MAX || x.imaginary==INT16_MIN || x.imaginary==INT16_MAX;
        }
        power *= 1.0f/FP2_DSS_SLEEP_CAPON_LOOPS;
        if (power>peak) { peak=power;peak_bin=range; }
        if (range==OBS_REF_RANGE) { ref_power=power;ref_i=sum_i/48.0f;ref_q=sum_q/48.0f; }
    }
    observe_occupancy(raw);
    OBS[FP2_SLEEP_OBS_RAW_PEAK_BIN]=peak_bin;
    OBS[FP2_SLEEP_OBS_RAW_PEAK_POWER]=observe_bits(peak);
    OBS[FP2_SLEEP_OBS_RAW_REF_POWER]=observe_bits(ref_power);
    OBS[FP2_SLEEP_OBS_RAW_REF_I]=observe_bits(ref_i);
    OBS[FP2_SLEEP_OBS_RAW_REF_Q]=observe_bits(ref_q);
    OBS[FP2_SLEEP_OBS_RAW_NONZERO]=nonzero;
    OBS[FP2_SLEEP_OBS_RAW_SATURATED]=saturated;
    const float energy=ref_i*ref_i+ref_q*ref_q;
    if (energy>1.0f) {
        const float scale=refined_inverse_sqrt(energy);
        phase_i += ref_i*scale; phase_q += ref_q*scale;
        ++phase_valid;
    }
    // Publish the bin even before the first dispersion window closes.
    if (OBS_REF_TAG) OBS[FP2_SLEEP_OBS_RAW_PHASE_VALID]|=OBS_REF_TAG;
    if (++phase_frames==14) {
        float dispersion=0;
        if (phase_valid) dispersion=1.0f-(phase_i*phase_i+phase_q*phase_q)/((float)phase_valid*phase_valid);
        if (dispersion<0) dispersion=0;
        OBS[FP2_SLEEP_OBS_RAW_DISPERSION]=observe_bits(dispersion);
        OBS[FP2_SLEEP_OBS_RAW_PHASE_VALID]=OBS_REF_TAG|phase_valid;
        phase_i=phase_q=0; phase_frames=phase_valid=0;
    }
}

#ifdef FP2_RADAR_SLEEP_APP
static float detail_power(const Fp2DssIq16 *row,unsigned step) {
    float sum=0;
    for (unsigned c=0;c<48;++c) {
        const float i=(float)row[c*step].real,q=(float)row[c*step].imaginary;
        sum+=i*i+q*q;
    }
    return sum*(1.0f/48.0f);
}
static volatile uint32_t *detail_begin(const Fp2DssSleepCloudProfile *profile,uint32_t frame,bool fine) {
    static uint32_t last[2];
#ifdef FP2_SLEEP_EMPTY_ROOM_CHECK
    // Session 22 locked on bin 11 with nobody seated. Keep both views
    // on that range throughout the unattended check, even after rollover.
    const unsigned selected_range=OBS_REF_RANGE;
#else
    static const unsigned bins[]={19,6,3,12,16,24,32,48};
    const unsigned selected_range=bins[(frame/400)%8];
#endif
    // Let RF and the cross-frame fine history settle. The first snapshots
    // are independent of tracker admission.
    if (frame<32 || (last[fine] && frame-last[fine]<400)) return NULL;
    last[fine]=frame;
    volatile uint32_t *p=fp2_dss_bench+FP2_SLEEP_DETAIL_BASE+fine*FP2_SLEEP_DETAIL_WORDS;
    for (unsigned i=0;i<FP2_SLEEP_DETAIL_WORDS;++i) p[i]=0;
    p[FP2_SLEEP_DETAIL_FRAME]=fp2_dss_bench[FP2_BENCH_FRAME_STARTS];
    p[FP2_SLEEP_DETAIL_CLASS]=fine ? FP2_MODE_FINE : FP2_MODE_CLOUD;
    p[FP2_SLEEP_DETAIL_RANGE]=selected_range;
    p[FP2_SLEEP_DETAIL_POSITIVE]=profile->positive_phase;
    p[FP2_SLEEP_DETAIL_NEGATIVE]=profile->negative_phase;
    p[FP2_SLEEP_DETAIL_RANGE_STEP]=observe_bits(profile->range_step);
    p[FP2_SLEEP_DETAIL_STATIONARY_BINS]=profile->stationary_bins;
    p[FP2_SLEEP_DETAIL_VERSION]=UINT32_C(0x53445031);
    for (unsigned a=0;a<12;++a) p[FP2_SLEEP_DETAIL_LANES+a]=detail_lanes[a];
    for (unsigned a=0;a<24;++a) p[FP2_SLEEP_DETAIL_CALIBRATION+a]=detail_calibration[a];
    return p;
}
#endif
#endif

bool fp2_dss_sleep_cloud_init(Fp2DssSleepCloud *state, const Fp2RadarPhaseCalibration *calibration) {
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
    for (unsigned a=0;a<12;++a) {
        detail_calibration[2*a]=observe_bits(calibration->pairs[a].imaginary);
        detail_calibration[2*a+1]=observe_bits(calibration->pairs[a].real);
    }
#endif
    state->frames = 0;
    for (unsigned range = 0; range < FP2_RADAR_SLEEP_HEATMAP_RANGES; ++range) {
        state->peak[range] = 0.0f;
    }
    fp2_dss_sleep_capon_steering(calibration, state->azimuth, state->elevation);
    return fp2_dss_doppler_twiddles(FP2_DSS_SLEEP_DOPPLER_BINS, state->twiddles,
                                   FP2_DSS_SLEEP_DOPPLER_BINS) != 0;
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(fp2_dss_sleep_unwrap_range, "--opt_for_speed=4")
#endif
void fp2_dss_sleep_unwrap_range(Fp2DssIq16 *restrict output, const Fp2DssIq16 *restrict history, uint32_t frame_number) {
    const unsigned oldest = ((frame_number - 1) % FP2_DSS_SLEEP_FINE_HISTORY_FRAMES + 1) %
                            FP2_DSS_SLEEP_FINE_HISTORY_FRAMES;
    const unsigned offset = oldest * (FP2_DSS_SLEEP_CAPON_SAMPLES / FP2_DSS_SLEEP_FINE_HISTORY_FRAMES);
    const unsigned remaining = FP2_DSS_SLEEP_CAPON_SAMPLES - offset;
#if defined(__TI_COMPILER_VERSION__)
    // Both rows are32-byte aligned; history slots contain24 complex samples.
    // Copy bit patterns in pairs, without adding work to each L3 sample load.
    if ((((uintptr_t)output|(uintptr_t)history)&7u)==0) {
        _nassert((offset&1u)==0);_nassert((remaining&1u)==0);
        for (unsigned i=0;i<remaining;i+=2) _amem8(output+i)=_amem8_const(history+offset+i);
        for (unsigned i=0;i<offset;i+=2) _amem8(output+remaining+i)=_amem8_const(history+i);
        return;
    }
#endif
    for (unsigned i = 0; i < remaining; ++i) {
        output[i] = history[offset + i];
    }
    for (unsigned i = 0; i < offset; ++i) {
        output[remaining + i] = history[i];
    }
}

static bool fine_inverse(Fp2DssSleepCloud *state, Fp2DssIq16 *row, unsigned range) {
    const uint32_t mask = UINT32_C(1) << (range % 32);
    uint32_t *ready = &state->inverse_ready[range / 32];
    if ((*ready & mask) == 0) {
        FP2_BENCH_BEGIN(inverse);
        FP2_BENCH_COUNT(FP2_MODE_RANGES);
        if (!fp2_dss_sleep_fine_inverse(&state->scratch.fine, row, state->inverse[range])) {
            return false;
        }
        FP2_BENCH_END(inverse, FP2_SLEEP_BENCH_INVERSE);
        *ready |= mask;
    }
    return true;
}

void fp2_dss_sleep_cloud(Fp2DssSleepCloud *state, const Fp2DssSleepCloudProfile *profile,
                          Fp2DssSleepCube cube[2], Fp2RadarSleepHeatmapBuffer *heatmap,
                          Fp2RadarSleepPoints *points, Fp2RadarSleepBenchmarks *benchmarks) {
    const uint32_t started = dsp_cycles();
    const uint32_t frame_number = ++state->frames;
#ifdef FP2_RADAR_BENCH
    FP2_BENCH_BEGIN(observation);
    observe_raw(&cube[0][0][0], fp2_dss_bench[FP2_BENCH_FRAME_STARTS]);
#endif
    const bool fine_active = frame_number >= FP2_DSS_SLEEP_FINE_HISTORY_FRAMES &&
                             frame_number % FP2_DSS_SLEEP_FINE_PERIOD == 0;
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
    volatile uint32_t *const detail=detail_begin(profile,frame_number,fine_active);
    if (detail) for (unsigned r=0;r<64;++r)
        detail[FP2_SLEEP_DETAIL_RAW_POWER+r]=observe_bits(detail_power(cube[0][r]+4,12));
#endif
#ifdef FP2_RADAR_BENCH
    fp2_dss_bench[FP2_MODE_FRAME_CLASS] = fine_active ? FP2_MODE_FINE : FP2_MODE_CLOUD;
#endif
    FP2_BENCH_END(observation, FP2_SLEEP_BENCH_OBSERVATION);
    FP2_BENCH_BEGIN(coarse);
    fp2_dss_sleep_start_points(points);
    const uint32_t heatmap_started = dsp_cycles();
    for (unsigned range = FIRST_RANGE; range < RANGE_LIMIT; ++range) {
        Fp2DssIq16 *row = cube[0][range];
        if (fine_active) {
            fp2_dss_sleep_unwrap_range(row, cube[1][range], frame_number);
        }
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
        if (detail) {
            if (range<64) detail[FP2_SLEEP_DETAIL_INPUT_POWER+range]=fine_active ?
                observe_bits(detail_power(row+4,12)) : detail[FP2_SLEEP_DETAIL_RAW_POWER+range];
            if (range==detail[FP2_SLEEP_DETAIL_RANGE]) for (unsigned c=0;c<576;++c) {
                union {Fp2DssIq16 iq;uint32_t bits;} word={.iq=row[c]};
                detail[FP2_SLEEP_DETAIL_IQ+c]=word.bits;
            }
        }
#endif
        fp2_dss_sleep_capon_range(&state->scratch.coarse, row, profile->positive_phase, profile->negative_phase,
                                 state->azimuth, FP2_RADAR_SLEEP_HEATMAP_RANGES,
                                 &heatmap->power[0][range], &state->peak[range]);
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
        if (detail) {
            if (range<64) detail[FP2_SLEEP_DETAIL_CONDITION_POWER+range]=observe_bits(detail_power(state->scratch.coarse.samples+4*48,1));
            if (range==detail[FP2_SLEEP_DETAIL_RANGE]) {
                for (unsigned a=0;a<187;++a)
                    detail[FP2_SLEEP_DETAIL_POWER+a]=observe_bits(heatmap->power[a][range]);
                unsigned nonzero=0;
                for (unsigned c=0;c<576;++c) {
                    const Fp2DssIq16 x=state->scratch.coarse.samples[c];
                    nonzero+=(x.real!=0)|(x.imaginary!=0);
                }
                detail[FP2_SLEEP_DETAIL_CONDITION_NONZERO]=nonzero;
            }
        }
#endif
    }

    FP2_BENCH_END(coarse, FP2_SLEEP_BENCH_COARSE);
#ifdef FP2_RADAR_BENCH
    float spectrum_peak=0;
    unsigned spectrum_range=0, nonfinite=0;
    for (unsigned r=FIRST_RANGE;r<RANGE_LIMIT;++r) {
        const float value=state->peak[r];
        // Maxima ignore NaNs (NaN>peak is false). Inspect the actual cells;
        // exponent bits also distinguish TI's canonical0x7fffffff NaN.
        for (unsigned a=0;a<FP2_DSS_SLEEP_CFAR_ANGLES;++a)
            nonfinite += (observe_bits(heatmap->power[a][r]) & UINT32_C(0x7f800000))==UINT32_C(0x7f800000);
        if (value>spectrum_peak) { spectrum_peak=value;spectrum_range=r; }
    }
    OBS[FP2_SLEEP_OBS_SPECTRUM_PEAK]=observe_bits(spectrum_peak);
    OBS[FP2_SLEEP_OBS_SPECTRUM_RANGE]=spectrum_range;
    OBS[FP2_SLEEP_OBS_SPECTRUM_NONFINITE]=nonfinite;
#endif
    FP2_BENCH_BEGIN(cfar);
    const uint32_t detector_started = dsp_cycles();
    benchmarks->dynamic_heatmap_cycles = detector_started - heatmap_started;
    bool exhausted = false;
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
    if (detail) {
        detail_probe=(Fp2DssSleepCfarProbe){.selected_range=detail[FP2_SLEEP_DETAIL_RANGE],.noise=detail_noise};
        for (unsigned a=0;a<187;++a) detail_noise[a]=0;
    }
#endif
#if defined(FP2_DSS_SLEEP_UNBOUNDED) && FP2_DSS_SLEEP_UNBOUNDED
    const size_t count = fp2_dss_sleep_cfar(&heatmap->power[0][0], state->peak, state->hits,
                                            FP2_DSS_SLEEP_CFAR_MAX_HITS);
#else
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
    const size_t count = detail ? fp2_dss_sleep_cfar_observe(&heatmap->power[0][0],state->peak,state->hits,
        FP2_DSS_SLEEP_CFAR_MAX_HITS,started,FP2_DSS_SLEEP_CFAR_STOP_CYCLES,&exhausted,&detail_probe) :
        fp2_dss_sleep_cfar_bounded(&heatmap->power[0][0],state->peak,state->hits,
        FP2_DSS_SLEEP_CFAR_MAX_HITS,started,FP2_DSS_SLEEP_CFAR_STOP_CYCLES,&exhausted);
#else
    const size_t count = fp2_dss_sleep_cfar_bounded(&heatmap->power[0][0], state->peak, state->hits,
        FP2_DSS_SLEEP_CFAR_MAX_HITS, started, FP2_DSS_SLEEP_CFAR_STOP_CYCLES, &exhausted);
#endif
#endif
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
    if (detail) {
        const uint32_t values[]={detail_probe.cells,detail_probe.range_passes,detail_probe.angle_passes,
            detail_probe.peak_passes,observe_bits(detail_probe.candidate_power),observe_bits(detail_probe.candidate_noise),
            detail_probe.candidate_range,detail_probe.candidate_angle,detail_probe.angles_done,exhausted};
        for (unsigned i=0;i<10;++i) detail[FP2_SLEEP_DETAIL_CELLS+i]=values[i];
        for (unsigned a=0;a<187;++a) detail[FP2_SLEEP_DETAIL_NOISE+a]=observe_bits(detail_noise[a]);
        detail[FP2_SLEEP_DETAIL_HITS]=(uint32_t)count;
    }
#endif
    FP2_BENCH_END(cfar, FP2_SLEEP_BENCH_CFAR);
#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
    if (detail) {
        detail[FP2_SLEEP_DETAIL_COARSE_CYCLES]=fp2_dss_bench[FP2_SLEEP_BENCH_COARSE];
        detail[FP2_SLEEP_DETAIL_CFAR_CYCLES]=fp2_dss_bench[FP2_SLEEP_BENCH_CFAR];
    }
#endif
#ifdef FP2_RADAR_BENCH
    fp2_dss_bench[FP2_MODE_HITS] = (uint32_t)count;
#endif
#ifdef FP2_RADAR_BENCH
    OBS[fine_active ? FP2_SLEEP_OBS_FINE_HITS : FP2_SLEEP_OBS_CLOUD_HITS]+=(uint32_t)count;
#endif
    const uint32_t refinement_started = dsp_cycles();
    benchmarks->dynamic_detection_cycles = refinement_started - detector_started;
    for (unsigned i = 0; i < sizeof(state->inverse_ready) / sizeof(*state->inverse_ready); ++i) {
        state->inverse_ready[i] = 0;
    }
    const Fp2DssSleepPointGrid grid = {
        .range_step = profile->range_step,
        .velocity_step = profile->velocity_step,
        .doppler_fft_size = FP2_DSS_SLEEP_DOPPLER_BINS,
        .stationary_only = fine_active,
        .stationary_bins = profile->stationary_bins,
    };
    // CFAR already bounds the list to 150 hits. Keep its order and
    // use elapsed cycles to stop admission on expensive frames.
    for (size_t i = 0; i < count; ++i) {
#if !defined(FP2_DSS_SLEEP_UNBOUNDED) || !FP2_DSS_SLEEP_UNBOUNDED
        if ((uint32_t)(dsp_cycles() - started) >= FP2_DSS_SLEEP_REFINE_STOP_CYCLES) {
            exhausted = true;
            break;
        }
#endif
        const Fp2DssCfarHit *hit = &state->hits[i];
        if ((float)hit->range * grid.range_step > FP2_DSS_SLEEP_POINT_MAX_METRES) {
            continue;
        }
#ifdef FP2_RADAR_BENCH
        const uint32_t attempt_started=dsp_cycles();
        ++OBS[FP2_SLEEP_OBS_REFINE_ATTEMPTS];
#endif
        Fp2DssIq16 *row = cube[0][hit->range];
        if (!fine_inverse(state, row, hit->range)) {
#ifdef FP2_RADAR_BENCH
            ++OBS[FP2_SLEEP_OBS_INVERSE_FAILS];
            const uint32_t failed_cycles=dsp_cycles()-attempt_started;
            if (failed_cycles>OBS[FP2_SLEEP_OBS_MAX_ATTEMPT_CYCLES]) OBS[FP2_SLEEP_OBS_MAX_ATTEMPT_CYCLES]=failed_cycles;
#endif
            continue;
        }
        FP2_BENCH_BEGIN(direction);
        FP2_BENCH_COUNT(FP2_MODE_ATTEMPTS);
        Fp2DssDirection estimate;
        uint16_t bin;
        // The start of the published heatmap doubles as the elevation spectrum workspace.
        if (fp2_dss_sleep_fine_direction(&state->scratch.fine, row, state->inverse[hit->range], hit->angle,
                                         state->azimuth, state->elevation, state->twiddles, heatmap->power[0],
                                         &estimate, &bin)) {
            FP2_BENCH_END(direction, FP2_SLEEP_BENCH_DIRECTION);
            FP2_BENCH_BEGIN(format);
            const Fp2DssSleepPointDirection direction = {
                .azimuth = estimate.azimuth, .elevation = estimate.elevation, .peak_power = estimate.peak,
                .doppler_bins = &bin,
            };
            fp2_dss_sleep_append_points(points, &grid, hit, &direction, 1, 1);
            FP2_BENCH_END(format, FP2_SLEEP_BENCH_FORMAT);
        }
#ifdef FP2_RADAR_BENCH
        else { FP2_BENCH_END(direction, FP2_SLEEP_BENCH_DIRECTION); FP2_BENCH_COUNT(FP2_MODE_REJECTED); ++OBS[FP2_SLEEP_OBS_DIRECTION_REJECTS]; }
#endif
#ifdef FP2_RADAR_BENCH
        const uint32_t attempt_cycles=dsp_cycles()-attempt_started;
        if (attempt_cycles>OBS[FP2_SLEEP_OBS_MAX_ATTEMPT_CYCLES]) OBS[FP2_SLEEP_OBS_MAX_ATTEMPT_CYCLES]=attempt_cycles;
#endif
    }
#ifdef FP2_RADAR_BENCH
    OBS[fine_active ? FP2_SLEEP_OBS_FINE_POINTS : FP2_SLEEP_OBS_CLOUD_POINTS]+=points->dynamic_count+points->static_count;
    OBS[FP2_SLEEP_OBS_EXHAUSTED_FRAMES]+=exhausted;
    ++OBS[FP2_SLEEP_OBS_SEQUENCE];
    fp2_dss_bench[FP2_BENCH_DYNAMIC_POINTS] = points->dynamic_count;
    fp2_dss_bench[FP2_BENCH_STATIC_POINTS] = points->static_count;
#endif
    if (exhausted) { FP2_BENCH_COUNT(FP2_MODE_BUDGET_EXHAUSTED); }
    (void)started;
    benchmarks->dynamic_points = points->dynamic_count;
    benchmarks->dynamic_angle_doppler_cycles = dsp_cycles() - refinement_started;
}
