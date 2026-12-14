#include "dss_sleep_vitals.h"

_Static_assert(offsetof(Fp2RadarSleepDspVitals, breath_deviation) == 4, "DSP score offset");
_Static_assert(offsetof(Fp2RadarSleepDspVitals, heart_rate) == 12, "DSP rate offset");
_Static_assert(offsetof(Fp2RadarSleepDspVitals, waveforms) == 20, "DSP waveform offset");
_Static_assert(sizeof(Fp2RadarSleepDspVitals) == FP2_RADAR_SLEEP_VITALS_SIZE, "DSP result size");

bool fp2_dss_sleep_vitals_init(Fp2DssSleepVitalState *state) {
    if (state == NULL || !fp2_dss_sleep_signal_init(&state->workspace)) {
        return false;
    }
    state->breathing = (Fp2DssSleepBreathingRate){0};
    state->heartbeat = (Fp2DssSleepHeartbeatRate){0};
    return true;
}

void fp2_dss_sleep_measure_vitals(Fp2DssSleepVitalState *state,
                                  const Fp2DssComplexImRe iq[FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS],
                                  float activity, uint8_t qualifier, Fp2RadarSleepDspVitals *record) {
    fp2_dss_sleep_signal(&state->workspace, iq, &state->signal);

    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_RATES, true);
    Fp2DssSleepRate breathing, heartbeat;
    Fp2DssSleepVitalLog log;
    fp2_dss_sleep_vital_log_begin(&log, (char *)record->auxiliary);
    fp2_dss_sleep_breathing_rate_logged(state->signal.breathing_power, activity, qualifier,
                                       &state->breathing, &breathing, &log);
    fp2_dss_sleep_heartbeat_rate_logged(state->signal.heartbeat_power, state->breathing.activity_held,
                                       state->breathing.qualifier, &state->heartbeat, &heartbeat, &log);

    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_RATES, false);
    record->breath_deviation = breathing.confidence;
    record->heart_deviation = heartbeat.confidence;
    record->heart_rate = heartbeat.rate;
    record->breath_rate = breathing.rate;
    for (size_t sample = 0; sample < FP2_RADAR_SLEEP_TRACE_SAMPLES; ++sample) {
        record->waveforms[0][sample] = state->signal.heartbeat_trace[sample];
        record->waveforms[1][sample] = state->signal.breathing_trace[sample];
    }
}

#include "dss_sleep_phase.h"
#include "dss_math.h"

/* The uniform estimator never shares filter delays with the breathing-clock estimator.
 * Reuse its FFT workspace and previous-rate fields, so no additional sample
 * arrays or persistent tables are needed. Units below are phase radians. */
static float uniform_power(const Fp2DssComplex *fft, unsigned bin) {
    return fft[bin].real * fft[bin].real + fft[bin].imaginary * fft[bin].imaginary;
}

static float uniform_peak(const Fp2DssComplex *fft, unsigned first, unsigned limit, unsigned *index) {
    unsigned best=first;
    for (unsigned bin=first+1;bin<limit;++bin)
        if (uniform_power(fft,bin)>uniform_power(fft,best)) best=bin;
    const float left=uniform_power(fft,best-1), center=uniform_power(fft,best), right=uniform_power(fft,best+1);
    const float curvature=left-2.0f*center+right;
    float offset=curvature<0.0f ? 0.5f*(left-right)*refined_reciprocal(curvature) : 0.0f;
    if (offset>0.5f) offset=0.5f;
    if (offset< -0.5f) offset= -0.5f;
    *index=best;
    return (float)best+offset;
}

static void uniform_window(Fp2DssComplex *output, const Fp2DssComplex *phase) {
    const float step=0x1.921fb6p+2f/299.0f;
    const float cosine=fp2_dss_window_sine((step)+0x1.921fb6p+0f), sine=fp2_dss_window_sine(step);
    float c=1.0f, s=0.0f;
    for (unsigned i=0;i<300;++i) {
        output[i]=(Fp2DssComplex){phase[i].real*(0.5f-0.5f*c),0.0f};
        const float next=c*cosine-s*sine;
        s=s*cosine+c*sine; c=next;
    }
    for (unsigned i=300;i<512;++i) output[i]=(Fp2DssComplex){0};
}

// Fit both quadratures together; a non-integer number of periods does not make
// sine and cosine orthogonal. Recurrences avoid per-sample RTS trig calls.
static void uniform_fit(const Fp2DssComplex *phase, unsigned first, unsigned limit,
                         float bin, float *real, float *imaginary) {
    const float angle=bin*(0x1.921fb6p+2f/512.0f);
    const float cs=fp2_dss_window_sine((angle)+0x1.921fb6p+0f), sn=fp2_dss_window_sine(angle);
    float c=fp2_dss_window_sine(angle*(float)first+0x1.921fb6p+0f), s=fp2_dss_window_sine(angle*(float)first);
    float cc=0, ss=0, sc=0, yc=0, ys=0;
    for (unsigned i=first;i<limit;++i) {
        const float y=phase[i].real;
        cc+=c*c; ss+=s*s; sc+=s*c; yc+=y*c; ys+=y*s;
        const float next=c*cs-s*sn;
        s=s*cs+c*sn; c=next;
    }
    const float determinant=cc*ss-sc*sc;
    *real=determinant>0 ? (yc*ss-ys*sc)*refined_reciprocal(determinant) : 0;
    *imaginary=determinant>0 ? (ys*cc-yc*sc)*refined_reciprocal(determinant) : 0;
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(estimate_cell, "--opt_for_speed=2")
#endif
static void estimate_cell(Fp2DssSleepVitalState *restrict state,
    const Fp2DssComplexImRe iq[restrict FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS],
    float activity, uint8_t qualifier, Fp2RadarSleepDspVitals *restrict record, unsigned receiver) {
    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_WAVEFORMS,true);
    enum { SAMPLES=300, CELLS=60 };
    const float rate_per_bin=60.0f/(512.0f*0.07f);
    Fp2DssSleepSignalWorkspace *w=&state->workspace;
    // Select the strongest cell by integrated IQ energy. Range/antenna phase
    // offsets then cancel; weak sidelobe cells cannot inject phase singularities.
    unsigned best=0; float strongest=0;
    for (unsigned cell=0;cell<CELLS;++cell) {
        // Inverse of the three BPM permutations in fp2_dss_sleep_gather_sample.
        static const uint8_t rx[12]={3,1,2,0,3,1,3,1,2,0,2,0};
        if (receiver<4 && rx[cell%12]!=receiver) continue;
        float energy=0;
        for (unsigned i=0;i<SAMPLES;++i) {
            const Fp2DssComplexImRe sample=iq[i*CELLS+cell];
            energy+=sample.real*sample.real+sample.imaginary*sample.imaginary;
        }
        if (energy>strongest) {strongest=energy;best=cell;}
    }
    float previous=0, unwrapped=0, velocity=0, sum=0, weighted=0;
    unsigned abrupt=0;
    for (unsigned i=0;i<SAMPLES;++i) {
        const Fp2DssComplexImRe sample=iq[i*CELLS+best];
        // IQ16 quantization can hit the negative real axis exactly; the
        // phase there is pi, which the phase helper does not return.
        const float phase=sample.imaginary==0 && sample.real<0 ? 0x1.921fb6p+1f :
            fp2_dss_sleep_phase(sample.imaginary,sample.real,&w->zero_pair);
        if (!i) unwrapped=phase;
        else {
            float difference=phase-previous;
            if (difference>0x1.921fb6p+1f) difference-=0x1.921fb6p+2f;
            if (difference< -0x1.921fb6p+1f) difference+=0x1.921fb6p+2f;
            // Nearest acceleration, rather than nearest previous phase, avoids
            // a one-turn error when fast respiration briefly exceeds pi/step.
            if (i>1) {
                if (difference-velocity>0x1.921fb6p+1f) difference-=0x1.921fb6p+2f;
                if (difference-velocity< -0x1.921fb6p+1f) difference+=0x1.921fb6p+2f;
                abrupt+=fp2_dss_absolute(difference-velocity)>1.5f;
            }
            unwrapped+=difference;velocity=difference;
        }
        previous=phase;
        w->heartbeat[i]=(Fp2DssComplex){unwrapped,0};
        sum+=unwrapped;weighted+=((float)i-149.5f)*unwrapped;
    }
    const float mean=sum/300.0f, slope=weighted/2249975.0f;
    for (unsigned i=0;i<SAMPLES;++i) w->heartbeat[i].real-=mean+slope*((float)i-149.5f);
    uniform_window(w->breathing,w->heartbeat);
    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_WAVEFORMS,false);
    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_FFT,true);
    fp2_dss_doppler_fft(w->breathing,512,w->coefficients,w->fft);
    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_FFT,false);
    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_WAVEFORMS,true);
    unsigned breath_index;
    const float breath_bin=uniform_peak(w->fft,3,27,&breath_index);
    float bc,bs;uniform_fit(w->heartbeat,0,300,breath_bin,&bc,&bs);
    const float breath_amplitude=bc*bc+bs*bs;
    // Remove the fitted respiratory fundamental before estimating the pulse.
    const float angle=breath_bin*(0x1.921fb6p+2f/512.0f), cs=fp2_dss_window_sine((angle)+0x1.921fb6p+0f), sn=fp2_dss_window_sine(angle);
    float c=1, s=0;
    unsigned trace=0;
    float phase_energy=0, residual_energy=0;
    for (unsigned i=0;i<SAMPLES;++i) {
        const float respiratory_phase=bc*c+bs*s;
        const float phase=w->heartbeat[i].real;
        phase_energy+=phase*phase;
        w->heartbeat[i].real-=respiratory_phase;
        residual_energy+=w->heartbeat[i].real*w->heartbeat[i].real;
        if (trace<15 && i==255+3*trace) {
            record->waveforms[0][trace]=w->heartbeat[i].real;
            record->waveforms[1][trace]=respiratory_phase;
            ++trace;
        }
        const float next=c*cs-s*sn;s=s*cs+c*sn;c=next;
    }
    uniform_window(w->breathing,w->heartbeat);
    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_WAVEFORMS,false);
    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_FFT,true);
    fp2_dss_doppler_fft(w->breathing,512,w->coefficients,w->fft);
    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_FFT,false);
    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_WAVEFORMS,true);
    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_WAVEFORMS,false);
    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_RATES,true);
    unsigned heart_index;
    const float heart_bin=uniform_peak(w->fft,24,103,&heart_index);
    float noise=0;unsigned neighbors=0;
    for (unsigned bin=24;bin<103;++bin) {
        const int distance=(int)bin-(int)heart_index;
        if ((distance>=4 && distance<=12) || (distance<=-4 && distance>=-12)) {
            noise+=uniform_power(w->fft,bin);++neighbors;
        }
    }
    const float prominence=uniform_power(w->fft,heart_index)*(float)neighbors;
    float hc0,hs0,hc1,hs1;
    uniform_fit(w->heartbeat,0,150,heart_bin,&hc0,&hs0);
    uniform_fit(w->heartbeat,150,300,heart_bin,&hc1,&hs1);
    const float amplitude0=hc0*hc0+hs0*hs0, amplitude1=hc1*hc1+hs1*hs1;
    const float dot=hc0*hc1+hs0*hs1;
    // Each half must exceed0.25rad (~0.096mm at61.84GHz), agree in phase
    // within60degrees, and beat local colored-motion noise by8x in power.
    const bool heart_evidence=amplitude0>0.0625f && amplitude1>0.0625f &&
        dot>0 && dot*dot>0.25f*amplitude0*amplitude1 && prominence>8.0f*noise;
    const bool usable=qualifier!=0 && strongest>300.0f && abrupt<=8;
    const float breath=breath_bin*rate_per_bin, heart=heart_bin*rate_per_bin;
    bool harmonic_ambiguity=false;
    for (unsigned order=2;order<=12;++order) {
        // Propagate the observed sub-bin respiratory uncertainty rather than
        // claiming cardiac identity for an indistinguishable breathing harmonic.
        const float tolerance=0.5f+0.125f*(float)order;
        if (fp2_dss_absolute(heart-(float)order*breath)<=tolerance) harmonic_ambiguity=true;
    }
    // Adjacent estimates share 284/300 samples. Repeated agreement alone
    // can promote slow drift at the bottom of the FFT search. Require three
    // cycles across the actual sampling aperture and a fit that explains
    // more of the detrended phase energy than it leaves behind.
    const bool resolved=breath_bin*(SAMPLES-1)>=3.0f*512.0f;
    const bool breath_evidence=resolved && breath_amplitude>1.0f && 2.0f*residual_energy<phase_energy;
    if (usable && breath_evidence) {
        state->breathing.samples=(uint8_t)(fp2_dss_absolute(breath-state->breathing.previous_rate)<1.0f ?
            (state->breathing.samples<3 ? state->breathing.samples+1 : 3) : 1);
        state->breathing.previous_rate=breath;
        record->breath_rate=breath;
        record->breath_deviation=activity==0 && state->breathing.samples>=3 ? 100 : 50;
    } else {record->breath_rate=0;record->breath_deviation=0;state->breathing.samples=0;}
    if (usable && heart_evidence) {
        state->heartbeat.bin_count=(uint8_t)(fp2_dss_absolute(heart-state->heartbeat.previous_rate)<3.0f ?
            (state->heartbeat.bin_count<3 ? state->heartbeat.bin_count+1 : 3) : 1);
        state->heartbeat.previous_rate=heart;
        record->heart_rate=heart;
        record->heart_deviation=activity==0 && state->heartbeat.bin_count>=3 && !harmonic_ambiguity ? 100 : 50;
    } else {record->heart_rate=0;record->heart_deviation=0;state->heartbeat.bin_count=0;}
    // Compact diagnostics in the existing untyped512-byte area: UV01,
    // selected cell, abrupt-step count, two half-window phase amplitudes and
    // peak/local-noise power ratio. All scalar words are little endian on DSP.
    const uint32_t quality=(usable ? 1u : 0u)|(heart_evidence ? 2u : 0u)|(harmonic_ambiguity ? 4u : 0u);
    const uint32_t header[]={UINT32_C(0x31305655),best,abrupt,quality};
    const float evidence[]={amplitude0,amplitude1,noise>0 ? prominence*refined_reciprocal(noise) : 0};
    for (unsigned i=0;i<sizeof(header);++i) record->auxiliary[i]=((const uint8_t *)header)[i];
    for (unsigned i=0;i<sizeof(evidence);++i) record->auxiliary[sizeof(header)+i]=((const uint8_t *)evidence)[i];
    FP2_SLEEP_TRACE(FP2_SLEEP_TRACE_RATES,false);
}

void fp2_dss_sleep_measure_uniform_vitals(Fp2DssSleepVitalState *restrict state,
    const Fp2DssComplexImRe iq[restrict FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS],
    float activity, uint8_t qualifier, Fp2RadarSleepDspVitals *restrict record) {
    estimate_cell(state,iq,activity,qualifier,record,4);
}

void fp2_dss_sleep_cardiac(Fp2DssSleepVitalState *state, const Fp2DssComplexImRe *iq,
    unsigned depth, float activity, uint8_t qualifier, Fp2RadarSleepDspVitals *record) {
    float votes[4];
    unsigned count=0;
    const unsigned prior=state->heartbeat.bin_count;
    const float previous=state->heartbeat.previous_rate;
    // Each half-window needs a coherent pulse above local motion noise.
    // Avoid counting the same physical receiver three times through BPM.
    if (depth==300 && qualifier) {
        for (unsigned rx=0;rx<4;++rx) {
            estimate_cell(state,iq,activity,qualifier,record,rx);
            // UV01 flags are little-endian. Require usable, pulse evidence
            // and no overlap with a harmonic of the fitted respiration.
            if (record->auxiliary[12]==3) votes[count++]=record->heart_rate;
        }
    }
    // Require two receivers within a single physical resolution element.
    // Reject a split decision between two distinct pulse candidates.
    unsigned best=0;
    float selected=0;
    bool split=false;
    for (unsigned i=0;i<count;++i) {
        float sum=0;
        unsigned agree=0;
        for (unsigned j=0;j<count;++j) {
            if (votes[j]>=votes[i] && votes[j]-votes[i]<3.0f) {
                ++agree;
                sum+=votes[j];
            }
        }
        const float mean=sum*(agree==4 ? .25f : agree==3 ? 1.0f/3.0f : agree==2 ? .5f : 1.0f);
        if (agree>best) {
            best=agree;
            selected=mean;
            split=false;
        } else if (agree==best && fp2_dss_absolute(mean-selected)>=3.0f) split=true;
    }
    if (best<2 || split) {
        state->heartbeat.bin_count=0;
        record->heart_rate=record->heart_deviation=0;
        return;
    }
    state->heartbeat.previous_rate=selected;
    state->heartbeat.bin_count=fp2_dss_absolute(selected-previous)<3.0f ? (prior<3 ? prior+1 : 3) : 1;
    record->heart_rate=selected;
    record->heart_deviation=activity==0 && state->heartbeat.bin_count==3 ? 100 : 50;
}
