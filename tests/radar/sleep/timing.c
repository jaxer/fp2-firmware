#include "dss_sleep_vitals.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
bool reference_vitals_init(Fp2DssSleepVitalState *);
void reference_measure_vitals(Fp2DssSleepVitalState *, const Fp2DssComplexImRe *,
                             float, uint8_t, Fp2RadarSleepDspVitals *);
static Fp2DssSleepVitalState reference_state,timed_state;
static Fp2RadarSleepDspVitals reference_record,timed_record;
static Fp2DssComplexImRe iq[FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS];
static unsigned begins[4], ends[4];
void fp2_dss_sleep_trace(unsigned stage, bool begin) {
    assert(stage < 4);
    if (begin) ++begins[stage]; else ++ends[stage];
}
static uint32_t random_state=684309;
static uint32_t random_word(void) {
    random_state^=random_state<<13;random_state^=random_state>>17;
    return random_state^=random_state<<5;
}
int main(void) {
    assert(reference_vitals_init(&reference_state));
    assert(fp2_dss_sleep_vitals_init(&timed_state));
    for (unsigned test=0; test<32; ++test) {
        const float scales[]={0.0f,1.0e-10f,1.0f,1.0e10f};
        const float scale=scales[test%4];
        for (size_t i=0; i<FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS; ++i) {
            iq[i].real=(float)((int32_t)(random_word()%65536)-32768)*scale;
            iq[i].imaginary=(float)((int32_t)(random_word()%65536)-32768)*scale;
        }
        memset(begins,0,sizeof(begins));memset(ends,0,sizeof(ends));
        reference_measure_vitals(&reference_state,iq,(float)(test%3),test%4,&reference_record);
        fp2_dss_sleep_measure_vitals(&timed_state,iq,(float)(test%3),test%4,&timed_record);
        assert(memcmp(&reference_state,&timed_state,sizeof(reference_state))==0);
        assert(memcmp(&reference_record,&timed_record,sizeof(reference_record))==0);
        assert(memcmp(begins,ends,sizeof(begins))==0);
        assert(begins[0]==60 && begins[1]==120 && begins[2]==121 && begins[3]==1);
    }
    puts("sleep timing: 32 full vital-state/record differentials and observer counts, zero mismatches");
    return 0;
}
