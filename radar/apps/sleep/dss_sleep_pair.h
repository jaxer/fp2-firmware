#ifndef FP2_DSS_SLEEP_PAIR_H
#define FP2_DSS_SLEEP_PAIR_H

// Timing build only. A second estimator on the breathing clock sees the same RF
// frames. It has its own range votes, filters, activity latch and rate votes.
#include "dss_sleep_history.h"
#include "dss_sleep_vitals.h"
#include "radar_sleep_runtime.h"
#include <string.h>

typedef struct {
    Fp2DssSleepVitalState estimator;
    Fp2DssSleepRangeTracker range;
    Fp2DssSleepHistory cursor;
    Fp2RadarSleepDspVitals result;
} Fp2SleepReference;

static bool reference_init(Fp2SleepReference *s, Fp2DssIq16 *packed) {
    memset(s,0,sizeof(*s));
    memset(packed,0,FP2_DSS_SLEEP_HISTORY_STORAGE*sizeof(*packed));
    return fp2_dss_sleep_vitals_init(&s->estimator);
}

static bool reference_deposit(Fp2SleepReference *s, Fp2DssIq16 *packed,
                              const Fp2DssIq16 *raw, int16_t center) {
    s->result.range_bin=(uint16_t)center;
    s->result.target_id=1;
    return fp2_dss_sleep_deposit_history(&s->cursor,FP2_DSS_SLEEP_BREATH_INTERVAL,packed,raw,center);
}

static void reference_measure(Fp2SleepReference *s, Fp2DssIq16 *packed,
                              Fp2DssComplexImRe *scratch, float activity, uint8_t qualifier) {
    // The uniform worker has finished with cube 0. Use the same
    // projection as the shipping DSP, including its spare deposit.
    fp2_dss_sleep_project_packed(packed,scratch);
    fp2_dss_sleep_measure_vitals(&s->estimator,scratch,activity,qualifier,&s->result);
}
static void reference_header(const Fp2SleepReference *s, Fp2RadarSleepDspVitals *vitals_record) {
    // The uniform worker owns auxiliary[0..27]. The two snapshots are
    // published together before the ordinary DPM result notification.
    uint8_t *pair=vitals_record->auxiliary+FP2_PAIR_OFFSET;
    const uint32_t tag=s->result.target_id ? FP2_PAIR_MAGIC : 0;
    memcpy(pair,&tag,4);
    memcpy(pair+4,&s->result,FP2_PAIR_BYTES);
    pair[4+FP2_PAIR_BYTES]=s->estimator.breathing.activity_held;
}
#endif
