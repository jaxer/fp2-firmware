#ifndef FP2_DSS_SLEEP_VITAL_LOG_H
#define FP2_DSS_SLEEP_VITAL_LOG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { FP2_DSS_SLEEP_VITAL_LOG_BYTES = 512 };

typedef struct {
    char *text;
    size_t length;
} Fp2DssSleepVitalLog;

// Convert the finite settings +24 value for the first header halfword.
// Refresh it when the IQ16 deposit counter starts a new cycle.
uint16_t fp2_dss_sleep_vital_header(float setting);

// The log owns only the tail beginning at byte 140 of the vital record.
// The two halfwords at the start of the record are set during gathering.
void fp2_dss_sleep_vital_log_begin(Fp2DssSleepVitalLog *log, char text[FP2_DSS_SLEEP_VITAL_LOG_BYTES]);
void fp2_dss_sleep_vital_log_breath(Fp2DssSleepVitalLog *log, double raw, double output,
                                   double primary_power, double primary_rate,
                                   double secondary_power, double secondary_rate, double energy);
void fp2_dss_sleep_vital_log_peaks(Fp2DssSleepVitalLog *log, bool upper, unsigned count,
                                  double first, double second);
void fp2_dss_sleep_vital_log_track(Fp2DssSleepVitalLog *log, unsigned proposed, unsigned current,
                                  unsigned previous, unsigned errors);
void fp2_dss_sleep_vital_log_heart(Fp2DssSleepVitalLog *log, double raw, double output,
                                  double energy, bool active, unsigned stage);

#endif
