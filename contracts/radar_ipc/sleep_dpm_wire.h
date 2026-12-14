#ifndef FP2_SLEEP_DPM_WIRE_H
#define FP2_SLEEP_DPM_WIRE_H

#include "radar_core.h"

enum {
    FP2_SLEEP_DPM_CHANNEL = 6,
    FP2_SLEEP_DPM_HEADER_BYTES = 16,
    FP2_SLEEP_DPM_RESPONSE_BYTES = 552,
    FP2_SLEEP_DPM_DSS_SUBFRAME_BYTES = 504,
    FP2_SLEEP_DPM_MSS_RANGE_BYTES = 104,
    FP2_SLEEP_DPM_MSS_TRACKER_BYTES = 348,
};

typedef enum {
    FP2_SLEEP_DPM_START = 2,
    FP2_SLEEP_DPM_STOP = 3,
    FP2_SLEEP_DPM_IOCTL = 4,
} Fp2SleepDpmOperation;

typedef enum {
    FP2_SLEEP_DPM_DSS_SUBFRAME = 100,
    FP2_SLEEP_DPM_DSS_COMMON = 101,
    FP2_SLEEP_DPM_MSS_RANGE = 200,
    FP2_SLEEP_DPM_MSS_COMMON = 201,
    FP2_SLEEP_DPM_MSS_TRACKER = 203,
} Fp2SleepDpmIoctl;

typedef struct {
    Fp2SleepDpmOperation operation;
    Fp2SleepDpmIoctl command;
    const uint8_t *data;
    size_t size;
} Fp2SleepDpmRequest;

typedef struct {
    Fp2SleepDpmRequest request;
    Fp2RadarCore core;
    int32_t status;
} Fp2SleepDpmResponse;

#endif
