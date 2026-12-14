#ifndef FP2_NORMAL_WIRE_H
#define FP2_NORMAL_WIRE_H
#include "wire_frame.h"

// IDs and tags have one declaration-only owner, shared with the radar.
#include "normal_attributes.h"
static inline uint8_t fp2_attribute_high(uint16_t attribute) { return (uint8_t)(attribute >> 8); }
static inline uint8_t fp2_attribute_low(uint16_t attribute) { return (uint8_t)attribute; }
#endif
