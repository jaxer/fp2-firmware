#include "dss_sleep_vital_log.h"

uint16_t fp2_dss_sleep_vital_header(float setting)
{
    return (uint16_t)(int32_t)setting;
}

static void append_char(Fp2DssSleepVitalLog *log, char value)
{
    if (log->length < FP2_DSS_SLEEP_VITAL_LOG_BYTES - 1) {
        log->text[log->length++] = value;
    }
}

static void append_text(Fp2DssSleepVitalLog *log, const char *text)
{
    while (*text) {
        append_char(log, *text++);
    }
}

static void append_number(Fp2DssSleepVitalLog *log, double value)
{
    const union {
        double value;
        uint64_t bits;
    } number = {.value = value};
    const bool negative = (number.bits >> 63) != 0;
    const int exponent = (int)((number.bits >> 52) & UINT64_C(0x7ff)) - 1023;
    uint64_t fraction = number.bits << 12;

    if (exponent == 1024) {
        append_text(log, fraction ? "nan" : (negative ? "-inf" : "+inf"));
        return;
    }
    if (negative) {
        append_char(log, '-');
    }
    fraction = (fraction >> 1) | (UINT64_C(1) << 63);

    // Collect the integer bits in decimal. The half bit rounds the magnitude
    // up, including exact ties (zero-precision decimal format).
    uint8_t digits[309];
    size_t count = 1;
    digits[0] = 0;
    for (int bit = exponent; bit >= 0; --bit) {
        unsigned carry = (unsigned)(fraction >> 63);
        fraction <<= 1;
        for (size_t digit = 0; digit < count; ++digit) {
            unsigned doubled = 2u * digits[digit] + carry;
            carry = doubled >= 10;
            digits[digit] = (uint8_t)(doubled - 10u * carry);
        }
        if (carry) {
            digits[count++] = (uint8_t)carry;
        }
    }
    if (exponent >= -1 && (fraction >> 63) != 0) {
        size_t digit = 0;
        while (digit < count && digits[digit] == 9) {
            digits[digit++] = 0;
        }
        if (digit == count) {
            digits[count++] = 0;
        }
        ++digits[digit];
    }
    while (count != 0) {
        append_char(log, (char)('0' + digits[--count]));
    }
}

static void append_field(Fp2DssSleepVitalLog *log, const char *prefix, double value)
{
    append_text(log, prefix);
    append_number(log, value);
}

void fp2_dss_sleep_vital_log_begin(Fp2DssSleepVitalLog *log, char text[FP2_DSS_SLEEP_VITAL_LOG_BYTES])
{
    *log = (Fp2DssSleepVitalLog){text, 0};
    for (size_t byte = 0; byte < FP2_DSS_SLEEP_VITAL_LOG_BYTES; ++byte) {
        text[byte] = '\0';
    }
}

void fp2_dss_sleep_vital_log_breath(Fp2DssSleepVitalLog *log, double raw, double output,
                                   double primary_power, double primary_rate,
                                   double secondary_power, double secondary_rate, double energy)
{
    append_field(log, "BR=", raw);
    append_field(log, ", o=", output);
    append_field(log, ", max=", primary_power);
    append_field(log, ",", primary_rate);
    append_field(log, ", sec=", secondary_power);
    append_field(log, ",", secondary_rate);
    append_field(log, ", en=", energy);
    append_char(log, '\n');
}

void fp2_dss_sleep_vital_log_peaks(Fp2DssSleepVitalLog *log, bool upper, unsigned count,
                                  double first, double second)
{
    append_field(log, upper ? "two=" : "one=", count);
    append_field(log, upper ? ",max2=" : ",max1=", first);
    append_field(log, ",", second);
    append_char(log, '\n');
}

void fp2_dss_sleep_vital_log_track(Fp2DssSleepVitalLog *log, unsigned proposed, unsigned current,
                                  unsigned previous, unsigned errors)
{
    append_field(log, "max=", proposed);
    append_field(log, ",curr=", current);
    append_field(log, ",last=", previous);
    append_field(log, ",err=", errors);
    append_char(log, '\n');
}

void fp2_dss_sleep_vital_log_heart(Fp2DssSleepVitalLog *log, double raw, double output,
                                  double energy, bool active, unsigned stage)
{
    append_field(log, "HR=", raw);
    append_field(log, ", o=", output);
    append_field(log, ", en=", energy);
    append_field(log, ", flag=", active);
    append_field(log, ", stage=", stage);
    append_char(log, '\n');
}
