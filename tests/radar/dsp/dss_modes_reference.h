/* Scalar reference implementations of the fall and sleep DSP kernels. */
#include "dss_doppler.h"
#include "dss_fall_angle.h"
#include "dss_fall_cfar.h"
#include "dss_fall_conv.h"
#include "dss_fall_fft.h"
#include "dss_fall_input.h"
#include "dss_fall_motion.h"
#include "dss_fall_network.h"
#include "dss_fall_static.h"
#include "dss_fall_tensor.h"
#include "dss_fall_window.h"
#include "dss_math.h"
#include "dss_sleep_capon.h"
#include "dss_sleep_cloud.h"
#include "dss_sleep_spectrum.h"
void ref_fp2_dss_fall_cfar_magnitudes(const Fp2DssFallQ31 spectrum[FP2_DSS_FALL_INPUT_WIDTH], int32_t magnitudes[FP2_DSS_FALL_INPUT_WIDTH]);
bool ref_fp2_dss_fall_cfar(const int32_t *magnitudes, uint32_t *integral,
                        uint8_t *mask, uint16_t range_count);
Fp2DssFallQ31 ref_fp2_dss_fall_q31_rotate(Fp2DssFallQ31 bin, Fp2DssFallQ31 weight);
bool ref_fp2_dss_fall_fft(Fp2DssFallQ31 *output, Fp2DssFallQ31 *work,
                     const Fp2DssFallQ31 *twiddles, uint16_t count);
Fp2DssFallQ31 ref_fp2_dss_fall_angle_rotate(Fp2DssFallQ31 sample, Fp2DssFallSteering weight);
void ref_fp2_dss_fall_angle_accumulate(Fp2DssFallQ31 spectrum[FP2_DSS_FALL_ANGLE_BINS],
                                   const Fp2DssFallSteering steering[FP2_DSS_FALL_ANGLE_BINS],
                                   const Fp2DssFallQ31 *sample);
uint16_t ref_fp2_dss_fall_angle_peak(const Fp2DssFallQ31 spectrum[FP2_DSS_FALL_ANGLE_BINS],
                                  float power[FP2_DSS_FALL_ANGLE_BINS], float *maximum);
bool ref_fp2_dss_fall_angle_project(float azimuth_ratio, uint16_t elevation_bin,
                                float *azimuth, float *elevation);
float ref_fp2_dss_fall_angle_score(float power);
void ref_fp2_dss_fall_conv(float *output, const float *input, size_t width, size_t height,
                       size_t input_channels, size_t kernel, size_t output_channels,
                       const float *weights, const float *biases);
void ref_fp2_dss_fall_dense_relu(float *output, const float *input, size_t inputs, size_t outputs,
                             const float *weights, const float *biases);
void ref_fp2_dss_fall_infer(Fp2DssFallNetworkWorkspace *workspace, const Fp2DssFallModel *model,
                        float input[FP2_DSS_FALL_INPUT_FLOATS], float output[2]);
void ref_fp2_dss_fall_pool2x2(const float *input, size_t width, size_t height,
                         size_t channels, float *output);
void ref_fp2_dss_fall_normalize(float *input, size_t count);
bool ref_fp2_dss_fall_condition_chirps(const int16_t *samples, uint16_t history_count,
                                    uint16_t chirp_count, int16_t *conditioned);
void ref_fp2_dss_fall_add_power(float *power, const Fp2DssFallQ31 *fft, size_t count);
void ref_fp2_dss_fall_magnitude_row(float *output, const float *power, size_t count);
size_t ref_fp2_dss_fall_window_coefficients(uint16_t sample_count, int32_t *half_window,
                                        size_t capacity);
bool ref_fp2_dss_fall_window_apply(const int16_t *input, const int32_t *half_window,
                               uint16_t sample_count, Fp2DssFallQ31 *output);
void ref_fp2_dss_fall_motion_condition(const Fp2DssIq16 *chirps, size_t stride,
                                    int16_t output[2 * FP2_DSS_FALL_INPUT_WIDTH]);
bool ref_fp2_dss_fall_motion_prepare(const Fp2DssRadarCube *cube,
                                 Fp2DssIq16 *conditioned, size_t capacity);
bool ref_fp2_dss_fall_motion_update(const Fp2DssRadarCube *cube,
                                 const Fp2DssFallDopplerCoefficients *coefficients,
                                 Fp2DssFallDopplerScratch *scratch,
                                 Fp2DssFallPresence *presence);
void ref_fp2_dss_fall_static_reset(Fp2DssFallStaticHistory *history);
bool ref_fp2_dss_fall_static_prepare(const Fp2DssRadarCube *cube,
                                 Fp2DssFallStaticHistory *history,
                                 Fp2DssIq16 *conditioned, size_t capacity);
void ref_fp2_dss_sleep_capon_steering(const Fp2RadarPhaseCalibration *calibration,
                                  Fp2DssComplexImRe *azimuth, Fp2DssComplexImRe *elevation);
bool ref_fp2_dss_sleep_decode_capon_bpm(Fp2DssIq16 range[FP2_DSS_SLEEP_CAPON_SAMPLES],
                                    uint8_t positive_phase, uint8_t negative_phase);
void ref_fp2_dss_sleep_condition_capon_range(const Fp2DssIq16 input[FP2_DSS_SLEEP_CAPON_SAMPLES],
                                         Fp2DssIq16 output[FP2_DSS_SLEEP_CAPON_SAMPLES],
                                         Fp2DssComplexImRe mean[FP2_RADAR_ANTENNAS]);
bool ref_fp2_dss_sleep_capon_range(Fp2DssSleepCaponRange *workspace, Fp2DssIq16 *raw,
                               uint8_t positive_phase, uint8_t negative_phase,
                               const Fp2DssComplexImRe *azimuth, size_t range_stride,
                               float *heatmap_range, float *peak);
void ref_fp2_dss_sleep_spectrum_add(Fp2DssComplex *sum, const Fp2DssComplex *spectrum, size_t bins);
void ref_fp2_dss_sleep_spectrum_power(const Fp2DssComplex *sum, float *power, size_t bins);
bool ref_fp2_dss_sleep_cloud_init(Fp2DssSleepCloud *state, const Fp2RadarPhaseCalibration *calibration);
void ref_fp2_dss_sleep_unwrap_range(Fp2DssIq16 *output, const Fp2DssIq16 *history, uint32_t frame_number);
void ref_fp2_dss_sleep_cloud(Fp2DssSleepCloud *state, const Fp2DssSleepCloudProfile *profile,
                          Fp2DssSleepCube cube[2], Fp2RadarSleepHeatmapBuffer *heatmap,
                          Fp2RadarSleepPoints *points, Fp2RadarSleepBenchmarks *benchmarks);
