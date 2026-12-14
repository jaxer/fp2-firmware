"""ctypes mirror of Fp2DssSleepVitalState (radar/dsp/vitals) for host-built firmware."""

import ctypes

FFT_SIZE = 512


class Delay(ctypes.Structure):
    _fields_ = [("recent", ctypes.c_float), ("older", ctypes.c_float)]


class Filters(ctypes.Structure):
    _fields_ = [("breathing", Delay * 2), ("heartbeat", Delay * 6)]


class Complex(ctypes.Structure):
    _fields_ = [("real", ctypes.c_float), ("imaginary", ctypes.c_float)]


class SignalWorkspace(ctypes.Structure):
    _fields_ = [
        ("filters", Filters),
        ("zero_pair", ctypes.c_uint32),
        ("coefficients", Complex * FFT_SIZE),
        ("breathing", Complex * FFT_SIZE),
        ("heartbeat", Complex * FFT_SIZE),
        ("fft", Complex * FFT_SIZE),
        ("breathing_sum", Complex * 30),
        ("heartbeat_sum", Complex * 150),
    ]


class Signal(ctypes.Structure):
    _fields_ = [
        ("breathing_power", ctypes.c_float * 30),
        ("heartbeat_power", ctypes.c_float * 150),
        ("heartbeat_trace", ctypes.c_float * 15),
        ("breathing_trace", ctypes.c_float * 15),
    ]


class BreathingRate(ctypes.Structure):
    _fields_ = [
        ("recent", ctypes.c_float * 5),
        ("previous_rate", ctypes.c_float),
        ("activity_age", ctypes.c_uint8),
        ("activity_held", ctypes.c_uint8),
        ("qualifier", ctypes.c_uint8),
        ("samples", ctypes.c_uint8),
    ]


class HeartbeatRate(ctypes.Structure):
    _fields_ = [
        ("bins", ctypes.c_uint16 * 10),
        ("previous_bin", ctypes.c_uint16),
        ("previous_rate", ctypes.c_float),
        ("rates", ctypes.c_uint8 * 60),
        ("mismatches", ctypes.c_uint8),
        ("bin_count", ctypes.c_uint8),
        ("rate_cursor", ctypes.c_uint8),
        ("rate_count", ctypes.c_uint8),
    ]


class VitalsState(ctypes.Structure):
    _fields_ = [
        ("workspace", SignalWorkspace),
        ("signal", Signal),
        ("breathing", BreathingRate),
        ("heartbeat", HeartbeatRate),
    ]
