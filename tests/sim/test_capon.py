"""Local numerical guards for the normal-manifold lag fold; no device access."""

import ctypes as C
import unittest
import numpy as np
from sim.native import Native, calibration_record
from sim.capon import evaluate, packed, steering


class CaponTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.exact = Native(capon_lags=False, diagnostics=True)
        cls.lags = Native(capon_lags=True, diagnostics=True)
        cls.default = Native(diagnostics=True)

    @classmethod
    def tearDownClass(cls):
        cls.exact.close()
        cls.lags.close()
        cls.default.close()

    def test_default_selects_grouped_kernel(self):
        rows = steering(self.exact, True)
        rng = np.random.default_rng(9000)
        z = rng.normal(size=(12, 12)) + 1j * rng.normal(size=(12, 12))
        p = packed(z @ z.conj().T + np.eye(12))
        reference, grouped, default = [
            evaluate(n, p, rows) for n in (self.exact, self.lags, self.default)
        ]
        self.assertEqual(default.tobytes(), grouped.tobytes())
        self.assertNotEqual(reference.tobytes(), grouped.tobytes())

    def test_every_pair_sign_and_calibration(self):
        rng = np.random.default_rng(9001)
        self.exact.reset(
            calibration_record(np.exp(1j * rng.uniform(-np.pi, np.pi, 12)))
        )
        rows = steering(self.exact, True)
        for i in range(12):
            for j in range(i + 1, 12):
                for coefficient in (1, 1j):
                    matrix = np.eye(12, dtype=complex)
                    matrix[i, j] = coefficient
                    p = packed(matrix)
                    a, b = [
                        evaluate(n, p, rows, False) for n in (self.exact, self.lags)
                    ]
                    np.testing.assert_allclose(b, a, rtol=2e-6, atol=2e-6)

    def test_conditioned_and_near_null_inverse(self):
        rng = np.random.default_rng(9002)
        self.exact.reset()
        rows = steering(self.exact, True)
        for condition in (10, 1000, 1e8):
            for _ in range(100):
                q, _ = np.linalg.qr(
                    rng.normal(size=(12, 12)) + 1j * rng.normal(size=(12, 12))
                )
                p = packed((q * np.geomspace(1, 1 / condition, 12)) @ q.conj().T)
                a, b = [evaluate(n, p, rows) for n in (self.exact, self.lags)]
                np.testing.assert_allclose(b, a, rtol=1e-4, atol=0.0)
        # A rank-one aligned manifold makes a tiny denominator: use the exact
        # fallback rather than letting a manifold residual create a huge peak.
        z = rows[70, :, 1].astype(float) + 1j * rows[70, :, 0]
        z /= np.linalg.norm(z)
        p = packed(np.eye(12) - np.outer(z, z.conj()) * (1 - 1e-8))
        a, b = [evaluate(n, p, rows) for n in (self.exact, self.lags)]
        self.assertEqual(a.tobytes(), b.tobytes())

    def test_exceptional_and_outside_normal_grid_use_exact_kernel(self):
        rows = steering(self.exact, True)
        p = packed(np.eye(12, dtype=complex))
        for value in (0.0, 1e-40, 1e30, -1.0, np.inf, np.nan):
            with np.errstate(invalid="ignore"):
                v = p * np.float32(value)
            if np.isnan(value):
                v.fill(value)
            for n in (self.exact, self.lags):
                n.lib.sim_native_spectrum.argtypes = [
                    C.c_void_p,
                    C.c_void_p,
                    C.c_uint16,
                    C.c_bool,
                    C.c_size_t,
                    C.c_void_p,
                ]
            out = [np.empty(203, np.float32) for _ in range(2)]
            for n, o in zip((self.exact, self.lags), out):
                n.lib.sim_native_spectrum(
                    v.ctypes.data, rows.ctypes.data, 203, True, 1, o.ctypes.data
                )
            self.assertEqual(out[0].tobytes(), out[1].tobytes())
        for count in (0, 1, 7, 8, 63, 202):
            out = [np.full(407, -123.0, np.float32) for _ in range(2)]
            peaks = [
                n.lib.sim_native_spectrum(
                    p.ctypes.data, rows.ctypes.data, count, True, 2, o.ctypes.data
                )
                for n, o in zip((self.exact, self.lags), out)
            ]
            self.assertEqual(peaks[0], peaks[1])
            self.assertEqual(out[0].tobytes(), out[1].tobytes())

    def test_fine_direction_is_bit_identical(self):
        rng = np.random.default_rng(9003)
        self.exact.reset()
        rows = steering(self.exact, False)
        grid = (C.c_float * 4).in_dll(self.exact.lib, "fp2_dss_normal_grid")
        elevation = np.empty((107, 12, 2), np.float32)
        generate = self.exact.lib.fp2_dss_generate_steering
        generate.argtypes = [
            C.c_float,
            C.c_float,
            C.c_uint16,
            C.c_void_p,
            C.c_uint8,
            C.c_void_p,
            C.c_void_p,
        ]
        generate(
            grid[0],
            grid[1],
            107,
            self.exact.el.ctypes.data,
            12,
            None,
            elevation.ctypes.data,
        )
        for n in (self.exact, self.lags):
            n.lib.fp2_dss_estimate_direction.argtypes = [
                C.c_void_p,
                C.c_uint16,
                C.c_void_p,
                C.c_void_p,
                C.c_void_p,
                C.c_uint16,
                C.c_bool,
                C.c_void_p,
                C.c_void_p,
                C.c_void_p,
            ]
            n.lib.fp2_dss_estimate_direction.restype = C.c_bool
        for case in range(3000):
            matrix = (
                rng.normal(size=(12, 12)) + 1j * rng.normal(size=(12, 12))
            ) * 0.001
            np.fill_diagonal(matrix, 2.0)
            matrix *= (1.0, 1e-38, 1e30, -1.0, 0.0)[case % 5]
            p = packed(matrix)
            angle = int(rng.integers(203))
            azimuth = rows[angle].copy()
            if case % 17 == 0:
                p.view(np.uint32)[:] = rng.integers(
                    0x7F800001, 0x7FFFFFFF, p.shape, dtype=np.uint32
                )
            outputs = []
            for n in (self.exact, self.lags):
                spectrum = np.full(107, -1.0, np.float32)
                weights = np.full(24, -1.0, np.float32)
                direction = np.full(3, -1.0, np.float32)
                ok = n.lib.fp2_dss_estimate_direction(
                    C.addressof(grid),
                    angle,
                    p.ctypes.data,
                    azimuth.ctypes.data,
                    elevation.ctypes.data,
                    107,
                    True,
                    spectrum.ctypes.data,
                    weights.ctypes.data,
                    direction.ctypes.data,
                )
                outputs.append(
                    (ok, spectrum.tobytes(), weights.tobytes(), direction.tobytes())
                )
            self.assertEqual(*outputs)
