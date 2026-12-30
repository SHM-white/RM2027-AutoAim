"""Unit tests for the offline EKF tuning audit."""

import io
import json
import math
import unittest
from contextlib import redirect_stderr, redirect_stdout

from tools.ekf_tuning_audit import (
    analyze_covariance_diag,
    compare_ekf_profiles,
    main,
    steady_state_kalman_1d,
)


class CovarianceTests(unittest.TestCase):
    def test_diagonal(self):
        result = analyze_covariance_diag([4, 1, 2], "Q")
        self.assertEqual(result["min"], 1)
        self.assertEqual(result["max"], 4)
        self.assertEqual(result["condition_number"], 4)
        self.assertEqual(result["warnings"], [])

    def test_warning_threshold(self):
        self.assertFalse(analyze_covariance_diag([1, 1e6], "R")["warnings"])
        self.assertTrue(analyze_covariance_diag([1, 1e7], "R")["warnings"])

    def test_invalid_diagonal(self):
        for values in ([], [0], [1, -1], [math.nan], [math.inf]):
            with self.subTest(values=values), self.assertRaises(ValueError):
                analyze_covariance_diag(values, "Q")


class KalmanTests(unittest.TestCase):
    def test_riccati_and_settling(self):
        for q, r in ((0.01, 1), (1, 1), (10, 0.5)):
            with self.subTest(q=q, r=r):
                result = steady_state_kalman_1d(q, r, 0.02)
                p, k = result["p_steady"], result["K"]
                self.assertAlmostEqual(k, p / (p + r))
                self.assertAlmostEqual(p, (1 - k) * p + q)
                self.assertAlmostEqual(math.exp(-0.02 / result["tau_s"]), 1 - k)
                frames = result["settling_frames_95"]
                self.assertLessEqual((1 - k) ** frames, 0.05)
                self.assertGreater((1 - k) ** (frames - 1), 0.05)

    def test_profile_changes(self):
        base = dict(q_pos=0.01, r_meas=1, dt_s=0.02)
        for q, r in ((0.04, 1), (0.01, 0.25)):
            with self.subTest(q=q, r=r):
                diff = compare_ekf_profiles(base, dict(base, q_pos=q, r_meas=r))
                self.assertEqual(diff["q_pos_ratio"], q / base["q_pos"])
                self.assertEqual(diff["r_meas_ratio"], r / base["r_meas"])
                self.assertGreater(diff["gain_delta"], 0)
                self.assertLess(diff["tau_s_delta"], 0)
                self.assertLess(diff["settling_frames_95_delta"], 0)


class CliTests(unittest.TestCase):
    args = ["--q-pos", "0.01", "--r-meas", "1", "--fps", "50"]

    def test_json(self):
        output = io.StringIO()
        with redirect_stdout(output):
            self.assertEqual(main(self.args + ["--compare-q-pos", "0.04", "--json"]), 0)
        result = json.loads(output.getvalue())
        self.assertEqual(result["base"]["dt_s"], 0.02)
        self.assertEqual(result["q_pos_ratio"], 4)
        self.assertEqual(result["r_meas_ratio"], 1)

    def test_invalid_arguments(self):
        for flag, value in (("--fps", "0"), ("--q-pos", "-1"), ("--r-meas", "nan"),
                            ("--compare-q-pos", "bad"), ("--compare-r-meas", "0")):
            with self.subTest(flag=flag), redirect_stderr(io.StringIO()):
                self.assertEqual(main(self.args + [flag, value]), 1)


if __name__ == "__main__":
    unittest.main()
