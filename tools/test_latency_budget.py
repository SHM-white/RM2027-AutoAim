import io
import json
import unittest
from contextlib import redirect_stdout

from tools.latency_budget import compute_latency_budget, default_pipeline_stages, main


class LatencyBudgetTests(unittest.TestCase):
    def test_totals_and_budget_boundary(self):
        result = compute_latency_budget(default_pipeline_stages(), budget_ms=34)
        self.assertEqual(result["total_p50_ms"], 21.5)
        self.assertEqual(result["total_p95_ms"], 34)
        self.assertFalse(result["over_budget"])

    def test_shares_and_dominant_stage(self):
        result = compute_latency_budget(default_pipeline_stages())
        shares = {row["name"]: row["share_pct"] for row in result["stages"]}
        self.assertAlmostEqual(sum(shares.values()), 100)
        self.assertAlmostEqual(shares["Inference"], 100 * 12 / 34)
        self.assertEqual(result["dominant_stage"], "Inference")

    def test_motion_errors(self):
        result = compute_latency_budget(default_pipeline_stages(),
                                        lateral_speed_mps=4, angular_rate_deg_s=60)
        self.assertAlmostEqual(result["lateral_lead_error_m"], 0.05)
        self.assertAlmostEqual(result["angular_lag_deg"], 2.04)

    def test_invalid_timings(self):
        for key in ("p50_ms", "p95_ms"):
            for value in (-1, float("nan"), float("inf")):
                with self.subTest(key=key, value=value):
                    stages = default_pipeline_stages()
                    stages[0][key] = value
                    with self.assertRaises(ValueError):
                        compute_latency_budget(stages)

    def test_over_budget_exit(self):
        with redirect_stdout(io.StringIO()):
            self.assertEqual(main(["--budget-ms", "33"]), 1)

    def test_cli_json(self):
        output = io.StringIO()
        with redirect_stdout(output):
            self.assertEqual(main(["--json"]), 0)
        self.assertEqual(json.loads(output.getvalue()),
                         compute_latency_budget(default_pipeline_stages()))


if __name__ == "__main__":
    unittest.main()
