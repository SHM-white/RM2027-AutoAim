"""Unit tests for the offline soft-sphere analyzer."""

import io
import json
import math
import unittest
from contextlib import redirect_stdout

if __package__:
    from . import kinematic_sensitivity as ks
else:
    import kinematic_sensitivity as ks


class KinematicSensitivityTests(unittest.TestCase):
    def test_parabola(self):
        speed, angle = 8.0, 0.4
        times, xs, zs = ks.simulate_sphere(speed, angle)
        self.assertEqual(len(times), 3001)
        for t, x, z in zip(times, xs, zs):
            self.assertAlmostEqual(x, speed * math.cos(angle) * t, delta=1e-5)
            self.assertAlmostEqual(z, speed * math.sin(angle) * t - 4.903325 * t**2, delta=1e-5)

    def test_drag_reduces_range(self):
        _, free, _ = ks.simulate_sphere(8, 0.4)
        _, damped, _ = ks.simulate_sphere(8, 0.4, drag_coeff=0.3)
        self.assertLess(damped[-1], free[-1])
        self.assertAlmostEqual(damped[-1], 8 * math.cos(0.4) * (1 - math.exp(-0.9)) / 0.3)

    def test_lower_arc_and_reachability(self):
        x, z, v, g = 4.0, 0.5, 8.0, 9.80665
        discriminant = v**4 - g * (g * x**2 + 2 * z * v**2)
        expected = math.atan((v**2 - math.sqrt(discriminant)) / (g * x))
        self.assertAlmostEqual(ks.elevation_for_range_height(x, z, v), expected, places=10)
        self.assertAlmostEqual(ks.elevation_for_range_height(v**2 / g, 0, v), math.pi / 4)
        self.assertIsNone(ks.elevation_for_range_height(7, 0, v))
        self.assertIsNone(ks.elevation_for_range_height(4, 0, v, drag_coeff=2))

    def test_speed_and_timing_offsets(self):
        result = ks.sensitivity_sweep(4, 0, 8, latency_delta_ms=12, lateral_speed_mps=1.5)
        angle = math.asin(9.80665 * 4 / 64) / 2
        flight = 4 / (8 * math.cos(angle))
        self.assertAlmostEqual(result["elevation_deg"], math.degrees(angle))
        self.assertAlmostEqual(result["flight_time_ms"], flight * 1000)
        for sign, speed in (("minus", 7.5), ("plus", 8.5)):
            expected = 4.903325 * flight**2 * (1 - (8 / speed)**2)
            self.assertAlmostEqual(result["speed_height_offset_m"][sign], expected)
        self.assertNotIn("drag_height_offset_m", result)
        self.assertEqual(result["latency_lead_offset_m"], {"minus": -0.018, "plus": 0.018})

    def test_drag_offsets(self):
        result = ks.sensitivity_sweep(4, 0.5, 8, drag_coeff=0.2)
        angle = math.radians(result["elevation_deg"])
        vx, vz = 8 * math.cos(angle), 8 * math.sin(angle)
        t = 4 / vx
        offsets = result["drag_height_offset_m"]
        self.assertGreater(offsets["minus"], 0)
        self.assertLess(offsets["plus"], 0)
        self.assertAlmostEqual(offsets["minus"], vz * t - 4.903325 * t**2 - 0.5)
        time = -math.log(1 - 0.4 * t) / 0.4
        self.assertAlmostEqual(offsets["plus"], (vz + 9.80665 / 0.4) * t - 9.80665 * time / 0.4 - 0.5)

    def test_cli_json(self):
        output = io.StringIO()
        with redirect_stdout(output):
            ks.main(["--distance", "4", "--height", "0.5", "--speed", "8", "--drag", "0.2",
                     "--speed-delta", "0.3", "--latency-delta", "15", "--lateral-speed", "2", "--json"])
        self.assertEqual(json.loads(output.getvalue()), ks.sensitivity_sweep(
            4, 0.5, 8, drag_coeff=0.2, speed_delta_mps=0.3, latency_delta_ms=15, lateral_speed_mps=2))


if __name__ == "__main__":
    unittest.main()
