import io
import json
import math
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

if __package__:
    from .camera_fov_planner import compute_fov, main, plan_optical_budget
else:
    from camera_fov_planner import compute_fov, main, plan_optical_budget


class CameraFovPlannerTests(unittest.TestCase):
    def test_fov_with_distinct_focal_lengths(self):
        fov = compute_fov(720, 540, 1440, 1080)
        self.assertAlmostEqual(fov["hfov_deg"], 90)
        self.assertAlmostEqual(fov["vfov_deg"], 90)
        self.assertAlmostEqual(fov["dfov_deg"], math.degrees(math.acos(-1 / 3)))

    def test_distance_scaling(self):
        near = plan_optical_budget(1000, 800, 1440, 1080, distance_m=4)
        far = plan_optical_budget(1000, 800, 1440, 1080, distance_m=8)
        self.assertAlmostEqual(near["mm_per_px_x"], 4)
        self.assertAlmostEqual(near["mm_per_px_y"], 5)
        self.assertAlmostEqual(near["width_px"], 33.75)
        self.assertAlmostEqual(near["height_px"], 25)
        for key in ("mm_per_px_x", "mm_per_px_y"):
            self.assertAlmostEqual(far[key], 2 * near[key])
        for key in ("width_px", "height_px", "smear_px"):
            self.assertAlmostEqual(far[key], near[key] / 2)

    def test_exposure_scaling(self):
        short = plan_optical_budget(1000, 800, 1440, 1080, exposure_ms=5)
        long = plan_optical_budget(1000, 800, 1440, 1080, exposure_ms=10)
        self.assertAlmostEqual(short["smear_px"], 2.5)
        self.assertAlmostEqual(long["smear_px"], 2 * short["smear_px"])

    def test_warning_thresholds(self):
        limit = plan_optical_budget(1000, 384, 1440, 1080, exposure_ms=6)
        self.assertEqual(limit["flags"], {
            "low_panel_resolution": False, "high_motion_blur": False,
        })
        low = plan_optical_budget(1000, 383, 1440, 1080, exposure_ms=6)
        blur = plan_optical_budget(1000, 384, 1440, 1080, exposure_ms=7)
        self.assertTrue(low["flags"]["low_panel_resolution"])
        self.assertFalse(low["flags"]["high_motion_blur"])
        self.assertTrue(blur["flags"]["high_motion_blur"])
        self.assertFalse(blur["flags"]["low_panel_resolution"])

    def test_yaml_cli_json(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "camera.yaml"
            path.write_text("camera_matrix: [720, 0, 720, 0, 540, 540, 0, 0, 1]\n",
                            encoding="utf-8")
            output = io.StringIO()
            with redirect_stdout(output):
                status = main(["--config", str(path), "--distance", "3", "--json"])
        self.assertEqual(status, 0)
        result = json.loads(output.getvalue())
        self.assertAlmostEqual(result["hfov_deg"], 90)
        self.assertAlmostEqual(result["vfov_deg"], 90)
        self.assertAlmostEqual(result["width_px"], 32.4)
        self.assertAlmostEqual(result["height_px"], 22.5)


if __name__ == "__main__":
    unittest.main()
