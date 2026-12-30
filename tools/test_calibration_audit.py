"""Unit tests for the offline calibration audit."""

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest

if __package__:
    from . import calibration_audit as audit
else:
    import calibration_audit as audit


IDENTITY = [1, 0, 0, 0, 1, 0, 0, 0, 1]
Z90 = [0, -1, 0, 1, 0, 0, 0, 0, 1]
CAMERA = [800, 0, 320, 0, 800, 240, 0, 0, 1]
DISTORTION = [-0.1, 0.02, 0, 0, 0.01]


class CalibrationMathTests(unittest.TestCase):
    def test_intrinsics(self):
        result = audit.analyze_intrinsics(CAMERA, DISTORTION)
        self.assertEqual((result["cx"], result["cy"]), (320, 240))
        self.assertEqual(result["aspect_ratio"], 1)
        self.assertEqual(result["warnings"], [])
        result = audit.analyze_intrinsics([840, *CAMERA[1:]], [-1.1, 0, 0, 0])
        self.assertEqual(len(result["warnings"]), 2)

    def test_invalid_intrinsics(self):
        for index, value in [(0, 0), (1, 1), (2, float("nan")), (4, -1)]:
            matrix = CAMERA.copy()
            matrix[index] = value
            with self.subTest(index=index), self.assertRaises(ValueError):
                audit.analyze_intrinsics(matrix, DISTORTION)
        with self.assertRaises(ValueError):
            audit.analyze_intrinsics(CAMERA, [0, 0, 0])

    def test_rotation(self):
        result = audit.analyze_rotation(Z90)
        self.assertEqual(result["determinant"], 1)
        self.assertEqual(result["orthogonality_error"], 0)
        self.assertAlmostEqual(result["angle_deg"], 90)
        self.assertEqual(result["euler_zyx_deg"], (90, 0, 0))
        self.assertAlmostEqual(audit.rotation_angle_deg(IDENTITY, IDENTITY), 0)
        self.assertAlmostEqual(audit.rotation_angle_deg(IDENTITY, Z90), 90)

    def test_reject_shear_and_reflection(self):
        for matrix in ([1, 1, 0, 0, 1, 0, 0, 0, 1], [-1, *IDENTITY[1:]]):
            with self.subTest(matrix=matrix), self.assertRaises(ValueError):
                audit.analyze_rotation(matrix)

    def test_projection(self):
        project = audit.project_pinhole_brown_conrady
        self.assertEqual(project((0, 0, 3), CAMERA, DISTORTION), (320, 240))
        u, v = project((1, 2, 4), CAMERA, DISTORTION)
        opposite = project((-1, -2, 4), CAMERA, DISTORTION)
        self.assertAlmostEqual(u + opposite[0], 640)
        self.assertAlmostEqual(v + opposite[1], 480)
        self.assertLess(u, 520)
        self.assertGreater(u, 320)
        u, v = project((1, 0, 2), CAMERA, [0, 0, 0.01, 0.02])
        self.assertAlmostEqual(u, 732)
        self.assertAlmostEqual(v, 242)
        with self.assertRaises(ValueError):
            project((1, 2, 0), CAMERA, DISTORTION)


class CalibrationFileTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.base = Path(directory.name) / "base.yaml"
        self.target = Path(directory.name) / "target.yaml"
        self.write_config(self.base, CAMERA, IDENTITY, [0, 0, 0])
        self.write_config(self.target, [810, 0, 322, 0, 805, 237, 0, 0, 1], Z90, [0.3, 0.4, 0])

    @staticmethod
    def write_config(path, camera, rotation, translation):
        path.write_text(f"camera_matrix: {camera}\n"
                        f"distort_coeffs: {DISTORTION}\n"
                        f"R_gimbal2imubody: {IDENTITY}\n"
                        f"R_camera2gimbal: {rotation}\n"
                        f"t_camera2gimbal: {translation}\n", encoding="utf-8")

    def test_compare(self):
        delta = audit.compare_configs(self.base, self.target)
        self.assertEqual([delta[k] for k in ("dfx", "dfy", "dcx", "dcy")], [10, 5, 2, -3])
        self.assertAlmostEqual(delta["R_gimbal2imubody_deg"], 0)
        self.assertAlmostEqual(delta["R_camera2gimbal_deg"], 90)
        self.assertAlmostEqual(delta["t_camera2gimbal_l2"], 0.5)

    def run_json(self, *args):
        with redirect_stdout(io.StringIO()) as output:
            status = audit.main(["--json", *map(str, args)])
        return status, json.loads(output.getvalue())

    def test_json_comparison(self):
        status, reports = self.run_json(self.target, "--compare", self.base)
        self.assertEqual(status, 0)
        self.assertEqual(reports[0]["path"], str(self.base))
        self.assertEqual(reports[1]["delta"]["dfx"], 10)

    def test_cli_errors(self):
        self.write_config(self.target, CAMERA, [-1, *IDENTITY[1:]], [0, 0, 0])
        self.write_config(self.base, [0, *CAMERA[1:]], IDENTITY, [0, 0, 0])
        status, reports = self.run_json(self.base, self.target, self.base.with_name("missing.yaml"))
        self.assertEqual(status, 1)
        self.assertEqual(len(reports), 3)
        for report in reports:
            self.assertIn("error", report)


if __name__ == "__main__":
    unittest.main()
