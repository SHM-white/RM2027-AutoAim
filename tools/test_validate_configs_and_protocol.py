"""Unit tests for the offline config and UART validator."""

import contextlib
import io
import json
import math
from pathlib import Path
import struct
import tempfile
import unittest

if __package__:
    from . import validate_configs_and_protocol as validator
else:
    import validate_configs_and_protocol as validator


ROOT = Path(__file__).resolve().parents[1]
IDENTITY = [1, 0, 0, 0, 1, 0, 0, 0, 1]
CAMERA = [800, 0, 320, 0, 800, 240, 0, 0, 1]


class YamlTests(unittest.TestCase):
    def test_nested_comments_quotes_and_numbers(self):
        data, duplicates = validator.parse_yaml_with_duplicates(
            r"""# full line
remote_logger:
  name: 'it''s #1' # comment
  other: "a \"#\" b"
  ports:
    enabled: true
    local: FALSE
    id: "2bdf:0001"
terms: [9e6, 1e-4, +2, -.25, 3., 'x,y', "#[]"] # ]
path: assets/file.onnx
"""
        )
        self.assertEqual(duplicates, [])
        logger = data["remote_logger"]
        self.assertEqual(logger["name"], "it's #1")
        self.assertEqual(logger["other"], 'a "#" b')
        self.assertEqual(logger["ports"], {"enabled": True, "local": False, "id": "2bdf:0001"})
        self.assertEqual(data["terms"], [9000000.0, 0.0001, 2, -0.25, 3.0, "x,y", "#[]"])
        self.assertIsInstance(data["terms"][2], int)
        self.assertEqual(data["path"], "assets/file.onnx")

    def test_array_continuations_and_block_lists(self):
        data, duplicates = validator.parse_yaml_with_duplicates(
            "a: [1, # ]\n  2,\n  [3, 4],\n]\n"
            "b:\n  - -1\n  - 'a#b'\n  - [2, 3]\n"
            "c:\n- true\n- false\nnext: []\n"
        )
        self.assertEqual(data, {"a": [1, 2, [3, 4]], "b": [-1, "a#b", [2, 3]],
                                "c": [True, False], "next": []})
        self.assertEqual(duplicates, [])

    def test_inline_flow_mappings(self):
        data, duplicates = validator.parse_yaml_with_duplicates(
            """roi: {x: 420, y: 50, width: 600, height: 600}
metadata: {'a:b,c': "left: right, #1", nested: {label: 'one, two: three',
  values: [1, {enabled: true, tags: ["{x,y}", 2]}]}}
"""
        )
        self.assertEqual(duplicates, [])
        self.assertEqual(data["roi"], {"x": 420, "y": 50, "width": 600, "height": 600})
        self.assertEqual(data["metadata"], {
            "a:b,c": "left: right, #1",
            "nested": {"label": "one, two: three",
                       "values": [1, {"enabled": True, "tags": ["{x,y}", 2]}]},
        })

    def test_flow_mapping_duplicates(self):
        data, duplicates = validator.parse_yaml_with_duplicates("roi: {x: 1, x: 2}")
        self.assertEqual(data, {"roi": {"x": 2}})
        self.assertEqual(duplicates, [(1, "roi.x")])
        data, duplicates = validator.parse_yaml_with_duplicates(
            "{key: 1, key: 2, nested: {x: 3,\n  # comment\n  'x': 4}}"
        )
        self.assertEqual(data, {"key": 2, "nested": {"x": 4}})
        self.assertEqual(duplicates, [(1, "key"), (3, "nested.x")])

    def test_duplicate_scope_and_physical_lines(self):
        data, duplicates = validator.parse_yaml_with_duplicates(
            "a:\n  x: [1,\n      2]\n  # comment\n  x: 3\n"
            "b:\n  x: 4\n  x: 5\na:\n  x: 6\n"
        )
        self.assertEqual(data, {"a": {"x": 6}, "b": {"x": 5}})
        self.assertEqual(duplicates, [(5, "a.x"), (8, "b.x"), (9, "a")])
        normal = validator.validate_config(data, duplicates)
        self.assertEqual(normal["status"], "WARN")
        self.assertEqual([issue["code"] for issue in normal["issues"]], ["DUPLICATE_KEY"] * 3)
        strict = validator.validate_config(data, duplicates, strict=True)
        self.assertEqual(strict["status"], "FAIL")
        self.assertEqual(strict["issues"][0]["line"], 5)

    def test_parse_errors(self):
        for text in ("missing colon", "a: [1, 2", "a: 1]", "a: [1,,2]", 'a: "unclosed',
                     "a: 1\n  b: 2", "a:\n    b: 2\n  c: 3"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                validator.parse_yaml_with_duplicates(text)


class MatrixTests(unittest.TestCase):
    def test_determinant_and_frobenius_norm(self):
        self.assertEqual(validator.determinant_3x3(IDENTITY), 1)
        self.assertEqual(validator.orthogonality_error(IDENTITY), 0)
        self.assertEqual(validator.determinant_3x3([1, 2, 3, 0, 1, 4, 5, 6, 0]), 1)
        shear = [1, 1, 0, 0, 1, 0, 0, 0, 1]
        self.assertAlmostEqual(validator.orthogonality_error(shear), math.sqrt(3))
        reflection = [-1, 0, 0, 0, 1, 0, 0, 0, 1]
        self.assertEqual(validator.determinant_3x3(reflection), -1)
        self.assertEqual(validator.orthogonality_error(reflection), 0)

    def test_zyx_axis_order_and_singularity(self):
        for rotation, expected in (
            (IDENTITY, (0, 0, 0)),
            ([0, -1, 0, 1, 0, 0, 0, 0, 1], (90, 0, 0)),
            ([1, 0, 0, 0, 0, 1, 0, -1, 0], (0, 0, -90)),
            ([0, 0, 1, 0, 1, 0, -1, 0, 0], (0, 90, 0)),
        ):
            with self.subTest(expected=expected):
                for angle, target in zip(validator.euler_zyx_deg(rotation), expected):
                    self.assertAlmostEqual(angle, target)


class ConfigTests(unittest.TestCase):
    def test_optional_keys_and_valid_boundaries(self):
        self.assertEqual(validator.validate_config({})["status"], "PASS")
        data = {
            "camera_matrix": CAMERA, "R_gimbal2imubody": IDENTITY, "R_camera2gimbal": IDENTITY,
            "t_camera2gimbal": [2, 0, 0], "t_muzzle2gimbal": [0, 0, 0],
            "ekf_p0_normal": [0] * 11, "ekf_nis_bad_rate": 1, "ekf_nis_window": 1,
            "gain": 0, "min_confidence": 1, "exposure_ms": 0.1, "roi": {"width": 1},
        }
        for length in (4, 5, 8, 12, 14):
            data["distort_coeffs"] = [0] * length
            report = validator.validate_config(data)
            self.assertEqual(report["status"], "PASS", report)
            self.assertEqual(len(report["issues"]), 2)
            for note in report["issues"]:
                self.assertEqual(note["level"], "INFO")
                for angle in ("yaw=", "pitch=", "roll="):
                    self.assertIn(angle, note["message"])

    def test_camera_intrinsics(self):
        for index, value in ((0, 0), (2, -1), (4, 0), (5, 0), (6, 1), (7, 1),
                             (8, 0), (0, 399), (0, 1601), (1, math.inf)):
            with self.subTest(index=index, value=value):
                camera = CAMERA.copy()
                camera[index] = value
                self.assertEqual(validator.validate_config({"camera_matrix": camera})["status"], "FAIL")
        for fx in (400, 1600):
            camera = [fx, *CAMERA[1:]]
            self.assertEqual(validator.validate_config({"camera_matrix": camera})["status"], "PASS")

    def test_rotation_and_translation_levels(self):
        for shear, expected in ((0.0001, "PASS"), (0.002, "WARN"), (0.02, "FAIL")):
            matrix = IDENTITY.copy()
            matrix[1] = shear
            with self.subTest(shear=shear):
                report = validator.validate_config({"R_camera2gimbal": matrix})
                self.assertEqual(report["status"], expected)
        reflection = [-1, *IDENTITY[1:]]
        report = validator.validate_config({"R_gimbal2imubody": reflection})
        self.assertEqual(report["status"], "FAIL")
        self.assertIn("ROTATION_DETERMINANT", [i["code"] for i in report["issues"]])
        for key in ("t_camera2gimbal", "t_muzzle2gimbal"):
            self.assertEqual(validator.validate_config({key: [1.5, 1.5, 0]})["status"], "WARN")

    def test_bad_vectors_and_scalars(self):
        cases = {
            "camera_matrix": [CAMERA[:-1], "invalid"],
            "distort_coeffs": [[0] * 6, [0, 0, "1", 0]],
            "R_camera2gimbal": [[0] * 8, [math.nan] * 9],
            "t_camera2gimbal": [[0, 0], [0, 0, math.inf]],
            "t_muzzle2gimbal": [[0, False, 1]],
            "ekf_p0_custom": [[0] * 10, [0] * 10 + [-0.1], [math.nan] * 11],
            "ekf_nis_bad_rate": [0, 1.1], "ekf_nis_window": [0, 0.99],
            "exposure_ms": [0, -1], "gain": [-1, True], "min_confidence": [0, 1.1],
            "roi": [{"width": 0}, {"height": -1}],
        }
        for key in ("ekf_r_yaw", "ekf_r_pitch", "ekf_r_distance_base", "ekf_r_armor_yaw_base"):
            cases[key] = [0, -1, math.inf, None]
        for key, values in cases.items():
            for value in values:
                with self.subTest(key=key, value=value):
                    self.assertEqual(validator.validate_config({key: value})["status"], "FAIL")

    def test_asset_root_and_opt_in(self):
        path = ROOT / "configs/sentry.yaml"
        data = {"model": "tools/crc.cpp", "classify_model": "tools/crc.hpp",
                "detector_model_path": "io/vision_protocol.hpp"}
        self.assertEqual(validator.validate_config(data, path=path, check_assets=True)["status"], "PASS")
        data["model"] = ""
        self.assertEqual(validator.validate_config(data, path=path)["status"], "PASS")
        report = validator.validate_config(data, path=path, check_assets=True)
        self.assertEqual(report["status"], "WARN")
        self.assertEqual(report["issues"][0]["code"], "MISSING_ASSET")

    def test_repository_configs_json(self):
        names = ("sentry.yaml", "sentry_sim.yaml", "sentry_mujoco.yaml")
        paths = [str(ROOT / "configs" / name) for name in names]
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = validator.main(["configs", *paths, "--json"])
        report = json.loads(output.getvalue())
        self.assertEqual(code, 0, report)
        self.assertEqual([entry["path"] for entry in report["files"]], paths)
        self.assertEqual(report["summary"]["FAIL"], 0)

    def test_diff_json(self):
        quarter_turn = [0, -1, 0, 1, 0, 0, 0, 0, 1]
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory) / "base.yaml"
            target = Path(directory) / "target.yaml"
            base.write_text(
                "roi: {x: 420, width: 600}\n"
                f"R_camera2gimbal: {IDENTITY}\nR_gimbal2imubody: {IDENTITY}\n",
                encoding="utf-8",
            )
            target.write_text(
                "roi:\n  y: 50\n  width: 640\n"
                f"R_camera2gimbal: {quarter_turn}\nR_gimbal2imubody: {IDENTITY}\n",
                encoding="utf-8",
            )
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                code = validator.main(["diff", str(base), str(target), "--json"])
        report = json.loads(output.getvalue())
        self.assertEqual(code, 0, report)
        self.assertEqual(report["only_in_base"], ["roi.x"])
        self.assertEqual(report["only_in_target"], ["roi.y"])
        self.assertEqual(report["changed"], [
            {"key": "R_camera2gimbal", "base": IDENTITY, "target": quarter_turn},
            {"key": "roi.width", "base": 600, "target": 640},
        ])
        self.assertEqual(report["rotation_deltas"], {
            "R_camera2gimbal": 90.0, "R_gimbal2imubody": 0.0,
        })


class ProtocolTests(unittest.TestCase):
    def test_real_header_sizes(self):
        expected = {"NavData": 55, "GimbalToVision": 43, "VisionToGimbal": 29}
        sizes = validator.parse_struct_sizes(ROOT / "io/vision_protocol.hpp")
        self.assertEqual(set(validator.FORMATS), set(expected))
        for name, size in expected.items():
            with self.subTest(name=name):
                self.assertEqual(sizes[name], size)
                self.assertEqual(struct.calcsize(validator.FORMATS[name]), size)

    def test_real_crc_table_and_known_vector(self):
        init, table = validator.parse_crc16(ROOT / "tools/crc.cpp")
        self.assertEqual(init, 0xffff)
        self.assertEqual(len(table), 256)
        self.assertEqual(validator.crc16_reflected(b"", init, table), init)
        self.assertEqual(validator.crc16_reflected(b"123456789", init, table), 0x6f91)

    def test_all_frames_round_trip_and_bit_flip(self):
        report = validator.validate_protocol(ROOT / "io/vision_protocol.hpp", ROOT / "tools/crc.cpp")
        self.assertEqual(report["errors"], [])
        self.assertEqual(report["status"], "PASS")
        self.assertEqual(set(report["structs"]), set(validator.FORMATS))
        for result in report["structs"].values():
            self.assertEqual(result["status"], "PASS")
            self.assertEqual(result["size"], result["header_size"])

    def test_missing_declarations_fail(self):
        declarations = ROOT / "tools/crc.hpp"
        for arguments in ({"header": declarations}, {"crc_source": declarations}):
            with self.subTest(arguments=arguments):
                report = validator.validate_protocol(**arguments)
                self.assertEqual(report["status"], "FAIL")
                self.assertTrue(report["errors"])


if __name__ == "__main__":
    unittest.main()
