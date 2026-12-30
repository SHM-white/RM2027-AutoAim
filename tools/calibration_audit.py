#!/usr/bin/env python3
"""Audit and compare camera calibrations in the project's YAML subset."""

import argparse
import importlib.util
import json
import math
from pathlib import Path


# Resolve the sibling even when this file is imported directly by path.
_spec = importlib.util.spec_from_file_location(
    "validate_configs_and_protocol",
    Path(__file__).resolve().with_name("validate_configs_and_protocol.py"),
)
validator = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(validator)

ROTATIONS = ("R_gimbal2imubody", "R_camera2gimbal")
SO3_TOL = 1e-3


def _vector(values, name, *sizes):
    if (not isinstance(values, (list, tuple)) or len(values) not in sizes
            or not all(validator._finite(v) for v in values)):
        raise ValueError(f"{name} requires {' or '.join(map(str, sizes))} finite numbers")
    return tuple(map(float, values))


def _matrix(values, name):
    if (isinstance(values, (list, tuple)) and len(values) == 3
            and all(isinstance(row, (list, tuple)) and len(row) == 3 for row in values)):
        values = [v for row in values for v in row]
    return _vector(values, name, 9)


def project_pinhole_brown_conrady(point_3d, camera_matrix, distort_coeffs):
    """Project a camera-frame point using k1, k2, p1, p2 and optional k3."""
    X, Y, Z = _vector(point_3d, "point_3d", 3)
    if Z <= 0:
        raise ValueError("projection requires positive depth")
    fx, skew, cx, _, fy, cy, *_ = _matrix(camera_matrix, "camera_matrix")
    coeffs = _vector(distort_coeffs, "distort_coeffs", 4, 5)
    k1, k2, p1, p2 = coeffs[:4]
    k3 = coeffs[4] if len(coeffs) == 5 else 0.0
    x, y = X / Z, Y / Z
    r2 = x*x + y*y
    radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
    xd = x * radial + 2*p1*x*y + p2 * (r2 + 2*x*x)
    yd = y * radial + p1 * (r2 + 2*y*y) + 2*p2*x*y
    return _vector((fx * xd + skew * yd + cx, fy * yd + cy), "projection", 2)


def analyze_intrinsics(camera_matrix, distort_coeffs):
    matrix = _matrix(camera_matrix, "camera_matrix")
    coeffs = _vector(distort_coeffs, "distort_coeffs", 4, 5)
    fx, skew, cx, lower, fy, cy, *bottom = matrix
    if min(fx, fy, cx, cy) <= 0:
        raise ValueError("fx, fy, cx and cy must be positive")
    if abs(skew) > 1e-6 or lower != 0 or bottom != [0, 0, 1]:
        raise ValueError("expected upper triangular camera_matrix with near-zero skew and last row [0, 0, 1]")
    ratio = fx / fy
    if not math.isfinite(ratio) or ratio <= 0:
        raise ValueError("invalid fx/fy")
    warnings = []
    if not 0.98 <= ratio <= 1.02:
        warnings.append("fx/fy deviates from 1 by more than 2%")
    if abs(coeffs[0]) > 1:
        warnings.append("|k1| exceeds 1.0")
    center = project_pinhole_brown_conrady((0, 0, 1), matrix, coeffs)
    if center != (cx, cy):
        raise ValueError("center ray misses the principal point")
    project_pinhole_brown_conrady((0.5, 0.5, 1), matrix, coeffs)
    return dict(fx=fx, fy=fy, cx=cx, cy=cy, skew=skew, aspect_ratio=ratio,
                distortion_count=len(coeffs), max_abs_distortion=max(map(abs, coeffs)),
                warnings=warnings)


def _angle(trace):
    cosine = max(-1.0, min(1.0, (trace - 1) / 2))
    return math.degrees(math.acos(cosine))


def analyze_rotation(matrix):
    r = _matrix(matrix, "rotation")
    det = validator.determinant_3x3(r)
    error = validator.orthogonality_error(r)
    if not (abs(det - 1) <= SO3_TOL and error <= SO3_TOL):
        raise ValueError(f"invalid SO(3) matrix (det={det:.8g}, orthogonality error={error:.6g})")
    return dict(determinant=det, orthogonality_error=error,
                angle_deg=_angle(r[0] + r[4] + r[8]), euler_zyx_deg=validator.euler_zyx_deg(r))


def rotation_angle_deg(r1, r2):
    """The Frobenius inner product equals trace(R1^T R2)."""
    a, b = _matrix(r1, "r1"), _matrix(r2, "r2")
    return 0.0 if a == b else _angle(math.fsum(x * y for x, y in zip(a, b)))


def _audit(path):
    data, _ = validator.parse_yaml_with_duplicates(Path(path).read_text(encoding="utf-8"))
    intrinsics = analyze_intrinsics(data.get("camera_matrix"), data.get("distort_coeffs"))
    rotations = {}
    for key in ROTATIONS:
        try:
            rotations[key] = analyze_rotation(data.get(key))
        except ValueError as exc:
            raise ValueError(f"{key} {exc}") from exc
    translation = _vector(data.get("t_camera2gimbal"), "t_camera2gimbal", 3)
    report = dict(path=str(path), intrinsics=intrinsics, rotations=rotations,
                  t_camera2gimbal=translation)
    return data, report


def _deltas(base, target):
    left, a = base
    right, b = target
    changes = {"d" + k: b["intrinsics"][k] - a["intrinsics"][k]
               for k in ("fx", "fy", "cx", "cy")}
    for key in ROTATIONS:
        changes[key + "_deg"] = rotation_angle_deg(left[key], right[key])
    distance = math.dist(a["t_camera2gimbal"], b["t_camera2gimbal"])
    if not math.isfinite(distance):
        raise ValueError("non-finite translation difference")
    changes["t_camera2gimbal_l2"] = distance
    return changes


def compare_configs(base_path, target_path):
    """Return target minus base in pixels, rotation angles in degrees and L2 distance."""
    return _deltas(_audit(base_path), _audit(target_path))


def _format_report(report, markdown=False):
    heading = "## " if markdown else ""
    detail = "- " if markdown else "  "
    if "error" in report:
        if markdown:
            return f"## FAIL {report['path']}\n\n- {report['error']}"
        return f"FAIL {report['path']} — {report['error']}"
    intr = report["intrinsics"]
    lines = [f"{heading}{'WARN' if intr['warnings'] else 'PASS'} {report['path']}"]
    if markdown:
        lines.append("")
    lines.append(detail + " ".join(f"{k}={v:.8g}" for k, v in intr.items() if k != "warnings"))
    for warning in intr["warnings"]:
        lines.append(f"{detail}WARN {warning}")
    for key, r in report["rotations"].items():
        angles = ", ".join(f"{v:.5f}" for v in r["euler_zyx_deg"])
        lines.append(f"{detail}{key} det={r['determinant']:.8g} "
                     f"orthogonality error={r['orthogonality_error']:.6g} "
                     f"angle={r['angle_deg']:.5f}° ZYX=({angles})°")
    lines.append(f"{detail}t_camera2gimbal={report['t_camera2gimbal']}")
    if "delta" in report:
        lines.append(detail + "Delta " + " ".join(f"{k}={v:.8g}" for k, v in report["delta"].items()))
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path, metavar="YAML")
    parser.add_argument("--compare", type=Path, metavar="BASE_YAML")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--strict", action="store_true",
                        help="exit with status 1 if any calibration reports warnings")
    parser.add_argument("--md-out", type=Path, metavar="PATH",
                        help="also write the Markdown report to PATH")
    parser.add_argument("--json-out", type=Path, metavar="PATH",
                        help="also write the JSON report to PATH")
    args = parser.parse_args(argv)
    base = None
    reports = []
    paths = [args.compare, *args.paths] if args.compare else args.paths
    for index, path in enumerate(paths):
        try:
            audit = _audit(path)
            report = audit[1]
            if args.compare and index == 0:
                base = audit
            elif base:
                report["delta"] = _deltas(base, audit)
        except (OSError, ValueError, OverflowError, RecursionError) as exc:
            report = dict(path=str(path), error=str(exc))
        reports.append(report)
    if args.md_out is not None:
        sections = [_format_report(report, markdown=True) for report in reports]
        markdown = "# Calibration audit\n\n" + "\n\n".join(sections) + "\n"
        try:
            args.md_out.parent.mkdir(parents=True, exist_ok=True)
            args.md_out.write_text(markdown, encoding="utf-8")
        except OSError as exc:
            parser.error(f"cannot write --md-out {args.md_out}: {exc}")
    if args.json_out is not None:
        try:
            args.json_out.parent.mkdir(parents=True, exist_ok=True)
            args.json_out.write_text(json.dumps(reports, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        except OSError as exc:
            parser.error(f"cannot write --json-out {args.json_out}: {exc}")
    if args.json:
        print(json.dumps(reports, indent=2, allow_nan=False))
    else:
        for report in reports:
            print(_format_report(report))
    return int(any(
        "error" in report or (args.strict and report["intrinsics"]["warnings"])
        for report in reports
    ))


if __name__ == "__main__":
    raise SystemExit(main())
