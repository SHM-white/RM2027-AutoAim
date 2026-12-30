#!/usr/bin/env python3
"""Estimate pinhole field of view, panel resolution and horizontal motion blur."""

import argparse
import json
import math
from pathlib import Path

if __package__:
    from .validate_configs_and_protocol import parse_yaml_with_duplicates
else:
    from validate_configs_and_protocol import parse_yaml_with_duplicates


def _load_config(path):
    data, duplicates = parse_yaml_with_duplicates(Path(path).read_text(encoding="utf-8"))
    if duplicates:
        line, key = duplicates[0]
        raise ValueError(f"line {line}: duplicate key {key}")

    defaults = {}
    if "camera_matrix" in data:
        matrix = data["camera_matrix"]
        if not isinstance(matrix, list) or len(matrix) != 9:
            raise ValueError("expected camera_matrix with nine entries")
        if not all(type(v) in (int, float) and math.isfinite(v) for v in matrix):
            raise ValueError("camera_matrix entries must be finite numbers")
        _positive(fx=matrix[0], fy=matrix[4])
        defaults.update(fx=matrix[0], fy=matrix[4])
    if "exposure_ms" in data:
        exposure = data["exposure_ms"]
        if type(exposure) not in (int, float) or not math.isfinite(exposure) or exposure < 0:
            raise ValueError("exposure_ms must be a finite nonnegative number")
        defaults["exposure_ms"] = exposure
    if not defaults:
        raise ValueError("expected camera_matrix or exposure_ms")
    return defaults


def load_intrinsics(path):
    config = _load_config(path)
    if "fx" not in config:
        raise ValueError("expected camera_matrix with nine entries")
    return config["fx"], config["fy"]


def _positive(**values):
    for name, value in values.items():
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be a positive finite number")


def compute_fov(fx, fy, image_width, image_height):
    """Return horizontal, vertical and diagonal angles for a centered image."""
    _positive(fx=fx, fy=fy, image_width=image_width, image_height=image_height)
    x = image_width / (2 * fx)
    y = image_height / (2 * fy)
    return {
        "hfov_deg": math.degrees(2 * math.atan(x)),
        "vfov_deg": math.degrees(2 * math.atan(y)),
        "dfov_deg": math.degrees(2 * math.atan(math.hypot(x, y))),
    }


def plan_optical_budget(fx, fy, image_width, image_height, *, distance_m=4.0,
                        panel_width_m=0.135, panel_height_m=0.125,
                        exposure_ms=5.0, relative_speed_mps=2.0):
    """Project a front-facing panel moving parallel to the image's x axis."""
    fov = compute_fov(fx, fy, image_width, image_height)
    _positive(distance_m=distance_m, panel_width_m=panel_width_m,
              panel_height_m=panel_height_m)
    if not all(math.isfinite(v) and v >= 0 for v in (exposure_ms, relative_speed_mps)):
        raise ValueError("exposure and speed must be finite and nonnegative")

    mm_per_px_x = distance_m * 1000 / fx
    mm_per_px_y = distance_m * 1000 / fy
    width_px = panel_width_m * fx / distance_m
    height_px = panel_height_m * fy / distance_m
    smear_px = relative_speed_mps * exposure_ms / mm_per_px_x  # m/s × ms gives mm
    return {
        **fov,
        "mm_per_px_x": mm_per_px_x,
        "mm_per_px_y": mm_per_px_y,
        "width_px": width_px,
        "height_px": height_px,
        "smear_px": smear_px,
        "flags": {
            "low_panel_resolution": height_px < 12,
            "high_motion_blur": smear_px > 3.0,
        },
    }


def _format_markdown(result):
    lines = ["# Camera FOV planner", "", "| Metric | Value |", "| --- | ---: |"]
    lines.extend(f"| `{key}` | {value:.3f} |"
                 for key, value in result.items() if key != "flags")
    lines.extend(["", "## Warnings", ""])
    warnings = [f"- `{flag}`" for flag, active in result["flags"].items() if active]
    lines.extend(warnings or ["None."])
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, metavar="PATH",
                        help="YAML defaults for camera_matrix and exposure_ms")
    parser.add_argument("--fx", type=float, help="horizontal focal length in pixels")
    parser.add_argument("--fy", type=float, help="vertical focal length in pixels")
    parser.add_argument("--width", type=int, default=1440)
    parser.add_argument("--height", type=int, default=1080)
    parser.add_argument("--distance", type=float, default=4.0, help="panel distance in metres")
    parser.add_argument("--exposure-ms", type=float)
    parser.add_argument("--speed", type=float, default=2.0, help="horizontal speed in m/s")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--md-out", type=Path, metavar="PATH",
                        help="also write a UTF-8 Markdown report")
    parser.add_argument("--json-out", type=Path, metavar="PATH",
                        help="also write a UTF-8 JSON report")
    args = parser.parse_args(argv)
    config = {}
    if args.config is not None:
        try:
            config = _load_config(args.config)
        except (OSError, ValueError, OverflowError) as exc:
            parser.error(f"--config {args.config}: {exc}")

    fx = args.fx if args.fx is not None else config.get("fx")
    fy = args.fy if args.fy is not None else config.get("fy")
    exposure = args.exposure_ms if args.exposure_ms is not None else config.get("exposure_ms", 5.0)
    if fx is None or fy is None:
        parser.error("provide --config with camera_matrix or both --fx and --fy")
    try:
        result = plan_optical_budget(
            fx, fy, args.width, args.height, distance_m=args.distance,
            exposure_ms=exposure, relative_speed_mps=args.speed,
        )
    except (OSError, ValueError) as exc:
        parser.error(str(exc))

    if args.md_out is not None:
        try:
            args.md_out.parent.mkdir(parents=True, exist_ok=True)
            args.md_out.write_text(_format_markdown(result), encoding="utf-8")
        except OSError as exc:
            parser.error(f"--md-out {args.md_out}: {exc}")

    if args.json_out is not None:
        try:
            args.json_out.parent.mkdir(parents=True, exist_ok=True)
            args.json_out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        except OSError as exc:
            parser.error(f"--json-out {args.json_out}: {exc}")

    if args.json:
        print(json.dumps(result, indent=2))
    else:
        for key, value in result.items():
            if key != "flags":
                print(f"{key} = {value:.3f}")
        for flag, active in result["flags"].items():
            if active:
                print(f"WARNING {flag}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
