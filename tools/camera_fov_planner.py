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


def load_intrinsics(path):
    data, _ = parse_yaml_with_duplicates(Path(path).read_text(encoding="utf-8"))
    matrix = data.get("camera_matrix")
    if not isinstance(matrix, list) or len(matrix) != 9:
        raise ValueError("expected camera_matrix with nine entries")
    return matrix[0], matrix[4]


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


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help="YAML file containing camera_matrix")
    parser.add_argument("--fx", type=float, help="horizontal focal length in pixels")
    parser.add_argument("--fy", type=float, help="vertical focal length in pixels")
    parser.add_argument("--width", type=int, default=1440)
    parser.add_argument("--height", type=int, default=1080)
    parser.add_argument("--distance", type=float, default=4.0, help="panel distance in metres")
    parser.add_argument("--exposure-ms", type=float, default=5.0)
    parser.add_argument("--speed", type=float, default=2.0, help="horizontal speed in m/s")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    fx, fy = args.fx, args.fy
    try:
        if args.config is not None:
            if fx is not None or fy is not None:
                parser.error("--config cannot be combined with --fx or --fy")
            fx, fy = load_intrinsics(args.config)
        elif fx is None or fy is None:
            parser.error("provide --config or both --fx and --fy")
        result = plan_optical_budget(
            fx, fy, args.width, args.height, distance_m=args.distance,
            exposure_ms=args.exposure_ms, relative_speed_mps=args.speed,
        )
    except (OSError, ValueError) as exc:
        parser.error(str(exc))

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
