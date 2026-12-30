#!/usr/bin/env python3
"""Offline elevation and timing sensitivity for a soft competition sphere."""

import argparse
import json
import math
from pathlib import Path


G = 9.80665


def _validate(speed, drag, *values):
    if not all(math.isfinite(v) for v in (speed, drag, *values)):
        raise ValueError("all inputs must be finite")
    if speed <= 0 or drag < 0:
        raise ValueError("speed must be positive and drag nonnegative")


def simulate_sphere(speed_mps, elevation_rad, *, drag_coeff=0.0, max_time_s=3.0, dt=0.001):
    """Return RK4 samples from launch through max_time_s, including both endpoints."""
    _validate(speed_mps, drag_coeff, elevation_rad, max_time_s, dt)
    if dt <= 0 or max_time_s < 0:
        raise ValueError("dt must be positive and max_time_s nonnegative")

    def derivative(state):
        _, _, vx, vz = state
        return vx, vz, -drag_coeff * vx, -G - drag_coeff * vz

    def advance(state, slope, step):
        return tuple(y + step * dy for y, dy in zip(state, slope))

    state = (0.0, 0.0, speed_mps * math.cos(elevation_rad), speed_mps * math.sin(elevation_rad))
    times, xs, zs = [0.0], [0.0], [0.0]
    while times[-1] < max_time_s:
        t = min(len(times) * dt, max_time_s)
        h = t - times[-1]
        k1 = derivative(state)
        k2 = derivative(advance(state, k1, h / 2))
        k3 = derivative(advance(state, k2, h / 2))
        k4 = derivative(advance(state, k3, h))
        state = tuple(y + h * (a + 2*b + 2*c + d) / 6
                      for y, a, b, c, d in zip(state, k1, k2, k3, k4))
        times.append(t)
        xs.append(state[0])
        zs.append(state[1])
    return times, xs, zs


def _crossing(distance, angle, speed, drag):
    """Exact (height, time) at a fixed x, independent of the RK4 sample grid."""
    free_time = distance / (speed * math.cos(angle))
    q = drag * free_time
    if q >= 1:
        return None  # Horizontal motion approaches v_x / drag asymptotically.
    time = -math.log1p(-q) / drag if drag else free_time
    # Evaluate (-log(1-q) - q) / q² without cancellation near zero.
    if q < 1e-3:
        factor = 0.5 + q * (1/3 + q * (1/4 + q * (1/5 + q/6)))
    else:
        factor = (-math.log1p(-q) - q) / (q * q)
    return distance * math.tan(angle) - G * free_time**2 * factor, time


def elevation_for_range_height(distance_m, delta_z_m, speed_mps, *, drag_coeff=0.0):
    """Bisect the increasing branch of height versus angle, in radians."""
    _validate(speed_mps, drag_coeff, distance_m, delta_z_m)
    if distance_m <= 0:
        raise ValueError("distance must be positive")
    a = drag_coeff * distance_m / speed_mps
    if a >= 1:
        return None
    b = G * distance_m / speed_mps**2
    # At maximum height for this distance, cos(theta) - b*sin(theta) = a.
    low = -math.acos(a)
    high = math.acos(a / math.hypot(1, b)) - math.atan(b)
    peak = _crossing(distance_m, high, speed_mps, drag_coeff)
    if peak is None or peak[0] < delta_z_m - 1e-12:
        return None
    if abs(peak[0] - delta_z_m) <= 1e-12:
        return high
    for _ in range(60):
        mid = (low + high) / 2
        point = _crossing(distance_m, mid, speed_mps, drag_coeff)
        if point is None or point[0] < delta_z_m:
            low = mid
        else:
            high = mid
    return high


def sensitivity_sweep(distance_m, delta_z_m, speed_mps, *, drag_coeff=0.0,
                      speed_delta_mps=0.5, latency_delta_ms=10.0, lateral_speed_mps=1.0):
    """Return signed offsets at fixed elevation. A missing crossing gives None."""
    _validate(speed_mps, drag_coeff, speed_delta_mps, latency_delta_ms, lateral_speed_mps)
    if not 0 <= speed_delta_mps < speed_mps or latency_delta_ms < 0:
        raise ValueError("deltas must be nonnegative and speed delta smaller than speed")
    angle = elevation_for_range_height(distance_m, delta_z_m, speed_mps, drag_coeff=drag_coeff)
    if angle is None:
        return {"reachable": False}
    height, time = _crossing(distance_m, angle, speed_mps, drag_coeff)

    def offset(speed, drag):
        point = _crossing(distance_m, angle, speed, drag)
        return None if point is None else point[0] - height

    lead = lateral_speed_mps * latency_delta_ms / 1000
    result = {
        "reachable": True,
        "elevation_deg": math.degrees(angle),
        "flight_time_ms": time * 1000,
        "speed_height_offset_m": {
            "minus": offset(speed_mps - speed_delta_mps, drag_coeff),
            "plus": offset(speed_mps + speed_delta_mps, drag_coeff),
        },
        "latency_lead_offset_m": {"minus": -lead, "plus": lead},
    }
    if drag_coeff:
        result["drag_height_offset_m"] = {
            "minus": offset(speed_mps, 0.0),
            "plus": offset(speed_mps, 2 * drag_coeff),
        }
    return result


def _markdown(result):
    if not result["reachable"]:
        return "Panel coordinates are unreachable."

    def fmt(value):
        return "unreachable" if value is None else f"{value:+.6f}"

    rows = [f"Elevation {result['elevation_deg']:.4f}° | Flight time {result['flight_time_ms']:.3f} ms"]
    for key in ("pitch_offset", "yaw_offset"):
        if key in result:
            rows.append(f"{key} = {result[key]}")
    rows.extend([
        "",
        "| Offset (m) | −Δ | +Δ |",
        "|---|---:|---:|",
    ])
    for key, label in (("speed_height_offset_m", "Speed → height"),
                       ("drag_height_offset_m", "Drag → height"),
                       ("latency_lead_offset_m", "Latency → lateral lead")):
        if key in result:
            pair = result[key]
            rows.append(f"| {label} | {fmt(pair['minus'])} | {fmt(pair['plus'])} |")
    return "\n".join(rows)


def _config_defaults(path):
    if not path.is_file():
        raise ValueError("expected an existing YAML file")
    if __package__:
        from .validate_configs_and_protocol import parse_yaml_with_duplicates
    else:
        from validate_configs_and_protocol import parse_yaml_with_duplicates

    config, duplicates = parse_yaml_with_duplicates(Path(path).read_text(encoding="utf-8"))
    if duplicates:
        raise ValueError(f"duplicate YAML keys: {duplicates}")
    if not isinstance(config, dict):
        raise ValueError("expected a YAML mapping")

    defaults = {}
    for key in ("default_bullet_speed", "pitch_offset", "yaw_offset"):
        if key in config:
            value = config[key]
            if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
                raise ValueError(f"{key} must be a finite number")
            defaults[key] = float(value)
    return defaults


def _nonnegative_mm(value):
    limit = float(value)
    if not math.isfinite(limit) or limit < 0:
        raise argparse.ArgumentTypeError("expected a finite, nonnegative limit in mm")
    return limit


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, metavar="PATH", help="YAML speed and offset defaults")
    parser.add_argument("--distance", type=float, required=True, help="horizontal distance (m)")
    parser.add_argument("--height", type=float, default=0.0, help="panel height above launch (m)")
    parser.add_argument("--speed", type=float, help="launch speed (m/s), overrides default_bullet_speed")
    parser.add_argument("--pitch-offset", type=float, help="reported pitch offset in config units")
    parser.add_argument("--yaw-offset", type=float, help="reported yaw offset in config units")
    parser.add_argument("--drag", type=float, default=0.0, help="linear drag (1/s)")
    parser.add_argument("--speed-delta", type=float, default=0.5, help="speed change (m/s)")
    parser.add_argument("--latency-delta", type=float, default=10.0, help="timing change (ms)")
    parser.add_argument("--lateral-speed", type=float, default=1.0, help="lateral speed (m/s)")
    parser.add_argument("--strict", action="store_true",
                        help="exit 1 after reporting if any specified limit is exceeded")
    parser.add_argument("--max-drop-delta-mm", type=_nonnegative_mm, metavar="FLOAT",
                        help="maximum absolute height change from speed or drag (mm)")
    parser.add_argument("--max-lateral-error-mm", type=_nonnegative_mm, metavar="FLOAT",
                        help="maximum absolute lateral change from latency (mm)")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--md-out", type=Path, metavar="PATH", help="also save the Markdown report to PATH")
    parser.add_argument("--json-out", type=Path, metavar="PATH", help="also save the JSON report to PATH")
    args = parser.parse_args(argv)
    if args.config is not None:
        try:
            defaults = _config_defaults(args.config)
        except Exception as error:
            parser.error(f"--config {args.config}: {error}")
        if args.speed is None:
            args.speed = defaults.get("default_bullet_speed")
        if args.pitch_offset is None:
            args.pitch_offset = defaults.get("pitch_offset")
        if args.yaw_offset is None:
            args.yaw_offset = defaults.get("yaw_offset")
    if args.speed is None:
        parser.error("--speed is required unless --config provides default_bullet_speed")
    offsets = {}
    for key in ("pitch_offset", "yaw_offset"):
        value = getattr(args, key)
        if value is not None:
            if not math.isfinite(value):
                parser.error(f"--{key.replace('_', '-')} must be finite")
            offsets[key] = value
    try:
        result = sensitivity_sweep(
            args.distance, args.height, args.speed, drag_coeff=args.drag,
            speed_delta_mps=args.speed_delta, latency_delta_ms=args.latency_delta,
            lateral_speed_mps=args.lateral_speed,
        )
    except ValueError as error:
        parser.error(str(error))
    result.update(offsets)
    report = _markdown(result) if not args.json or args.md_out is not None else None
    if args.md_out is not None:
        try:
            args.md_out.parent.mkdir(parents=True, exist_ok=True)
            args.md_out.write_text(report + "\n", encoding="utf-8")
        except OSError as error:
            parser.error(f"--md-out {args.md_out}: {error}")
    if args.json_out is not None:
        try:
            args.json_out.parent.mkdir(parents=True, exist_ok=True)
            args.json_out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        except OSError as error:
            parser.error(f"--json-out {args.json_out}: {error}")
    print(json.dumps(result, indent=2, allow_nan=False) if args.json else report)
    if args.strict:
        for key, limit_mm in (("speed_height_offset_m", args.max_drop_delta_mm),
                              ("drag_height_offset_m", args.max_drop_delta_mm),
                              ("latency_lead_offset_m", args.max_lateral_error_mm)):
            if limit_mm is None or key not in result:
                continue
            if any(abs(value) * 1000 > limit_mm for value in result[key].values() if value is not None):
                return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
