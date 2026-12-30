#!/usr/bin/env python3
"""Estimate a camera-to-servo latency budget from per-stage percentiles."""

import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean


DETECT_COLUMNS = ("total_ms", "pre_ms", "forward_ms", "post_ms", "other_ms")


def default_pipeline_stages():
    """Return illustrative timings in milliseconds."""
    return [
        {"name": "Exposure midpoint", "p50_ms": 1, "p95_ms": 2},
        {"name": "Sensor readout", "p50_ms": 3, "p95_ms": 4},
        {"name": "USB/CSI transport", "p50_ms": 2, "p95_ms": 3},
        {"name": "Inference", "p50_ms": 8, "p95_ms": 12},
        {"name": "EKF update", "p50_ms": 0.5, "p95_ms": 1},
        {"name": "UART link", "p50_ms": 1, "p95_ms": 2},
        {"name": "Servo response", "p50_ms": 6, "p95_ms": 10},
    ]


def _nonnegative(value, label):
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError(f"{label} must be a finite non-negative number")
    return value


def _read_detect_csv(path):
    """Summarize complete timing rows using the nearest-rank p95."""
    samples = {key: [] for key in DETECT_COLUMNS}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream, strict=True)
        header = next(reader, [])
        required = ("frame", "model", "backend", *DETECT_COLUMNS)
        for key in required:
            if header.count(key) != 1:
                raise ValueError(f"{path}: expected exactly one {key} column")
        indices = {key: header.index(key) for key in DETECT_COLUMNS}
        for row in reader:
            if not row:
                continue
            if len(row) != len(header):
                raise ValueError(f"{path}:{reader.line_num}: expected {len(header)} fields")
            for key, index in indices.items():
                label = f"{path}:{reader.line_num}: {key}"
                try:
                    value = float(row[index])
                except ValueError:
                    raise ValueError(f"{label} must be numeric") from None
                samples[key].append(_nonnegative(value, label))

    count = len(samples["total_ms"])
    if not count:
        raise ValueError(f"{path}: no valid detector timing rows")
    summary = {"frame_count": count}
    rank = math.ceil(0.95 * count)
    for key, values in samples.items():
        values.sort()
        summary[key] = {"mean": mean(values), "p95": values[rank - 1]}
    return summary


def compute_latency_budget(stages, *, budget_ms=35.0, lateral_speed_mps=2.0,
                           angular_rate_deg_s=90.0, detector=None):
    """Sum stage percentiles and attribute the p95 total to each stage."""
    _nonnegative(budget_ms, "budget_ms")
    _nonnegative(lateral_speed_mps, "lateral_speed_mps")
    _nonnegative(angular_rate_deg_s, "angular_rate_deg_s")
    rows = []
    detector_stage = None
    for i, stage in enumerate(stages):
        name = stage.get("name") if isinstance(stage, dict) else None
        if not isinstance(name, str) or not name.strip():
            raise ValueError(f"stage {i} needs a non-empty name")
        if detector is not None and name.strip().casefold() in ("inference", "detector", "detection"):
            if detector_stage is not None:
                raise ValueError("--from-detect-csv matches multiple detector stages")
            detector_stage = name
            # A long tail can put the measured mean above the nearest-rank p95.
            p50 = detector["total_ms"]["mean"]
            p95 = detector["total_ms"]["p95"]
        else:
            p50 = _nonnegative(stage.get("p50_ms"), f"{name} p50_ms")
            p95 = _nonnegative(stage.get("p95_ms"), f"{name} p95_ms")
            if p95 < p50:
                raise ValueError(f"{name} p95_ms must be at least p50_ms")
        rows.append({"name": name, "p50_ms": p50, "p95_ms": p95})
    if detector is not None and detector_stage is None:
        raise ValueError("--from-detect-csv requires an Inference, Detector or Detection stage")
    if not rows:
        raise ValueError("at least one stage is required")

    total50 = math.fsum(row["p50_ms"] for row in rows)
    total95 = math.fsum(row["p95_ms"] for row in rows)
    for row in rows:
        row["share_pct"] = row["p95_ms"] / total95 * 100 if total95 else 0.0
    result = {
        "stages": rows,
        "total_p50_ms": total50,
        "total_p95_ms": total95,
        "budget_ms": budget_ms,
        "over_budget": total95 > budget_ms,
        "dominant_stage": max(rows, key=lambda row: row["p95_ms"])["name"],
        "lateral_lead_error_m": lateral_speed_mps * (total95 - total50) * 1e-3,
        "angular_lag_deg": angular_rate_deg_s * total95 * 1e-3,
    }
    if detector is not None:
        result["detector"] = {**detector, "stage": detector_stage, "p50_source": "mean"}
    return result


def _print_markdown(result, stream=None):
    if "detector" in result:
        detector = result["detector"]
        print(f"**Detector timings** ({detector['frame_count']} frames). "
              "The budget uses mean total_ms in the detector's p50 slot.\n", file=stream)
        print("| Timing | Mean (ms) | p95 (ms) |", file=stream)
        print("| :--- | ---: | ---: |", file=stream)
        for key in DETECT_COLUMNS:
            stats = detector[key]
            print(f"| {key} | {stats['mean']:g} | {stats['p95']:g} |", file=stream)
        print(file=stream)
    print("| Stage | p50 (ms) | p95 (ms) | p95 share |", file=stream)
    print("| :--- | ---: | ---: | ---: |", file=stream)
    for row in result["stages"]:
        name = " ".join(row["name"].splitlines()).replace("|", r"\|")
        print(f"| {name} | {row['p50_ms']:g} | {row['p95_ms']:g} | "
              f"{row['share_pct']:.2f}% |", file=stream)
    print(f"| **Total** | {result['total_p50_ms']:g} | {result['total_p95_ms']:g} | |",
          file=stream)
    status = "Over" if result["over_budget"] else "Within"
    print(f"\n**{status} budget** ({result['budget_ms']:g} ms). "
          f"Dominant stage is {result['dominant_stage']}.", file=stream)
    print(f"\nLateral lead error is {result['lateral_lead_error_m']:g} m. "
          f"Angular lag is {result['angular_lag_deg']:g}°.", file=stream)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stages", type=Path, metavar="JSON_PATH")
    parser.add_argument("--from-detect-csv", type=Path, metavar="PATH",
                        help="use detector CSV mean and p95 for the Inference stage")
    parser.add_argument("--budget-ms", type=float, default=35.0)
    parser.add_argument("--strict", action="store_true",
                        help="exit with status 1 after reporting if total p95 exceeds "
                             "--budget-ms (already the default)")
    parser.add_argument("--speed", type=float, default=2.0, help="lateral speed in m/s")
    parser.add_argument("--omega", type=float, default=90.0, help="angular rate in deg/s")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--md-out", type=Path, metavar="PATH",
                        help="also write the Markdown report to PATH")
    parser.add_argument("--json-out", type=Path, metavar="PATH",
                        help="also write the JSON report to PATH")
    args = parser.parse_args(argv)
    try:
        stages = (json.loads(args.stages.read_text(encoding="utf-8"))
                  if args.stages else default_pipeline_stages())
        if not isinstance(stages, list):
            raise ValueError("--stages requires a JSON array")
        detector = _read_detect_csv(args.from_detect_csv) if args.from_detect_csv else None
        result = compute_latency_budget(stages, budget_ms=args.budget_ms,
                                        lateral_speed_mps=args.speed,
                                        angular_rate_deg_s=args.omega,
                                        detector=detector)
        if args.md_out is not None:
            args.md_out.parent.mkdir(parents=True, exist_ok=True)
            with args.md_out.open("w", encoding="utf-8") as stream:
                _print_markdown(result, stream)
        if args.json_out is not None:
            args.json_out.parent.mkdir(parents=True, exist_ok=True)
            args.json_out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n",
                                     encoding="utf-8")
    except csv.Error as exc:
        parser.error(f"{args.from_detect_csv}: malformed CSV: {exc}")
    except (OSError, ValueError, OverflowError) as exc:
        parser.error(str(exc))
    if args.json:
        print(json.dumps(result, indent=2, allow_nan=False))
    else:
        _print_markdown(result)
    return int(result["over_budget"])


if __name__ == "__main__":
    raise SystemExit(main())
