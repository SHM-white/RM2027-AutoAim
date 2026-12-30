#!/usr/bin/env python3
"""Audit covariance diagonals and scalar random-walk Kalman profiles."""

import argparse
import json
import math
import sys
from pathlib import Path


def _positive(value, name):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return value


def analyze_covariance_diag(values, name):
    """Compute the condition number for a diagonal covariance."""
    entries = [_positive(value, name) for value in values]
    if not entries:
        raise ValueError(f"{name} must have at least one diagonal entry")
    low, high = min(entries), max(entries)
    condition = high / low
    warnings = []
    if condition > 1e6:
        warnings.append(f"{name} condition number exceeds 1e6")
    return {"name": name, "min": low, "max": high,
            "condition_number": condition, "warnings": warnings}


def steady_state_kalman_1d(q_pos, r_meas, dt_s):
    """Return the prior variance, gain and step-response timing per update."""
    q = _positive(q_pos, "q_pos")
    r = _positive(r_meas, "r_meas")
    dt = _positive(dt_s, "dt_s")

    # P = q/2 + sqrt((q/2)^2 + q*r). Scale before taking the root.
    scale = max(q, r)
    half_q = 0.5 * (q / scale)
    p = half_q + math.hypot(half_q, math.sqrt(q) * math.sqrt(r) / scale)
    gain = p / (p + r / scale)
    # -log(1-K) = log(1+P/R), even when K rounds to one.
    decay = math.log1p(p) if r == scale else (
        math.log(p + r / scale) + (math.log(scale) - math.log(r))
    )
    return {"p_steady": p * scale, "K": gain, "tau_s": dt / decay,
            "settling_frames_95": math.ceil(math.log(20) / decay)}


def _profile(params):
    q = _positive(params["q_pos"], "q_pos")
    r = _positive(params["r_meas"], "r_meas")
    dt = params["dt_s"] if "dt_s" in params else 1 / _positive(params["fps"], "fps")
    return {"q_pos": q, "r_meas": r, "dt_s": dt,
            **steady_state_kalman_1d(q, r, dt)}


def compare_ekf_profiles(base_params, target_params):
    """Ratios are target/base and deltas are target minus base."""
    base = _profile(base_params)
    target = _profile(target_params)
    return {
        "base": base,
        "target": target,
        "q_pos_ratio": target["q_pos"] / base["q_pos"],
        "r_meas_ratio": target["r_meas"] / base["r_meas"],
        "gain_delta": target["K"] - base["K"],
        "tau_s_delta": target["tau_s"] - base["tau_s"],
        "settling_frames_95_delta": target["settling_frames_95"] - base["settling_frames_95"],
    }


def _audit_config(config):
    """Count findings in nested YAML mappings, including aliased sections only once."""
    pending = [config]
    seen = set()
    checked = warnings = errors = 0
    while pending:
        node = pending.pop()
        if not isinstance(node, (dict, list)) or id(node) in seen:
            continue
        seen.add(id(node))
        if isinstance(node, list):
            pending.extend(node)
            continue
        pending.extend(node.values())
        for key, value in node.items():
            name = str(key).lower()
            diagonal = name in ("q_diag", "r_diag") or (
                name in ("q", "r") and isinstance(value, list)
            )
            if not diagonal and name not in ("q_pos", "r_meas"):
                continue
            checked += 1
            try:
                if diagonal:
                    if not isinstance(value, list):
                        raise ValueError(f"{key} must be a list")
                    warnings += len(analyze_covariance_diag(value, key)["warnings"])
                else:
                    _positive(value, key)
            except (TypeError, ValueError, OverflowError):
                errors += 1
    status = "ERROR" if errors else "WARN" if warnings else "OK" if checked else "SKIP"
    return status, warnings, errors


def _markdown_summary(paths, *, strict=False):
    if __package__:
        from .validate_configs_and_protocol import parse_yaml_with_duplicates
    else:
        from validate_configs_and_protocol import parse_yaml_with_duplicates

    files = set()
    for path in paths:
        if path.is_dir():
            files.update(p for p in path.rglob("*")
                         if p.suffix.lower() in (".yaml", ".yml") and p.is_file())
        else:
            files.add(path)
    if not files:
        raise ValueError("no YAML files found")

    lines = ["| Filename | Status | Warnings | Errors |", "|---|---|---:|---:|"]
    reports = []
    failed = False
    for path in sorted(files):
        try:
            source = path.read_text(encoding="utf-8-sig")
            if source.startswith("%YAML:1.0"):
                source = source.partition("\n")[2]
            config, _ = parse_yaml_with_duplicates(source)
            status, warnings, errors = _audit_config(config)
        except (OSError, ValueError):
            status, warnings, errors = "ERROR", 0, 1
        reports.append({"filename": path.name, "status": status,
                        "warnings": warnings, "errors": errors})
        filename = path.name.replace("|", r"\|").replace("\n", " ")
        lines.append(f"| {filename} | {status} | {warnings} | {errors} |")
        failed |= errors > 0 or (strict and (status != "OK" or warnings > 0))
    return "\n".join(lines) + "\n", int(failed), reports


def _markdown_profiles(result):
    lines = [
        "## EKF tuning audit",
        "",
        "| Profile | Q | R | dt (s) | Prior P | Gain K | τ (s) | 95% (frames) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name in ("base", "target"):
        if name in result:
            row = result[name]
            lines.append(f"| {name} | {row['q_pos']:.6g} | {row['r_meas']:.6g} | "
                         f"{row['dt_s']:.6g} | {row['p_steady']:.6g} | {row['K']:.6g} | "
                         f"{row['tau_s']:.6g} | {row['settling_frames_95']} |")
    if "target" in result:
        lines.append(f"\nQ ×{result['q_pos_ratio']:.6g}, R ×{result['r_meas_ratio']:.6g}, "
                     f"ΔK {result['gain_delta']:+.6g}, Δτ {result['tau_s_delta']:+.6g} s, "
                     f"Δ95% {result['settling_frames_95_delta']:+d} frames")
    return "\n".join(lines) + "\n"


class _Parser(argparse.ArgumentParser):
    def error(self, message):
        raise ValueError(message)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    parser = _Parser(description=__doc__)
    parser.add_argument("--markdown", action="store_true",
                        help="summarize YAML files or directories (default: configs/)")
    parser.add_argument("--md-out", type=Path, metavar="PATH",
                        help="also write the Markdown report to PATH")
    parser.add_argument("--json-out", type=Path, metavar="PATH",
                        help="also write the JSON report to PATH")
    if "--markdown" in argv:
        parser.add_argument("--strict", action="store_true",
                            help="exit 1 on any warning or non-OK row")
        parser.add_argument("paths", nargs="*", type=Path, default=[Path("configs")])
    else:
        parser.add_argument("--q-pos", type=float, required=True)
        parser.add_argument("--r-meas", type=float, required=True)
        parser.add_argument("--fps", type=float, required=True)
        parser.add_argument("--compare-q-pos", type=float)
        parser.add_argument("--compare-r-meas", type=float)
        parser.add_argument("--json", action="store_true")
    try:
        args = parser.parse_args(argv)
        if args.markdown:
            markdown, status, result = _markdown_summary(args.paths, strict=args.strict)
        else:
            base = dict(q_pos=args.q_pos, r_meas=args.r_meas, fps=args.fps)
            if args.compare_q_pos is None and args.compare_r_meas is None:
                result = {"base": _profile(base)}
            else:
                target = base.copy()
                if args.compare_q_pos is not None:
                    target["q_pos"] = args.compare_q_pos
                if args.compare_r_meas is not None:
                    target["r_meas"] = args.compare_r_meas
                result = compare_ekf_profiles(base, target)
            markdown = _markdown_profiles(result)
            status = 0
        if args.md_out is not None:
            try:
                args.md_out.parent.mkdir(parents=True, exist_ok=True)
                args.md_out.write_text(markdown, encoding="utf-8")
            except OSError as exc:
                parser.error(f"cannot write --md-out {args.md_out}: {exc}")
        if args.json_out is not None:
            try:
                args.json_out.parent.mkdir(parents=True, exist_ok=True)
                args.json_out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n",
                                         encoding="utf-8")
            except OSError as exc:
                parser.error(f"cannot write --json-out {args.json_out}: {exc}")
        if not args.markdown and args.json:
            print(json.dumps(result, indent=2, allow_nan=False))
        else:
            print(markdown, end="")
        return status
    except (ValueError, OverflowError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
