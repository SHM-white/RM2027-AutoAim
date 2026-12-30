#!/usr/bin/env python3
"""Read-only checks for calibration YAML and packed UART frames."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import re
import struct
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / "io/vision_protocol.hpp"
CRC_SOURCE = ROOT / "tools/crc.cpp"


# Match complete quoted tokens before looking for comments or delimiters.
_QUOTED = re.compile(r'''"(?:[^"\\]|\\.)*"|'(?:[^']|'')*' ''', re.VERBOSE)
_TOKEN = re.compile(_QUOTED.pattern + r"|[#\[\]{},:]", re.VERBOSE)
_NUMBER = re.compile(r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?")
_CLOSERS = {"[": "]", "{": "}"}


def _logical_lines(text):
    """Join flow collections, retaining newlines for duplicate diagnostics."""
    parts = []
    pending = []
    for number, raw in enumerate(text.splitlines(), 1):
        for token in _TOKEN.finditer(raw):
            symbol = token.group()
            if symbol == "#":
                raw = raw[:token.start()]
                break
            if symbol in _CLOSERS:
                pending.append(_CLOSERS[symbol])
            elif symbol in ("]", "}") and (not pending or pending.pop() != symbol):
                raise ValueError(f"line {number}: unexpected {symbol!r}")
        if not raw.strip() and not parts:
            continue
        if not parts:
            start = number
            indent = len(raw) - len(raw.lstrip(" "))
            if raw[indent] == "\t":
                raise ValueError(f"line {number}: tab in indentation")
        parts.append(raw.strip())
        if not pending:
            yield start, indent, "\n".join(parts)
            parts.clear()
    if pending:
        raise ValueError(f"line {start}: expected {pending[-1]!r}")


def _unquote(s):
    if not _QUOTED.fullmatch(s):
        raise ValueError("malformed quoted string")
    if s.startswith("'"):
        return s[1:-1].replace("''", "'")
    return json.loads(s)


def _separators(s, delimiter):
    """Locate unquoted delimiters outside nested flow collections."""
    depth = 0
    for token in _TOKEN.finditer(s):
        symbol = token.group()
        if symbol in _CLOSERS:
            depth += 1
        elif symbol in ("]", "}"):
            depth -= 1
            if depth < 0:
                raise ValueError("unexpected text after flow collection")
        elif symbol == delimiter and depth == 0:
            yield token.start()


def _mapping_entry(s):
    colon = next(_separators(s, ":"), None)
    if colon is None or not s[:colon].strip():
        raise ValueError("expected key: value")
    key = s[:colon].strip()
    if key.startswith(("'", '"')):
        key = _unquote(key)
    return key, s[colon + 1:]


def _flow_items(s, number):
    if not s.endswith(_CLOSERS[s[0]]):
        raise ValueError("unexpected text after flow collection")
    body = s[1:-1]
    start = 0
    for end in _separators(body, ","):
        item = body[start:end]
        yield number, item
        number += item.count("\n")
        start = end + 1
    if body[start:].strip():
        yield number, body[start:]


def _value(s, number, path, duplicates):
    number += s.count("\n", 0, len(s) - len(s.lstrip()))
    s = s.strip()
    if not s:
        raise ValueError("empty array element")
    if s.startswith(("'", '"')):
        return _unquote(s)
    if s.startswith("["):
        return [_value(item, line, f"{path}.{index}", duplicates)
                for index, (line, item) in enumerate(_flow_items(s, number))]
    if s.startswith("{"):
        result = {}
        for line, item in _flow_items(s, number):
            line += item.count("\n", 0, len(item) - len(item.lstrip()))
            key, raw = _mapping_entry(item)
            dotted = f"{path}.{key}" if path else key
            if key in result:
                duplicates.append((line, dotted))
            result[key] = _value(raw, line, dotted, duplicates) if raw.strip() else None
        return result
    if s.lower() in ("true", "false"):
        return s.lower() == "true"
    if s.lower() in ("null", "~"):
        return None
    if _NUMBER.fullmatch(s):
        return float(s) if any(c in s for c in ".eE") else int(s)
    if re.search(r":(?:\s|$)", s):
        raise ValueError("unsupported or malformed mapping value")
    return s


def _list_item(s):
    return s == "-" or s.startswith("- ")


def parse_yaml_with_duplicates(text: str) -> tuple[dict[str, Any], list[tuple[int, str]]]:
    """Parse the config subset. Later values win within the same mapping."""
    lines = list(_logical_lines(text.lstrip("\ufeff")))
    if lines and lines[0][2] == "---":
        lines.pop(0)
    if lines and lines[-1][2] == "...":
        lines.pop()
    duplicates = []
    pos = 0

    if lines and lines[0][2].startswith("{"):
        if len(lines) > 1:
            raise ValueError(f"line {lines[1][0]}: unexpected content after mapping")
        number, _, raw = lines[0]
        try:
            return _value(raw, number, "", duplicates), duplicates
        except ValueError as exc:
            raise ValueError(f"line {number}: {exc}") from exc

    def block(indent, path, sequence=False):
        nonlocal pos
        result = [] if sequence else {}
        while pos < len(lines):
            number, level, line = lines[pos]
            if level < indent or (sequence and not _list_item(line) and level == indent):
                break
            if level != indent or sequence != _list_item(line):
                raise ValueError(f"line {number}: unexpected indentation or list item")
            pos += 1
            try:
                if sequence:
                    key = str(len(result))
                    raw = line[1:].strip()
                else:
                    key, raw = _mapping_entry(line)
                dotted = f"{path}.{key}" if path else key
                if not sequence and key in result:
                    duplicates.append((number, dotted))
                value = _value(raw, number, dotted, duplicates) if raw else None
            except ValueError as exc:
                raise ValueError(f"line {number}: {exc}") from exc

            if not raw and pos < len(lines):
                child_number, child_level, child = lines[pos]
                is_list = _list_item(child)
                # YAML also permits a sequence aligned with its parent key.
                if child_level > indent or (child_level == indent and is_list and not sequence):
                    if child.startswith(("[", "{")):
                        pos += 1
                        try:
                            value = _value(child, child_number, dotted, duplicates)
                        except ValueError as exc:
                            raise ValueError(f"line {child_number}: {exc}") from exc
                    else:
                        value = block(child_level, dotted, is_list)
            if sequence:
                result.append(value)
            else:
                result[key] = value
        return result

    data = block(lines[0][1] if lines else 0, "")
    if pos != len(lines):
        raise ValueError(f"line {lines[pos][0]}: inconsistent indentation")
    return data, duplicates


def determinant_3x3(m):
    a, b, c, d, e, f, g, h, i = m
    return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)


def orthogonality_error(m):
    total = 0.0
    for i in range(3):
        for j in range(3):
            dot = sum(m[k + i] * m[k + j] for k in (0, 3, 6))
            delta = dot - (i == j)
            total += delta * delta
    return math.sqrt(total)


def euler_zyx_deg(m):
    """Return yaw, pitch and roll in degrees, choosing zero roll at gimbal lock."""
    horizontal = math.hypot(m[0], m[3])
    pitch = math.atan2(-m[6], horizontal)
    if horizontal > 1e-12:
        yaw = math.atan2(m[3], m[0])
        roll = math.atan2(m[7], m[8])
    else:
        yaw = math.atan2(-m[1], m[4])
        roll = 0.0
    return tuple(map(math.degrees, (yaw, pitch, roll)))


def _finite(x):
    try:
        return type(x) in (int, float) and math.isfinite(x)
    except OverflowError:
        return False


def _fields(mapping, prefix=""):
    for key, value in mapping.items():
        path = prefix + key
        yield path, key, value
        if isinstance(value, dict):
            yield from _fields(value, path + ".")


def _report(path, issues):
    levels = {issue["level"] for issue in issues}
    status = "FAIL" if "FAIL" in levels else "WARN" if "WARN" in levels else "PASS"
    return {"path": str(path), "status": status, "issues": issues}


def validate_config(data, duplicates=(), *, path="<memory>", strict=False, check_assets=False):
    issues = []

    def add(level, code, key, message, **extra):
        issues.append(dict(level=level, code=code, key=key, message=message, **extra))

    for number, dotted in duplicates:
        add("FAIL" if strict else "WARN", "DUPLICATE_KEY", dotted,
            f"line {number} repeats this key", line=number)

    positive = {
        "exposure_ms", "roi.width", "roi.height", "ekf_r_yaw", "ekf_r_pitch",
        "ekf_r_distance_base", "ekf_r_armor_yaw_base",
    }
    lengths = {
        "camera_matrix": (9,), "distort_coeffs": (4, 5, 8, 12, 14),
        "R_gimbal2imubody": (9,), "R_camera2gimbal": (9,),
        "t_camera2gimbal": (3,), "t_muzzle2gimbal": (3,),
    }
    if check_assets:
        root = next((p.parent for p in Path(path).absolute().parents if p.name == "configs"),
                    Path.cwd())

    for field, key, value in _fields(data):
        if check_assets and key.endswith(("_model_path", "classify_model", "model")):
            if isinstance(value, str) and (not value or not (root / value).exists()):
                add("WARN", "MISSING_ASSET", field, f"missing asset {value!r}")

        if field in positive:
            if not _finite(value) or value <= 0:
                add("FAIL", "INVALID_SCALAR", field, "expected a finite number > 0")
        elif field in ("gain", "ekf_nis_window"):
            minimum = 0 if field == "gain" else 1
            if not _finite(value) or value < minimum:
                add("FAIL", "INVALID_SCALAR", field, f"expected a finite number >= {minimum}")
        elif field in ("min_confidence", "ekf_nis_bad_rate"):
            if not _finite(value) or not 0 < value <= 1:
                add("FAIL", "INVALID_SCALAR", field, "expected a number in (0, 1]")

        is_p0 = key.startswith("ekf_p0_")
        sizes = (11,) if is_p0 else lengths.get(field)
        if not sizes:
            continue
        if not isinstance(value, list) or len(value) not in sizes or not all(map(_finite, value)):
            counts = "/".join(map(str, sizes))
            add("FAIL", "INVALID_VECTOR", field, f"expected a list of {counts} finite numbers")
            continue

        if is_p0:
            if min(value) < 0:
                add("FAIL", "NEGATIVE_EKF_P0", field, "variances must be nonnegative")
        elif field == "camera_matrix":
            fx, fy, cx, cy = value[0], value[4], value[2], value[5]
            if min(fx, fy, cx, cy) <= 0:
                add("FAIL", "CAMERA_MATRIX", field, "fx, fy, cx and cy must be positive")
            elif not 0.5 <= fx / fy <= 2:
                add("FAIL", "CAMERA_MATRIX", field, "fx/fy must be in [0.5, 2]")
            if value[6:] != [0, 0, 1]:
                add("FAIL", "CAMERA_MATRIX", field, "last row must be [0, 0, 1]")
        elif field.startswith("R_"):
            matrix = list(map(float, value))
            det = determinant_3x3(matrix)
            error = orthogonality_error(matrix)
            yaw, pitch, roll = euler_zyx_deg(matrix)
            add("INFO", "ROTATION_ZYX", field,
                f"yaw={yaw:.4f} pitch={pitch:.4f} roll={roll:.4f} deg, "
                f"det={det:.8g}, orthogonality error={error:.6g}")
            if not abs(det - 1) <= 1e-3:
                add("FAIL", "ROTATION_DETERMINANT", field, f"det={det:.8g}, expected 1 +/- 0.001")
            if not error <= 1e-3:
                add("WARN" if error <= 1e-2 else "FAIL", "ROTATION_ORTHOGONALITY",
                    field, f"orthogonality error={error:.6g}, expected <= 0.001")
        elif field.startswith("t_"):
            length = math.hypot(*value)
            if length > 2.0:
                add("WARN", "LARGE_TRANSLATION", field, f"norm={length:.6g} m exceeds 2 m")
    return _report(path, issues)


def validate_file(path, *, strict=False, check_assets=False):
    path = Path(path)
    try:
        data, duplicates = parse_yaml_with_duplicates(path.read_text(encoding="utf-8"))
    except (OSError, ValueError, RecursionError) as exc:
        code = "FILE_ERROR" if isinstance(exc, OSError) else "YAML_PARSE_ERROR"
        return _report(path, [dict(level="FAIL", code=code, key="", message=str(exc))])
    return validate_config(data, duplicates, path=path, strict=strict, check_assets=check_assets)


FORMATS = {
    "NavData": "<2sBBBddddddH",
    "GimbalToVision": "<2sB4f5fHH",
    "VisionToGimbal": "<2sB6fH",
}


def _cpp_text(path):
    source = Path(path).read_text(encoding="utf-8")
    return re.sub(r"//[^\n]*|/\*.*?\*/", " ", source, flags=re.DOTALL)


def parse_struct_sizes(header):
    assertions = re.findall(
        r"\bstatic_assert\s*\(\s*sizeof\s*\(\s*(\w+)\s*\)\s*==\s*(\d+)\s*[,)]",
        _cpp_text(header),
    )
    sizes = {}
    for name, size in assertions:
        if name in sizes and sizes[name] != int(size):
            raise ValueError(f"conflicting sizeof assertions for {name}")
        sizes[name] = int(size)
    return sizes


def parse_crc16(crc_source):
    source = _cpp_text(crc_source)
    init = re.search(r"\bCRC16_INIT\s*=\s*([^;]+);", source)
    table = re.search(r"\bCRC16_TABLE\s*\[\s*(\d*)\s*\]\s*=\s*\{([^{}]*)\}\s*;", source)
    if not init or not table:
        raise ValueError("missing CRC16_INIT or CRC16_TABLE")

    def uint16(token):
        value = int(token.strip().rstrip("uUlL"), 0)
        if not 0 <= value <= 0xffff:
            raise ValueError(f"CRC16 constant outside uint16 range: {token}")
        return value

    entries = table[2].strip().rstrip(",").split(",")
    if table[1] not in ("", "256") or len(entries) != 256:
        raise ValueError(f"CRC16_TABLE must have 256 entries, found {len(entries)}")
    return uint16(init[1]), [uint16(entry) for entry in entries]


def crc16_reflected(data, init, table):
    crc = init
    for byte in data:
        crc = (crc >> 8) ^ table[(crc ^ byte) & 0xff]
    return crc


def check_frame(fmt, fields, init, table):
    """Use exactly representable values so unpacked fields compare directly."""
    payload = struct.pack(fmt[:-1], *fields)
    frame = payload + struct.pack("<H", crc16_reflected(payload, init, table))
    decoded = struct.unpack(fmt, frame)
    if decoded[:-1] != fields or crc16_reflected(frame[:-2], init, table) != decoded[-1]:
        raise ValueError("field or CRC16 round-trip mismatch")
    damaged = bytearray(frame)
    damaged[3] ^= 1
    if crc16_reflected(damaged[:-2], init, table) == decoded[-1]:
        raise ValueError("CRC16 accepted a flipped payload bit")


def validate_protocol(header=HEADER, crc_source=CRC_SOURCE):
    report = {"status": "PASS", "structs": {}, "errors": []}
    try:
        sizes = parse_struct_sizes(header)
        init, table = parse_crc16(crc_source)
    except (OSError, ValueError) as exc:
        report["status"] = "FAIL"
        report["errors"].append(str(exc))
        return report

    report.update(crc16_init=init, crc16_entries=len(table))
    values = (0.25, -0.5, 1.0, -2.0, 3.5, 4.0)
    fields = {
        "NavData": (b"AB", 1, 0, 0, *values),
        "GimbalToVision": (b"AB", 2, 1.0, 0.0, 0.0, 0.0, *values[:5], 513),
        "VisionToGimbal": (b"AB", 3, *values),
    }
    for name, fmt in FORMATS.items():
        size = struct.calcsize(fmt)
        result = dict(size=size, header_size=sizes.get(name), status="PASS")
        report["structs"][name] = result
        try:
            if name not in sizes:
                raise ValueError("missing sizeof assertion")
            if sizes[name] != size:
                raise ValueError(f"header declares {sizes[name]} bytes, Python expects {size}")
            check_frame(fmt, fields[name], init, table)
        except (ValueError, struct.error) as exc:
            result["status"] = report["status"] = "FAIL"
            report["errors"].append(f"{name}: {exc}")
    return report


def self_test():
    data, duplicates = parse_yaml_with_duplicates(
        "roi:\n  width: 3\n  width: 4\nterms: [9e6, 1e-4]\n"
        "name: 'a#b' # comment\nother: \"#\"\n"
    )
    if data != {"roi": {"width": 4}, "terms": [9e6, 1e-4], "name": "a#b", "other": "#"}:
        raise ValueError("YAML subset parsing failed")
    if duplicates != [(3, "roi.width")]:
        raise ValueError("duplicate detection failed")
    invalid = {
        "R_gimbal2imubody": [-1, 0, 0, 0, 1, 0, 0, 0, 1],
        "R_camera2gimbal": [1, 1, 0, 0, 1, 0, 0, 0, 1],
        "camera_matrix": [-1, 0, 4, 0, 1, 4, 0, 0, 1],
        "ekf_p0_test": [0] * 10 + [-1],
    }
    failures = {i["key"] for i in validate_config(invalid)["issues"] if i["level"] == "FAIL"}
    if failures != set(invalid):
        raise ValueError(f"invalid inputs accepted: {sorted(set(invalid) - failures)}")
    protocol = validate_protocol()
    if protocol["status"] != "PASS":
        raise ValueError(", ".join(protocol["errors"]))


def _md_table(headers, rows):
    def row(values):
        cells = (str(value).replace("\\", "\\\\").replace("|", "\\|")
                 .replace("<", "&lt;").replace("\n", "<br>") for value in values)
        return "| " + " | ".join(cells) + " |"

    return [row(headers), row(["---"] * len(headers)), *(row(values) for values in rows)]


def _write_markdown(parser, path, lines):
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    except OSError as exc:
        parser.error(f"--md-out {path}: {exc}")


def _write_json(parser, path, payload):
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    except OSError as exc:
        parser.error(f"--json-out {path}: {exc}")


def _configs(args, parser):
    files = []
    for path in args.paths:
        if path.is_dir():
            paths = sorted(p for p in path.glob("*.yaml") if p.is_file())
        else:
            paths = [path]
        files.extend(validate_file(p, strict=args.strict, check_assets=args.check_assets)
                     for p in paths)
    counts = {s: sum(f["status"] == s for f in files) for s in ("PASS", "WARN", "FAIL")}
    failed = counts["FAIL"] > 0 or (args.strict and counts["WARN"] > 0)
    if args.md_out is not None:
        lines = ["# Configuration validation", "",
                 f"**Result** {'FAIL' if failed else 'PASS'} (strict mode {'on' if args.strict else 'off'})",
                 "", " · ".join(f"{key}={count}" for key, count in counts.items()), ""]
        lines.extend(_md_table(("File", "Status"),
                               ((f["path"], f["status"]) for f in files)))
        if any(f["issues"] for f in files):
            lines.extend(["", "## Issues", ""])
            lines.extend(_md_table(
                ("File", "Level", "Code", "Key", "Message"),
                ((f["path"], i["level"], i["code"], i["key"], i["message"])
                 for f in files for i in f["issues"]),
            ))
        _write_markdown(parser, args.md_out, lines)
    payload = dict(files=files, summary=counts, strict=args.strict, failed=failed)
    if args.json_out is not None:
        _write_json(parser, args.json_out, payload)
    if args.json:
        print(json.dumps(payload, indent=2))
    else:
        for report in files:
            print(report["status"], report["path"])
            for item in report["issues"]:
                print(" ", item["level"], item["code"], item["key"], item["message"])
        print(" ".join(f"{key}={count}" for key, count in counts.items()))
    return int(failed)


def _diff(args, parser):
    def read_fields(path):
        data, _ = parse_yaml_with_duplicates(path.read_text(encoding="utf-8"))
        return {field: value for field, _, value in _fields(data)
                if not isinstance(value, dict) or not value}

    try:
        base = read_fields(args.base_yaml)
        target = read_fields(args.target_yaml)
    except (OSError, ValueError, RecursionError) as exc:
        if args.md_out is not None:
            _write_markdown(parser, args.md_out, ["# Configuration diff", "", "    FAIL " +
                                                  str(exc).replace("\n", "\n    ")])
        payload = {"error": str(exc)}
        if args.json_out is not None:
            _write_json(parser, args.json_out, payload)
        print(json.dumps(payload) if args.json else f"FAIL {exc}")
        return 1

    changed = []
    rotation_deltas = {}
    for key in sorted(base.keys() & target.keys()):
        left, right = base[key], target[key]
        if left != right or isinstance(left, bool) != isinstance(right, bool):
            changed.append(dict(key=key, base=left, target=right))
        if key.rsplit(".", 1)[-1] not in ("R_gimbal2imubody", "R_camera2gimbal"):
            continue
        if all(isinstance(m, list) and len(m) == 9 and all(map(_finite, m))
               for m in (left, right)):
            # trace(R1^T R2) is the elementwise inner product.
            trace = sum(float(a) * float(b) for a, b in zip(left, right))
            cosine = max(-1.0, min(1.0, (trace - 1.0) / 2.0))
            rotation_deltas[key] = math.degrees(math.acos(cosine))

    only_in_base = sorted(base.keys() - target.keys())
    only_in_target = sorted(target.keys() - base.keys())
    if args.md_out is not None:
        lines = ["# Configuration diff", ""]
        lines.extend(_md_table(("Input", "File", "Unique fields"), [
            ("Base", args.base_yaml, ", ".join(only_in_base) or "none"),
            ("Target", args.target_yaml, ", ".join(only_in_target) or "none"),
        ]))
        lines.extend(["", f"## Changed fields ({len(changed)})", ""])
        lines.extend(_md_table(("Key", "Base", "Target"),
                               ((i["key"], repr(i["base"]), repr(i["target"])) for i in changed)))
        if rotation_deltas:
            lines.extend(["", "## Rotation deltas", ""])
            lines.extend(_md_table(("Key", "Degrees"),
                                   ((k, f"{v:.6f}") for k, v in rotation_deltas.items())))
        _write_markdown(parser, args.md_out, lines)
    payload = dict(only_in_base=only_in_base, only_in_target=only_in_target,
                   changed=changed, rotation_deltas=rotation_deltas)
    if args.json_out is not None:
        _write_json(parser, args.json_out, payload)
    if args.json:
        print(json.dumps(payload, indent=2))
    else:
        print("Only in base:", ", ".join(only_in_base) or "none")
        print("Only in target:", ", ".join(only_in_target) or "none")
        print(f"Changed ({len(changed)}):")
        for item in changed:
            print(f"  {item['key']}: {item['base']!r} -> {item['target']!r}")
        print("Rotation deltas (degrees):")
        for key, angle in rotation_deltas.items():
            print(f"  {key}: {angle:.6f}")
    return 0


def _protocol(args, parser):
    report = validate_protocol(args.header, args.crc_source)
    if args.md_out is not None:
        lines = ["# Protocol validation", "", f"**Result** {report['status']}", "",
                 "## Packed sizes and CRC16 checks", ""]
        lines.extend(_md_table(("Struct", "Size (bytes)", "Status"),
                               ((name, r["size"], r["status"]) for name, r in report["structs"].items())))
        if report["errors"]:
            lines.extend(["", "## Errors", ""])
            lines.extend(_md_table(("Error",), ((error,) for error in report["errors"])))
        _write_markdown(parser, args.md_out, lines)
    if args.json_out is not None:
        _write_json(parser, args.json_out, report)
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        for name, result in report["structs"].items():
            detail = "CRC16 round-trip and bit-flip rejection OK" if result["status"] == "PASS" else ""
            print(result["status"], name, result["size"], "bytes", detail)
        for error in report["errors"]:
            print("FAIL", error)
    return int(report["status"] != "PASS")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true", help="run built-in offline checks")
    commands = parser.add_subparsers(dest="command")
    configs = commands.add_parser("configs", help="validate YAML files or directories")
    configs.add_argument("paths", nargs="+", type=Path)
    configs.add_argument("--strict", action="store_true", help="fail on warnings")
    configs.add_argument("--check-assets", action="store_true", help="check model paths")
    diff = commands.add_parser("diff", help="compare two YAML configurations")
    diff.add_argument("base_yaml", type=Path)
    diff.add_argument("target_yaml", type=Path)
    protocol = commands.add_parser("protocol", help="check packed sizes and CRC16")
    protocol.add_argument("--header", type=Path, default=HEADER)
    protocol.add_argument("--crc-source", type=Path, default=CRC_SOURCE)
    for command in (configs, diff, protocol):
        command.add_argument("--json", action="store_true")
        command.add_argument("--md-out", type=Path, metavar="PATH",
                             help="also write a UTF-8 Markdown report")
        command.add_argument("--json-out", type=Path, metavar="PATH",
                             help="also write a UTF-8 JSON report")
    args = parser.parse_args(argv)
    if args.self_test:
        if args.command:
            parser.error("use --self-test on its own")
        try:
            self_test()
        except ValueError as exc:
            print(f"SELF-TEST FAIL {exc}")
            return 1
        print("SELF-TEST OK")
        return 0
    if args.command == "configs":
        return _configs(args, parser)
    if args.command == "diff":
        return _diff(args, parser)
    if args.command == "protocol":
        return _protocol(args, parser)
    parser.error("choose configs, diff, protocol or --self-test")


if __name__ == "__main__":
    raise SystemExit(main())
