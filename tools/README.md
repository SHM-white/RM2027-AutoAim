# 离线诊断工具

## 离线 Python 工具速查

| 脚本 | 用途 | 常用参数 |
| --- | --- | --- |
| `validate_configs_and_protocol.py` | 检查配置、比较配置或校验串口协议 | `configs PATH [PATH ...] [--strict] [--check-assets]`、`diff BASE_YAML TARGET_YAML`、`protocol [--header FILE] [--crc-source FILE]` 均支持 `--json`、`--json-out PATH`、`--md-out PATH`。单独运行 `--self-test` 可自检 |
| `calibration_audit.py` | 检查相机标定并与基准比较 | `YAML [YAML ...]`、`--compare BASE_YAML`、`--json`、`--json-out PATH`、`--md-out PATH`、`--strict`（有警告时也以状态码 1 退出） |
| `camera_fov_planner.py` | 估算相机视场、光学分辨率和运动模糊 | `--config YAML`、`--fx`、`--fy`、`--width`、`--height`、`--distance`、`--exposure-ms`、`--speed`、`--json`、`--json-out PATH`、`--md-out PATH` |
| `kinematic_sensitivity.py` | 分析软球运动对速度和延迟变化的敏感性 | `--config YAML`、`--distance`、`--height`、`--speed`、`--drag`、`--speed-delta`、`--latency-delta`、`--lateral-speed`、`--strict`、`--max-drop-delta-mm FLOAT`、`--max-lateral-error-mm FLOAT`、`--json`、`--json-out PATH`、`--md-out PATH` |
| `ekf_tuning_audit.py` | 比较 EKF 参数或汇总配置 | `--q-pos`、`--r-meas`、`--fps`、`--compare-q-pos`、`--compare-r-meas`、`--markdown PATH`、`--strict`（仅限 `--markdown`）、`--json`、`--json-out PATH`、`--md-out PATH` |
| `latency_budget.py` | 估算相机到舵机的延迟预算 | `--from-detect-csv FILE`、`--stages FILE`（JSON）、`--budget-ms`、`--strict`（超预算返回 1，默认行为）、`--speed`、`--omega`、`--json`、`--json-out PATH`、`--md-out PATH` |
| `compare_detections.py` | 比对检测结果 | `--json` 在终端输出 JSON，`--json-out PATH` 另存 UTF-8 JSON 结果，`--md-out PATH` 另存 UTF-8 Markdown 摘要 |
| `ir2onnx.py` | 检查 OpenVINO IR 或转换为 ONNX | `XML [OUT]`、`--bin`、`--inspect`、`--fq`、`--opset`、`--validate`、`--image`、`--report`、`--json-out PATH` |

## 快速运行

在项目根目录执行以下命令，依次检查配置、校验串口协议并估算相机到舵机的延迟预算。

```sh
python3 tools/validate_configs_and_protocol.py configs configs/sentry.yaml
python3 tools/validate_configs_and_protocol.py protocol
python3 tools/latency_budget.py
```

各工具的 `test_*.py` 单元测试命令见对应小节。

## Config and UART protocol validator

`tools/validate_configs_and_protocol.py` uses only the Python standard library.
It reads the project's YAML subset, compares calibration values, and checks
packed UART frames and CRC16 offline. It leaves input files unchanged.

### Usage

Run from the repository root. Brackets mark optional arguments.

```text
python3 tools/validate_configs_and_protocol.py configs PATH [PATH ...] [--strict] [--check-assets] [--json]
python3 tools/validate_configs_and_protocol.py diff BASE_YAML TARGET_YAML [--json]
python3 tools/validate_configs_and_protocol.py protocol [--header FILE] [--crc-source FILE] [--json]
python3 tools/validate_configs_and_protocol.py --self-test
```

- `configs` checks files or the immediate `*.yaml` files in each directory.
  It checks duplicate keys, selected numeric ranges, vector lengths and
  calibration matrices. `--check-assets` warns about missing model paths.
- `diff` lists added, removed and changed fields and reports rotation
  differences in degrees for `R_gimbal2imubody` and `R_camera2gimbal`.
  Differences alone return exit code 0. Read or parse errors return 1.
- `protocol` compares packed sizes for `NavData`, `GimbalToVision` and
  `VisionToGimbal` with assertions in `io/vision_protocol.hpp` (`--header`).
  It uses the CRC16 constants in `tools/crc.cpp` (`--crc-source`) to check
  frame round-trips and rejection of a flipped payload bit.
- `--self-test` runs the built-in offline checks on its own.

Use `-h` or `--help` for usage. Each subcommand prints text by default.
Add `--json` to print JSON to standard output. With `configs`, `diff` or
`protocol`, use `--md-out <PATH>` for a UTF-8 Markdown report or `--json-out <PATH>`
for a UTF-8 JSON file, with or without `--json`.

### Results

`PASS` means no warnings or failures. `WARN` is advisory by default.
`FAIL` returns exit code 1. Repeated keys such as `R_gimbal2imubody` or
`min_confidence` in the same mapping produce a warning, and the last value
wins. With `configs --strict`, duplicates become failures and any remaining
warning also causes exit code 1.

### Unit tests

```sh
python3 -m unittest tools/test_validate_configs_and_protocol.py
```

## Camera calibration audit

`tools/calibration_audit.py` checks camera intrinsics, Brown–Conrady projection
with four or five coefficients, both SO(3) rotations and the translation vector.
Run from the repository root with one or more complete calibration files.
Use `--md-out <PATH>` for a UTF-8 Markdown report or `--json-out <PATH>` for a
UTF-8 JSON file while keeping text or `--json` output on stdout.

```sh
python3 tools/calibration_audit.py configs/demo.yaml configs/mvs.yaml
python3 tools/calibration_audit.py configs/demo.yaml --compare configs/example.yaml --json
python3 -m unittest tools/test_calibration_audit.py
```

`--compare` lists the base first, then reports each target's intrinsic changes
(target minus base in pixels), rotation differences in degrees and translation
distance in the input units. An aspect ratio more than 2% from 1 or `|k1| > 1`
produces a warning. Warnings alone return 0. Missing or invalid calibration
data and read errors return 1.

## Camera FOV and optical resolution

`tools/camera_fov_planner.py` reads focal lengths in pixels from the YAML
`camera_matrix` and uses `exposure_ms` when present. Explicit `--fx`, `--fy`
and `--exposure-ms` values override the YAML. Use the image dimensions for
that calibration (default 1440 × 1080). The centered pinhole model estimates
horizontal, vertical and diagonal FOV, millimetres per pixel, the projected
size of a front-facing 135 × 125 mm LED panel and horizontal motion blur.
It flags panel heights below 12 px and blur above 3 px.
Use `--md-out <PATH>` for a UTF-8 Markdown report or `--json-out <PATH>` for a
UTF-8 JSON file alongside the standard text or `--json` output.

```sh
python3 tools/camera_fov_planner.py --config configs/calibration.yaml
python3 tools/camera_fov_planner.py --config configs/demo.yaml --distance 4 --exposure-ms 5 --speed 2
python3 tools/camera_fov_planner.py --fx 1000 --fy 1000 --width 1440 --height 1080 --json
python3 -m unittest tools/test_camera_fov_planner.py
```

Distance is in metres and relative speed is in metres per second.

## Soft-sphere kinematic sensitivity

`tools/kinematic_sensitivity.py` uses the Python standard library to sample
trajectories with RK4 (1 ms steps) and solve for the lower arc to an LED panel.
Run from the repository root. With or without `--json` on stdout, use
`--md-out <PATH>` to save a Markdown report or `--json-out <PATH>` to save a
UTF-8 JSON file.

```sh
python3 tools/kinematic_sensitivity.py --distance 4 --height 0.5 --speed 8 --drag 0.2
python3 tools/kinematic_sensitivity.py --distance 4 --config configs/sentry.yaml
python3 -m unittest tools/test_kinematic_sensitivity.py
```

Distance and relative height are in metres. At fixed elevation, the table
shows height changes for speed ±0.5 m/s and, for positive drag k (1/s),
drag values 0 and 2k. Lateral lead changes use ±10 ms of timing uncertainty
at 1 m/s. Override these defaults with `--speed-delta`, `--latency-delta`
and `--lateral-speed`. JSON reports `"reachable": false` for an unreachable
baseline and `null` for a perturbation that cannot reach the panel distance.

Use `--strict` with `--max-drop-delta-mm FLOAT` for height changes from speed
or drag, `--max-lateral-error-mm FLOAT` for lateral changes from latency, or both.
Limits must be finite and nonnegative. After printing and saving any requested
reports, the tool exits with status 1 if any absolute change in millimetres
exceeds its limit. Equal values pass and unreachable results are skipped.

## EKF tuning audit

`tools/ekf_tuning_audit.py` uses only the standard library for scalar profiles. It reports the
steady-state gain, time constant and frames to 95% settling for a scalar
random walk. Supply process variance per frame, measurement variance and
frame rate. Use either comparison flag or both. Omitted comparison values
stay at baseline. Add `--json` for JSON output in place of Markdown.
For scalar profiles or `--markdown` YAML summaries, use `--md-out <PATH>` for a
UTF-8 Markdown report or `--json-out <PATH>` for a UTF-8 JSON file without
changing stdout.

```sh
python3 tools/ekf_tuning_audit.py --q-pos 0.01 --r-meas 1 --fps 50 --compare-q-pos 0.04 --compare-r-meas 0.5
python3 tools/ekf_tuning_audit.py --markdown configs/
python3 -m unittest tools/test_ekf_tuning_audit.py
```

With PyYAML installed, `--markdown` recursively summarizes YAML files by
filename, status, warning count and error count. It checks `Q`/`R` lists,
`Q_diag`/`R_diag` and scalar `q_pos`/`r_meas` values at any depth.
Files without recognized fields show `SKIP`. Errors, including missing or
invalid YAML files, give exit code 1. Add `--strict` to `--markdown` to
also exit 1 on any warning or any status other than `OK`, including `SKIP`.

For diagonal Q or R, `analyze_covariance_diag(values, name)` checks positive
finite entries and warns when the condition number exceeds 1e6. The scalar
gain calculation assumes independent position updates and omits velocity coupling.

## Camera-to-servo latency budget

`tools/latency_budget.py` sums stage p50 and p95 timings and reports each
stage's share of the p95 total, the dominant stage, lateral lead error and
angular lag. The default timings are illustrative. Summing stage percentiles
gives a budget estimate, not a measured end-to-end percentile.

```sh
python3 tools/latency_budget.py
python3 tools/latency_budget.py --from-detect-csv 'logs/detect_timing_<ts>.csv'
python3 tools/latency_budget.py --stages stages.json --budget-ms 35 --speed 2 --omega 90 --json
python3 -m unittest tools/test_latency_budget.py
```

Supply `--stages` as a path to a JSON array of objects with `name`, `p50_ms`
and `p95_ms`. Speed is in m/s and angular rate is in degrees/s. Use
`--md-out <PATH>` for a UTF-8 Markdown report or `--json-out <PATH>` for a
UTF-8 JSON file, creating missing
parent directories. Stdout still uses Markdown by default or JSON with `--json`.
`--strict` makes the default behavior explicit. After writing all requested reports,
the command exits with status 1 if the p95 total exceeds `--budget-ms` (default 35 ms)
and 0 otherwise.
