# OmniScope 网页调试与遥测

仓库通过 git 子模块引入兄弟队伍的
[OmniScope](https://github.com/LBWGitHub001/OmniScope) 调试平台：

```bash
git submodule update --init --recursive
```

`third_party/OmniScope/sdk` 提供 C++ 遥测 SDK（`OmniScope::Cpp`），
`third_party/OmniScope/host` 提供 Python + React 网页门户。当前在
`auto_aim_debug_mpc` 中接入，用于实时曲线、3D 场景、图像流和日志观察。

## 启动

先启动上位机门户（在机器人或同一局域网调试 PC 上均可）：

```bash
./scripts/debug/omniscope_host.sh --port 8080 --no-browser
# 或直接：
./third_party/OmniScope/host/start.sh --port 8080
```

浏览器打开 `http://127.0.0.1:8080/`，首页会通过 UDP beacon 自动发现车辆。
首次启动时脚本会尝试创建虚拟环境；仅 Watch/Replay 时系统 Python 标准库即可运行，
导出视频等功能需要 `host/requirements.txt` 中的可选依赖。

运行自瞄调试入口：

```bash
# 推荐：无本地 OpenCV GUI，检测/控制主循环最快，网页承担调试显示
./build-release/auto_aim_debug_mpc configs/sentry.yaml --headless

# 或保留本地 GUI，网页同时可用
./build-release/auto_aim_debug_mpc configs/sentry.yaml

# 不需要任何遥测时关闭
./build-release/auto_aim_debug_mpc configs/sentry.yaml --omniscope=false
```

程序启动日志会出现：

```text
OmniScope 遥测已启用：sender=sentry_auto_aim remote=1 local=0 control=15000 beacon=15999 log_dir=logs
```

在网页首页点击对应车辆进入 Watch；车辆标识来自配置中的
`remote_logger.sender_name`。同一局域网多台机器人应使用不同的 `sender_name`。

## 已发布的调试数据

`auto_aim_debug_mpc` 每帧发布：

- 曲线：FPS、`detect_ms`、`tracker_ms`、`read_age_ms`、`image_age_ms`、
  弹速、反馈云台 yaw/pitch 及角速度、MPC 指令 yaw/pitch/速度/加速度、
  yaw/pitch 误差、MPC 求解耗时、目标滤波位置/朝向/转速，以及 detect 分段耗时
  （`detect_pre_ms` / `detect_forward_ms` / `detect_post_ms` / `detect_other_ms`）。
- EKF 诊断：`ekf_residual_yaw_deg` / `ekf_residual_pitch_deg` /
  `ekf_residual_distance_m` / `ekf_residual_angle_deg`、`ekf_nis`、`ekf_nees`、
  `ekf_recent_nis_failure_rate`、`ekf_nis_fail`、`ekf_nees_fail`；目标状态还输出
  `target_vx/vy/vz`、`target_radius_m`、`target_radius_offset_m`、
  `target_height_offset_m`、`target_distance_m`。
- 装甲板原始观测（YOLO 识别后经 PnP 解算到云台坐标系的球坐标，按画面中心距离排序）：
  - `obs_armor_count`：本帧有效观测数量；
  - `obs_armor{i}_yaw_deg` / `obs_armor{i}_pitch_deg` / `obs_armor{i}_distance_m`：
    第 i 个装甲板相对云台的 yaw、pitch（度）与距离（米），最多输出 8 个；
  - `obs_armor{i}_confidence` / `obs_armor{i}_name` / `obs_armor{i}_type`：置信度与类别编号；
  - 最近画面中心的一个同时以 `obs_armor_yaw_deg` / `obs_armor_pitch_deg` /
    `obs_armor_distance_m` 输出，方便直接选择曲线。
- 图像流：
  - `camera_feed`：原始相机画面；
  - `auto_aim_hud`：本地 GUI 启用时渲染出的相机区域叠加画面（含检测框、跟踪与轨迹）。
- 3D marker（`world` 坐标系，并发布静默 TF `world -> base_link`）：
  - `gimbal`：当前云台前向与 MPC 指令前向箭头；
  - `mpc_reference` / `mpc_command`：预测参考轨迹与 MPC 指令轨迹；
  - `target_armor` / `target`：跟踪器估计的装甲板位置与目标中心。
- 日志：启动模式、跟踪器状态变化、规划线程 `TX FOLLOW` / `TX STOP` 状态变化。

图像流只在网页订阅对应通道时才通过 UDP 发送；`camera_feed` 默认 640 宽、
JPEG 质量 60，具体由配置控制。

## 配置

在 YAML 中添加 `remote_logger` 节点（`configs/sentry.yaml`、
`configs/jetson_trt.yaml`、`configs/sentry_sim.yaml` 已提供示例）：

```yaml
remote_logger:
  sender_name: "sentry_auto_aim"
  control_port: 15000
  beacon_port: 15999
  enable_remote: true
  enable_local: false   # true 时写 logs/run_*.rlog，可在网页 Replay/Dump 回放
  log_dir: "logs"
  var_buffer_size: 1024
  img_buffer_size: 10
  img_width: 640
  img_quality: 60
  heartbeat_interval_ms: 500
  app: "normal"
  beacon_interval_ms: 1000
  head_timeout_ms: 2000
```

缺省 `remote_logger` 时仍会以默认值启用（`sender_name` 为 `auto_aim_mpc`、
不写本地 rlog），可用 `--omniscope=false` 完全关闭。网络需要放通 UDP
`15000`（车控制）、`15001`（队首数据，由 Host 自动分配）、`15999`（beacon）。

SDK 写入的 `logger.hpp` / `omni.hpp` 封装位于 `tools/omni.hpp` / `tools/omni.cpp`，
后续其他入口也可以直接复用 `tools::omni::plot/image/log/markers/tf`。

## EKF 参数配置

`tasks/auto_aim/tracker.cpp` 从配置读取以下可选 EKF 参数；缺省值与旧版硬编码一致：

```yaml
ekf_v1: 100.0                 # 普通目标线性加速度过程噪声方差
ekf_v2: 400.0                 # 普通目标角加速度过程噪声方差
ekf_outpost_v1: 10.0          # 前哨站线性加速度过程噪声方差
ekf_outpost_v2: 0.1           # 前哨站角加速度过程噪声方差
ekf_r_yaw: 0.004              # yaw 观测测量方差
ekf_r_pitch: 0.004            # pitch 观测测量方差
ekf_r_distance_log_coeff: 1.0 # distance 方差 = log(|delta_angle|+1)*coeff + base
ekf_r_distance_base: 1.0
ekf_r_armor_yaw_log_coeff: 0.005 # armor yaw 方差 = log(|distance|+1)*coeff + base
ekf_r_armor_yaw_base: 0.09
ekf_p0_normal: [1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1]
ekf_p0_balance: [1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1]
ekf_p0_outpost: [1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0, 0]
ekf_p0_base: [1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0]
ekf_nis_threshold: 0.711
ekf_nees_threshold: 0.711
ekf_nis_window: 100
ekf_nis_bad_rate: 0.4
```

`ekf_p0_*` 必须为 11 个数，对应状态 `x vx y vy z vz a w r l h`；缺失、数量不对或无法解析时
会回退到默认值并打印警告。
