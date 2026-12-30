# EKF 自适应过程噪声调参

## 竖直方向解耦

平地行驶时，机器人中心高度变化很小。若竖直过程噪声随水平机动一起增大，PnP 俯仰误差会放大高度估计的波动。将竖直加速度方差固定为 `ekf_v1_z: 0.25`，普通目标的初始竖直速度方差设为 `ekf_p0_normal[5] = 0.25`。在竖直解耦对照中，`static` 从 52.9% 恢复到 97.2%，高度误差 `dz` 的标准差从 9.35 cm 降至 1.44 cm。

## 水平速度包络

水平速度包络上升快（`tau_up = 0.15 s`）、衰减慢（`tau_down = 1.5 s`），便于快速跟随起步，并在换向短暂过零时保留机动响应。

- 包络不超过 `ekf_v1_speed_deadband: 0.35` m/s 时，保持 `ekf_v1: 4.0`。提高死区是为了让 7 rad/s 原地自旋时面板 PnP 抖动引起的表观平移落在死区内，稳定中心估计。
- 包络超过死区后，水平加速度方差逐步增大，达到 `ekf_v1_speed_full: 0.80` m/s 时取 `ekf_v1_moving_max: 80.0`。因此，持续横移 0.6–0.94 m/s 覆盖了逐步增大和达到上限两个区间。

## 硬件在环（HIL）实测（Window #4）

| 工况 | `matrix-p249w3bv` | `matrix-zc2x0ryl` |
| --- | ---: | ---: |
| `static` | 95.7% | 97.2% |
| `strafe` | 19.2% | 42.5% |
| `complex` | 20.8% | 34.7% |
| `strafe_spin@3` | 21.4% | 52.9% |
| `strafe_spin@7` | 26.6% | 45.7% |
| `complex_spin@3` | 26.8% | 34.8% |
| `complex_spin@7` | 30.3% | 37.1% |
| `spin@3` | 86.8% | 80.0% |
| `spin@7` | 72.7% | 50.7% |
| **全部 9 次运行的平均值** | **44.5%** | **52.8%** |

9 次运行的平均命中率提高 8.3 个百分点，其中 `strafe_spin@3` 提升最大，`spin@3` 和 `spin@7` 分别下降 6.8 和 22.0 个百分点。

## 开环速度门控加速度前馈（Window #5）

速度门控加速度前馈采用 `ekf_accel_lead_gain: 2.8`、`ekf_accel_lead_tau_s: 0.16` 和 `ekf_accel_lead_max_m_s2: 2.0`。

`Tracker::update_target` 调用 `target_.predict(t, false)`，将加速度前馈排除在 11 维匀速模型（CV-EKF）的先验预测之外，消除了闭环配置在 `gain=1.0` 时出现的 7 Hz 反馈振荡。`Target::update` 仅在未切换装甲板（`!is_switch_`）时用速度变化更新加速度估计。切换时跳过速度尖峰，执行 `accel_xy_ema_ *= 0.5`，将已有估计衰减一半。

下表对比基线 `matrix-p249w3bv` 与 `matrix-3mvubsh2`（`w5_gain28`）的 9 次实测结果。命中率变化沿用实测汇总值，可能与表中舍入后的数值之差略有出入。

| 工况 | 基线命中率 | `w5_gain28` 命中率 | 变化（百分点） | `miss`（cm，基线 → `w5_gain28`） |
| --- | ---: | ---: | ---: | ---: |
| `static` | 95.7% | 97.1% | +1.4 | 0.00 |
| `spin@3` | 86.8% | 81.4% | −5.4 | 11.55 → 10.30 |
| `spin@7` | 72.7% | 58.6% | −14.1 | 11.57 → 9.45 |
| `strafe` | 19.2% | 56.9% | +37.8 | 8.67 → 8.11 |
| `complex` | 20.8% | 45.2% | +24.4 | 9.90 → 9.42 |
| `strafe_spin@3` | 21.4% | 37.1% | +15.7 | — |
| `strafe_spin@7` | 26.6% | 47.1% | +20.6 | 11.67 → 9.37 |
| `complex_spin@3` | 26.8% | 37.7% | +10.9 | 13.80 → 9.58 |
| `complex_spin@7` | 30.3% | 40.0% | +9.7 | 15.53 → 10.41 |

`mean_plate_rate` 从 0.445 提高到 0.557（+11.2 个百分点），`min_plate_rate` 从 0.192 提高到 0.371（约为基线的 1.93 倍）。`w5_gain28` 的 `max_by_trq_rms` 为 1.79 N·m。`strafe` 提升最大，该工况的 `lightbar` 命中率为 55.6%。两种原地自旋工况的 `miss` 均减小，但命中率均下降。

**弹速鲁棒性**　在 `static`、`spin@3` 和 `strafe` 三种工况下分别采用 13.0、15.0 和 17.0 m/s 三档弹速，汇总得到 `mean_plate_rate = 0.763`、`min_plate_rate = 0.411`、`mean_miss_cm = 6.39 cm`、`max_by_trq_rms = 1.50 N·m`。

### Window #5 遥测与诊断工具

- `sentry.cpp` 启动时用一行日志汇总配置，包含 `config_path`、`enemy_color`、`use_mpc_planner`、`ekf_v1`、`ekf_v1_moving_max`、`ekf_v1_z`、`ekf_accel_lead_gain`、`default_bullet_speed` 和 `score_threshold`。
- `auto_aim_debug_mpc` 在 OmniScope 中新增 `tracker_state`、`target_speed_ema`、`target_v1_xy`、`target_ax_ema` 和 `target_ay_ema`，可对照跟踪状态、速度包络、水平加速度方差和两轴加速度估计。
- `auto_aim_debug_mpc` 退出时打印 `跟踪统计：...`。指定 `--summary-json <path>` 可导出 `frames`、`empty_detect_frames`、`empty_detect_rate`、`tracking_frames`、`temp_lost_entries`、`temp_lost_recoveries`、`full_lost_entries` 和 `exit_reason`。

### 极端横向加速度边界（幅频扫描）

正弦横移的峰值加速度为 `a_peak = amp × (2π × hz)²`。表中各项指标按 Native / Hybrid MIT 的顺序列出。

| `amp`（m） | `hz`（Hz） | `a_peak`（m/s²，约） | `plate_rate` | `mean_miss_cm`（cm） | `center_err_px`（px） |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.45 | 0.25 | 1.11 | 62.0% / 57.6% | 8.95 / 9.45 | — |
| 0.80 | 0.40 | 5.05 | 13.9% / 13.7% | 12.09 / 10.45 | 285.6 / 291.1 |

`ekf_accel_lead_max_m_s2 = 2.0` 将前馈使用的加速度估计限制在 2.0 m/s² 以内。第一组的理论峰值低于上限，第二组的峰值则明显超限。限幅会牺牲部分峰值补偿，同时限制前馈增益对速度差分噪声的放大。

**静止工况诊断**　`static` 全程的 `empty_detect` 占比为 50.8%，统计范围包括初始 SAFE 标定帧和以 14 Hz 发射的模拟弹丸穿过视线的时段。发射前的锁定窗口（`09.888–10.404`）内空检测为 0 帧。

## 实机时延标定

先实测相机曝光与图像传输的总时延，核对固件 `vision_capture_latency_s` 已补偿的部分，再按剩余时延调整 `low_speed_delay_time` 和 `high_speed_delay_time`，避免重复补偿。

## Window #6 HIL 消融验证

- **加速度限幅**　扫描 `ekf_accel_lead_max_m_s2`（`2.0 / 4.0 / 5.5 / 6.0`）。放宽限幅后，脱靶距离从 10.05 cm 降至 8.98 cm，暂失次数从 126.5 降至 113.5，但 `mean_plate_rate` 从 0.414 降至 0.382，暂保留默认值 `2.0`。
- **前馈增益**　将 `ekf_accel_lead_gain` 从 `2.8` 降至 `0.0` 关闭前馈后，四个动态工况的 `mean_plate_rate` 从 0.479 降至 0.405。`d025_a70_g14` 的命中率为 0.439，脱靶距离为 9.25 cm。消融结果确认前馈观测器有效，保留默认增益 `2.8`。
- **预测时延**　同步扫描 `low_speed_delay_time` 和 `high_speed_delay_time`（`0.025 / 0.055 / 0.085 s`）。时延增至 55 ms 和 85 ms 时均出现过预测，`mean_plate_rate` 分别降至 0.402 和 0.405，两项默认值均保持 `0.025 s`。
- **CLI 观测性**　`src/sentry.cpp` 已与 `auto_aim_debug_mpc` 对齐（`8f385b1`），支持通过 `--summary-json <path>` 导出 8 项跟踪统计与状态迁移计数。`standard_mpc`、`auto_aim_debug` 和 `auto_buff_debug_mpc` 已统一启动摘要日志。

### 实验 E（12 s/run 低方差复核：`max_yaw_acc = 35 vs 70`，共 24 次）

采用 Hybrid MIT 后端，在 `configs/realism_gimbal_real.yaml` 和 `configs/realism_sim2real_gap.yaml` 下分别对两档限幅运行下表 6 种工况（`omega=3.0`）。24 次运行均为 `ok`，`in_frame_rate=1.000`，`by_disables=0`。

**弹速说明**　两份配置在 A/B 两组中的快照均为 `default_bullet_speed=15.0`，两组可直接对比。实验结束后已恢复为 `17.0`。

| `max_yaw_acc` | 批次 | `mean_plate` | `min_plate` | `mean_miss`（cm） | `max_by_trq_rms`（N·m） | `temp_lost` |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 35 | `matrix-8wuojsvy` | 0.589 | 0.328 | 8.35 | 1.21 | 198.2 |
| 70 | `matrix-_riubmns` | 0.602 | 0.364 | 8.55 | 1.27 | 196.6 |
| 变化 | — | +1.3 个百分点 | +3.6 个百分点 | +0.21 | +0.06 | −1.6 |

各工况命中率按 `35 → 70` 列出。两表的变化量沿用实测汇总值，可能与表中舍入后的数值之差略有出入。

| 工况 | `gimbal_real` | 变化（百分点） | `sim2real_gap` | 变化（百分点） |
| --- | ---: | ---: | ---: | ---: |
| `static` | 0.985 → 0.985 | 0.0 | 0.992 → 0.969 | −2.3 |
| `spin` | 0.859 → 0.814 | −4.5 | 0.868 → 0.814 | −5.4 |
| `strafe` | 0.485 → 0.516 | +3.1 | 0.598 → 0.556 | −4.2 |
| `complex` | 0.424 → 0.364 | −6.1 | 0.402 → 0.432 | +3.0 |
| `strafe_spin` | **0.380 → 0.558** | **+17.8** | **0.372 → 0.421** | **+4.9** |
| `complex_spin` | **0.328 → 0.414** | **+8.6** | 0.375 → 0.379 | +0.4 |

**结论**　将限幅放宽至 `70` 后，两份配置下的平移叠加自旋工况均有改善，`strafe_spin` 分别提高 17.8 和 4.9 个百分点，`complex_spin` 分别提高 8.6 和 0.4 个百分点。原地自旋（`spin`）则分别下降 4.5 和 5.4 个百分点。实验 G 在 `default_bullet_speed=17.0` 下复核前，`configs/sentry_mujoco.yaml` 和 `configs/sentry.yaml` 均保留 `max_yaw_acc=35`，后续可考虑按工况自适应限幅。

**CLI 观测性**　`src/` 下 5 个实时入口均已支持 `--summary-json <path>`，包括
`auto_aim_debug_mpc`、`src/sentry.cpp`（`8f385b1`）、`src/standard_mpc.cpp`（`deb707e`）、
`src/auto_aim_debug.cpp`（`554d41c`）和 `src/auto_buff_debug_mpc.cpp`（`155786c`）。
后者输出 3 个检测字段（`frames`、`avg_fps`、`empty_detect_frames`）。

**固件 HIL**　实验 D、F 共运行 54 次（12 s/run），两次均复现 `mean_plate=0.587`。
据此，`skywalker_code`（`ef90fcb`，`big_yaw_profile.hpp`）将 Hybrid MIT 的 `mit_velocity_kd` 从 `1.55f` 调至 `1.90f`，实车仍默认使用 `NativeVelocity`。
实验 G 待在统一的 `default_bullet_speed=17.0` 下对比 `NativeVelocity` 与 Hybrid MIT（`kd=1.90`），并复核 `max_yaw_acc=35 vs 70`。

### 实验 G（统一 `default_bullet_speed=17.0` 复核，共 48 次）

固件由 `skywalker_code` 的 `ef90fcb`（`mit_velocity_kd=1.90f`）构建。每批在 `gimbal_real` 和 `sim2real_gap` 下各运行 6 种工况（12 s/run），全程统一使用 `default_bullet_speed=17.0`。4 批共 48 次运行均为 `ok`，`in_frame_rate=1.000`，`by_disables=0`。

**后端对比**　`NativeVelocity`（`matrix-czynb2gc`）与 Hybrid MIT（`kd=1.90`，`matrix-f5nmat_l`）的结果如下。

| 指标 | `NativeVelocity` | Hybrid MIT | 变化 |
| --- | ---: | ---: | ---: |
| `mean_plate` | 0.558 | 0.582 | +2.4 个百分点 |
| `min_plate` | 0.304 | 0.354 | +5.0 个百分点 |
| `mean_miss`（cm） | 8.24 | 8.01 | −0.23 |
| `max_by_trq_rms`（N·m） | 1.38 | 1.22 | −12% |

Hybrid MIT 在 12 种工况组合中有 10 种命中率提高或持平。`gimbal_real` 下的 `strafe_spin` 提升最大（0.328 → 0.457，+12.9 个百分点）。`strafe` 的 `trq_rms` 降低 49%。台架验证前，实车仍默认使用 `NativeVelocity`。

**限幅复核**　将 `max_yaw_acc` 从 `35`（`matrix-ye5sxgkc`）放宽至 `70`（`matrix-69xkx66b`）后，`mean_plate` 从 0.595 降至 0.581（按实测汇总值下降 1.3 个百分点），`mean_miss` 从 8.04 cm 增至 8.31 cm（+0.27 cm）。

| 命中率（`35 → 70`） | `gimbal_real` | `sim2real_gap` |
| --- | ---: | ---: |
| 6 种工况均值 | 0.601 → 0.583 | 0.589 → 0.579 |
| `static` | 1.000 → 0.984 | 0.991 → 0.985 |
| `spin` | 0.798 → 0.754 | 0.860 → 0.817 |
| `strafe` | 0.606 → 0.523 | 0.576 → 0.523 |

**结论**　统一弹速后，放宽限幅使两份配置的平均命中率均下降，`static`、`spin` 和 `strafe` 也均退化。因此，`configs/sentry_mujoco.yaml` 和 `configs/sentry.yaml` 均**保留默认值 `max_yaw_acc=35`**。

### 实验 H 补充（机械故障预设 `tensioner_drag` + `belt_play`，24 次 @ 12 s/run）

- `NativeVelocity`（`matrix-qaxqel0i`）的 `mean_plate=0.587`，`min_plate=0.326`，`max_by_trq_rms=2.02 N·m`。
- Hybrid MIT（`kd=1.90`，`matrix-stveyfns`）的 `mean_plate=0.576`（下降 1.1 个百分点），`min_plate=0.289`，`max_by_trq_rms=2.03 N·m`。

**故障对比**　从 `NativeVelocity` 切换到 Hybrid MIT 后，`tensioner_drag` 下的 `sy_delta_rms` 降低约 18%–20%，但 `mean_plate` 从 0.583 降至 0.563。
`belt_play` 下，`mean_plate` 从 0.591 降至 0.589，`max_by_trq_rms` 从 0.93 升至 1.20 N·m。`min_plate` 从 0.341 提高至 0.395，两种平移叠加自旋工况的命中率分别提高 4.3 和 5.4 个百分点。

**结论**　优先排除张紧器拖滞和皮带间隙问题。硬件台架验证通过前，实车继续使用 `NativeVelocity`，并保持 `max_yaw_acc=35`。
