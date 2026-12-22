# 自瞄模块说明与决策接入指南

> 面向：开发机器人决策（行为状态机、追击、开火许可、目标过滤）的同学。
> 依据：当前仓库代码（`src/sentry.cpp`、`io/uds/*`、`io/gimbal/*`、`tasks/auto_aim/*`、`configs/sentry.yaml`）。
> 协议细节可同时参考 [视觉—决策 UDS 通信接口说明](vision-nav-decision-interface.md) 和
> [AB 协议与自瞄数据来源](protocols/gimbal-ab.md)；双向数据清单、ROS2 遗留与 UDS 迁移审计见
> [决策—自瞄数据交互与协议现状](auto-aim-decision-data-protocol.md)。

## 0. 先看结论

1. 自瞄不是决策进程里的一个库，而是**独立运行的视觉进程 `sentry`**。视觉负责相机采集、识别、跟踪、解算、弹道、瞄准和云台串口控制；决策通过 **Unix Domain Socket（UDS）** 与视觉交互。
2. 通信角色固定：**视觉是 server，决策是 client**。默认路径 `/tmp/rm_sentry/vision.sock`，由配置项 `ipc_socket_path` 指定。
3. 决策从自瞄拿到的是**目标状态和视觉健康状态**，不是云台指令：
   - `VisionTarget`（≤50 Hz）：目标 ID、跟踪状态、世界系/云台系坐标、速度、云台 yaw/pitch。
   - `VisionStatus`（10 Hz）：相机、云台、跟踪器、帧计数等健康信息。
4. 决策向视觉发送的是**行为模式、开火许可和目标过滤**：
   - `DecisionCommand`（10 Hz 心跳，必须持续发送）：`mode`、`fire_enable`。
   - `DecisionTargetSelection`：目标白名单（按装甲板/兵种 ID）。
   - `DecisionInvincible`：无敌名单（按装甲板/兵种 ID）。
5. 决策**不能直接控制云台**，也不能通过 UDS 强制开火。`fire_enable=1` 只是“允许开火”，视觉还要同时满足自己的锁定、瞄准误差、`auto_fire` 配置等条件。最终云台执行由视觉通过 `com_port` 的 AB 串口完成。
6. 追击、底盘运动、比赛阶段/血量、自身定位由决策负责。视觉不掌握场地系，不转发裁判帧。
7. **接入前必须注意的 3 个当前代码现实**：
   - `configs/sentry.yaml` 默认 `auto_fire: false`，不改为 `true` 时决策发 `fire_enable=1` 也不会开火。
   - Release（`NDEBUG`）构建的 `sentry.cpp` 仍有 `game_progress == 4` 总门控；当前新串口链路视觉收不到裁判帧，`game_progress` 恒为 0，会导致 Release 下视觉**既不控制云台也不开火**。见 §7。
   - 视觉默认硬编码剔除 **5 号步兵**和**前哨站**，决策白名单选这两个 ID 无效。

---

## 1. 系统位置与数据流

```text
                 Jetson
┌──────────────────────────────────────────────────────────────────────┐
│  Vision: sentry (UDS server, /tmp/rm_sentry/vision.sock)             │
│                                                                      │
│  Camera ──▶ YOLO ──▶ filter_armors ──▶ Tracker(EKF) ──▶ Aimer        │
│                              ▲                │           │          │
│                              │                │           ▼          │
│  Decision ◀── VisionTarget / VisionStatus ◀──┘        Shooter       │
│     │  (UDS)                                                    │    │
│     │                                                            ▼    │
│     └── DecisionCommand/TargetSelection/Invincible ──▶ 开火许可/过滤  │
│                                                                      │
│  Gimbal ◀── AB 29B 控制（mode/yaw/pitch）── 视觉主循环                │
│     └── AB 43B 反馈（yaw/pitch/弹速/云台模式等）                      │
└──────────────────────────────────────────────────────────────────────┘
        ▲                                         │
        │ com_port（USB CDC，只连视觉）            │ 云台/底盘电控
        ▼                                         ▼
   云台板 ─── 板间串口 ─── 底盘板
                              ▲
   决策/导航 ◀── 导航串口 USART1 ── 云台板（原始裁判帧直读；底盘 9B 速度帧下发）
```

| 模块 | 位置 | 职责 |
|---|---|---|
| 自瞄入口 | `src/sentry.cpp` | 主循环、UDS server、决策过滤/许可、丢失扫掠、云台发送 |
| UDS 协议 | `io/uds/messages.hpp` | 消息结构、常量、CRC16 |
| UDS 服务端 | `io/uds/uds_server.{hpp,cpp}` | bind/listen/accept、收发、超时/失效、状态缓存 |
| 检测 | `tasks/auto_aim/yolo.*`、`yolos/*` | 模型推理，输出 `Armor` 列表（含四关键点、类别、颜色） |
| 解算 | `tasks/auto_aim/solver.*`、`armor_geometry.hpp` | 相机 PnP、手眼变换、装甲板 yaw 优化、云台↔世界变换 |
| 跟踪 | `tasks/auto_aim/tracker.*`、`target.*` | 单目标状态机、11 维 EKF、目标丢失/重置 |
| 瞄准 | `tasks/auto_aim/aimer.*`、`tools/trajectory.*` | 选板、弹道飞行时间迭代、yaw/pitch 补偿 |
| 开火判定 | `tasks/auto_aim/shooter.*` | 根据瞄准误差和云台到位情况判断是否可以开火 |
| MPC 规划器 | `tasks/auto_aim/planner/*` | 仅 `standard_mpc`、`auto_aim_debug_mpc` 使用；**当前 `sentry` 不使用** |
| 云台通信 | `io/gimbal/gimbal.*`、`io/vision_protocol.hpp` | AB 协议收发、反馈超时保护、可选裁判回调 |

---

## 2. 视觉侧自瞄内部流程（每帧做什么）

`src/sentry.cpp` 主循环按顺序执行：

1. `camera.read(img, timestamp)` 取图和图像时间戳。
2. `gimbal.q(timestamp)` 按时间插值云台姿态，交给 `solver.set_R_gimbal2world(q)`。
   - 姿态四元数当前由 AB 反馈的 `yaw/pitch` 合成，`roll=0`，不是使用包里的原始 `q[4]`。
   - AB 反馈超过 500 ms 视为失效：`q()` 返回单位四元数，`gimbal.state()` 返回全 0。
3. `yolo.detect(img)` 得到当前帧全部装甲板。
4. `filter_armors(...)` 依次过滤：
   - 非 `enemy_color`（配置里的红/蓝方）；
   - `ArmorName::five`（5 号步兵，**硬过滤**）；
   - `ArmorName::outpost`（前哨站，**硬过滤**）；
   - `InvincibleList` 中列出的 ID（名单完全来自决策 `DecisionInvincible`，视觉不自行判断无敌状态）；
   - 若 `TargetSelection.enabled=1 && count>0`，只保留白名单里的 ID。
5. `tracker.track(armors, timestamp)`：
   - 单目标跟踪，内部再过滤一次非敌方颜色；
   - 按优先级/图片中心排序后，在 `lost` 状态选第一个装甲板建目标；
   - 返回 `std::list<Target>`，当前实现最多 1 个元素；只有 `state == "lost"` 时返回空；`detecting`/`tracking`/`temp_lost` 都会返回 1 个目标。
6. 生成云台指令：
   - `tracker.state() == "lost"` 时：若距上次非丢失已超过 1 s，执行正弦扫掠；否则发停控指令（`control=false`）。
   - 否则调用 `aimer.aim(targets, timestamp, gimbal.state().bullet_speed)`。
7. 开火判定：
   - `dec = ipc.command()`（断线或超过 500 ms 没收到 `DecisionCommand` 时返回全 0）；
   - `allow_fire = dec.fire_enable != 0 && dec.mode != Retreat(3)`；
   - 非 `lost` 时 `command.shoot = shooter.shoot(...) && allow_fire`，否则 `false`。
8. **Release 构建专属门控**（`#ifdef NDEBUG`）：`game_progress != 4` 时强制 `command.control=false; command.shoot=false`。
9. `gimbal.send(command)` 发 AB 29B 控制帧。
10. 按节流频率发送 UDS：`VisionTarget` 每 20 ms 一次（≤50 Hz），`VisionStatus` 每 100 ms 一次（10 Hz）。

### 2.1 跟踪状态机与 EKF

`Tracker` 状态字符串及 UDS 编码：

| 字符串 | `TargetStateCode` | 含义 |
|---|---|---|
| `lost` | 0 | 无目标；`VisionTarget.valid=0`，不下发瞄准 |
| `detecting` | 1 | 刚检测到，连续探测计数尚未达到 `min_detect_count`（默认 5 帧）；**注意此时 `valid=1` 且会进入瞄准** |
| `tracking` | 2 | 稳定跟踪 |
| `temp_lost` | 3 | 短暂丢失，EKF 继续预测；默认超过 `max_temp_lost_count`（15 帧）才回 `lost`，前哨站为 75 帧 |
| `switching` | 4 | 多相机候选交接态；当前单相机 `sentry` 不会进入，预留 |

其他行为：

- 相邻帧时间差 `dt > 0.1 s`（例如相机掉线）直接回 `lost`。
- EKF 估计发散（半径约束不合法）或 NIS 滑窗失败率超过 `ekf_nis_bad_rate`（默认 0.4）会重置为 `lost`。
- 单相机 `sentry` 一旦进入 `tracking`，不会因为画面里出现更高优先级目标而切换，只有丢失超时后重新进入 `lost` 才会重新选目标。
- `Armor::priority` 在 `sentry` 路径中没有被赋值（旧 `Decider::set_priority` 未在 `sentry` 调用），因此多目标时“优先级排序”目前不是可靠行为；建议用决策侧白名单约束目标类型，见 §7。

EKF 状态为 11 维（世界系）：`[x, vx, y, vy, z, vz, a, w, r, l, h]`，其中 `(x,y,z)` 是目标**旋转中心**，`a` 是当前装甲板朝向角，`w` 是自转角速度，`r/l/h` 是半径与装甲板几何修正量。

### 2.2 Aimer（当前 `sentry` 使用的瞄准器）

- 输入当前 `gimbal.state().bullet_speed`。若弹速 `< 14 m/s`（包括云台反馈失效时为 0），代码会回退为 `23 m/s`。
- 预测时间：`future = 图像时间戳 + (now - 图像时间戳) + delay_time`。
  - `|w| > decision_speed`（默认 7 rad/s，小陀螺）使用 `high_speed_delay_time`（默认 0.0 s）；
  - 否则使用 `low_speed_delay_time`（默认 0.3 s）。
- 选板 `choose_aim_point()`：
  - 未发生过装甲板切换时只用当前板；
  - 慢速/静止目标在 ±60° 内选板，并用 `lock_id_` 防止两块板之间抖动；
  - 小陀螺目标按 `w` 方向选“迎面出现”的装甲板（普通目标 `comming_angle=55°` / `leaving_angle=20°`，前哨站固定 70°/30°）；没有可打板则返回无效。
- 弹道：无空气阻力、重力 `g=9.7833`，支持枪口平移 `t_muzzle2gimbal`（当前 `sentry.yaml` 为 `[0,0,0]`，需要实测标定）。
  - 最多 10 次迭代飞行时间，相邻两次差 `< 1 ms` 收敛；
  - 加上 `yaw_offset`、`pitch_offset`（默认 `yaw_offset=-2.3°`，`pitch_offset=0°`）；代码约定世界系抬头为负，发送前取负。
- 不可解弹道、目标为空、瞄准点无效时返回 `Command{control=false, shoot=false, 0, 0}`。
- 当前 `sentry` 每帧输出的是**角度指令**，速度/角速度/角加速度固定为 0；MPC 规划器不在 `sentry` 的 UDS 链路中。

### 2.3 Shooter（视觉侧开火门槛）

`Shooter::shoot()` 返回 true 需要同时满足：

- `command.control == true`（有有效瞄准指令）；
- `targets` 非空；
- YAML `auto_fire: true`（**总开关**）；
- 目标水平距离 `hypot(ekf_x[0], ekf_x[2]) > judge_distance`（默认 2 m）时用 `second_tolerance`（默认 2°），否则用 `first_tolerance`（默认 3°）；
- `command.yaw` 没有突变：与上一次指令 yaw 差 `< 2 * tolerance`；
- 当前云台 yaw 已跟上上一帧指令 yaw：`|gimbal_yaw_current - last_command_yaw| < tolerance`；
- `aimer.debug_aim_point.valid == true`。

也就是说 `fire_enable=1` 只是许可，视觉还要求云台实际跟到位且瞄准解有效。决策侧不要假设“发了 `fire_enable=1` 立即出弹”。

### 2.4 丢失目标时的行为

- 丢失不超过 1 s：`command = {control=false, shoot=false, 0, 0}`，云台模式 0（不控制）。
- 丢失超过 1 s：视觉自己进入正弦扫掠（`control=true`）：
  - `yaw = 0.5 * sin(t * 0.6) * π`（约 ±90°）；
  - `pitch = 15° * sin(t * 5.0) + 7.5°`。
- 扫掠**不受** `DecisionCommand.mode` 控制，当前也不会因为决策发不同模式而改变搜索策略；只有 Release 门控会把它压掉。
- 丢失时永远不开火。

### 2.5 云台输出

`gimbal.send(io::Command)` 转换为 AB `VisionToGimbal`（29 B）：

| 字段 | 值 |
|---|---|
| `mode` | `control ? (shoot ? 2 : 1) : 0`（0 不控制，1 控制不开火，2 控制且开火） |
| `yaw` / `pitch` | Aimer/扫掠算出的**绝对角度**（rad，云台零位/世界系约定） |
| `yaw_vel/yaw_acc/pitch_vel/pitch_acc` | `sentry` 路径固定 0 |

反馈失效（超过 500 ms）时 `Gimbal::send_gimbal_data()` 会强制改发 `mode=0` 和全 0 数据，不会重放旧瞄准值。

---

## 3. 坐标系、目标 ID、时间与状态

### 3.1 坐标系

**云台系（`frame=0`）**：x 前、y 左、z 上，单位 m/rad；yaw 绕 z 逆时针为正。`Solver` 通过 `R_camera2gimbal`、`t_camera2gimbal` 把 PnP 结果转到云台系。

**视觉世界系（`frame=2`）**：

- 由云台反馈 `yaw/pitch` 构造四元数后变换得到，重力对齐，roll 固定 0；
- yaw 零位是云台 IMU/反馈零位，**不保证是场地正北**；
- **原点是当前云台位置**：代码只做旋转 `R_gimbal2world * xyz_in_gimbal`，没有任何底盘平移补偿。机器人移动后世界系跟着云台平移，因此：
  - 可以用 `world_x/world_y` 得到目标相对云台的瞬时方向；
  - **不能**把 `world_x/world_y` 当作固定场地坐标，也不能直接用于边跑边打的目标运动预测（机器人自身运动会被误算成目标速度）。
- 当前 `TargetState.frame` 的切换逻辑：默认填世界系 `x/y/z`；如果当前帧 `armors` 中找到与目标同名的检测板，则改填云台系 `gimbal_x/y/z` 并设 `frame=0`。`world_*` 和 `gimbal_*` 两个字段组都会尽量填，见下表。

**场地系（`frame=3`）**：视觉不维护、不下发。由决策根据自身定位/裁判数据维护，需要坐标变换时自行处理（`DecisionPose` 当前视觉只保存不使用，见 §7）。

### 3.2 `TargetState` 字段语义

| 字段 | 类型 | 含义与注意点 |
|---|---|---|
| `valid` | u8 | 1=有目标（`detecting/tracking/temp_lost` 都可能为 1），0=无目标（此时其余坐标字段为 0，`state` 强制 0） |
| `state` | u8 | 0 Lost、1 Detecting、2 Tracking、3 TempLost、4 Switching（当前单相机不会出现 4） |
| `target_id` | u8 | 1..8；当前目标 `ArmorName + 1`；0=无 |
| `frame` | u8 | `x/y/z` 所在系：0=云台系，2=世界系；本版本不会发 1/3 |
| `x,y,z` | float | 按 `frame` 的坐标；云台系时是**当前检测到的那块装甲板**位置，世界系时是 EKF 旋转中心 |
| `vx,vy` | float | m/s，**始终世界系**下的 EKF 旋转中心速度（即使 `frame=0` 也是世界系） |
| `world_x,y,z` | float | m，EKF 目标旋转中心坐标（世界系，定义见 §3.1） |
| `gimbal_x,y,z` | float | m，当前检测到的装甲板在云台系的位置；**仅在当前帧存在同名检测板时填充**，目标短暂丢失/没有匹配板时为 0（不要拿它当 EKF 中心） |
| `distance` | float | 当前 `x/y/z` 到云台原点的距离（m） |
| `yaw` | float | rad，EKF 的 `a`（当前装甲板朝向角，世界系）；不是目标速度方向或车体朝向 |
| `gimbal_yaw` | float | rad，发送时最近一次 AB 反馈的云台 yaw（IMU 零位）；反馈失效时为 0 |
| `gimbal_pitch` | float | rad，AB 反馈云台 pitch；反馈失效时为 0 |

### 3.3 目标 ID（1-based）

| ID | `ArmorName` | 含义 | 当前 `sentry` 可见性 |
|---|---|---|---|
| 1 | `one` | 英雄 | 可打 |
| 2 | `two` | 工程 | 可打 |
| 3 | `three` | 3 号步兵 | 可打 |
| 4 | `four` | 4 号步兵 | 可打 |
| 5 | `five` | 5 号步兵 | **硬过滤，不可见** |
| 6 | `sentry` | 哨兵 | 可打 |
| 7 | `outpost` | 前哨站 | **硬过滤，不可见** |
| 8 | `base` | 基地 | 可打 |

- ID 表示**装甲板兵种/类别**，不区分同兵种的多台机器人个体。
- `not_armor` 枚举值为 8，若意外出现会映射成 9；检测器已过滤 `not_armor`，协议约定只使用 1..8。
- 决策白名单/无敌名单 ID 与上表一致。

### 3.4 时间与频率

| 项 | 约定 |
|---|---|
| 时间基准 | 相机、跟踪、UDS 头 `stamp_ns` 都使用 `CLOCK_MONOTONIC`（`steady_clock` 同源）；决策不要用墙钟比较 |
| `VisionTarget` | 每 20 ms 发送一次，最高 50 Hz；即使无目标也会继续发 `valid=0` |
| `VisionStatus` | 每 100 ms 发送一次，10 Hz |
| `DecisionCommand` | 决策每 100 ms 至少发一次；变化时立即发 |
| 视觉判定命令失效 | 超过 500 ms 未收到**有效的 `DecisionCommand`**，`fire_enable` 视为 0、`mode` 视为 0 |
| `TargetSelection`/`InvincibleList`/`DecisionPose` 失效 | 超过 500 ms 未收到**任何有效决策消息**恢复默认 |
| 决策侧建议判定视觉断线 | 500 ms 无任何视觉消息；或按 `VisionTarget`/`VisionStatus` 头时间戳判断过期 |
| 视觉 socket 收发 | 非阻塞，UDS 发送失败不影响视觉主循环 |

---

## 4. UDS 通信接口

### 4.1 Socket 规则

| 项 | 约定 |
|---|---|
| 类型 | `AF_UNIX` + `SOCK_SEQPACKET`（保留消息边界，一次 `send` 一条消息） |
| 路径 | `ipc_socket_path`，默认 `/tmp/rm_sentry/vision.sock`，两边必须一致 |
| 角色 | **视觉 bind/listen（server），决策 connect（client）**；决策不要 bind |
| 目录/权限 | 视觉创建缺失父目录（`0700`），socket `chmod 0660` |
| 用户校验 | 服务端用 `SO_PEERCRED` 校验 `cred.uid == getuid()`；**当前实现要求同一 UID**，不同用户会被直接 close，`chmod 0660` 不能绕过该检查 |
| 连接数 | 只允许一个决策 client；新连接accept时会关闭旧连接并清空旧决策状态 |
| 启动顺序 | 任意；视觉先启动则决策 `connect` 重试（建议 200 ms 间隔），决策先启动则在视觉 listen 后自然连上 |
| 清理 | 视觉启动时 `unlink` 旧 socket，退出时 `unlink`；视觉重启后决策会收到断线并重连 |

### 4.2 帧格式与消息类型

帧格式直接复用 [`io/uds/messages.hpp`](../io/uds/messages.hpp)，**建议整文件复制到决策工程**，不要手抄字段：

- 固定 28 字节头 + 载荷：
  - `magic = 0x31564D52`（小端内存字节 `'R','M','V','1'`）
  - `version = 1`
  - `type`、`seq`、`stamp_ns`（`CLOCK_MONOTONIC`）、`payload_size`、`crc16`、`reserved`
- 载荷 `<= 1024` 字节；
- CRC16：反射多项式 `0x8408`，初值 `0xFFFF`，无最终异或；覆盖“**`crc16` 字段置 0 的 28 字节头 + 载荷**”；
- 接收端校验失败直接丢包（当前服务端不计数不回复错误）。

| 值 | 消息 | 方向 | 载荷大小 | 频率 | 当前状态 |
|---|---|---|---|---|---|
| 1 | `VisionTarget` | 视觉 → 决策 | 64 B `TargetState` | ≤50 Hz | 使用中 |
| 2 | `VisionReferee` | 视觉 → 决策 | 260 B `RefereeFrame` | — | **已废弃/保留号**；裁判帧由决策从导航串口直读 |
| 3 | `VisionStatus` | 视觉 → 决策 | 12 B `VisionStatus` | 10 Hz | 使用中 |
| 16 | `DecisionCommand` | 决策 → 视觉 | 4 B `DecisionCommand` | 10 Hz 心跳 | 使用中 |
| 17 | `DecisionTargetSelection` | 决策 → 视觉 | 18 B `TargetSelection` | 变化时 + 1 Hz | 使用中 |
| 18 | `DecisionInvincible` | 决策 → 视觉 | 17 B `InvincibleList` | 变化时 + 1 Hz | 使用中 |
| 19 | `DecisionHeartbeat` | 决策 → 视觉 | 空 | 10 Hz（可选） | 仅刷新 `last_rx_`，**不能替代 `DecisionCommand`** |
| 20 | `DecisionPose` | 决策 → 视觉 | 28 B `DecisionPose` | 50 Hz（可选） | 服务端保存，但 `sentry` 未读取、未启用补偿 |

### 4.3 `VisionStatus` 字段

| 字段 | 含义 |
|---|---|
| `tracking_state` | 同 `TargetState.state` |
| `game_progress` | 视觉侧从裁判回调 `0x0001` 解析的阶段；当前新串口链路通常恒为 0，**不要作为比赛阶段权威来源** |
| `camera_ok` | 当前帧 `img` 非空 |
| `gimbal_ok` | 云台反馈有效且新鲜（<500 ms） |
| `frame_count` | 视觉主循环计数（可用于判断视觉是否卡死/重启） |
| `target_id` | 当前目标 ID，0=无（与 `VisionTarget.target_id` 一致） |
| `reserved[3]` | 保留 0 |

### 4.4 决策 → 视觉消息

#### `DecisionCommand`（4 B，必须 10 Hz 发送）

```cpp
struct DecisionCommand {
  uint8_t mode;        // 0=IDLE 1=PATROL 2=PURSUE 3=RETREAT 4=RECOVER 5=BUFF
  uint8_t fire_enable; // 1=允许视觉开火，0=禁止
  uint8_t target_id;   // 第一版视觉不使用（仅可记录）；目标过滤请用 TargetSelection
  uint8_t reserved;
};
```

- **心跳**：每 100 ms 至少发一次；`mode`/`fire_enable` 变化立即发。
- 视觉 `ipc.command()` 只在连接有效且最近 500 ms 内收到过合法 `DecisionCommand` 时返回该值，否则返回全 0。
- `allow_fire = (fire_enable != 0) && (mode != Retreat)`；`mode==RETREAT` 时视觉强制禁火。
- 当前视觉对 `mode` 的其他取值**不做行为切换**（不改变瞄准、不会切换搜索策略）；丢失后仍按自己的正弦扫掠。`mode` 主要用于后续扩展和表达意图。
- `fire_enable` 是“允许”，最终是否开火还要过视觉 `Shooter` 与 `auto_fire`/Release 门控。`target_id` 当前不生效。

#### `DecisionTargetSelection`（18 B）

```cpp
struct TargetSelection {
  uint8_t enabled; // 0=不限制；1=只打 ids 里的目标
  uint8_t count;   // 0..16（服务端拒绝 >16）
  int8_t ids[16];  // 1..8
};
```

- `enabled=0` 或 `count=0`：不限制（视觉按自身逻辑选目标）。
- `enabled=1 && count>0`：只保留白名单中的兵种；非法 ID 忽略；若最终白名单里没有任何合法 ID，则**不做限制**（注意不是“禁止所有目标”）。
- 白名单是在 `sentry.cpp` 的 `filter_armors()` 中过滤装甲板，早于 tracker；`5`、`7` 已被硬过滤，白名单选它们无效。
- 变化时立即发，且建议 1 Hz 重发（视觉重启/重连后会丢状态）。超时 500 ms 自动恢复不限制。

#### `DecisionInvincible`（17 B）

```cpp
#pragma pack(push, 1)
struct InvincibleList {
  uint8_t count;  // 0..16；>16 服务端整包丢弃
  int8_t ids[16]; // 1..8，1-based 兵种 ID，与 §3.3 相同
};
#pragma pack(pop)
static_assert(sizeof(InvincibleList) == 17);
```

- **数据来源**：视觉模块本身**没有无敌状态的数据来源，不会自行判断谁处于无敌/刚复活状态**。无敌名单必须由决策侧从导航串口读取的裁判帧中解析得到，再通过 `DecisionInvincible` 下发。旧版 ROS `Decider::get_invincible_armor(enemy_status)` 不在当前 `sentry` 路径中。
- 视觉在 `sentry.cpp` 的 `filter_armors()` 中调用 `ipc.invincible()`，把名单中对应的 `ArmorName` 从候选装甲板中剔除，再送入 `tracker`。
- 名单只按**兵种 ID**过滤，会剔除该兵种的所有装甲板，**不能区分同兵种的多台机器人个体**；非法 ID（不在 1..8）忽略。
- `count=0` 表示当前没有无敌敌人，视觉清空过滤（不是“全部无敌”）。变化时立即发送，并建议 1 Hz 周期重发。
- 过期/失效：`UdsServer::invincible()` 在未连接、或超过 500 ms 未收到任何有效决策消息时返回空名单，即**不过滤**。正常每 100 ms 发 `DecisionCommand` 会刷新 `last_rx_`；但视觉重启/决策重连后服务端会清空名单，所以必须周期重发。
- 过滤时机：在检测后、跟踪前执行。如果当前已锁定目标随后被加入无敌名单，该帧起目标板被移除，跟踪器会根据丢失机制进入 `temp_lost`/`lost`。
- 5 号步兵和前哨站已被 `filter_armors()` 硬过滤，把它们放进无敌名单没有额外效果。
- 发送代码（使用 §4.5 的 `VisionClient`）：

```cpp
// 英雄(1) 和哨兵(6) 当前无敌
vision.send_invincible({1, 6});

// 当前没有无敌敌人，清空名单
vision.send_invincible({});
```

原始发送方式为：`type = DecisionInvincible(18)`，载荷 17 字节 `InvincibleList`，外面仍按 §4.2 封 28 字节头和 CRC16；可参考 §4.5 中 `send_invincible()` 的实现。

#### `DecisionHeartbeat`（空载荷）与 `DecisionPose`（28 B）

- `DecisionHeartbeat` 只刷新 `last_rx_`（影响白名单/无敌/pose 的过期），**不刷新 `DecisionCommand` 的 500 ms 有效期**，也不给开火许可；不要再单独依赖它做命令心跳。
- `DecisionPose` 当前视觉只保存到 `UdsServer`，`sentry.cpp` 没有读取也没有用于坐标变换；发不发不影响当前自瞄行为。

### 4.5 最小客户端示例

完整协议定义复制 `io/uds/messages.hpp`，下面给出一个可直接改成决策模块的最小 C++ 骨架：

```cpp
#include "messages.hpp"  // 复制自本仓库 io/uds/messages.hpp

#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

class VisionClient {
public:
  explicit VisionClient(std::string path) : path_(std::move(path)) {}
  ~VisionClient() { close_fd(); }

  bool connected() const { return fd_ >= 0; }

  bool reconnect() {
    close_fd();
    int fd = ::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    if (fd < 0) return false;
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path_.c_str());
    if (::connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
      ::close(fd);
      return false;
    }
    fd_ = fd;
    seq_ = 0;
    return true;
  }

  bool send_command(uint8_t mode, bool fire_enable, uint8_t target_id = 0) {
    io::uds::DecisionCommand cmd{};
    cmd.mode = mode;
    cmd.fire_enable = fire_enable ? 1 : 0;
    cmd.target_id = target_id;
    return send_packet(io::uds::MsgType::DecisionCommand, &cmd, sizeof(cmd));
  }

  bool send_selection(bool enabled, const std::vector<int8_t> & ids) {
    if (ids.size() > 16) return false;
    io::uds::TargetSelection sel{};
    sel.enabled = enabled ? 1 : 0;
    sel.count = static_cast<uint8_t>(ids.size());
    for (size_t i = 0; i < ids.size(); ++i) sel.ids[i] = ids[i];
    return send_packet(io::uds::MsgType::DecisionTargetSelection, &sel, sizeof(sel));
  }

  bool send_invincible(const std::vector<int8_t> & ids) {
    if (ids.size() > 16) return false;
    io::uds::InvincibleList inv{};
    inv.count = static_cast<uint8_t>(ids.size());
    for (size_t i = 0; i < ids.size(); ++i) inv.ids[i] = ids[i];
    return send_packet(io::uds::MsgType::DecisionInvincible, &inv, sizeof(inv));
  }

  // 返回 true 表示收到一条校验通过的视觉消息；无消息/断线返回 false。
  bool poll_once(int timeout_ms, io::uds::Header & header, std::vector<uint8_t> & payload) {
    if (fd_ < 0) return false;
    pollfd pfd{fd_, POLLIN, 0};
    const int rc = ::poll(&pfd, 1, timeout_ms);
    if (rc <= 0) return false;
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      close_fd();
      return false;
    }
    if (!(pfd.revents & POLLIN)) return false;

    uint8_t buf[2048];
    const ssize_t n = ::recv(fd_, buf, sizeof(buf), 0);
    if (n <= 0) {
      close_fd();
      return false;
    }
    if (static_cast<size_t>(n) < sizeof(io::uds::Header)) return false;

    io::uds::Header h{};
    std::memcpy(&h, buf, sizeof(h));
    if (h.magic != io::uds::kMagic || h.version != io::uds::kVersion ||
        h.payload_size > io::uds::kMaxPayload ||
        sizeof(h) + h.payload_size != static_cast<size_t>(n))
      return false;

    const uint16_t expected_crc = h.crc16;
    h.crc16 = 0;
    uint8_t check[2048];
    std::memcpy(check, buf, static_cast<size_t>(n));
    std::memcpy(check, &h, sizeof(h));
    if (io::uds::crc16(check, static_cast<size_t>(n)) != expected_crc) return false;

    header = h;
    payload.assign(buf + sizeof(h), buf + n);
    return true;
  }

private:
  bool send_packet(io::uds::MsgType type, const void * payload, size_t size) {
    if (fd_ < 0 || size > io::uds::kMaxPayload) return false;
    uint8_t buf[sizeof(io::uds::Header) + io::uds::kMaxPayload]{};
    io::uds::Header h{};
    h.magic = io::uds::kMagic;
    h.version = io::uds::kVersion;
    h.type = static_cast<uint16_t>(type);
    h.seq = seq_++;
    h.stamp_ns = now_ns();
    h.payload_size = static_cast<uint32_t>(size);
    std::memcpy(buf, &h, sizeof(h));
    if (size != 0) std::memcpy(buf + sizeof(h), payload, size);
    h.crc16 = io::uds::crc16(buf, sizeof(h) + size);
    std::memcpy(buf, &h, sizeof(h));
    const ssize_t n = ::send(fd_, buf, sizeof(h) + size, MSG_NOSIGNAL | MSG_DONTWAIT);
    if (n != static_cast<ssize_t>(sizeof(h) + size)) {
      close_fd();
      return false;
    }
    return true;
  }

  static uint64_t now_ns() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + ts.tv_nsec;
  }

  void close_fd() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }

  std::string path_;
  int fd_ = -1;
  uint32_t seq_ = 0;
};
```

主循环建议（示例，按决策自己的周期调整）：

```cpp
using namespace std::chrono_literals;
VisionClient vision("/tmp/rm_sentry/vision.sock");
auto last_cmd = std::chrono::steady_clock::now() - 1s;

while (running) {
  if (!vision.connected()) {
    stop_chassis();  // 重连期间停车、禁止开火
    if (!vision.reconnect()) {
      std::this_thread::sleep_for(200ms);
      continue;
    }
    last_cmd = std::chrono::steady_clock::now() - 1s;  // 连上立即发命令
  }

  io::uds::Header h{};
  std::vector<uint8_t> payload;
  while (vision.poll_once(0, h, payload)) {
    if (h.type == static_cast<uint16_t>(io::uds::MsgType::VisionTarget) &&
        payload.size() == sizeof(io::uds::TargetState)) {
      io::uds::TargetState st{};
      std::memcpy(&st, payload.data(), sizeof(st));
      // 用 h.stamp_ns 做新鲜度检查，更新决策侧目标缓存
    } else if (h.type == static_cast<uint16_t>(io::uds::MsgType::VisionStatus) &&
               payload.size() == sizeof(io::uds::VisionStatus)) {
      io::uds::VisionStatus status{};
      std::memcpy(&status, payload.data(), sizeof(status));
      // 更新 camera_ok / gimbal_ok / frame_count 等健康状态
    }
  }

  const auto now = std::chrono::steady_clock::now();
  if (now - last_cmd >= 100ms) {
    const bool allow_fire = decision_allows_fire();  // 决策自己的条件；默认 false
    if (!vision.send_command(static_cast<uint8_t>(mode), allow_fire)) stop_chassis();
    last_cmd = now;
  }

  // 白名单/无敌名单：变化时 + 每 1 s 重发
  std::this_thread::sleep_for(20ms);
}
```

> `std::memcpy` 只在长度匹配时进行；当前服务端对长度不匹配的消息直接忽略。不要在 `poll` 线程里做耗时底盘控制计算。

---

## 5. 决策侧推荐用法

### 5.1 目标状态判定与行为映射

| 视觉状态 | 决策侧建议 |
|---|---|
| 未连接 / 超时 / 无消息 | 清空目标、`fire_enable=0`、底盘停车；重连后不要沿用旧目标 |
| `VisionStatus.camera_ok==0` 或 `gimbal_ok==0` | 视为自瞄不可用：不请求开火；可继续底盘行为但不要依赖视觉目标 |
| `TargetState.valid==0` / `state==Lost` | 清空自瞄目标；可继续巡逻/搜索；禁止开火 |
| `state==Detecting(1)` | 刚出现目标，尚未稳定；可用于云台预瞄/转向，但建议决策侧**不要**给 `fire_enable=1` |
| `state==Tracking(2)` | 稳定跟踪；可用于追击、对准和申请开火（仍需决策自身条件） |
| `state==TempLost(3)` | 短暂遮挡/丢失，EKF 仍外推；可短时间保持追击，建议决策侧不新开火或只在严格条件下保持许可；超过视觉丢失阈值会回 Lost |
| `state==Switching(4)` | 当前单相机 `sentry` 不会产生；按过渡态处理/忽略 |

补充：视觉的 `Tracking` 只代表跟踪器收敛，不等于“已经对准”或“可以开火”；`fire_enable` 还要经过视觉 `Shooter` 的云台到位/容差检查。

### 5.2 目标追踪与追击

- 用 `world_x/world_y/world_z` 作为目标旋转中心的相对位置；用 `vx/vy` 判断目标是否移动/横移，但注意世界系原点随云台移动（§3.1）：
  - 当前哨兵底盘运动时，视觉世界系没有平移补偿，`vx/vy` 会混入机器人自身速度；如果要做“边跑边打”，需要在决策侧结合自身运动/定位修正，或后续升级视觉侧接口。
- 瞬时方位优先用 `gimbal_*`（只有 `frame=0` / 当前帧检测板存在时有值），预测位置用 `world_*`（`temp_lost` 时 `gimbal_*` 可能为 0）。
- 从云台系到决策底盘/场地朝向的方位换算（需标定零位差）：

```text
a = atan2(gimbal_y, gimbal_x)             // 目标在云台系的方位角
bearing_chassis = a + gimbal_yaw - yaw_chassis + yaw_offset_zero
// gimbal_yaw: 视觉 TargetState.gimbal_yaw（云台反馈零位）
// yaw_chassis: 决策自己的底盘 yaw
// yaw_offset_zero: 视觉/底盘两套 IMU 零位标定常数，必须实车标定
```

同样也可以用世界系方向：`atan2(world_y, world_x)` 本身已相对云台零位朝向，再减底盘 yaw 并加零位偏移。**`yaw_offset_zero` 不标定只能得到近似“朝云台当前方向转”**，追击方位会偏。

### 5.3 开火许可链

视觉出弹需要同时满足（从决策视角总结）：

1. 决策已连接视觉，且视觉最近 500 ms 内收到过合法 `DecisionCommand`；
2. 决策 `DecisionCommand.fire_enable=1`；
3. `DecisionCommand.mode != Retreat(3)`；
4. 视觉 `auto_fire: true`；
5. 视觉未处于 `lost`，且 `Shooter` 判定瞄准有效、云台实际到位、角度稳定；
6. Release 构建下还需 `game_progress == 4`（当前已知阻塞项，见 §7）；
7. 云台串口反馈有效（过期会强制 mode=0）。

决策侧建议：

- `fire_enable` 默认 0，只在决策自己的状态机允许（例如比赛中、目标 `Tracking`、未撤退、无敌名单正确、视觉健康）时发 1；
- 决策断线/视觉重启/自身急停时立即置 0；
- 不要用 `DecisionHeartbeat` 代替 `DecisionCommand` 续期；
- 比赛阶段和血量由决策从导航串口读取裁判帧判断，通过 `fire_enable`/`mode` 体现，不要依赖 `VisionStatus.game_progress`。

### 5.4 目标筛选与无敌兵种过滤

#### 目标白名单

- 想只打某类目标：发 `DecisionTargetSelection`，例如只打英雄/哨兵：`enabled=1, ids={1,6}`。
- 想禁止所有目标：当前协议不支持通过 `enabled=1, count=0` 表达；`count=0`/非法 ID 会退化成“不限制”。需要禁止开火请用 `fire_enable=0`。
- 白名单只按**兵种 ID**过滤，不能区分同兵种的多台机器人，也不能指定某台具体机器人（`DecisionCommand.target_id` 当前不生效）。

#### 无敌兵种过滤（`DecisionInvincible`）

视觉模块**不会自己识别敌方是否无敌**，也没有从视觉串口接收裁判帧；它只提供过滤执行器。完整链路是：

```text
决策从导航串口解析裁判帧（无敌/刚复活状态）
        │
        ├─ 变化时立即发送 + 建议 1 Hz 重发
        ▼
UDS DecisionInvincible（InvincibleList，ID 1..8）
        ▼
视觉 filter_armors() 剔除对应兵种装甲板 → Tracker 看不到该目标
```

- 决策判断出哪些兵种处于无敌状态后，把这些 1-based 兵种 ID 填入 `InvincibleList.ids`，`count` 填有效数量，`type=18` 发给视觉。
- 没有无敌敌人时发 `count=0`；不要不发，否则视觉重启/重连后可能保留空状态（默认不过滤）或旧名单（若决策没重发）。
- 建议发送时机：名单变化时立即发，并每 1 Hz 重发一次；正常 10 Hz 的 `DecisionCommand` 负责刷新区间/开火许可，但重连后名单需要主动恢复。
- 单包最多 16 个 ID，`count > 16` 服务端整包丢弃；非法 ID 被视觉忽略；只按兵种过滤，无法区分同兵种不同机器人。
- 超时/断线规则：未连接或 500 ms 内没有收到任何有效决策消息时，`ipc.invincible()` 返回空名单（不过滤）；名单不会单独比 `DecisionCommand` 更早过期，但视觉重启/新连接会清空全部决策状态。
- 注意：5 号步兵和前哨站被 `sentry.cpp` 硬过滤，放进无敌名单没有额外效果；`DecisionInvincible` 只影响视觉“看不看得到/打不打得到”该目标，不会替决策做底盘行为判断。
- 发送示例（`VisionClient`）：

```cpp
// 变化时立即发送，之后每 1 s 重发
vision.send_invincible({1, 6});  // 英雄(1)、哨兵(6) 无敌
vision.send_invincible({});      // 清空，没有无敌敌人
```

### 5.5 联调前的配置约定

| 配置项 | 说明 |
|---|---|
| `enemy_color` | 必须与比赛己方颜色对应（`red`/`blue`）；错色会导致识别结果全被过滤 |
| `ipc_socket_path` | 决策和视觉必须一致，默认 `/tmp/rm_sentry/vision.sock` |
| `auto_fire` | **比赛必须为 `true`**；当前默认配置是 `false` |
| `min_detect_count` | 进入 `tracking` 前连续检测帧数（默认 5） |
| `max_temp_lost_count` | 普通目标 `temp_lost` 容忍帧数（默认 15）；前哨站 `outpost_max_temp_lost_count` 默认 75 |
| `yaw_offset` / `pitch_offset` | 视觉侧安装/瞄准补偿（默认 -2.3° / 0°），由视觉标定，决策不要重复加 |
| `t_muzzle2gimbal` | 枪口相对云台轴心的平移，当前为 0，需要实测填入以改善弹道 |
| `high_speed_delay_time` / `low_speed_delay_time` / `decision_speed` | 预测延迟参数（默认 0.0 s / 0.3 s / 7 rad/s） |
| `first_tolerance` / `second_tolerance` / `judge_distance` | Shooter 开火容差（默认 3° / 2° / 2 m） |
| `default_bullet_speed` | 仅 MPC `Planner` 在反馈弹速无效时使用；`sentry` 的 `Aimer` 使用反馈弹速，`<14 m/s` 时回退 23 m/s |
| 相机内参/外参/模型文件 | 视觉侧参数，切换相机/安装/模型时必须重新标定 |

---

## 6. 运行与调试入口

### 6.1 启动视觉与决策

```bash
# 默认 Debug 构建（不触发 NDEBUG Release 门控）
cmake --preset default
cmake --build --preset default --target sentry
./build/sentry configs/sentry.yaml

# Release 构建会编译 NDEBUG 分支，注意 §7 的 game_progress 门控
cmake --preset release
cmake --build --preset release --target sentry
./build-release/sentry configs/sentry.yaml
```

决策进程用同一个 `ipc_socket_path` 作为 client 连接；启动顺序任意。联调前确认：

```bash
ls -l /tmp/rm_sentry/vision.sock
```

### 6.2 视觉侧独立调试

- `auto_aim_debug_mpc`：真实相机 + 云台反馈 + 跟踪/MPC 可视化；**不使用 UDS**，不要和 `sentry` 同时占用同一相机和云台串口；默认跟随但固定不开火。见 [自瞄 MPC 实机可视化](debugging/auto-aim-mpc-gui.md)。
- `auto_aim_test`：回放录像 + 姿态文件调试自瞄算法；见 [测试索引](../tests/README.md)。
- `gimbal_test` / `gimbal_feedback_test`：云台 AB 串口与原始四元数诊断。
- OmniScope 网页遥测：见 [OmniScope 调试说明](debugging/omniscope.md)。

### 6.3 联调顺序建议

1. 视觉启动，确认 socket 存在；决策 connect 成功，发送 `DecisionCommand`（默认 `fire_enable=0`）。
2. 观察决策收到 `VisionStatus`（`camera_ok`、`gimbal_ok`、`frame_count`）和 `VisionTarget`（`valid`、`state`、`target_id`、坐标）。
3. 静态目标核对 `frame`、`world_*`、`gimbal_*`、`gimbal_yaw`；标定 `yaw_offset_zero` 与视觉 `yaw_offset/pitch_offset`。
4. 发送 `TargetSelection` / `Invincible`，观察目标过滤是否生效（注意 5/7 默认不可见）。
5. 将 `auto_fire: true`，在 Debug 构建或已移除 Release 门控的前提下，把 `fire_enable=1`、`mode!=Retreat`，观察视觉是否进入开火条件（可配合视觉日志/调试入口）。
6. 杀决策进程/断 socket：确认视觉 500 ms 内 `fire_enable` 视为 false 并停火；决策侧同步停车；重启后能重连。
7. 重启视觉进程：确认决策收到断线并重连，重连后重新下发白名单/无敌名单/命令。
8. 验证不同用户启动时的 `SO_PEERCRED` 行为（当前要求同 UID）。

---

## 7. 已知限制与集成前必须确认的问题

以下均来自当前代码，建议在正式接入决策前逐项确认/修复：

1. **Release 构建 `game_progress == 4` 总门控（高优先级）**
   - `src/sentry.cpp` 中 `#ifdef NDEBUG` 下：`if (game_progress.load() != 4) { command.control=false; command.shoot=false; }`。
   - `game_progress` 仅从云台串口的裁判帧回调 `0x0001` 更新；但新架构视觉串口（USB CDC）只跑 AB 协议，不传裁判帧，所以实机 `game_progress` 恒为 0，Release 下视觉不控制、不开火。
   - 当前可用方案：联调先用 Debug 构建，或由视觉/接口负责人移除该门控改为完全由决策 `fire_enable`/`mode` 控制；不要在决策侧依赖 `VisionStatus.game_progress`。
2. **`auto_fire` 默认 false**：`configs/sentry.yaml` 当前是 `auto_fire: false`，比赛/联调开火必须改为 `true`，否则 `fire_enable=1` 不会产生 mode=2。
3. **默认硬过滤 5 号步兵和前哨站**：`filter_armors()` 中无条件删除 `ArmorName::five` 与 `ArmorName::outpost`；白名单/无敌名单无法重新启用它们。需要打前哨站必须改视觉代码。
4. **`sentry` 路径的装甲板优先级未初始化**：`Armor::priority` 只在旧 `Decider::set_priority()` 中赋值，`sentry` 未调用；tracker 中的优先级排序无法作为可靠选板依据。多个同类/异类目标同时出现时，目标选择可能不符合预期。建议决策用 `TargetSelection` 限制兵种，或修复视觉侧优先级赋值。
5. **单目单目标，跟踪中不主动切目标**：进入 `tracking` 后只有在 `temp_lost` 超时或发散/重置回 `lost` 后才重新选目标；同兵种多台机器人无法区分（ID 只是兵种）。
6. **`DecisionCommand.target_id` 当前不生效**；`DecisionCommand.mode` 只有 `Retreat` 会影响开火，其它模式不改变瞄准/搜索，丢失后的正弦扫掠也不受 `mode` 控制。
7. **`DecisionPose` 未启用**：UDS 服务端只保存，`sentry.cpp` 不读；视觉世界系没有底盘平移补偿，机器人移动时 `world_*`/`vx/vy` 会跟着动。当前不具备“边跑边打”的视觉补偿。
8. **`world_*` 与 `gimbal_*` 语义不同**：
   - `world_*` 是 EKF 旋转中心（`vx/vy` 也是它的世界系速度）；
   - `gimbal_*` 是当前帧检测到的装甲板，只在与目标同名的装甲板出现在当前帧时填充，否则为 0；
   - `gimbal_yaw/pitch` 在云台反馈失效时为 0；`sentry` 在云台反馈失效时不会像调试入口那样暂停，而是继续用单位四元数/全 0 状态跑循环，决策应通过 `VisionStatus.gimbal_ok` 判断并禁火。
9. **`valid=1` 不等于稳定跟踪**：`detecting` 和 `temp_lost` 也会 `valid=1`；决策侧建议显式判断 `state==Tracking(2)` 才请求开火。
10. **`VisionStatus.game_progress` 当前通常为 0**；裁判帧改由决策从导航串口读取，比赛阶段门控必须由决策接管。
11. **`VisionReferee` 已废弃**：不要依赖 UDS 接收裁判帧；决策从导航串口按官方裁判协议解析。
12. **单连接/同 UID/socket 路径**：只支持一个决策 client；跨用户会被 `SO_PEERCRED` 拒绝（需改视觉代码或保持同用户运行）；不要同时运行两个决策客户端。
13. **弹速回退**：云台反馈失效或弹速 `< 14 m/s` 时 `Aimer` 按 23 m/s 计算；实际弹速需要接线/标定确认，否则弹道补偿会偏。
14. **`sentry` 使用 `Aimer`，不是 MPC `Planner`**：当前 UDS 自瞄链路没有 MPC 规划、也没有速度/加速度前馈；只有 `standard_mpc`/`auto_aim_debug_mpc` 使用 `Planner`。不要假设 UDS 接的是 MPC 版本。
15. **`sentry` 与调试程序互斥**：`auto_aim_debug_mpc`/`standard_mpc` 不是 UDS 客户端，会占用同一相机/云台串口；调试完关闭再启动 `sentry`。
16. **视觉自身不判断无敌状态**：`sentry` 只执行决策下发的 `DecisionInvincible` 名单，不解析裁判帧、不知道谁无敌；未发送、连接断开、超时 500 ms 或视觉重启后未重发时都等同于“不滤任何无敌目标”。无敌判断必须由决策从导航串口裁判帧解析并持续下发。

---

## 8. 代码索引

| 内容 | 位置 |
|---|---|
| 视觉主循环 / UDS 对接 / 过滤与许可 | `src/sentry.cpp` |
| UDS 消息定义（**复制这个文件**） | `io/uds/messages.hpp` |
| UDS 服务端实现 | `io/uds/uds_server.cpp`、`io/uds/uds_server.hpp` |
| 云台 AB 协议与收发 | `io/gimbal/gimbal.cpp`、`io/gimbal/gimbal.hpp`、`io/vision_protocol.hpp` |
| 检测模型适配 | `tasks/auto_aim/yolo.cpp`、`tasks/auto_aim/yolos/*` |
| 装甲板/几何/解算 | `tasks/auto_aim/armor.hpp`、`tasks/auto_aim/armor_geometry.hpp`、`tasks/auto_aim/solver.cpp` |
| 跟踪器与 EKF | `tasks/auto_aim/tracker.cpp`、`tasks/auto_aim/target.cpp` |
| 瞄准与开火 | `tasks/auto_aim/aimer.cpp`、`tasks/auto_aim/shooter.cpp` |
| 弹道 | `tools/trajectory.cpp` |
| MPC 规划器（非 `sentry` 链路） | `tasks/auto_aim/planner/planner.cpp` |
| 配置 | `configs/sentry.yaml`（实机）、`configs/sentry_mujoco.yaml`/`configs/sentry_sim.yaml`（仿真/联调） |
| 历史 UDS 接口说明 | `docs/vision-nav-decision-interface.md` |
| 云台 AB 协议说明 | `docs/protocols/gimbal-ab.md` |
