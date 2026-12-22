# 决策—自瞄数据交互与协议现状

> 面向：机器人决策开发、视觉开发、负责联调/协议维护的同学。
> 本文专门梳理**决策与自瞄模块之间需要互相发送哪些数据、方向、现有协议、缺失协议**，并分析
> 上游 `sp_vision_25` / 本仓库初始提交中的 ROS2 遗留代码以及当前 UDS 迁移尚未完成的部分。
> 自瞄内部算法细节和 UDS 收发示例见 [自瞄模块说明与决策接入指南](auto-aim-decision-guide.md)。

---

## 0. 结论摘要

当前视觉进程 `sentry` 与外部决策进程之间**只有 Unix Domain Socket（UDS）这一条实际在用的进程间链路**：

```text
决策进程（UDS client）  ──UDS──▶ 视觉 sentry（UDS server） ──AB 串口──▶ 云台板/发射机构
决策进程（导航串口）    ──导航 USART1──▶ 云台板（9B 底盘速度；上行透传原始裁判帧）
```

现状可以概括为：

1. **视觉 → 决策，已有生效协议**
   - `VisionTarget`（类型 1）：单个目标状态摘要。
   - `VisionStatus`（类型 3）：视觉健康状态。
2. **决策 → 视觉，已有生效协议**
   - `DecisionCommand`（类型 16）：模式 + 开火许可 + 建议目标 ID。
   - `DecisionTargetSelection`（类型 17）：目标白名单。
   - `DecisionInvincible`（类型 18）：无敌名单。
3. **已定义消息但未生效/未完成迁移**
   - `DecisionPose`（类型 20）：服务端保存但 `sentry` 完全不读，无运动补偿。
   - `VisionReferee`（类型 2）：协议号和发送函数保留，但新硬件视觉串口不传裁判帧，实际收不到。
   - `DecisionHeartbeat`（类型 19）：服务端只刷新 `last_rx_`，不替代 `DecisionCommand`，当前没有实际发送端。
   - `DecisionCommand.target_id` 字段存在但视觉忽略；`DecisionCommand.mode` 只有 `Retreat` 会影响开火，其余模式没有行为实现。
4. **当前完全没有协议的数据（需新增协议或继续走导航串口/本地逻辑）**
   - 多目标/原始敌方装甲板列表、装甲板大小类型、置信度、检测框、机器人个体 ID。
   - 决策自身位姿/速度/里程计 → 视觉（用于边跑边打补偿）。
   - 决策 → 视觉的比赛阶段/血量/裁判状态（视觉不处理裁判帧；开火由 `fire_enable`/`mode` 可选门控控制，不再需要旧 `game_progress` 门控）。
   - 视觉 → 决策的原始裁判帧（新架构改走导航串口直读，UDS 中已废弃）。
   - 决策直接控制云台/瞄准角/搜索方向/接管控云台/停止瞄准。
   - 发弹反馈、子弹计数、实际发射状态。
   - 底盘速度/导航指令经由视觉转发（新架构已删除，改由决策直接走导航串口）。
5. **ROS2 遗留**：上游 `sp_vision_25` 初始状态存在的 ROS2 接口是
   `auto_aim_target_pos`、`enemy_status`、`autoaim_target` 三个话题；
   `nav_referee_data`、`cmd_vel` 是 fork 在 UDS 迁移前追加的 ROS2 遗留。
   当前根 CMake 已不编译任何 ROS2 目标，但相关源码、消息定义和文档仍保留在仓库中。

---

## 1. 数据流与进程边界

### 1.1 当前运行架构

```text
┌──────────────────────────── Jetson（同一主机） ────────────────────────────┐
│                                                                            │
│  决策/导航进程（独立可执行程序，UDS client）                               │
│    ├─ 行为状态机 / 追击 / 目标选择 / 开火许可 / 裁判帧解析                 │
│    ├─ UDS：收 VisionTarget / VisionStatus                                  │
│    │       发 DecisionCommand / TargetSelection / Invincible / [Pose]      │
│    ├─ 导航串口 USART1：读原始裁判帧；发 9B 底盘速度帧                      │
│    └─ 不直接控制云台；云台由视觉控制                                       │
│                              │ UDS（/tmp/rm_sentry/vision.sock）           │
│                              ▼                                             │
│  视觉进程 sentry（UDS server）                                             │
│    ├─ 相机 → YOLO → 过滤 → Tracker(EKF) → Aimer → Shooter                 │
│    ├─ 根据决策 fire_enable / mode / 名单决定过滤和是否允许开火             │
│    └─ AB 串口（com_port，USB CDC）：云台反馈 43B / 云台控制 29B            │
│                              │                                             │
└──────────────────────────────┼─────────────────────────────────────────────┘
                               ▼
                 云台板（sentry_gimbal）──板间串口──底盘板（sentry_chassis）──裁判系统
```

关键边界：

- **视觉拥有云台与发射控制链路的最终执行权**。决策通过 UDS 只能提供开火许可、模式、目标过滤；不能直接发送云台 yaw/pitch 或开火位。
- **决策拥有导航串口**。原始裁判帧由云台板导航串口（USART1）直接透传给决策/导航；视觉串口（USB CDC）只跑云台 AB 协议，不再转发裁判帧和底盘速度。
- 两个进程的启动顺序任意；UDS 单连接、同 UID、视觉为 server。

### 1.2 旧架构（上游初始 / UDS 迁移前）对照

```text
上游 sp_vision_25（初始提交 87a3cda）：
  视觉 sentry ──ROS2 话题 auto_aim_target_pos──▶ 导航/决策
  导航/决策  ──ROS2 话题 enemy_status──────────▶ 视觉 sentry（无敌名单）
  导航/决策  ──ROS2 话题 autoaim_target────────▶ 视觉 sentry（白名单，主 sentry 中注释）
  视觉云台/发射控制：CBoard CAN（或后续 Gimbal AB）
  比赛模式：由下位机/CBoard/Gimbal 的 mode 决定是否进入自瞄；视觉内部 Shooter 自动开火

fork 在 UDS 迁移前追加的 ROS2/串口遗留（当前已不在生产链路）：
  导航/决策 ──ROS2 cmd_vel──▶ 视觉 CmdVelSubscriber ──NavSerial 55B──▶ 导航 MCU（见归档 sentry_test_new）
  视觉 ROS2 封装提供 nav_referee_data 发布接口（未在最终主程序找到调用点）
  视觉内部 SentryDecider（tasks/sentry_decision）：云台回调收裁判帧 → 内部状态机 → NavSerial 55B 速度
```

---

## 2. 当前生效的 UDS 协议与数据项

### 2.1 协议框架

| 项 | 约定 |
|---|---|
| 传输 | `AF_UNIX` + `SOCK_SEQPACKET` |
| 角色/路径 | 视觉 server / 决策 client；路径取自 `ipc_socket_path`，默认 `/tmp/rm_sentry/vision.sock` |
| 用户校验 | 当前服务端要求 `SO_PEERCRED.uid == getuid()`，**必须同一 UID**；跨用户会被拒绝 |
| 连接数 | 只允许一个决策 client；新连接会关闭旧连接并清空旧决策状态 |
| 消息边界 | 一次 `send()` 一个完整消息；固定 28 B `Header` + payload（≤1024 B） |
| 帧头/校验 | `magic=0x31564D52`（`RMV1`）、`version=1`、`type`、`seq`、`stamp_ns`（`CLOCK_MONOTONIC`）、`payload_size`、`crc16`（反射多项式 `0x8408`，初值 `0xFFFF`，覆盖 `crc16=0` 的头 + 载荷） |
| 结构定义 | `io/uds/messages.hpp`（建议整文件复制到决策工程） |
| 服务端实现 | `io/uds/uds_server.{hpp,cpp}`；视觉主循环 `src/sentry.cpp` |

### 2.2 UDS 消息类型总表（含未生效/未完成项）

| 类型值 | 消息名 | 方向 | 载荷 | 频率/超时 | 当前状态 |
|---|---|---|---|---|---|
| 1 | `VisionTarget` | 视觉 → 决策 | `TargetState` 64 B | 每 20 ms（≤50 Hz） | **生效**；仅单目标摘要 |
| 2 | `VisionReferee` | 视觉 → 决策 | `RefereeFrame` 260 B | 事件触发 | **保留类型/已废弃**：`sentry` 仍注册云台裁判回调并调用 `send_referee`，但视觉 USB CDC 不传裁判帧，实际不生效；裁判帧由决策从导航串口直读 |
| 3 | `VisionStatus` | 视觉 → 决策 | `VisionStatus` 12 B | 每 100 ms（10 Hz） | **生效**；其中 `game_progress` 无实际来源（通常 0） |
| 16 | `DecisionCommand` | 决策 → 视觉 | `DecisionCommand` 4 B | 建议 10 Hz；视觉只认最近 500 ms 的合法 `DecisionCommand` | **生效（部分字段）**：`fire_enable` 和 `mode==Retreat` 生效；`target_id` 未使用；其他 `mode` 未实现行为 |
| 17 | `DecisionTargetSelection` | 决策 → 视觉 | `TargetSelection` 18 B | 变化时立即 + 建议 1 Hz | **生效**；`enabled=1 && count>0` 白名单；空/非法退化为不限制 |
| 18 | `DecisionInvincible` | 决策 → 视觉 | `InvincibleList` 17 B | 变化时立即 + 建议 1 Hz | **生效**；`count=0` 清空；视觉不自行判断无敌状态 |
| 19 | `DecisionHeartbeat` | 决策 → 视觉 | 空 | 可选 10 Hz | 服务端已处理（只刷新 `last_rx_`），但不替代 `DecisionCommand` 的 500 ms 有效期；当前无实际发送端 |
| 20 | `DecisionPose` | 决策 → 视觉 | `DecisionPose` 28 B | 预留 50 Hz | **仅定义/存储，未接入**：`UdsServer::pose()` 保存，但 `sentry.cpp` 从未读取，无坐标/运动补偿效果 |

超时/失效语义（按当前 `UdsServer` 实现）：

- `ipc.command()`：未连接，或最近 500 ms 内没有收到**合法 `DecisionCommand`** → 返回全 0（`fire_enable=0`）。
- `ipc.target_selection()` / `ipc.invincible()` / `ipc.pose()`：未连接，或最近 500 ms 内没有收到**任何有效决策消息** → 返回默认值（不限制/空/全 0）。
- 新连接 accept 时服务端重置全部决策状态：`command_`、`selection_`、`invincible_`、`pose_` 清零。
- `VisionTarget` / `VisionStatus` 只在有 client 连接时发送；发送非阻塞，发送失败不影响视觉主循环。

### 2.3 逐项数据对照（含“暂无协议”）

#### A. 视觉（自瞄）→ 决策

| 数据项 | 源 → 目的 | 当前协议/状态 | 说明 |
|---|---|---|---|
| 当前跟踪目标状态（单一目标） | `sentry` → 决策 | **现有 UDS `VisionTarget`** | `TargetState`：`valid/state/target_id/frame/x/y/z/vx/vy/world_*/gimbal_*/distance/yaw/gimbal_yaw/gimbal_pitch`；仅 EKF 当前选中的 1 个目标 |
| 目标跟踪状态/丢失指示 | `sentry` → 决策 | **现有 UDS `VisionTarget.state/valid`** | Lost/Detecting/Tracking/TempLost/Switching；`detecting`/`temp_lost` 时 `valid` 也可能为 1 |
| 视觉健康状态 | `sentry` → 决策 | **现有 UDS `VisionStatus`** | `tracking_state/game_progress/camera_ok/gimbal_ok/frame_count/target_id/reserved`；10 Hz |
| 原始裁判帧（cmd_id + 数据） | 视觉 → 决策 | **无有效 UDS 协议**（保留号 `VisionReferee` 已废弃）；**现走导航串口** | 旧 ROS `nav_referee_data` 不再使用；新架构由云台板 USART1 直接透传原始裁判帧给决策/导航，视觉不转发 |
| 比赛阶段/裁判信息 | 视觉 → 决策 | **暂无可靠协议** | `VisionStatus.game_progress` 字段存在但从云台裁判回调获取，当前视觉串口无裁判帧 → 通常为 0；比赛阶段必须由决策从导航串口解析 |
| 多个敌方目标 / 原始装甲板检测列表 | 视觉 → 决策 | **暂无协议** | `sentry` 使用单目标 `Tracker`，每周期最多返回一个 `Target`；UDS/旧 ROS 均未发送全部 `Armor` 列表、检测框、置信度、大小装甲类型、装甲板实例 ID |
| 装甲板大小类型（big/small）、具体机器人个体身份 | 视觉 → 决策 | **暂无协议** | `TargetState.target_id` 只是兵种 ID（1..8），不区分同兵种不同机器人；ArmorType 仅在视觉内部使用 |
| 瞄准解/期望云台角/弹道结果 | 视觉 → 决策 | **暂无协议** | Aimer/Planner 结果只在视觉内部发送给云台，UDS 没有 `aim_yaw/aim_pitch/plan` 字段（`TargetState` 里只有当前云台反馈角 `gimbal_yaw/pitch`） |
| 实际开火/发弹状态、子弹计数 | 视觉 → 决策 | **暂无协议** | 云台反馈 `bullet_count` 等只在视觉内部解析，`VisionStatus` 未转发；决策无法从 UDS 确认实际出弹 |
| 云台模式/连接原始反馈 | 视觉 → 决策 | **暂无协议（仅摘要）** | `VisionStatus.gimbal_ok` 是是否有新鲜反馈的摘要；AB 原始 43B 反馈只到视觉，不转发给决策 |

#### B. 决策 → 视觉（自瞄）

| 数据项 | 源 → 目的 | 当前协议/状态 | 说明 |
|---|---|---|---|
| 开火许可 | 决策 → `sentry` | **现有 UDS `DecisionCommand.fire_enable`** | 1=允许；视觉还需满足 `Shooter` 条件、`auto_fire: true`、非 `Retreat` 等；断线/500 ms 超时自动为 0 |
| 行为模式 | 决策 → `sentry` | **现有字段，语义未完整实现** | `DecisionCommand.mode` 枚举 `Idle/Patrol/Pursue/Retreat/Recover/Buff`；当前只有 `Retreat` 强制禁火，其它模式不改变瞄准、搜索、过滤；没有 ACK/模式切换确认 |
| 目标白名单 | 决策 → `sentry` | **现有 UDS `DecisionTargetSelection`** | `enabled` + `count` + `ids[16]`；按兵种 ID 过滤；旧 ROS `autoaim_target` 语义为空数组=不限制，新协议用 `enabled` 明确区分 |
| 无敌敌人名单 | 决策 → `sentry` | **现有 UDS `DecisionInvincible`** | `count` + `ids[16]`；按兵种 ID 剔除；视觉不自行判断无敌；旧 ROS `enemy_status` 替换项 |
| 决策心跳 | 决策 → `sentry` | **现有可选协议 `DecisionHeartbeat`** | 空载荷，仅刷新 `last_rx_`；必须另外发 `DecisionCommand` 才能保留开火许可 |
| 指定单个目标（`DecisionCommand.target_id`） | 决策 → `sentry` | **字段存在但未生效（暂无有效协议）** | `sentry.cpp` 没有读取 `dec.target_id`；且 ID 只是兵种，无法指定某台具体机器人 |
| 决策自身位姿/速度/里程计（用于边跑边打） | 决策 → `sentry` | **仅有未接入的 `DecisionPose` 结构（暂无生效协议）** | 结构体定义了 `x/y/yaw/vx/vy/wz/localization_state`，`UdsServer` 存到 `pose_`，但 `sentry.cpp` 不调用 `ipc.pose()`，视觉不做坐标变换/运动补偿；上游文档也明确“边跑边打”尚未实现 |
| 比赛阶段/血量/裁判状态（供视觉门控/行为） | 决策 → `sentry` | **暂无协议（不再需要旧门控）** | 旧架构是视觉内部 `SentryDecider` 直接从云台裁判回调读取 `0x0001/0x0003/0x0201/0x0203`；拆出决策后视觉没有 UDS 字段接收这些状态。原 Release `game_progress` 门控已删除，当前通过 `fire_enable/mode` 可选门控表达是否允许开火 |
| 搜索方向/搜索扇区/巡逻策略 | 决策 → `sentry` | **暂无协议** | 视觉丢失后仍固定执行自己的正弦扫掠（yaw ±约 90°、pitch ±15°），不受 `mode` 控制；没有目标方位提示/UDS 搜索指令 |
| 停止瞄准/接管或释放云台控制权 | 决策 → `sentry` | **暂无协议** | UDS 没有 `enable/disable tracking`、`stop control` 字段；`fire_enable=0` 只禁止开火，不停止云台跟踪/瞄准 |
| 云台/发射机构直接控制（yaw/pitch、开火位、模式切换） | 决策 → 视觉 → 云台 | **暂无协议** | 决策不直接连视觉云台串口；AB 协议只由视觉 `Gimbal` 使用；UDS 无云台角/开火原始指令（`fire_enable` 是许可不是直接开火位） |
| 底盘速度/导航指令（旧 `cmd_vel` / `NavData`） | 决策/导航 → 视觉/底盘 MCU | **无 UDS 协议，已移出视觉** | 旧架构 ROS2 `cmd_vel` → 视觉 `CmdVelSubscriber` → `NavSerial` 55B；新架构由决策/导航通过云台板导航串口直发 9B 速度帧，视觉不参与 |
| 裁判帧/自身定位数据经视觉转发 | 决策 → 视觉 → 其他模块 | **暂无协议（已删除）** | 新架构视觉不再持有导航串口；没有 UDS 转发通道 |

> 说明：表中的“暂无协议”表示**当前没有可用的消息定义、收发实现或约定语义**，不能直接当作已支持能力使用；需要由视觉/决策双方先定义协议或明确复用现有导航串口链路。

---

## 3. 当前 UDS 服务端代码实际使用情况

`UdsServer` 对外提供的接口与 `sentry` 实际使用情况：

| `UdsServer` 接口 | 协议类型 | `sentry.cpp` 使用情况 |
|---|---|---|
| `send_target()` | `VisionTarget(1)` | 使用；每 20 ms 节流发送 |
| `send_status()` | `VisionStatus(3)` | 使用；每 100 ms 节流发送 |
| `send_referee()` | `VisionReferee(2)` | 注册在 `Gimbal` 的 `nav_referee_callback` 中调用；新硬件视觉串口不传裁判帧，实际不会触发 |
| `command()` | `DecisionCommand(16)` | 使用；读取 `fire_enable`、`mode`，**未读取 `target_id`** |
| `target_selection()` | `DecisionTargetSelection(17)` | 使用；传入 `filter_armors()` |
| `invincible()` | `DecisionInvincible(18)` | 使用；传入 `filter_armors()` |
| `pose()` | `DecisionPose(20)` | **未使用** |
| `fresh()` | 任意有效消息 | **未使用** |
| `connected()` | 连接状态 | **未使用**（发送接口内部自行判断） |

`UdsServer::dispatch()` 对 `DecisionCommand` 和 `DecisionInvincible`/`TargetSelection` 的载荷长度/`count` 有校验（长度不符或 `count > 16` 直接忽略）；`DecisionPose` 长度符合即保存。`VisionTarget` 的构造逻辑在 `src/sentry.cpp` 的 `make_target_state()`，`VisionStatus` 构造在主循环中。

---

## 4. 上游 `sp_vision_25` 与 ROS2 遗留代码分析

### 4.1 分析依据

- 上游仓库：`TongjiSuperPower/sp_vision_25`，检查的 HEAD 为 `bd9f5e798fa3c6dd3b483ae6627796afb41c608d`。
- 该 HEAD 与本地仓库初始提交 `87a3cda` 的以下文件逐文件一致：
  `src/sentry.cpp`、`src/sentry_bp.cpp`、`src/sentry_debug.cpp`、`src/sentry_multithread.cpp`、
  `io/ros2/{ros2,publish2nav,subscribe2nav}.{hpp,cpp}`、
  `tasks/omniperception/decider.{hpp,cpp}`、`configs/sentry.yaml`。
- 上游初始仓库**不包含** `sp_msgs/` 消息包目录，也不包含 `cmd_vel_subscriber`、`nav_referee` 相关文件；
  这些是本 fork 后续接入导航时追加的。
- 本地相关演进入口（供追溯）：
  - `4a160e0` 创建本地 `sp_msgs` 消息定义；
  - `1822392` 将 `cmd_vel` 订阅转发整合进 ROS2 模块；
  - `d71df1f` 在 `io/gimbal`/`io/ros2` 添加裁判系统数据转发接口；
  - `2d743da` 将视觉内哨兵决策拆到 `tasks/sentry_decision`；
  - `e8508fd` 引入 UDS server 并移除构建中的 ROS2 依赖；
  - `47f0f8d` 更新 UDS 接口文档。

### 4.2 上游初始 ROS2 接口清单

上游 `src/sentry.cpp` 的典型主循环包含：

```cpp
io::ROS2 ros2;
io::CBoard cboard(config_path);
...
decider.get_invincible_armor(ros2.subscribe_enemy_status());
decider.armor_filter(armors);
// decider.get_auto_aim_target(armors, ros2.subscribe_autoaim_target());  // 主 sentry 中被注释
decider.set_priority(armors);
auto targets = tracker.track(armors, timestamp);
...
Eigen::Vector4d target_info = decider.get_target_info(armors, targets);
ros2.publish(target_info);
```

#### 话题 1：`auto_aim_target_pos`（视觉 → 导航/决策）

| 项 | 内容 |
|---|---|
| 节点/发布者 | 视觉进程内 `Publish2Nav` 节点 `auto_aim_target_pos_publisher` |
| 话题名 | `auto_aim_target_pos` |
| 消息类型 | `std_msgs/msg/String` |
| 载荷格式 | 逗号分隔字符串：`x,y,z,id`（由 `std::to_string` 拼接） |
| 实际数值 | `Decider::get_target_info()` 返回 `Eigen::Vector4d{x, y, 1, ArmorName+1}`：`x`、`y` 是当前同名检测板 `armor.xyz_in_gimbal` 的前两维；第 3 项固定为 `1`（不是真正的 z 坐标）；第 4 项为 1-based 兵种 ID |
| 无目标/无匹配 | 返回全 0 向量，仍发布字符串 `"0.000000,0.000000,0.000000,0.000000"` |
| 坐标系 | 云台系（仅 x/y，无 z） |
| 频率/节流 | 主循环每帧无条件调用 `ros2.publish()`，无节流、无时间戳 |
| 状态 | 上游主 `sentry.cpp` 中启用；`sentry_bp`、`sentry_debug`、`sentry_multithread`、`sentry_test_new` 也调用；当前仓库 **ROS2 未编译**，已被 UDS `VisionTarget` 替代 |

遗留问题：只有位置两维 + 常量 + 兵种 ID，没有 `valid/state`、速度、云台 yaw/pitch、z、时间戳；无法直接用于稳定追击/丢失区分。`get_target_info` 只按 `armor.name == target.name` 匹配第一个检测板，不检查大小装甲类型。

#### 话题 2：`enemy_status`（导航/决策 → 视觉，无敌名单）

| 项 | 内容 |
|---|---|
| 节点/订阅者 | 视觉进程内 `Subscribe2Nav` 节点 `nav_subscriber` |
| 话题名 | `enemy_status` |
| 消息类型 | `sp_msgs/msg/EnemyStatusMsg`（本地 `sp_msgs/msg/EnemyStatusMsg.msg`） |
| 字段 | `builtin_interfaces/Time timestamp`；`int8[] invincible_enemy_ids` |
| 视觉处理 | `Subscribe2Nav` 用容量 1 的 `ThreadSafeQueue` 保存最新消息；收到回调清空队列再 push；连续收到至少 2 条后启动/重置 1500 ms 定时器，1500 ms 无新消息清空队列；`Decider::get_invincible_armor()` 将 `id` 转成 `ArmorName(id - 1)` 加入 `invincible_armor_`，`armor_filter()` 过滤同名装甲板 |
| ID 范围 | 1-based 兵种 ID（1 英雄、2 工程、3/4/5 步兵、6 哨兵、7 前哨站、8 基地）；旧代码**未校验 id 范围**，`id <= 0` 或过大时会构造非法 `ArmorName` |
| 状态 | 上游所有 sentry 入口都调用 `get_invincible_armor(ros2.subscribe_enemy_status())`；当前已被 UDS `DecisionInvincible` 替代 |

遗留细节：旧超时为约 1.5 s（新 UDS 为 500 ms）；`enemy_status_counter_ >= 2` 后才启动定时器，因此只收到 1 条消息时不会过期；携带 ROS 时间戳但视觉代码基本只打印，不用于时效判断。

#### 话题 3：`autoaim_target`（导航/决策 → 视觉，目标白名单）

| 项 | 内容 |
|---|---|
| 节点/订阅者 | 视觉进程内 `Subscribe2Nav` 节点 `nav_subscriber` |
| 话题名 | `autoaim_target` |
| 消息类型 | `sp_msgs/msg/AutoaimTargetMsg`（本地 `sp_msgs/msg/AutoaimTargetMsg.msg`） |
| 字段 | `builtin_interfaces/Time timestamp`；`int8[] target_ids` |
| 视觉处理 | 同样容量 1 队列 + 1500 ms 超时定时器；`Decider::get_auto_aim_target()` 将合法 ID（`1..ARMOR_NAMES.size()`，即 1..9，含 `not_armor` 对应 9）转为白名单，`armors.remove_if` 只保留白名单兵种；空数组表示不限制（不会清空已有白名单外的所有目标——空数组直接 return，因此无法表达“禁止所有目标”） |
| 启用情况 | 上游主 `sentry.cpp` 和 `sentry_bp.cpp` 中调用被注释；`sentry_debug.cpp` 实际调用；`sentry_multithread.cpp`、`sentry_test_new.cpp` 未调用 |
| 状态 | 当前被 UDS `DecisionTargetSelection` 替代；新协议用 `enabled` 字段区分“不限制”和“限制为空” |

#### 上游没有的 ROS2/导航数据

上游初始仓库中没有以下协议：

- 决策开火许可 / 行为模式；
- 决策自身位姿/速度/里程计；
- 视觉健康状态；
- 视觉 → 决策原始裁判帧 `nav_referee_data`；
- 底盘速度 `cmd_vel` 订阅转发（是 fork 后续追加）。

### 4.3 fork 在 UDS 迁移前追加的 ROS2/串口遗留

| 遗留项 | 来源/代码 | 数据内容与方向 | 当前状态与分析 |
|---|---|---|---|
| `nav_referee_data` | `io/ros2/ros2.{hpp,cpp}`、`io/gimbal/gimbal.{hpp,cpp}`；本地提交 `d71df1f` 添加 | ROS2 `std_msgs/msg/UInt8MultiArray`；视觉发布节点 `nav_referee_pub_node`，话题 `nav_referee_data`；载荷前 2 字节为小端 `cmd_id`，后续为原始裁判数据字节 | `ROS2::publish_nav_referee_data()` 接口存在于源码；在仓库历史/当前主程序未找到实际调用点；后续 UDS 保留 `VisionReferee(2)` + `UdsServer::send_referee()`，但新硬件视觉串口不传裁判帧，**已废弃**；新架构由云台板导航串口直读 |
| `cmd_vel` 订阅 | `io/ros2/cmd_vel_subscriber.{hpp,cpp}`；本地提交 `1822392` 添加 | ROS2 `geometry_msgs/msg/Twist`；话题硬编码 `/red_standard_robot1/cmd_vel`；回调把 `linear/angular` 写入 `NavData` 队列；`ROS2::get_last_cmd_vel_data()` 取出最新值 | 仅归档 `src/archive/sentry_test_new.cpp` 调用并用 `io::NavSerial` 发送 55 B `NavData` 帧；上游主 sentry 未使用；UDS 迁移后 `sentry` 不再持有导航串口，**新架构无对应 UDS 协议**（决策直接向云台板导航串口发 9 B 速度帧） |
| `SentryDecider`（视觉内决策） | `tasks/sentry_decision/sentry_decision.{hpp,cpp}`；本地提交 `2d743da` 拆分 | 视觉进程内状态机：从 `Gimbal` 裁判回调解析 `0x0201`（机器人状态）、`0x0203`（位置）、`0x0003`（血量）、`0x0001`（比赛阶段）；线程生成 `NavData.linear_x/linear_y` 等速度；通过 `io::NavSerial` 55 B 发导航 MCU | 不是进程间协议；UDS 迁移后未编译（根 CMake 不再 `add_subdirectory(tasks/sentry_decision)`）；header 仍 include `io/ros2/ros2.hpp`；其 `game_progress`/低血量返航逻辑由外部决策接管，原残留 `game_progress == 4` 门控已从 `sentry.cpp` 删除 |
| 本地 `sp_msgs` 定义 | `sp_msgs/msg/EnemyStatusMsg.msg`、`AutoaimTargetMsg.msg`；本地提交 `4a160e0` | ROS2 消息包，定义 `timestamp` + `int8[]` | 根 CMake 不再查找/构建；保留作历史参考；当前 UDS 使用 `io/uds/messages.hpp` |

### 4.4 当前构建/代码中的 ROS2 遗留状态

- 根 `CMakeLists.txt` 已移除 `ament_cmake/rclcpp/std_msgs/geometry_msgs/sp_msgs` 查找；`io/CMakeLists.txt` 不再把 `io/ros2/*` 编译进 `io`；`src/CMakeLists.txt` 中 `sentry` 无条件构建。
- 以下目录/文件仍留在仓库中但**不参与当前默认构建**：
  - `io/ros2/*`（依赖外部 ROS2/sp_msgs 头文件，不能单独编译）
  - `sp_msgs/*`（独立消息包，根工程不构建）
  - `tasks/omniperception/*`（旧 `Decider` 全向感知；`tracker.hpp` 仍 include `perceptron.hpp` 仅为了 `DetectionResult` 类型，未链接其实现）
  - `tasks/sentry_decision/*`（旧视觉内决策）
  - `src/archive/*`、`tests/ros2/*`（不注册 CMake 目标）
- `io/nav_serial.{hpp,cpp}` 仍被 `io/CMakeLists.txt` 编译进 `io` 库，但当前 `sentry` 已不使用；这是尚未清理的旧导航串口实现。
- `io/ros2/cmd_vel_subscriber.*` 的 `geometry_msgs` 依赖和 `io/ros2/subscribe2nav.*` 的 `sp_msgs` 依赖只在恢复 ROS2 构建时才会暴露；当前代码正常编译不依赖它们。

---

## 5. UDS 迁移完整性审计

### 5.1 已完成的迁移部分

| 能力 | 现状 |
|---|---|
| 视觉—决策进程间通信 | `io/uds/messages.hpp` + `io/uds/uds_server.*` 已实现；视觉 `sentry` 已作为 server 启动；socket 父目录创建、权限、`SO_PEERCRED` 同 UID、单连接、断线重连、非阻塞发送均已实现 |
| 目标状态上报 | `VisionTarget` 已由 `sentry.cpp` 每 20 ms 发送；替代旧 ROS `auto_aim_target_pos` |
| 视觉健康上报 | `VisionStatus` 每 100 ms 发送；旧 ROS 无对应消息 |
| 无敌名单 | 决策 `DecisionInvincible` → `UdsServer` → `filter_armors()` 已接通；替代旧 ROS `enemy_status` |
| 目标白名单 | 决策 `DecisionTargetSelection` → `filter_armors()` 已接通；替代旧 ROS `autoaim_target` |
| 开火许可/模式 | `DecisionCommand` 已接收；`fire_enable` 与 `mode==Retreat` 生效；替代旧架构中视觉完全自主开火 |
| 构建去 ROS 化 | 根/`io`/`src` CMake 不再要求 ROS2/sp_msgs；默认 `sentry` 可无 ROS 环境构建；部署脚本不再 source ROS |

### 5.2 未完成/残留/不一致的迁移项

1. **`VisionReferee` / 裁判帧 / `game_progress` 残留（待清理）**
   - `io/uds/messages.hpp` 仍有 `VisionReferee=2`；`UdsServer` 仍有 `send_referee()`；`src/sentry.cpp` 仍给 `Gimbal` 注册 `nav_referee_callback` 并调用 `ipc.send_referee()`，同时从 `0x0001` 更新 `game_progress`。
   - 新架构视觉串口（USB CDC）只跑 AB 协议，不含裁判帧，因此该回调不会触发；`VisionStatus.game_progress` 通常恒 0。
   - Release 构建的 `game_progress == 4` 总门控已从 `src/sentry.cpp` 删除；当前控制/开火仅由决策 `DecisionCommand` 可选门控（`fire_enable`/`mode`）和视觉 `Shooter`/`auto_fire`/云台反馈/电控约束决定。
   - 仍需在后续协议重构中清理上述 `VisionReferee`/`game_progress` 残留；视觉不再需要比赛阶段信息协议。
2. **`DecisionPose` 只有结构体定义和存储，无消费端**
   - `io/uds/messages.hpp` 定义 `DecisionPose`、`UdsServer::dispatch()` 保存 `pose_`、`UdsServer::pose()` 可读取，但 `src/sentry.cpp` 完全没有调用 `ipc.pose()`。
   - 视觉 `Solver`/`Aimer` 没有使用决策位姿/速度做坐标变换或运动补偿；当前“边跑边打”仍不具备。
   - 没有约定 `localization_state` 的消费行为（全 0 也不影响视觉）。
3. **`DecisionCommand` 语义只有一部分实现**
   - `fire_enable` 生效；`mode==Retreat(3)` 强制禁火生效。
   - `mode` 的 `Idle(0)/Patrol(1)/Pursue(2)/Recover(4)/Buff(5)` 未被 `sentry.cpp` 使用，不改变瞄准/搜索/滤波/云台模式，也没有定义各模式与 `DecisionPose`/搜索协同的语义。
   - `target_id` 字段被 `sentry` 忽略（只靠 `DecisionTargetSelection` 做兵种白名单）；无法指定具体机器人实例。
   - 缺少模式变更 ACK/当前模式回传（可视化调试时只能看视觉侧日志/Plotter 的 `fire_enable`）。
4. **`DecisionHeartbeat` 不成体系**
   - 类型定义与 `UdsServer::dispatch()` 处理存在，只刷新 `last_rx_`（影响 selection/invincible/pose 过期），不刷新 `DecisionCommand` 专用时间戳，也不产生开火许可。
   - 没有实际决策端实现参考；建议直接以 10 Hz `DecisionCommand` 作为心跳，不要额外依赖 `DecisionHeartbeat`。
5. **`VisionTarget` 仅单目标摘要**
   - 当前 `Tracker` 是单目标状态机（`std::list<Target>` 最多 1 个）；`make_target_state()` 取 `targets.front()`。
   - 没有多目标/全装甲板列表、没有装甲板大小/置信度/坐标系外其他实例信息；旧 ROS `auto_aim_target_pos` 也只有单目标两维位置。
   - 如果决策同学需要“看到所有敌方装甲板后再选择”，当前协议和视觉跟踪器都不支持，需要扩展视觉侧 `Tracker`/UDS 协议，不能只在决策侧解决。
6. **丢失后的搜索/行为协同没有协议**
   - 视觉 `lost` 超过 1 s 后固定执行正弦扫掠（与旧 fork 行为相同），不接收决策搜索方向/扇区/是否搜索；`DecisionCommand.mode` 也不改变该行为。
   - 决策没有“要求视觉停止跟踪/释放云台/接管云台”的 UDS 字段；`fire_enable=0` 只禁止开火。
7. **决策自身/裁判/底盘数据没有进入视觉的新协议**
   - 旧 fork 的 `SentryDecider` 在视觉进程内直接读裁判帧并生成 `NavData` 导航速度；拆出决策后，视觉不再能获得比赛阶段/血量，也没有 UDS 协议让决策传入。
   - 旧 `cmd_vel`/`NavData` 转发路径已删除；新架构决策直接走导航串口，视觉没有对应 UDS 消息。
   - 旧 `io/nav_serial.*` 仍编入 `io` 库成为 dead code；旧 `VisionReferee` 成为 dead protocol；后续清理时需区分“保留供历史/调试”与“实际生效接口”。
8. **协议实现只在视觉侧**
   - 当前仓库内只有 `UdsServer`（server）和 `sentry` 发送/接收逻辑，**没有实际决策客户端实现**（`docs/auto-aim-decision-guide.md` 只给示例骨架）；`tests/` 下也没有 UDS 端到端测试目标。
   - 旧 `tests/ros2/*` 未注册构建；旧 `tests/archive/experiments/publish_test/subscribe_test` 也不参与构建。
9. **`auto_fire` 配置仍保留视觉总开关**
   - 这是上游遗留的本地开火门控：`configs/sentry.yaml` 默认 `auto_fire: false`；即使决策 `fire_enable=1` 也不会开火。接入前必须显式改成 `true`（并评估是否要由决策完全控制）。
10. **文档与代码的细节差异**
    - 旧文档 `docs/vision-nav-decision-interface.md` 中“决策侧仍需按 §4 接入”“不同用户可用组权限”等是待确认/旧草案；当前代码实际要求同 UID，且 UDS 客户端尚未落地。
    - 旧文档描述 `DecisionPose`“第一版只保存”与代码一致，但接口说明未强调 `sentry` 完全不读；新文档/本表按代码实际行为标注。

---

## 6. 建议的接入边界（当前协议能做什么/不能做什么）

### 6.1 可直接用现有 UDS 实现的

- 决策作为 UDS client 连接视觉，读取 `VisionTarget` + `VisionStatus` 做行为状态机、追击/撤退判断。
- 决策按 10 Hz 发送 `DecisionCommand`，用 `fire_enable` 控制是否允许开火，用 `mode=Retreat` 强制撤退禁火。
- 决策发送 `DecisionInvincible`（来自裁判帧解析）和 `DecisionTargetSelection`（兵种白名单），变化时立即发并 1 Hz 重发。
- 决策侧判断目标是否稳定 `state==Tracking`、`camera_ok/gimbal_ok`、自身比赛阶段/血量/急停状态，再决定是否置 `fire_enable=1`。
- 决策与导航通过导航串口直接控制底盘/读取裁判帧，不经过视觉。

### 6.2 当前做不到、需要双方先补协议/实现的

| 需求 | 当前状况 | 建议归属 |
|---|---|---|
| 决策要看到多个敌方目标/全部装甲板 | 无协议 + 视觉 `Tracker` 是单目标、`sentry` 只发 `targets.front()` | 视觉扩展多目标/装甲板列表 + 新 UDS 消息（或明确只维护单目标） |
| 决策要指定具体某一台机器人 | `target_id` 未使用且只是兵种 ID | 设计实例 ID 或扩展 `TargetSelection` 语义 |
| 决策要把自身位姿/速度给视觉做边跑边打补偿 | `DecisionPose` 仅结构体占位，视觉 `Sentry` 未消费 | 视觉侧实现 `pose()` 接入 + 坐标变换协议约定；或决策侧自行补偿 |
| 决策要告诉视觉比赛阶段/血量/模式门控 | 无 UDS 字段；旧视觉内 `SentryDecider` 已移除；旧 `game_progress==4` Release 门控已删除 | 由决策 `fire_enable/mode` 可选门控控制；视觉不再处理比赛阶段消息 |
| 决策要停止视觉云台跟踪/改变搜索方向 | 无协议；`mode` 未实现 | 新 UDS 消息/扩展 `DecisionCommand` 语义并在 `sentry.cpp` 实现 |
| 决策要直接控制云台瞄准或读取瞄准解/发弹反馈 | 无协议；云台 AB 只由视觉拥有 | 新协议或明确“视觉独占云台 + Shooter 联锁”的边界 |
| 决策/导航要视觉转发底盘速度/裁判帧 | 旧 ROS/NavSerial 路径已在生产删除；新架构直连导航串口 | 不再放回视觉；保持决策/导航直读直发 |

---

## 7. 代码/资料索引

| 内容 | 位置 |
|---|---|
| 当前视觉—决策 UDS 协议结构 | `io/uds/messages.hpp` |
| 当前 UDS server 实现 | `io/uds/uds_server.{hpp,cpp}` |
| 当前视觉主循环 / 发送接收与门控 | `src/sentry.cpp` |
| 当前 UDS 使用指南（含字段与最小客户端） | `docs/auto-aim-decision-guide.md` |
| 旧 UDS 接口草案（部分待确认项） | `docs/vision-nav-decision-interface.md` |
| 上游初始 ROS2 封装 | `io/ros2/{ros2,publish2nav,subscribe2nav}.{hpp,cpp}`（上游 `sp_vision_25` HEAD `bd9f5e7` / 本地初始 `87a3cda` 相同） |
| fork 追加的 ROS2 遗留 | `io/ros2/cmd_vel_subscriber.{hpp,cpp}`、`io/ros2/ros2.{hpp,cpp}` 中 `nav_referee_pub_`/`publish_nav_referee_data` |
| 本地 `sp_msgs` 消息定义（历史） | `sp_msgs/msg/EnemyStatusMsg.msg`、`sp_msgs/msg/AutoaimTargetMsg.msg`、`docs/protocols/sp-msgs.md` |
| 上游视觉内过滤/优先级逻辑 | `tasks/omniperception/decider.{hpp,cpp}` |
| fork 视觉内决策（未编译） | `tasks/sentry_decision/sentry_decision.{hpp,cpp}` |
| 旧导航串口（当前 `io` 仍编译但 `sentry` 不用） | `io/nav_serial.{hpp,cpp}`、`io/vision_protocol.hpp` |
| 旧哨兵入口（未编译，ROS2 使用示例） | `src/archive/sentry*.cpp` |
| 云台 AB 协议 | `docs/protocols/gimbal-ab.md`、`io/gimbal/gimbal.cpp`、`io/vision_protocol.hpp` |
| 当前构建边界 | 根 `CMakeLists.txt`、`io/CMakeLists.txt`、`src/CMakeLists.txt` |
| 上游源码参照 | `https://github.com/TongjiSuperPower/sp_vision_25`（分析时 HEAD `bd9f5e798fa3c6dd3b483ae6627796afb41c608d`） |
