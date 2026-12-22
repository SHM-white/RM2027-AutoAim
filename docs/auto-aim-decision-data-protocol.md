# 决策—自瞄：目标架构与协议现状

> 本文先给出**已确认的目标架构与目标协议**，再单独列出**当前代码尚未按目标实施的部分**和**已决定删除的 ROS2 遗留**，避免把“目标方案”“当前实现”“历史遗留”混在一起。
> 自瞄内部算法与当前 UDS 字段细节另见 [自瞄模块说明与决策接入指南](auto-aim-decision-guide.md)。

---

## 0. 目标架构（最终形态）

```text
┌──────────────────────────── Jetson（同一主机） ────────────────────────────┐
│                                                                            │
│  决策/导航进程（独立程序，UDS client）                                     │
│    ├─ 行为状态机 / 追击 / 目标选择 / 开火许可 / 裁判帧解析                 │
│    ├─ UDS：收 VisionTarget / VisionStatus                                  │
│    │       发 DecisionCommand / TargetSelection / Invincible / Heartbeat   │
│    │       （DecisionPose 保留定义，当前不参与控制）                       │
│    ├─ 导航串口 USART1：读原始裁判帧；发 9B 底盘速度帧                      │
│    └─ 不直接控制云台；不要求视觉处理裁判系统/底盘速度                      │
│                              │ UDS（/tmp/rm_sentry/vision.sock）           │
│                              ▼                                             │
│  视觉进程 sentry（UDS server）                                             │
│    ├─ 相机 → YOLO → 过滤 → Tracker(EKF) → Aimer → Shooter                 │
│    ├─ 按决策 fire_enable / mode / 白名单 / 无敌名单过滤与是否允许开火      │
│    ├─ 不处理裁判帧、不维护 game_progress、不持有导航串口                   │
│    └─ AB 串口（com_port，USB CDC）：云台反馈 43B / 云台控制 29B            │
│                              │                                             │
└──────────────────────────────┼─────────────────────────────────────────────┘
                               ▼
                 云台板（sentry_gimbal）──板间串口──底盘板（sentry_chassis）──裁判系统
```

### 0.1 职责边界

| 模块 | 负责 | 不负责 |
|---|---|---|
| 决策/导航进程 | 行为状态机、追击/撤退、目标选择、开火许可、无敌/白名单、裁判帧解析、底盘速度（导航串口 9B） | 不直接控制云台 yaw/pitch；不通过视觉转发导航/裁判数据 |
| 视觉 `sentry` | 识别、跟踪、瞄准、弹道、云台 AB 控制、视觉侧开火联锁（`Shooter`/`auto_fire`） | 不读裁判帧、不维护比赛阶段、不处理 `cmd_vel` 或底盘速度、不转发裁判系统消息 |
| 云台/底盘电控 | 执行云台/发射机构、底盘速度；**强制安全锁放在电控侧** | 决策/视觉的开火许可都只是请求/许可，不能绕过电控安全约束 |

### 0.2 通信边界

| 链路 | 方向 | 用途 | 目标状态 |
|---|---|---|---|
| UDS `/tmp/rm_sentry/vision.sock` | 视觉 server ↔ 决策 client | 目标状态、视觉健康、开火许可/模式、过滤名单、心跳、位姿占位 | **唯一视觉—决策进程间链路** |
| 云台 AB 串口 `com_port` | 视觉 ↔ 云台板 | 43B 云台反馈（yaw/pitch/弹速/模式等）、29B 云台/开火控制 | 仅视觉拥有 |
| 导航串口 USART1 | 决策/导航 ↔ 云台板 | 下行 9B 底盘速度；上行原始裁判帧透传 | 决策/导航直连，不经视觉 |
| ROS2 / `sp_msgs` | — | 历史接口 | **目标架构不使用，全部删除** |

---

## 1. 目标协议总览（已确认，待代码实施）

### 1.1 公共传输与帧格式

保持当前 UDS 帧格式不变：

- `AF_UNIX` + `SOCK_SEQPACKET`，文件路径 `ipc_socket_path`（默认 `/tmp/rm_sentry/vision.sock`）
- 视觉为 server，决策为 client；单连接；当前实现要求同 UID
- 固定 28 B `Header` + payload（≤1024 B）：
  - `magic=0x31564D52`（`RMV1`）
  - `version=1`
  - `type`、`seq`
  - `stamp_ns`（`CLOCK_MONOTONIC`）
  - `payload_size`
  - `crc16`（反射多项式 `0x8408`，初值 `0xFFFF`，覆盖 `crc16=0` 的头 + 载荷）
- 结构定义最终仍以 `io/uds/messages.hpp` 为准（协议重构实施时更新）

### 1.2 目标消息定义表

| 类型 | 消息 | 方向 | 目标定义与语义 | 发送/失效规则 |
|---|---|---|---|---|
| 1 | `VisionTarget` / `TargetState` | 视觉 → 决策 | **沿用现有 64B 单目标 EKF 摘要字段**：`valid/state/target_id/frame/x/y/z/vx/vy/world_*/gimbal_*/distance/yaw/gimbal_yaw/gimbal_pitch`；不做多目标扩展 | 每 20 ms（≤50 Hz）；仅连接时发送；无目标发 `valid=0` |
| 2 | ~~`VisionReferee`~~ | — | **删除**（连 `RefereeFrame`、`send_referee`、视觉侧云台裁判回调一并清理）；裁判帧由决策从导航串口直读 | — |
| 3 | `VisionStatus` | 视觉 → 决策 | 仅保留健康字段：`tracking_state`、`camera_ok`、`gimbal_ok`、`frame_count`、`target_id`、`reserved`（补齐对齐）；**删除 `game_progress`** | 每 100 ms（10 Hz） |
| 16 | `DecisionCommand` | 决策 → 视觉 | 保留 `mode` + `fire_enable` 两个字段（其余按 4B 对齐保留位或省略，**删除 `target_id`**）；`fire_enable` 是**可选 AND 门控**：为 0 必禁火，为 1 也只允许不能强制开火；`mode` 为可扩展枚举，初始定义 `Normal=0`、`Retreat=1`，`Retreat` 强制禁火 | 建议 10 Hz 心跳；**500 ms** 内无合法 `DecisionCommand` → `fire_enable` 视为 0、`mode` 视为 0 |
| 17 | `DecisionTargetSelection` / `TargetSelection` | 决策 → 视觉 | 简化结构：**删除 `enabled`**，保留 `count` + `ids[16]`；`count=0` 表示不限制；`ids` 为 1-based 兵种 ID（1..8）；非法 ID 忽略，全部非法按不限制；无法表达“禁止所有目标”（用 `fire_enable=0`）；视觉对 5 号步兵/前哨站的既有硬过滤保留 | 变化时立即发 + 建议 1 Hz 重发；**1500 ms** 无对应消息/心跳则恢复不限制 |
| 18 | `DecisionInvincible` / `InvincibleList` | 决策 → 视觉 | 保留 `count` + `ids[16]`（16 个 ID 足够）；1-based 兵种 ID；服务端校验 `count<=16`，过滤跳过 1..8 之外 ID；`count=0` 清空；视觉**不自行判断无敌**，必须由决策从裁判帧解析后下发 | 变化时立即发 + 建议 1 Hz 重发；**1500 ms** 无对应消息/心跳则清空；重连/视觉重启后需重发 |
| 19 | `DecisionHeartbeat` | 决策 → 视觉 | 保留空载荷消息；作为会话/名单保活：**刷新 `TargetSelection`、`DecisionInvincible`、`DecisionPose` 的 1500 ms 过期计时**；**不刷新** `DecisionCommand` 的 500 ms 开火许可有效期 | 可选 10 Hz；名单不重发时可用它续期（但重连后仍需重发名单） |
| 20 | `DecisionPose` | 决定 → 视觉 | 保留当前 28B 结构定义（`x/y/yaw/vx/vy/wz/localization_state/reserved[3]`）；服务端保存；**`sentry` 当前不消费，无运动补偿语义**，作为后续“边跑边打”的预留协议 | 可选；**1500 ms** 无对应消息/心跳失效；发送与否不影响当前控制 |

> 说明：`DecisionCommand` 的 `mode` 枚举保留可扩展性（后续新增模式时按数值追加，不改变 `Normal=0`/`Retreat=1` 的含义）；视觉只实现明确的模式行为，未实现的新值按默认行为处理（不改变当前瞄准/搜索，只参与 `!=Retreat` 判断前需先定义）。

### 1.3 失效/安全语义汇总

| 项 | 目标规则 |
|---|---|
| `DecisionCommand` | 未连接或最近 **500 ms** 无合法 `DecisionCommand` → 视觉 `fire_enable` 视为 0、`mode` 视为 0；视觉不能强制开火 |
| `TargetSelection` / `DecisionInvincible` / `DecisionPose` | 各自按最后一条对应消息或 `DecisionHeartbeat` 计算，超过 **1500 ms** 过期（白名单恢复不限制、无敌名单清空、pose 清零） |
| 连接 accept/断线 | 新连接清空全部决策状态；连接断开后视觉按上面的默认值行为处理 |
| 视觉→决策消息 | `VisionTarget` ≤50 Hz、`VisionStatus` 10 Hz；仅连接时发送；非阻塞发送 |
| 视觉侧最终开火链 | 决策 `fire_enable=1` AND `mode != Retreat` AND 视觉 `Shooter` 通过 AND `auto_fire: true`（比赛配置）AND 云台反馈有效；最终仍受电控安全锁约束 |
| 比赛阶段 | 视觉不再接收/解析裁判帧，不再有 `game_progress == 4` 总门控；比赛阶段由决策从导航串口解析，通过 `fire_enable`/`mode` 表达 |
| 旧 Release 门控 | **已从 `src/sentry.cpp` 删除** |

### 1.4 目标协议覆盖的数据清单

#### 视觉 → 决策

| 数据 | 目标协议 |
|---|---|
| 当前跟踪的单目标状态（ID/状态/坐标/速度/云台角等） | `VisionTarget`（沿用 64B 单目标） |
| 视觉健康状态（相机/云台/帧计数/跟踪状态） | `VisionStatus`（无 `game_progress`） |
| 多个敌方目标 / 原始装甲板列表 / 装甲板大小 / 置信度 / 具体机器人实例 ID | **暂无协议（目标协议未覆盖，需另行设计并改造多目标 Tracker）** |
| 瞄准解/期望云台角/发弹反馈/子弹计数 | **暂无协议（视觉独占云台与发射控制，不通过 UDS 暴露）** |
| 原始裁判帧 / 比赛阶段 | **不经视觉、无 UDS 协议**；决策从导航串口直读 |

#### 决策 → 视觉

| 数据 | 目标协议 |
|---|---|
| 开火许可 | `DecisionCommand.fire_enable`（可选 AND 门控，500 ms） |
| 行为模式 | `DecisionCommand.mode`（当前仅 `Normal`/`Retreat` 初始定义，可扩展；`Retreat` 强制禁火） |
| 目标白名单 | `DecisionTargetSelection`（简化后 `count/ids[16]`，1500 ms） |
| 无敌敌人名单 | `DecisionInvincible`（`count/ids[16]`，1500 ms） |
| 会话/名单保活 | `DecisionHeartbeat`（空载荷，刷新白名单/无敌/pose 计时，不刷新开火许可） |
| 决策自身位姿/速度/里程计 | `DecisionPose` 仅保留结构占位，**视觉未消费、暂无生效协议**；边跑边打需另行实现 |
| 比赛阶段/血量/裁判状态 | **无协议**；视觉不处理，决策本地解析裁判帧后通过 `fire_enable/mode` 表达 |
| 搜索方向/扇区/巡逻策略、停止瞄准/释放云台、直接控制云台角/开火位 | **暂无协议（目标协议未覆盖）** |
| 底盘速度/导航指令 | **不经视觉、无 UDS 协议**；决策/导航走导航串口 9B 速度帧 |
| 指定具体某一台机器人 | **暂无协议**（`DecisionCommand.target_id` 删除；现有 ID 仅代表兵种） |

---

## 2. 当前代码实现现状与目标差距

> 截至本次修改：**只完成了 Release `game_progress == 4` 总门控的删除**；第 1 节中的协议字段/结构/超时调整和遗留清理**尚未实施**。当前代码可运行行为以 `src/sentry.cpp`、`io/uds/*` 为准。

| 项目 | 目标方案 | 当前代码现状 | 状态 |
|---|---|---|---|
| UDS 公共帧格式 | 保持现状 | 已实现 `io/uds/messages.hpp`、`uds_server.*` | 已符合目标 |
| `VisionTarget` | 沿用当前 64B 单目标字段 | 已发送；每 20 ms 节流 | 已符合目标（无需结构修改） |
| `VisionReferee` | 删除 | `messages.hpp` 仍有 type 2；`uds_server` 有 `send_referee`；`sentry.cpp` 仍注册云台裁判回调调用 `ipc.send_referee`，并更新 `game_progress` | **待实施删除** |
| `VisionStatus` | 删除 `game_progress`，保留健康字段 | 仍含 `game_progress`（且无实际来源通常 0） | **待实施修改** |
| `DecisionCommand` | `mode` + `fire_enable`，删除 `target_id`，`mode` 初始仅 `Normal/Retreat` 可扩展 | 当前 4B 为 `mode/fire_enable/target_id/reserved`；`Mode` 有 6 个枚举值；仅 `fire_enable` + `mode==Retreat(3)` 生效 | **待实施修改** |
| `DecisionTargetSelection` | 去掉 `enabled`，保留 `count/ids[16]` | 当前有 `enabled/count/ids[16]` | **待实施修改** |
| `DecisionInvincible` | 保持 16 数组，1500 ms 独立过期，Heartbeat 可续期 | 结构已相同；但当前过期是统一 `last_rx_` 500 ms（任意合法决策消息刷新） | **待实施超时逻辑** |
| `DecisionHeartbeat` | 刷新白名单/无敌/pose 的 1500 ms 计时，不刷新 command | 当前刷新统一 `last_rx_`，影响 selection/invincible/pose；与目标需要拆成独立计时器 | **待实施调整** |
| `DecisionPose` | 保留结构、服务端保存、视觉不消费；1500 ms 过期 | 当前结构/保存已存在；1500 ms 独立计时未实现 | **部分实施** |
| Release `game_progress` 门控 | 删除，改由决策 `fire_enable/mode` 可选门控 | **已删除** `src/sentry.cpp` 中的 `#ifdef NDEBUG ... game_progress != 4` 块；`game_progress` 变量/回调/`VisionStatus.game_progress` 字段仍未清理 | **门控已删除，残留待清理** |
| 旧 ROS2/`sp_msgs` 遗留 | 删除整个 `io/ros2`、旧 `sp_msgs` 定义、`nav_referee_data`、`cmd_vel` | 当前未编译（根 CMake 无 ROS 依赖），但源码/目录仍在；`sp_msgs` 独立包仍在；`io/nav_serial.cpp` 仍编入 `io` 库但 `sentry` 不使用 | **待实施清理** |
| 决策 UDS client | 决策进程作为 client 接入 | 仓库内只有视觉侧 UDS server 实现，无实际决策客户端；文档提供示例骨架 | 决策侧尚未落地 |

当前代码中仍存在的旧行为/残留（目标方案中删除或替换）：

- `sentry.cpp` 仍构造 `game_progress` 原子量并在云台 `nav_referee_callback` 中更新、仍设置 `VisionStatus.game_progress`；
- `sentry.cpp` 仍注册 `nav_referee_callback` 调用 `ipc.send_referee()`；
- `io/uds/messages.hpp` 仍定义 `VisionReferee`/`RefereeFrame` 和旧 `Mode` 六值与 `TargetSelection.enabled`；
- `io/ros2/`、`sp_msgs/`、`tasks/omniperception/`、`tasks/sentry_decision/`、`src/archive/` 等遗留源码仍存在但不参与默认构建；
- `io/nav_serial.{hpp,cpp}` 仍被编译进 `io` 库但 `sentry` 不使用。

---

## 3. 历史遗留：ROS2 接入分析（已决定删除，不维护）

> 本节仅保留分析依据，不代表目标架构；目标架构不使用 ROS2/`sp_msgs`。上游 `sp_vision_25` 检查基线：`TongjiSuperPower/sp_vision_25` HEAD `bd9f5e798fa3c6dd3b483ae6627796afb41c608d`，其 `src/sentry*.cpp`、`io/ros2/*`、`tasks/omniperception/decider.*`、`configs/sentry.yaml` 与本地初始提交 `87a3cda` 对应文件一致。

### 3.1 上游初始 ROS2 话题

| 话题/消息 | 方向 | 内容与代码行为 | 与目标协议关系 |
|---|---|---|---|
| `auto_aim_target_pos`（`std_msgs/String`，节点 `auto_aim_target_pos_publisher`） | 视觉 → 导航/决策 | `Publish2Nav::send_data()` 发布 CSV：`x,y,1,id`；实际 `get_target_info()` 返回 `{armor.xyz_in_gimbal[0], armor.xyz_in_gimbal[1], 1, ArmorName+1}`；无目标返回 `0,0,0,0`；云台系、无时间戳/状态/速度/真正 z；主循环每帧无条件发布 | 被 `VisionTarget` 替代；**删除** |
| `enemy_status`（`sp_msgs/EnemyStatusMsg` = `Time timestamp; int8[] invincible_enemy_ids`） | 导航/决策 → 视觉 | `Subscribe2Nav` 容量 1 队列；约 1500 ms 无消息清空（收到至少 2 条后启定时器）；`get_invincible_armor()` 按 `ArmorName(id-1)` 过滤，无 ID 范围校验；主 sentry 启用 | 被 `DecisionInvincible` 替代；语义相同但新协议固定 16 个 ID、校验 1..8、1500 ms 独立过期；旧 ROS 消息**删除** |
| `autoaim_target`（`sp_msgs/AutoaimTargetMsg` = `Time timestamp; int8[] target_ids`） | 导航/决策 → 视觉 | `Subscribe2Nav` + `get_auto_aim_target()` 兵种白名单；空数组=不限制、无 `enabled`；主 `sentry.cpp` 中调用被注释，只有旧 `sentry_debug.cpp` 使用 | 目标改为 `DecisionTargetSelection`（简化 `count/ids[16]`，`count=0` 不限制）；旧 ROS 消息**删除** |

上游还**没有** `VisionTarget`、`VisionStatus`、`DecisionCommand`、`DecisionPose`、`DecisionHeartbeat`、开火许可/模式、视觉健康状态和决策自身位姿协议；这些均为本仓库 UDS 迁移新增/后续设计。

### 3.2 fork 追加的 ROS2/串口遗留（全部删除）

| 遗留项 | 来源/历史 | 说明 |
|---|---|---|
| `nav_referee_data`（`std_msgs/UInt8MultiArray`） | fork 提交 `d71df1f` 在 `io/ros2/ros2.*`、`io/gimbal/*` 增加 | 设计为视觉转发裁判帧（载荷前 2 字节小端 `cmd_id` + 原始数据），仓库中未找到最终主程序调用点；UDS `VisionReferee` 是它的残留；**目标删除**，裁判帧由导航串口直读 |
| `cmd_vel` 订阅（`geometry_msgs/Twist`，硬编码 `/red_standard_robot1/cmd_vel`） | fork 提交 `1822392` 增加 `io/ros2/cmd_vel_subscriber.*` | 仅归档 `src/archive/sentry_test_new.cpp` 使用，把 Twist 转 `NavData` 经 `io::NavSerial` 发 55B；**目标删除**，底盘速度由决策/导航直接走导航串口 9B |
| `tasks/sentry_decision`（视觉内 `SentryDecider`） | fork 提交 `2d743da` 拆分 | 视觉进程内旧决策状态机：云台裁判回调解析 `0x0201/0x0203/0x0003/0x0001`，生成 `NavData` 经 `NavSerial` 发导航 MCU；不是进程间协议；UDS 迁移后未编译；其 `game_progress`/低血量逻辑由外部决策接管 |
| 本地 `sp_msgs/` 消息包 | fork 提交 `4a160e0` 添加 | 仅定义 `EnemyStatusMsg`、`AutoaimTargetMsg` 供旧 ROS2 使用；根 CMake 不构建；**目标删除** |

---

## 4. 代码索引

| 内容 | 位置 |
|---|---|
| 当前 UDS 消息定义（待按目标协议更新） | `io/uds/messages.hpp` |
| 当前 UDS server（待改独立 1500 ms 计时/清理 referee/简化字段） | `io/uds/uds_server.{hpp,cpp}` |
| 当前视觉主循环（Release 门控已删；仍残留 game_progress/referee 回调） | `src/sentry.cpp` |
| 自瞄算法与当前 UDS 字段说明 | `docs/auto-aim-decision-guide.md` |
| 云台 AB 协议 | `docs/protocols/gimbal-ab.md`、`io/gimbal/gimbal.cpp`、`io/vision_protocol.hpp` |
| 旧 ROS2 封装（目标删除） | `io/ros2/*` |
| 旧消息定义（目标删除） | `sp_msgs/msg/*`、`docs/protocols/sp-msgs.md` |
| 旧视觉内过滤/优先级 | `tasks/omniperception/*` |
| 旧视觉内决策（目标删除） | `tasks/sentry_decision/*` |
| 旧导航串口（仍编入 `io` 但 `sentry` 不用） | `io/nav_serial.{hpp,cpp}` |
| 历史哨兵入口（不编译） | `src/archive/*` |
| 当前构建边界 | 根 `CMakeLists.txt`、`io/CMakeLists.txt`、`src/CMakeLists.txt` |
| 上游参照 | `https://github.com/TongjiSuperPower/sp_vision_25`（分析基线 `bd9f5e798fa3c6dd3b483ae6627796afb41c608d`） |
