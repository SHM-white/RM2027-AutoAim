# 视觉—决策 UDS 通信接口说明

> 代码基线：`dev` 分支 `a2a121d` + 本轮 UDS 改造（working tree）。
> 本文替代上一版“视觉—导航—决策 ROS2 接口说明”：新架构**不再使用 ROS2、`sp_msgs`、
> `cmd_vel` 或视觉侧导航串口**。视觉与决策是两个独立启动的 C++ 程序，通过
> **Unix Domain Socket（`AF_UNIX` + `SOCK_SEQPACKET`，文件路径）** 通信。
> 视觉侧改造已落地；决策侧仍需按 §4 接入。标注“建议 / 待定”的部分需要双方确认。

---

## 0. 结论

1. **通信方式**：`AF_UNIX` + `SOCK_SEQPACKET`，使用文件系统路径（不是抽象命名空间），
   视觉是 server，决策是 client。两个程序独立启动，因此不用 `socketpair()`。
2. **传输内容**：视觉 → 决策发送目标状态、视觉心跳（状态）；决策 → 视觉发送
   行为模式、开火许可、目标白名单、无敌名单、自身位姿（可选）。
   **原始裁判帧不再经过视觉转发**，改由导航/决策程序直接从云台板的导航串口（`USART1`）读取。
3. **双串口分流（同连云台板）**：云台板（`sentry_gimbal`，DM MC02）对上位机拆出**两个独立串口**：
   - **视觉串口**（`vision-uart` = USB CDC ACM，`cdc_acm_uart0`）：仅连视觉 `sentry`，只跑 AB 协议（43 B 反馈 / 29 B 控制），不含裁判帧、不含底盘速度。
   - **导航串口**（`navigation-uart` = `USART1` PA9/PA10，921600 8N1）：连导航/决策程序，下行 9 B 底盘速度帧（云台板再经板间串口 `USART10` 2 Mbps 转发给底盘板 `sentry_chassis`），上行透传原始裁判帧（底盘板 `USART10` 115200 → 板间串口 v4 → 云台板重组 → `USART1` TX）。
   原视觉侧的 N2（视觉 → 导航 MCU 的 `NavData`）和 N6（`cmd_vel` 回传）在新架构中删除，视觉不再持有导航串口，也不再转发速度或裁判帧。
4. **不再依赖 ROS**：`sentry` 不再 `find_package(rclcpp/std_msgs/geometry_msgs/sp_msgs)`，
   不需要 `source /opt/ros/humble/setup.bash`。
5. **仍存在的关键约束**：追击需要“目标坐标系 + 朝向基准”。视觉会同时给出云台系、
   世界系坐标和云台绝对 yaw；决策必须知道自己的底盘 yaw 与云台 IMU yaw 的零位关系，
   否则只能做“朝云台方向转”的近似追击。
6. **安全兜底**：决策断线/超时 500 ms，视觉必须把 `fire_enable` 当作 false；
   决策断线时底盘应主动停车。UDS 只传数据，不代替底盘急停。

---

## 1. 新架构与角色

```
                    ┌──────────────────────── Jetson ────────────────────────┐
                    │                                                        │
 [相机] ───────────▶│  Vision（本仓库 sentry）                                │
                    │    ├─ YOLO → Tracker → Aimer → Shooter                 │
                    │    ├─ UDS Server（/tmp/rm_sentry/vision.sock）          │
                    │    └─ 视觉串口（USB CDC，仅 AB 协议：43B 反馈 / 29B 控制）│
                    │            ▲                          │                │
                    │            │ 目标状态 / 视觉心跳       │ 模式/开火/名单   │
                    │            │                          ▼                │
                    │  Decision / Nav（独立 C++ 程序，UDS Client）            │
                    │    ├─ 行为状态机 / 目标选择 / 开火许可 / 裁判帧解析      │
                    │    ├─ 定位 / 路径 / 追击控制                            │
                    │    └─ 导航串口（USART1 921600：下行 9B 速度 / 上行裁判帧）│
                    └─────────────┬──────────────────────────┬───────────────┘
                                  │ USB CDC (vision-uart)    │ USART1 921600 (navigation-uart)
                                  │ AB 协议                  │ RX: 9B 速度 / TX: 原始裁判帧
                                  ▼                          ▼
                    ┌──────────────────── 云台板（sentry_gimbal, DM MC02）───┐
                    │  小 Yaw / Pitch / 发射机构 / 外置 CAN3 IMU / 遥控 DR16  │
                    │  InterBoardEndpoint (USART10, 2 Mbps, v4)              │
                    └────────────────────────────┬───────────────────────────┘
                                                 │ 板间串口 v4 (2 Mbps)
                                                 │ 云台→底盘: 速度/大Yaw | 底盘→云台: 裁判帧/反馈
                                                 ▼
                    ┌──────────────────── 底盘板（sentry_chassis, DM MC02）──┐
                    │  底盘驱动 / 大 Yaw                                      │
                    │  referee-uart (USART10, 115200 8N1) ◀── [裁判系统]      │
                    └────────────────────────────────────────────────────────┘
```

| 角色 | 职责 | 物理/通信连接 |
|---|---|---|
| Vision | 识别、跟踪、瞄准、开火判断；UDS server | 相机；云台板视觉串口（USB CDC，仅 AB 协议）；UDS |
| Decision / Nav | 行为、目标选择、开火许可、裁判帧解析、底盘/追击控制；UDS client | UDS（连视觉）；云台板导航串口（USART1 921600，发 9B 速度 + 读原始裁判帧） |
| 云台电控（`sentry_gimbal`） | 执行小 Yaw/Pitch、摩擦轮/拨盘；仲裁遥控/导航/视觉；经板间转发底盘速度、向导航串口透传原始裁判帧 | USB CDC（视觉 AB）；USART1 921600（导航/决策）；USART10 2M（板间连底盘板） |
| 底盘电控（`sentry_chassis`） | 执行底盘速度与大 Yaw；接收裁判系统串口并通过板间转发给云台板 | USART1 2M（板间连云台板）；USART10 115200（裁判系统，**不直接连 Jetson**） |

> 关键变化：上位机与同一块云台板之间拆为**两路独立串口**——视觉只走 USB CDC（AB 协议），
> 负责感知/瞄准 + UDS 服务端；导航/决策走 USART1（921600），直接读取原始裁判帧并下发 9 字节底盘速度
> （经云台板板间链路转发给底盘板）。视觉不再持有导航串口，也不再承担裁判帧转发。

---

## 2. 为什么选 UDS，而不是 ROS / socketpair / 共享内存

| 方案 | 独立启动 | 不受 IP/DNS/代理影响 | 消息边界 | 依赖 | 结论 |
|---|---|---|---|---|---|
| ROS2（DDS） | 是 | 否（网络配置、QoS、发现机制） | 由消息定义 | rclcpp、sp_msgs、DDS | **不再使用** |
| `AF_UNIX` + `SOCK_SEQPACKET` + 路径 | 是 | 是 | 保留 | 仅 POSIX | **采用** |
| `socketpair()` | 否（需要 fork/exec 传 fd） | 是 | 保留 | 仅 POSIX | 两程序独立启动，不适用 |
| 匿名管道 | 否（需要传 fd） | 是 | 字节流 | 仅 POSIX | 不适用 |
| POSIX 共享内存 | 是 | 是 | 需自己同步 | 共享内存命名空间 | 当前数据量小，不采用 |
| TCP 127.0.0.1 | 是 | 否（防火墙/路由/网络命名空间） | 字节流 | 网络栈 | 不采用 |

选择理由：

- 两程序**独立启动**，没有父子进程关系，`socketpair()` 无法让它们凭空找到对方。
- 文件路径型 UDS 不经过 TCP/IP，不受 IP、DNS、路由、HTTP/SOCKS 代理影响；
  抽象命名空间 UDS 会受网络命名空间影响，所以用**文件路径**。
- `SOCK_SEQPACKET` 可靠、有序、保留消息边界，不需要自己处理粘包/拆包。
- 数据量是“每帧几十字节到几百字节”，UDS 开销可忽略，不需要共享内存。
- 去掉 ROS 后，Jetson 上不再需要 source ROS 环境，启动依赖更少。

---

## 3. UDS 传输规范

### 3.1 角色、路径、权限

| 项 | 约定 |
|---|---|
| 类型 | `AF_UNIX`，`SOCK_SEQPACKET`（Linux 支持） |
| server | **视觉**（`sentry`）：`bind` + `listen` + `accept` |
| client | **决策**：`connect`，断线重连 |
| 路径 | 配置文件 `ipc_socket_path`，默认 `/tmp/rm_sentry/vision.sock` |
| 目录权限 | 视觉创建父目录时 `0700`；已存在则不强行改 |
| socket 权限 | `0660` |
| 对端校验 | `SO_PEERCRED` 校验 `uid == getuid()`；不同用户时用组权限并明确配置 |
| 单实例 | 一个视觉只允许一个决策连接；新连接到来时关闭旧连接 |
| 清理 | 视觉启动时 `unlink` 旧 socket；退出时 `unlink` |

> 路径必须两边一致。决策侧不要自己创建/绑定这个 socket，只 `connect`。
> 如果决策和视觉不在同一个用户下，必须提前用组权限或 `chmod/chown` 约定，
> 否则 `SO_PEERCRED` 会拒绝。

### 3.2 生命周期

**视觉（server）**

1. 读取 `ipc_socket_path`。
2. 创建父目录（如果不存在），权限 `0700`。
3. `unlink` 旧路径；`socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0)`。
4. `bind`、`chmod 0660`、`listen(4)`。
5. 后台线程 `poll` 监听 fd；`accept` 后校验 `SO_PEERCRED`，设为非阻塞。
6. 读线程解析消息，更新最新决策状态；写接口由主循环调用。
7. 决策断开后回到 `accept`，不影响视觉主循环。
8. 退出时关闭 fd、`unlink`。

**决策（client）**

1. 读取同一个 `ipc_socket_path`。
2. `socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0)`。
3. `connect`；失败则每 200 ms 重试（可退避到 1 s）。
4. `poll` 读消息；每 100 ms 至少发一次 `DecisionCommand`（心跳）。
5. 断线后关闭 fd、重连；断线期间开火许可视为 false，底盘主动停车。
6. 退出时关闭 fd。

**启动顺序**：任意。视觉先启动时，决策重试连接；决策先启动时，视觉 `bind` 后
决策自然连上。视觉重启时，决策会收到 `ECONNRESET` 并重连。

### 3.3 帧格式

每个 `send()` 是一个完整消息（`SOCK_SEQPACKET` 保留边界）。消息 = 固定 28 字节头 + 载荷。

```cpp
#pragma pack(push, 1)
struct Header {
  uint32_t magic;        // 0x31564D52，内存字节为 'R','M','V','1'
  uint16_t version;      // 1
  uint16_t type;         // MsgType
  uint32_t seq;          // 发送序号，逐包 +1
  uint64_t stamp_ns;     // CLOCK_MONOTONIC 纳秒
  uint32_t payload_size; // 载荷字节数，<= 1024
  uint16_t crc16;        // 见下
  uint16_t reserved;     // 0
};
#pragma pack(pop)
static_assert(sizeof(Header) == 28);
```

- **字节序**：本机同架构，按本机字节序即可；文档默认小端（Jetson/x86 都是）。
- **CRC16**：覆盖“`crc16` 字段置 0 的 28 字节头 + 载荷”。算法复用
  `tools::get_crc16`：反射多项式 `0x8408`、初值 `0xFFFF`、无最终异或、小端存放。
- **长度**：`payload_size <= 1024`；接收端用 2048 字节缓冲，校验
  `payload_size + 28 == recv_len`。
- **版本**：`magic` 或 `version` 不匹配直接丢包并计数；不要尝试兼容未知版本。
- **序号**：用于丢包/乱序诊断；`SOCK_SEQPACKET` 本身可靠有序，序号只做日志。

### 3.4 消息类型

| 值 | 名称 | 方向 | 载荷 | 频率 |
|---|---|---|---|---|
| 1 | `VisionTarget` | 视觉 → 决策 | `TargetState` | ≤ 50 Hz |
| 2 | `VisionReferee` | 视觉 → 决策（**已废弃/保留号**） | `RefereeFrame` | 不再使用（裁判帧改由导航串口直读） |
| 3 | `VisionStatus` | 视觉 → 决策 | `VisionStatus` | 10 Hz |
| 16 | `DecisionCommand` | 决策 → 视觉 | `DecisionCommand` | 10 Hz（心跳） |
| 17 | `DecisionTargetSelection` | 决策 → 视觉 | `TargetSelection` | 变化时 + 1 Hz |
| 18 | `DecisionInvincible` | 决策 → 视觉 | `InvincibleList` | 变化时 + 1 Hz |
| 19 | `DecisionHeartbeat` | 决策 → 视觉 | 空 | 10 Hz（可选，命令已含心跳） |
| 20 | `DecisionPose` | 决策 → 视觉 | `DecisionPose` | 50 Hz（可选，边跑边打用） |

### 3.5 载荷定义

#### `TargetState`（视觉 → 决策，64 字节）

```cpp
#pragma pack(push, 1)
struct TargetState {
  uint8_t valid;       // 1 = 有目标，0 = 无目标
  uint8_t state;       // 0=LOST 1=DETECTING 2=TRACKING 3=TEMP_LOST 4=SWITCHING
  uint8_t target_id;   // 1..8，0 = 无；1 英雄、2 工程、3/4/5 步兵、6 哨兵、7 前哨站、8 基地
  uint8_t frame;       // x/y/z 所在坐标系：0=云台 1=底盘 2=世界 3=场地
  float x, y, z;       // m，按 frame
  float vx, vy;        // m/s，世界系（EKF 速度）
  float world_x, world_y, world_z;   // m，EKF 旋转中心（世界系）
  float gimbal_x, gimbal_y, gimbal_z; // m，云台系（当前检测）
  float distance;      // m，目标到云台的距离
  float yaw;           // rad，目标朝向
  float gimbal_yaw;    // rad，采集时云台绝对 yaw（IMU）
  float gimbal_pitch;  // rad，采集时云台 pitch
};
#pragma pack(pop)
static_assert(sizeof(TargetState) == 64);
```

说明：

- `frame` 表示 `x/y/z` 的坐标系；视觉第一版在检测到目标时填 `0`（云台系），
  仅有 EKF 时填 `2`（世界系），并同时填好 `world_*` 和 `gimbal_*`，决策以 `frame` 为准。
- `world_*` 的原点是**视觉启动时的云台位置**，不是场地原点；yaw 零位是云台 IMU 零位，
  不保证是场地正北。决策不能直接当场地坐标。
- `gimbal_*` 是当前检测到的那块装甲板在云台系的位置；目标短暂丢失时可能为 0，
  以 `world_*`/EKF 为准。
- `gimbal_yaw/pitch` 用于决策做“云台系 → 底盘系/场地系”的旋转。

#### `RefereeFrame`（**已废弃/保留定义**，260 字节）

```cpp
#pragma pack(push, 1)
struct RefereeFrame {
  uint16_t cmd_id;     // 裁判命令码，如 0x0001/0x0003/0x0201/0x0203/0x0204
  uint16_t len;        // data 有效长度，<= 256
  uint8_t data[256];   // 原始载荷
};
#pragma pack(pop)
static_assert(sizeof(RefereeFrame) == 260);
```

- **已不再经视觉 UDS 转发**：电控 `sentry_gimbal` 将视觉（USB CDC，AB 协议）与导航（`USART1` 921600）拆为两路独立串口，原始裁判帧由底盘板 `USART10` → 板间链路 → 云台板 `InterBoardRefereeSource` → 云台板 `USART1` TX 直接透传给导航/决策程序。
- `MsgType::VisionReferee (2)` 与本结构体仅作协议号保留，决策侧应直接从导航串口按官方裁判协议校验 CRC8/CRC16 并解析（`0x0001/0x0003/0x0201/0x0203/0x0204` 等）。
- `0x0203` 的 `angle` 单位是**度**，正北为 0；`0x0001` 的 `game_progress` 在第一个字节的高 4 位（与官方位域一致）。

#### `VisionStatus`（视觉 → 决策，12 字节）

```cpp
#pragma pack(push, 1)
struct VisionStatus {
  uint8_t tracking_state; // 同 TargetState.state
  uint8_t game_progress;  // 已无视觉侧裁判来源（默认 0，比赛阶段由决策从导航串口解析）
  uint8_t camera_ok;      // 1=相机有帧
  uint8_t gimbal_ok;      // 1=云台反馈新鲜
  uint32_t frame_count;   // 视觉主循环计数
  uint8_t target_id;      // 当前锁定目标，0=无
  uint8_t reserved[3];
};
#pragma pack(pop)
static_assert(sizeof(VisionStatus) == 12);
```

#### `DecisionCommand`（决策 → 视觉，4 字节）

```cpp
#pragma pack(push, 1)
struct DecisionCommand {
  uint8_t mode;        // 0=IDLE 1=PATROL 2=PURSUE 3=RETREAT 4=RECOVER 5=BUFF
  uint8_t fire_enable; // 1=允许视觉开火，0=禁止
  uint8_t target_id;   // 0=自动；1..8=建议优先目标（第一版视觉可只记录）
  uint8_t reserved;
};
#pragma pack(pop)
static_assert(sizeof(DecisionCommand) == 4);
```

- **心跳**：决策每 100 ms 至少发一次；视觉 500 ms 收不到任何决策消息就视为断线。
- `fire_enable` 是**允许**，不是命令；视觉仍要满足自己的瞄准/开火条件。
- 视觉的 `Shooter` 仍受 YAML `auto_fire` 总开关约束：`auto_fire: false` 时即使
  `fire_enable=1` 也不会开火。比赛配置需把 `auto_fire` 设为 true，否则决策的
  开火许可无效。
- `mode == RETREAT` 时视觉应强制 `fire_enable` 为 false（双保险）。
- 第一版视觉对 `mode` 的使用：仅 `RETREAT` 影响开火；其它模式不改变瞄准/搜索。
  视觉丢失目标后仍按自己的正弦扫掠搜索。
- `target_id` 第一版可只用于日志；目标选择用 `TargetSelection`。

#### `TargetSelection`（决策 → 视觉，18 字节）

```cpp
#pragma pack(push, 1)
struct TargetSelection {
  uint8_t enabled;  // 0=不限制；1=只打 ids 里的目标
  uint8_t count;    // 0..16
  int8_t ids[16];   // 1..8
};
#pragma pack(pop)
static_assert(sizeof(TargetSelection) == 18);
```

- `enabled=0` 或 `count=0`：不限制（视觉按自己的优先级）。
- `enabled=1` 且 `count>0`：白名单，只保留这些 `ArmorName`。
- 与旧 `autoaim_target` 的区别：旧消息空数组=不限制，无法表达“禁止打任何目标”；
  新消息用 `enabled` 明确区分。

#### `InvincibleList`（决策 → 视觉，17 字节）

```cpp
#pragma pack(push, 1)
struct InvincibleList {
  uint8_t count;    // 0..16
  int8_t ids[16];   // 1..8
};
#pragma pack(pop)
static_assert(sizeof(InvincibleList) == 17);
```

- 1-based ID；视觉把这些目标从候选装甲板中剔除。
- `count=0` 表示当前没有无敌敌人；决策应周期发送，不要只在变化时发。

#### `DecisionPose`（决策 → 视觉，28 字节，可选）

```cpp
#pragma pack(push, 1)
struct DecisionPose {
  float x, y, yaw;   // 场地系位姿，m / rad
  float vx, vy, wz;  // 底盘系速度，m/s / rad/s
  uint8_t localization_state; // 0=无效 1=仅裁判 2=融合
  uint8_t reserved[3];
};
#pragma pack(pop)
static_assert(sizeof(DecisionPose) == 28);
```

- 用于“边跑边打”的运动补偿；第一版视觉可以只保存、不启用补偿。
- 如果决策没有可靠定位，发 `localization_state=0`，视觉不要用它做坐标变换。

### 3.6 频率、超时、失效

| 项 | 值 |
|---|---|
| `VisionTarget` | ≤ 50 Hz（按 20 ms 节流） |
| `VisionStatus` | 10 Hz |
| `VisionReferee` | **已废弃**（改由导航串口直读，不走 UDS） |
| `DecisionCommand` | 10 Hz 心跳；变化时立即发 |
| `DecisionTargetSelection`/`DecisionInvincible` | 变化时 + 1 Hz |
| `DecisionPose` | 50 Hz（可选） |
| 视觉判定决策断线 | 500 ms 无任何决策消息 |
| 决策判定视觉断线 | 500 ms 无任何视觉消息 |
| 断线后视觉开火许可 | 强制 false |
| 断线后决策底盘 | 主动停车，重连中不恢复上次速度 |

**视觉侧 fail-safe**：

- `fire_enable` 只在 `connected` 且最近 500 ms 内收到过 `DecisionCommand` 时有效；
  其它消息不能给开火许可续期。否则 false。
- `TargetSelection`/`InvincibleList` 过期后恢复默认（不限制 / 空）。
- 决策断线不影响视觉继续识别/跟踪，但不开火。
- **注意（待清理遗留门控）**：当前 `sentry.cpp` 的 Release 构建下仍残留 `game_progress == 4` 总门控；但由于视觉串口（USB CDC AB）已不收裁判帧，`game_progress` 会恒为 0，导致 Release 下视觉不控制、不开火。需改为由决策依据导航串口读到的裁判帧统一控制 `fire_enable`/`mode`，或由决策通过 UDS 通知比赛阶段。
- 因此**单独启动视觉、没有决策连接时不会开火**；台架调试需要同时启动决策，
  或临时改代码放开这个门控。

**决策侧 fail-safe**：

- 视觉断线时停止追击、底盘停车，不要沿用上一帧目标。
- 重连后先收到 `VisionStatus` 再恢复行为。
- 任何校验失败的消息丢弃并计数；不要用半包/错包。

---

## 4. 决策侧接入（重点）

### 4.1 接入步骤

1. **复制协议头**：把 §10.1 的 `messages.hpp` 放进决策工程（或抽成两边共享的
   header-only 目录）；不要各自改字段。
2. **作为 client**：`socket(AF_UNIX, SOCK_SEQPACKET, 0)`，`connect` 到
   `ipc_socket_path`；不要 `bind`。
3. **重连**：`connect` 失败每 200 ms 重试；运行中 `recv` 返回 0/`ECONNRESET` 就关闭重连。
4. **心跳**：每 100 ms 发一次 `DecisionCommand`；模式/开火变化时立即发。
5. **收包**：`poll` + `recv`；校验 `magic/version/payload_size/crc16`；按 `type` 分发。
6. **发包**：`Header + payload` 一次 `send`；`MSG_NOSIGNAL`；非阻塞或短超时，不能卡住
   底盘控制线程。
7. **断线处理**：开火 false、底盘停车、目标清空；重连成功后再恢复。
8. **不要依赖 ROS**：决策工程不需要 `rclcpp`/`sp_msgs`；UDS 是纯 POSIX。

### 4.2 C++ 客户端骨架

```cpp
#include "messages.hpp"

#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <thread>
#include <utility>

class VisionClient {
public:
  explicit VisionClient(std::string path) : path_(std::move(path)) {}
  ~VisionClient() { close(); }

  bool connect_once() {
    close();
    fd_ = ::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    if (fd_ < 0) return false;
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path_.c_str());
    if (::connect(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
      close();
      return false;
    }
    connected_ = true;
    return true;
  }

  // 返回 true 表示收到一条视觉消息；false 表示本轮无消息/断线。
  bool poll_once(int timeout_ms) {
    if (!connected_) return false;
    pollfd pfd{fd_, POLLIN, 0};
    int rc = ::poll(&pfd, 1, timeout_ms);
    if (rc <= 0) return false;
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      close();
      return false;
    }
    uint8_t buf[2048];
    ssize_t n = ::recv(fd_, buf, sizeof(buf), 0);
    if (n <= 0) {
      close();
      return false;
    }
    return handle(buf, static_cast<size_t>(n));
  }

  bool send_command(uint8_t mode, bool fire, uint8_t target_id = 0) {
    io::uds::DecisionCommand cmd{};
    cmd.mode = mode;
    cmd.fire_enable = fire ? 1 : 0;
    cmd.target_id = target_id;
    return send_packet(io::uds::MsgType::DecisionCommand, &cmd, sizeof(cmd));
  }

private:
  bool send_packet(io::uds::MsgType type, const void * payload, size_t size) {
    if (!connected_ || size > io::uds::kMaxPayload) return false;
    uint8_t buf[sizeof(io::uds::Header) + io::uds::kMaxPayload];
    auto * h = reinterpret_cast<io::uds::Header *>(buf);
    std::memset(h, 0, sizeof(*h));
    h->magic = io::uds::kMagic;
    h->version = io::uds::kVersion;
    h->type = static_cast<uint16_t>(type);
    h->seq = seq_++;
    h->stamp_ns = now_ns();
    h->payload_size = static_cast<uint32_t>(size);
    std::memcpy(buf + sizeof(*h), payload, size);
    h->crc16 = io::uds::crc16(buf, sizeof(*h) + size);
    ssize_t n = ::send(fd_, buf, sizeof(*h) + size, MSG_NOSIGNAL | MSG_DONTWAIT);
    if (n != static_cast<ssize_t>(sizeof(*h) + size)) { close(); return false; }
    return true;
  }

  bool handle(const uint8_t * buf, size_t n) {
    // 校验头、长度、CRC，然后按 type 分发；见 §10.1 的 helper。
    return true;
  }

  static uint64_t now_ns() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + ts.tv_nsec;
  }

  void close() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
    connected_ = false;
  }

  std::string path_;
  int fd_ = -1;
  bool connected_ = false;
  uint32_t seq_ = 0;
};
```

主循环建议：

```cpp
VisionClient vision("/tmp/rm_sentry/vision.sock");
while (running) {
  if (!vision.connected() && !vision.connect_once()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    continue;
  }
  if (!vision.poll_once(20)) { /* 超时/断线，继续 */ }
  if (now - last_cmd > 100ms) {
    vision.send_command(current_mode, fire_enable);
    last_cmd = now;
  }
}
```

### 4.3 决策要发什么

| 时机 | 消息 | 内容 |
|---|---|---|
| 每 100 ms | `DecisionCommand` | `mode`、`fire_enable`、`target_id` |
| 模式/开火变化 | `DecisionCommand` | 立即发，不等心跳 |
| 目标白名单变化 | `DecisionTargetSelection` | `enabled` + `ids` |
| 无敌名单变化 | `DecisionInvincible` | `count` + `ids` |
| 有定位时 50 Hz | `DecisionPose` | 场地位姿 + 底盘速度 |

- 白名单/无敌名单即使不变，也建议 1 Hz 重发，避免视觉重启后状态丢失。
- `fire_enable` 默认 0；只有决策明确允许时才发 1。
- 撤退/恢复/非比赛阶段：`fire_enable=0`。
- 视觉配置里的 `auto_fire` 是总开关；比赛时需为 `true`，否则决策发 1 也不会开火。

### 4.4 决策收什么、怎么用

| 来源 / 消息 | 用途 | 关键字段 |
|---|---|---|
| UDS `VisionTarget` | 追击/瞄准目标 | `valid`、`state`、`target_id`、`gimbal_*`、`world_*`、`gimbal_yaw` |
| UDS `VisionStatus` | 视觉健康 | `tracking_state`、`camera_ok`、`gimbal_ok`、`frame_count` |
| **导航串口（云台板 `USART1` TX，921600 8N1）** | **原始裁判帧**（比赛阶段/血量/位置/增益） | 标准官方裁判帧（含帧头 `0xA5`、CRC8、`cmd_id`、`data`、CRC16） |

> 导航串口与云台板是双向复用的：
> - **决策/导航 → 云台板（RX）**：9 字节底盘速度帧 `[0xAA, 0x06, vx_lo, vx_hi, vy_lo, vy_hi, wz_lo, wz_hi, xor]`（小端 `int16 / 1000`，`+X` 前、`+Y` 左、`+wz` 逆时针，平移在云台系），云台板经板间串口转发给底盘板。
> - **云台板 → 决策/导航（TX）**：原始裁判帧透传（底盘板 `USART10` 115200 → 板间串口 v4 → 云台板重组 → `USART1` TX 原样发出）。

决策侧从导航串口解包校验 CRC8/CRC16 后，按 `cmd_id` 分发：
- `0x0001`：`game_progress = data[0] >> 4`（比赛阶段）；
- `0x0003`：己方/双方机器人血量；
- `0x0201`：本机器人血量/热量/权限；
- `0x0203`：本机器人场地 `x/y/angle`（`angle` 单位度）；
- `0x0204`：回血/增益状态。

### 4.5 追击坐标与朝向基准（必须确认）

视觉给出的目标有三种坐标：

1. `gimbal_*`：云台系，x 前、y 左、z 上；瞬时、与底盘运动无关。
2. `world_*`：视觉世界系，重力对齐，原点在视觉启动时的云台；yaw 零位是云台 IMU 零位。
3. `frame` + `x/y/z`：视觉当前选定的主坐标（第一版建议云台系）。

决策要把目标转成“底盘系/场地系”，需要：

```text
bearing_chassis = atan2(gimbal_y, gimbal_x)
                + (gimbal_yaw - yaw_chassis) + gimbal_yaw_offset
```

- `gimbal_yaw`：视觉消息里的云台绝对 yaw；
- `yaw_chassis`：决策自己的底盘 yaw（场地系）；
- `gimbal_yaw_offset`：两边零位差的标定常数（如果两个 IMU 不是同一零位）。

如果决策没有 `gimbal_yaw_offset`，第一版只能做“朝云台前方转”的近似：把底盘转到
云台当前指向，而不是目标真实方位。**这个偏移必须实车标定**，否则追击会偏。

如果决策有可靠场地定位，也可以让视觉用 `DecisionPose` 做坐标变换；第一版视觉
只保存、不启用。

### 4.6 断线、重启、并发

- 决策重启：视觉 `accept` 新连接，关闭旧连接；状态从默认值开始（开火 false）。
- 视觉重启：决策收到 `ECONNRESET`，进入重连；重连期间底盘停车。
- 只允许一个决策连接；不要开多个 client 同时发命令。
- 决策不要在 `poll` 线程里做耗时控制计算；先拷贝最新目标，控制线程用自己的周期。

---

## 5. 视觉侧本地改造

> 2026-12：以下改动已在本分支落地（`io/uds`、`sentry`、CMake、配置、脚本）。
> 这里保留改动清单，便于复核和后续维护；行为以当前代码为准。

### 5.1 新增文件

| 文件 | 内容 |
|---|---|
| `io/uds/messages.hpp` | 协议常量、`Header`、各 payload、CRC helper |
| `io/uds/uds_server.hpp` | `UdsServer` 类声明 |
| `io/uds/uds_server.cpp` | socket/bind/listen/accept/poll/收发/状态 |

### 5.2 `UdsServer` API

```cpp
namespace io {

class UdsServer {
public:
  explicit UdsServer(const std::string & config_path);
  ~UdsServer();

  void start();
  void stop();

  // 视觉 → 决策；无连接或发送失败返回 false（不阻塞主循环）
  bool send_target(const uds::TargetState & target);
  bool send_referee(uint16_t cmd_id, const uint8_t * data, size_t len);
  bool send_status(const uds::VisionStatus & status);

  // 决策 → 视觉的最新状态；断线/超时返回 fail-safe 默认值
  uds::DecisionCommand command() const;
  uds::TargetSelection target_selection() const;
  uds::InvincibleList invincible() const;
  bool connected() const;
  bool fresh(std::chrono::milliseconds max_age = std::chrono::milliseconds(500)) const;

private:
  // 线程、fd、mutex、最新状态、路径
};

}  // namespace io
```

### 5.3 `sentry.cpp` 新流程

```cpp
io::UdsServer ipc(config_path);
ipc.start();

io::Gimbal gimbal(config_path, nullptr, nullptr,
  [&](uint16_t cmd_id, const std::vector<uint8_t> & data) {
    ipc.send_referee(cmd_id, data.data(), static_cast<uint16_t>(data.size()));
    if (cmd_id == 0x0001 && data.size() >= 11) {
      game_progress = static_cast<uint8_t>((data[0] >> 4) & 0x0F);
    }
  });

// camera / yolo / solver / tracker / aimer / shooter 不变

while (!exiter.exit()) {
  camera.read(img, timestamp);
  auto q = gimbal.q(timestamp);
  solver.set_R_gimbal2world(q);
  auto armors = yolo.detect(img);

  // 决策下发的过滤
  auto inv = ipc.invincible();
  auto sel = ipc.target_selection();
  filter_armors(armors, enemy_color, inv, sel);

  auto targets = tracker.track(armors, timestamp);

  io::Command command{false, false, 0, 0};
  if (tracker.state() == "lost") {
    // 搜索/扫掠保持不变，或按 mode 处理
  } else {
    command = aimer.aim(targets, timestamp, gimbal.state().bullet_speed);
  }

  auto dec = ipc.command();
  if (tracker.state() != "lost") {
    command.shoot = shooter.shoot(command, aimer, targets, gimbal_pos)
                    && dec.fire_enable && dec.mode != 3;  // RETREAT
  }

  gimbal.send(command);

  // 目标状态：50 Hz 节流
  ipc.send_target(make_target_state(targets, armors, gimbal.state(), tracker.state()));

  // 状态：10 Hz 节流
  io::uds::VisionStatus status{};
  status.tracking_state = /* tracker 状态映射 */ 0;
  status.game_progress = game_progress;
  ipc.send_status(status);
}
ipc.stop();
```

> **注意（当前代码与电控实机差异，待清理）**：当前 `sentry.cpp` 仍注册了 `Gimbal` 的
> `nav_referee_callback` 并转发 `ipc.send_referee`、维护 `game_progress`，但实际云台板
> `sentry_gimbal` 的视觉串口（USB CDC）只跑 AB 协议，**不会下发裁判帧**；裁判帧由云台板
> 导航串口（`USART1` TX）直接发给导航/决策程序。因此视觉侧上述裁判回调在实机上不会触发，
> 后续应移除 `sentry.cpp` 中的 `VisionReferee` 转发以及 Release 下的 `game_progress == 4` 门控
> （改为完全依赖决策下发的 `DecisionCommand`）。

### 5.4 CMake 与配置

**`io/CMakeLists.txt`**

- `add_library(io STATIC ...)` 增加 `uds/uds_server.cpp`。
- 删除 `if(SPVISION_WITH_ROS2)` 整块（不再编译 `io/ros2/*`）。
- `nav_serial.cpp` 可以保留（不影响），但 `sentry` 不再使用。

**根 `CMakeLists.txt`**

- 删除 `find_package(ament_cmake/rclcpp/std_msgs/geometry_msgs/rosidl_typesupport_cpp/sp_msgs)`。
- 删除 `SPVISION_WITH_ROS2` 设置。
- 删除 `add_subdirectory(tasks/omniperception)` 和 `add_subdirectory(tasks/sentry_decision)`：
  `sentry` 不再使用它们；`tracker.hpp` 只用到 `omniperception/DetectionResult` 头文件，
  不需要链接。文件保留在仓库里，后续需要 `Perceptron` 时再加回。

**`src/CMakeLists.txt`**

- `sentry` 改为无条件构建。
- 链接：`${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io`（不再需要
  `omniperception`、`sentry_decision`）。
- 过滤逻辑内联在 `sentry.cpp`，避免加载第二个模型。

**`configs/sentry.yaml`**

```yaml
ipc_socket_path: "/tmp/rm_sentry/vision.sock"
```

**`readme.md` / `docs/2027-vision-migration.md`**

- 删除 `source /opt/ros/humble/setup.bash`、`sp_msgs`、ROS 测试的说明。
- 增加 `ipc_socket_path` 与决策程序启动顺序说明。
- `scripts/deploy/watchdog.sh` 不再 source ROS；`scripts/setup/install_dependences.sh`
  删除 ROS2 安装段。

### 5.5 删除/保留

| 内容 | 处理 |
|---|---|
| `io/ros2/*` | 不再编译；文件保留作历史 |
| `io/nav_serial.*` | 不再被 `sentry` 使用；文件保留作历史 |
| `tasks/sentry_decision/*` | 不再编译；文件保留作历史 |
| `NavData`/`cmd_vel` | 从新接口删除；底盘控制归决策/底盘程序 |
| `sentry` 的 ROS 依赖 | 删除 |
| `sentry` 的 `DM_IMU` | 不再需要；可删除该对象 |
| `SentryDecider` 的血量/阶段逻辑 | 视觉只保留 `0x0001` 阶段解析用于自身门控；策略归决策 |

---

## 6. 功能清单（12 项，含已删除）

| 编号 | 功能 | 方向 | UDS 载体 | 状态 |
|---|---|---|---|---|
| N1 | 追击目标位置 | 视觉 → 决策 | `VisionTarget` | 新方案主接口 |
| N2 | 导航速度下发 `NavData` | 视觉 → 导航 MCU | **删除（改由导航/决策直连云台板 USART1）** | 9 字节速度帧直接由导航/决策发给云台板，再经板间转发到底盘板 |
| N3 | 裁判系统原始帧 | 云台板 → 导航/决策 | **不走 UDS（导航串口 `USART1` TX 直读）** | 底盘板 `USART10` → 板间 → 云台板 `USART1` TX |
| N4 | 无敌敌人名单 | 决策 → 视觉 | `DecisionInvincible` | 新方案 |
| N5 | 指定自瞄目标 | 决策 → 视觉 | `DecisionTargetSelection` | 新方案 |
| N6 | 导航速度回传 `cmd_vel` | 导航 → 视觉 | **删除** | 旧底盘方案，不再使用 |
| N7 | 目标状态/丢失 | 视觉 → 决策 | `VisionTarget.state` | 新方案 |
| N8 | 全向感知/搜索协同 | 决策 ↔ 视觉 | `DecisionCommand.mode` + 视觉搜索 | 第一版保留正弦扫掠 |
| N9 | 比赛阶段/血量/复活 | 云台板 → 导航/决策 | **导航串口裁判帧直读**（不再经视觉转发） | 决策本地解析后通过 `DecisionCommand` 控火/控模 |
| N10 | 自身位姿/运动补偿 | 决策 → 视觉 | `DecisionPose` | 可选，第一版只保存 |
| N11 | 开火许可 | 决策 → 视觉 | `DecisionCommand.fire_enable` | 新方案 |
| N12 | 行为模式 | 决策 → 视觉 | `DecisionCommand.mode` | 新方案 |

### 6.1 逐项说明（简版）

- **N1/N7**：`VisionTarget` 同时给出 `valid/state/id`、云台系、世界系、云台 yaw。
  决策用 `state` 区分 `TEMP_LOST` 和 `LOST`；用 `world_*` 做预测、`gimbal_*` 做瞬时方位。
- **N3/N9**：原始裁判帧不再经视觉串口或 UDS 转发，而是由底盘板 `USART10`（115200）→ 板间串口 v4 → 云台板 `InterBoardRefereeSource` → 云台板导航串口 `USART1` TX（921600）直接发给导航/决策程序，由决策本地解析；比赛阶段门控由决策通过 `DecisionCommand` 下发给视觉。
- **N4**：决策发 1-based 无敌 ID；视觉剔除。断线 500 ms 后自动清空。
- **N5**：`enabled=1` 时只打白名单；`enabled=0` 不限制。不再有“空数组=不限制”的歧义。
  视觉默认还会剔除 5 号步兵和前哨站（沿用旧 `armor_filter`）；若决策需要打前哨站，
  需要改 `sentry.cpp` 的 `filter_armors`。
- **N11/N12**：`fire_enable` 与 `mode` 每 100 ms 心跳；视觉只采纳最近 500 ms 的命令，
  且 `mode==RETREAT` 时强制禁火。
- **N8**：第一版视觉丢失后仍用正弦扫掠；决策可用 `mode` 表示“搜索”，后续再加
  搜索方向/扇区消息。
- **N10**：第一版视觉只保存 `DecisionPose`，不做补偿；要真正“边跑边打”，需要后续
  把目标量测转到场地系。

---

## 7. 坐标系、ID、时间

### 7.1 云台系

- x 前、y 左、z 上；yaw 绕 z 逆时针为正；单位 m/rad。
- 依据：`R_camera2gimbal` 与 `tools::xyz2ypd` 的约定。

### 7.2 视觉世界系

- 由云台 IMU 四元数构造，重力对齐，roll=0；
- 原点在视觉启动时的云台，**没有平移**；
- yaw 零位是 IMU 零位，**不保证场地正北**；
- `Target` 的 EKF 状态在这个系里。

### 7.3 场地系

- 由决策维护：裁判 `0x0203` + 轮式里程计/其他定位；
- 视觉不掌握场地系；需要时由决策发 `DecisionPose`，视觉再做变换。

### 7.4 目标 ID

| ID | 含义 |
|---|---|
| 1 | 英雄 |
| 2 | 工程 |
| 3/4/5 | 3/4/5 号步兵 |
| 6 | 哨兵 |
| 7 | 前哨站 |
| 8 | 基地 |
| 9 | `not_armor`（一般不用） |

`id` 一律 1-based：`ArmorName + 1`；决策发 0 表示“无/自动”。

### 7.5 时间

- UDS 头里的 `stamp_ns` 用 `CLOCK_MONOTONIC`，同一台机器上两个进程可直接比较。
- 视觉内部 `steady_clock` 与 `CLOCK_MONOTONIC` 同源；裁判帧的 `SyncTimeStamp` 是
  赛事时间，不作为 UDS 时间。
- 决策不要用系统墙钟做差；统一 monotonic。

---

## 8. 联调与验收

### 8.1 联调顺序

1. **握手**：视觉启动，`ls -l /tmp/rm_sentry/vision.sock`；决策 `connect` 成功。
2. **心跳**：决策 10 Hz 发 `DecisionCommand`；视觉日志显示 `connected/fresh`。
3. **目标**：静态目标，决策收到 `VisionTarget`，核对 `valid/id/gimbal_*/world_*`。
4. **开火许可**：决策切 `fire_enable=0/1`，视觉 `command.shoot` 跟随。
5. **裁判与导航串口**：底盘板接裁判系统，经板间转发到云台板，导航/决策从云台板导航串口（`USART1` 921600）直接收到原始裁判帧并核对 `cmd_id/len/data`，同时下发 9B 速度帧验证底盘响应。
6. **断线**：拔掉决策/杀进程，视觉 500 ms 内 `fire_enable=false`；决策重连成功。
7. **重启**：先启决策再启视觉、先启视觉再启决策，两种顺序都能连上。
8. **权限**：不同用户启动决策时，确认 `SO_PEERCRED`/组权限行为符合预期。

### 8.2 验收指标

| 指标 | 目标 |
|---|---|
| UDS 端到端延迟（视觉 send → 决策 recv） | < 1 ms（本机） |
| 目标消息频率 | 45–50 Hz |
| 决策命令频率 | 9–11 Hz |
| 断线检测 | ≤ 500 ms |
| 断线后开火 | 500 ms 内变 false |
| CRC/版本错误 | 丢弃并计数，不崩溃 |
| 视觉主循环 | 不被 UDS 发送阻塞（非阻塞 send） |

---

## 9. 风险与待确认

1. **朝向基准**：`gimbal_yaw_offset` 必须实车标定；没有它，追击只能近似。
2. **世界系原点**：视觉世界系原点在启动时的云台，机器人移动后会漂；真正的
   “边跑边打”需要 `DecisionPose` + 视觉补偿，第一版未实现。
3. **单连接**：只支持一个决策 client；多程序接入需要扩展为多连接或消息路由。
4. **socket 路径**：`/tmp` 可能被清理；视觉启动会重建。生产环境可改
   `/run/rm_sentry/vision.sock`（需要目录权限）。
5. **不同用户**：`SO_PEERCRED` 默认只允许同 UID；跨用户要提前约定组权限。
6. **旧代码**：`io/ros2`、`io/nav_serial`、`tasks/sentry_decision` 保留但不再编译；
   后续可删除，避免误用。
7. **过滤逻辑**：第一版在 `sentry.cpp` 内联过滤，和 `omniperception` 有重复；
   后续可抽公共函数。
8. **`SentryDecider` 删除与 Release 门控清理**：旧的血量撤退/阶段门控不再由视觉执行，决策必须接管；同时当前 `sentry.cpp` Release 构建下仍残留 `game_progress == 4` 门控，而视觉 USB CDC（AB 协议）不再收到裁判帧，**必须在实车前移除该门控或改由决策通过 UDS 告知比赛阶段**，否则 Release 下视觉永远不开火/不控制。

---

## 10. 附录

### 10.1 `messages.hpp`（建议直接复制）

```cpp
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace io::uds {

inline constexpr uint32_t kMagic = 0x31564D52;  // bytes 'R','M','V','1'
inline constexpr uint16_t kVersion = 1;
inline constexpr std::size_t kMaxPayload = 1024;

enum class MsgType : uint16_t {
  VisionTarget = 1,
  VisionReferee = 2,
  VisionStatus = 3,
  DecisionCommand = 16,
  DecisionTargetSelection = 17,
  DecisionInvincible = 18,
  DecisionHeartbeat = 19,
  DecisionPose = 20,
};

enum class TargetStateCode : uint8_t {
  Lost = 0,
  Detecting = 1,
  Tracking = 2,
  TempLost = 3,
  Switching = 4,
};

enum class Frame : uint8_t {
  Gimbal = 0,
  Chassis = 1,
  World = 2,
  Field = 3,
};

enum class Mode : uint8_t {
  Idle = 0,
  Patrol = 1,
  Pursue = 2,
  Retreat = 3,
  Recover = 4,
  Buff = 5,
};

#pragma pack(push, 1)
struct Header {
  uint32_t magic;
  uint16_t version;
  uint16_t type;
  uint32_t seq;
  uint64_t stamp_ns;
  uint32_t payload_size;
  uint16_t crc16;
  uint16_t reserved;
};
static_assert(sizeof(Header) == 28, "UDS header changed");

struct TargetState {
  uint8_t valid;
  uint8_t state;
  uint8_t target_id;
  uint8_t frame;
  float x, y, z;
  float vx, vy;
  float world_x, world_y, world_z;
  float gimbal_x, gimbal_y, gimbal_z;
  float distance;
  float yaw;
  float gimbal_yaw;
  float gimbal_pitch;
};
static_assert(sizeof(TargetState) == 64, "TargetState changed");

struct RefereeFrame {
  uint16_t cmd_id;
  uint16_t len;
  uint8_t data[256];
};
static_assert(sizeof(RefereeFrame) == 260, "RefereeFrame changed");

struct VisionStatus {
  uint8_t tracking_state;
  uint8_t game_progress;
  uint8_t camera_ok;
  uint8_t gimbal_ok;
  uint32_t frame_count;
  uint8_t target_id;
  uint8_t reserved[3];
};
static_assert(sizeof(VisionStatus) == 12, "VisionStatus changed");

struct DecisionCommand {
  uint8_t mode;
  uint8_t fire_enable;
  uint8_t target_id;
  uint8_t reserved;
};
static_assert(sizeof(DecisionCommand) == 4, "DecisionCommand changed");

struct TargetSelection {
  uint8_t enabled;
  uint8_t count;
  int8_t ids[16];
};
static_assert(sizeof(TargetSelection) == 18, "TargetSelection changed");

struct InvincibleList {
  uint8_t count;
  int8_t ids[16];
};
static_assert(sizeof(InvincibleList) == 17, "InvincibleList changed");

struct DecisionPose {
  float x, y, yaw;
  float vx, vy, wz;
  uint8_t localization_state;
  uint8_t reserved[3];
};
static_assert(sizeof(DecisionPose) == 28, "DecisionPose changed");
#pragma pack(pop)

// CRC16: reflected poly 0x8408, init 0xFFFF, no final xor.
inline uint16_t crc16(const uint8_t * data, std::size_t len)
{
  uint16_t crc = 0xFFFF;
  while (len--) {
    crc ^= *data++;
    for (int i = 0; i < 8; ++i)
      crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0x8408)
                      : static_cast<uint16_t>(crc >> 1);
  }
  return crc;
}

}  // namespace io::uds
```

> 视觉侧如果已经链接 `tools`，也可以直接用 `tools::get_crc16`；两边必须用同一种算法。

### 10.2 旧 ROS2 方案回顾（已废弃）

| 旧接口 | 旧载体 | 新替代 |
|---|---|---|
| 追击目标 | `auto_aim_target_pos` String | `VisionTarget` |
| 裁判转发 | `nav_referee_data` UInt8MultiArray | 不走 UDS；云台板导航串口（`USART1` TX）直读 |
| 无敌名单 | `enemy_status` | `DecisionInvincible` |
| 指定目标 | `autoaim_target` | `DecisionTargetSelection` |
| 开火/模式 | 无 | `DecisionCommand` |
| 导航速度 | `NavData` 55B + `cmd_vel` | 从视觉删除；导航/决策经云台板 `USART1` 发 9B 速度帧 |
| 视觉状态 | 无 | `VisionStatus` |

旧 ROS 方案的已知问题（仅作历史记录）：

- `0x0001/0x0003/0x0203` 被路由到空回调，`game_progress` 恒 0。
- `SentryDecider` 的 `INIT` 状态没有迁移，Release 下导航永远零速。
- 追击发布被注释；坐标在云台系且无时间戳。
- `NavData.mode` 恒 0。

新方案不再依赖这些代码路径；如果保留旧文件，不要在新 `sentry` 中引用。

### 10.3 代码索引

| 内容 | 位置 |
|---|---|
| 视觉主循环（现状） | `src/sentry.cpp` |
| 云台/裁判 | `io/gimbal/gimbal.cpp` |
| 跟踪 | `tasks/auto_aim/tracker.cpp` |
| 瞄准/开火 | `tasks/auto_aim/aimer.cpp`、`shooter.cpp` |
| 旧 ROS 桥接 | `io/ros2/*`（不再编译） |
| 旧导航串口 | `io/nav_serial.*`（不再使用） |
| 旧决策状态机 | `tasks/sentry_decision/*`（不再编译） |
| 新增 UDS | `io/uds/messages.hpp`、`uds_server.*` |

### 10.4 待确认清单

1. 视觉做 server、决策做 client，是否确认？
2. socket 路径用 `/tmp/rm_sentry/vision.sock` 还是 `/run/rm_sentry/vision.sock`？
3. 决策与视觉是否同一用户？跨用户时的组权限怎么定？
4. `gimbal_yaw_offset` 由谁标定、存在哪？
5. `DecisionPose` 第一版是否发？如果不发，边跑边打暂不实现。
6. 目标白名单/无敌名单的 1-based ID 是否与决策内部编号一致？
7. 是否需要多决策 client（例如调试工具同时接入）？
8. 视觉 `sentry.cpp` 残留的 `game_progress == 4` Release 门控：直接移除（全由决策 `fire_enable`/`mode` 控制），还是新增 UDS 字段由决策同步比赛阶段？
