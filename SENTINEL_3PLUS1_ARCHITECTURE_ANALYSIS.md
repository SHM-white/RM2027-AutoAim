# Sentinel 3+1 架构分析

## 0. 结论先行

目标架构是三台感知相机安装在大 yaw 机构上，提供宽范围候选目标，再由一台主瞄相机安装在小 yaw 机构上完成确认、跟踪、解算和火控。仓库当前并不存在这套 3+1 机械或软件架构。最小可行路径应先做“候选交接”，不应在第一阶段直接引入未经验证的多相机三维融合。候选交接稳定后，再根据视场重叠、遮挡和目标距离决定是否增加三维关联。

本文把内容分为：

* **代码事实**：由当前仓库源码或配置直接支持。
* **建议**：为 3+1 方案提出的实现方向，不代表现有代码已经具备。
* **待确认决策**：需要机械、电控、视觉共同给出答案的接口或参数。

## 1. 仓库、构建与运行地图

### 1.1 代码事实

* 根目录 `readme.md:19-21` 将系统描述为高算力主机上的识别、估计、决策，以及下位机上的控制器，并列出相机驱动、图像与姿态对齐、标定、跟踪、瞄准和火控等模块。
* `readme.md:78-87` 给出常规构建入口：`cmake -B build`，`make -C build/ -j\`nproc\``。`readme.md:45-53` 记录了历史平台、相机和通信环境，不能视为新 3+1 硬件的已确认规格。
* `CMakeLists.txt:127-168` 只有在 `ament_cmake`、`rclcpp`、`std_msgs`、`rosidl_typesupport_cpp` 和 `sp_msgs` 全部找到时，才添加 `sentry`、`sentry_bp`、`sentry_debug`、`sentry_test_new`、`sentry_multithread` 及 `tasks/sentry_decision`。缺少任一 ROS2 包时，这些目标被跳过。
* `src/sentry_multithread.cpp:48-63` 是当前最接近全向感知运行链路的入口。它构造一台 `io::Camera`、四台 `io::USBCamera`，再构造 `YOLO`、`Solver`、`Tracker`、`Aimer`、`Shooter`、`omniperception::Decider` 和 `Perceptron`。
* `src/sentry.cpp:46-64` 走带导航和裁判回调的单主相机链路，使用 `io::Gimbal`、`io::Camera`、`YOLO`、`Solver`、`Tracker`、`Aimer`、`Shooter` 和 `sentry_decision::SentryDecider`。
* `src/sentry_test_new.cpp:42-52` 使用 `io::Gimbal`、单台 `io::Camera`、`YOLO`、`Solver`、`Tracker`、`Planner` 和目标队列，属于实验性规划链路，不是现成的 3+1 入口。

### 1.2 运行主线

```text
相机采集 -> YOLO/传统识别 -> Armor
                         |-> 主相机 Tracker -> Solver -> Aimer/Shooter
                         |-> 全景 Perceptron -> Decider -> 候选交接
姿态/关节状态 -------------------------------> 时间对齐与控制
控制仲裁 -> 单一云台指令流 -> 串口或 CAN -> 下位机执行
导航、裁判、ROS2 -----------------------------> 任务许可与底盘接口
```

## 2. 三个 sentinel 入口的差异

| 入口 | 当前职责 | 与 3+1 的关系 |
|---|---|---|
| `src/sentry.cpp:33-175` | 单 `io::Camera` 主瞄。`gimbal.q(timestamp)` 提供姿态，丢失超过 1 秒时做扫转，调用 `gimbal.send` 和导航发送。 | 可作为小 yaw 主瞄、控制和导航基线，但没有全景候选交接。 |
| `src/sentry_multithread.cpp:35-124` | 一台工业相机做主瞄，四台 USB 相机由 `Perceptron` 四线程推理。`Tracker::track` 接收主相机装甲板和全景队列，在 `switching` 状态等待主相机确认。 | 最接近候选交接原型，但相机数量、来源字段、角度模型和控制 ownership 都需改。 |
| `src/sentry_test_new.cpp:30-177` | 单主相机检测，独立 planner 线程从容量 1 的目标队列取目标，发送带 yaw/pitch 位置、速度、加速度的云台命令，并发布导航目标。 | 可借鉴异步规划和高阶命令接口，但不能直接视为 3+1 实现。 |

## 3. 相机拓扑与身份问题

### 3.1 代码事实

当前固定拓扑是“1 台工业相机加 4 台 USB 相机”，不是目标的“3 台大 yaw 感知相机加 1 台小 yaw 主瞄相机”：

* `src/sentry_multithread.cpp:50-54` 硬编码一个 `io::Camera` 和 `video0`、`video2`、`video4`、`video6` 四个 `io::USBCamera`。
* `tasks/omniperception/perceptron.cpp:13-29` 的 `Perceptron` 构造函数固定接收四个 USB 指针，创建四个 YOLO 实例并启动四个推理线程。`Perceptron` 的固定四相机构造函数是 3+1 改造前的直接代码风险。
* `io/usbcamera/usbcamera.cpp:96-119` 通过 `/dev/` 加打开名访问设备。逻辑角色只由 `CAP_PROP_SHARPNESS` 推断，且只有值为 `2` 时设为 `left`，值为 `3` 时设为 `right`。这不是稳定的物理相机身份，也无法表示三路感知相机。
* `io/hikrobot/hikrobot.cpp:61-74` 枚举 HikRobot 设备后直接使用 `device_list.pDeviceInfo[0]`。`io/mindvision/mindvision.cpp:64-73` 同样枚举后取第一台设备。主相机身份取决于 SDK 枚举顺序。
* `configs/sentry.yaml:54-72` 只有一个 `camera_name`、一个 `vid_pid`、一组工业相机内参和一组 `R_camera2gimbal`、`t_camera2gimbal`。没有 USB 设备列表、每路 FOV、每路模式或每路标定。
* `omniperception::Decider` 在 `tasks/omniperception/decider.cpp:15-25` 读取 `image_width`、`image_height`、`fov_h`、`fov_v`、`new_fov_h`、`new_fov_v`、`mode`。这些键不在 `configs/sentry.yaml` 中。USB 驱动还需要 `usb_exposure`、`usb_frame_rate`、`usb_gamma`、`usb_gain`，同样不在该文件中。因此当前默认 `sentry_multithread` 配置很可能无法加载全部全景键。

### 3.2 建议

采用配置驱动的相机清单，每项至少包括：

```yaml
cameras:
  - id: perception_0
    role: large_yaw_perception
    device: /dev/sentinel_perception_0
    driver: usb
    image_width: ...
    image_height: ...
    fov_h: ...
    fov_v: ...
    intrinsics: ...
    distortion: ...
    T_camera_to_large_yaw: ...
  - id: perception_1
    role: large_yaw_perception
  - id: perception_2
    role: large_yaw_perception
  - id: primary
    role: small_yaw_primary
```

物理设备使用 udev 固定 symlink，逻辑 ID 不应从 sharpness、枚举顺序或 `/dev/videoN` 推导。每帧和每个检测结果都应携带稳定 `camera_id`。

### 3.3 待确认决策

* 四台相机的型号、分辨率、帧率、镜头和真实水平及垂直 FOV 是什么？目标 3+1 是否沿用现有工业相机和 USB 相机组合？
* 三个大 yaw 相机的安装方位、视场重叠、俯仰角和盲区是什么？
* 计算机 USB 控制器、带宽和供电是否能承载三路感知与一路主瞄同时工作？

## 4. 坐标、标定与时间

### 4.1 标定边界

**代码事实：** `tasks/auto_aim/solver.cpp:27-44` 只从配置加载一套 `camera_matrix`、`distort_coeffs`、`R_camera2gimbal` 和 `t_camera2gimbal`。`solver.cpp:61-79` 用该单套参数从像素求相机坐标，再变换到云台和世界坐标。`configs/sentry.yaml:64-72` 的数值只是现有单相机配置，不能移植给三路新相机，也不能推断新机械安装角。

**建议：** 每台相机分别做：

1. 内参 `K_i` 和畸变 `D_i`，记录分辨率、裁剪、缩放和重投影误差。
2. 手眼标定，得到 `T_camera_i_to_mount`。三路感知相机的父坐标应是 `large_yaw`，主相机的父坐标应是 `small_yaw`。
3. 标定 `large_yaw` 到 `small_yaw` 的零位偏置和安装平移，不能用 `Decider::delta_angle` 中的经验常数替代。
4. 若需要在大 yaw 坐标下合并三路观测，再以共同时间的 `large_yaw` 角和机体姿态变换。若需要直接交接到主相机，只传目标候选和测量不确定度，优先让主相机重新确认。

建议的 frame tree：

```text
world
  |
imu_body
  |
large_yaw              <- 大 yaw 关节角，带时间戳
  |-- camera_0          <- T_camera_0_to_large_yaw
  |-- camera_1          <- T_camera_1_to_large_yaw
  `-- camera_2          <- T_camera_2_to_large_yaw

small_yaw               <- 小 yaw 关节角，带时间戳
  `-- camera_primary    <- T_camera_primary_to_small_yaw
```

实际树中 `small_yaw` 应挂在真实机械父节点上。若小 yaw 和大 yaw 是串联机构，应明确 `small_yaw` 是相对大 yaw 的角，还是已经转换为机体或世界参考角。两套关节角必须按检测时间插值或外推到同一时间，不能只对 IMU 姿态做时间对齐。

### 4.2 当前时间戳和队列

* `io/usbcamera/usbcamera.cpp:126-150` 在 `cap_.read(img)` 成功后调用 `steady_clock::now()`，再把图像和时间戳写入容量 1 的队列。
* `io/hikrobot/hikrobot.cpp:112-144` 在 `MV_CC_GetImageBuffer` 返回后调用 `steady_clock::now()`，再转色和入队。
* `io/mindvision/mindvision.cpp:97-111` 在 SDK `CameraGetImageBuffer` 附近调用 `steady_clock::now()`，再处理和入队。
* 以上都是主机取帧或 SDK 返回附近的时间，不是已经验证的传感器曝光时间。仓库没有证明硬件触发、共享时钟或跨相机曝光同步。
* 三类相机的底层队列都是容量 1。`tools/thread_safe_queue.hpp:22-36` 在满时只有 `PopWhenFull=true` 才丢旧数据。当前相机队列模板参数在相机实现中未启用该参数，因此满队列时新帧会被拒绝，具体丢帧策略和阻塞关系必须实测。
* `tasks/omniperception/perceptron.cpp:16` 的共享检测队列容量为 10，`get_detection_queue()` 在 `perceptron.cpp:51-62` 一次清空。没有按时间排序、没有明确 stale-result rejection。检测结果可能跨相机混合，也没有延迟或队列溢出指标。
* `io/gimbal/gimbal.cpp:76-90` 的 `Gimbal::q` 会按时间插值四元数。`io/cboard.cpp:22-44` 的 `CBoard::imu_at` 也按时间插值姿态。现有工程有姿态时间对齐，但没有大 yaw 和小 yaw 两个关节状态的同等接口。

**建议的延迟预算：** 先把各段作为可测量项记录，而不是填写假定数字：曝光到主机取帧、排队等待、推理、候选排序、交接、主相机确认、跟踪更新、控制发送、机构响应。每条检测和命令带 `capture_ts`、`publish_ts`、`consume_ts`，以 p50、p95 和最大值验收。没有硬件同步时，交接门限必须显式包含跨相机时间差和两关节角速度带来的角度误差。

## 5. omniperception 当前能力与交接协议

### 5.1 代码事实

`tasks/omniperception/perceptron.cpp:89-98` 对每路图像检测后调用 `decider_.delta_angle(armors, cam->device_name)`，只把装甲板、采集时间戳和两个角度塞入 `DetectionResult`。`tasks/omniperception/detection.hpp:11-17` 明确只有 `armors`、`timestamp`、`delta_yaw`、`delta_pitch`，没有 camera/source ID、置信度、协方差或不确定度。

`tasks/omniperception/decider.cpp:109-129` 的 `delta_angle` 是粗 FOV 角度候选：`left` 和 `right` 使用硬编码的 `62` 度安装偏移及 FOV，其他情况使用硬编码的 `170` 度、`54.2` 度水平 FOV和 `44.5` 度垂直 FOV。它不是根据内参和外参做多相机三维融合，也没有跨相机关联。

`tasks/auto_aim/tracker.cpp:98-178` 把全景输出当作按优先级排序的 switch candidate。`tracker.cpp:139-153` 只有全景候选优先级更高且当前目标已收敛时才进入 `switching`，随后要求主相机出现同优先级目标确认。当前逻辑是候选切换，不是全景目标状态估计。

`Decider::sort` 在 `tasks/omniperception/decider.cpp:168-187` 过滤并排序每个结果后，比较器直接访问 `a.armors.front()`。过滤后为空的结果仍可能进入排序，存在 `front()` 访问空容器风险。

### 5.2 建议的目标交接契约

候选交接先采用显式结构，ROS、进程内队列或串行封装都应表达同一字段：

| 字段 | 作用 |
|---|---|
| `source_camera_id` | 稳定来源，如 `perception_0`，不能由数组下标临时猜测 |
| `capture_timestamp` | 图像或检测对应的采集时间 |
| `publish_timestamp` | 候选进入交接通道的时间 |
| `target_identity` | 装甲板类别、机器人 ID，若未知则明确 unknown |
| `angle_or_pose` | 至少是带坐标系的 yaw、pitch；有可靠标定时可给 3D pose |
| `confidence` | 检测置信度或候选质量 |
| `covariance_or_uncertainty` | 角度或位姿不确定度，不能用固定常数伪装 |
| `freshness` | `age`、有效截止时间或序号，用于丢弃 stale 结果 |
| `handoff_state` | `candidate`、`requested`、`primary_confirmed`、`rejected`、`expired`、`active` |

同时携带 `frame_id`、目标观测列表、关节角快照及其时间戳、算法版本和丢弃原因，便于回放和诊断。默认策略是候选只触发主相机转向或扩大搜索，不得直接获得开火权限。

## 6. 控制 ownership、复用边界与火控

### 6.1 代码事实

* `io/gimbal/gimbal.hpp:62-73` 的 `VisionToGimbal` 只有一条 yaw、yaw velocity、yaw acceleration、pitch、pitch velocity、pitch acceleration 加一个 mode。`io/command.hpp:6-13` 的 `Command` 也只有一个 `control`、一个 `shoot`、一个 yaw 和一个 pitch。
* `src/sentry_multithread.cpp:93-116` 在 switching、lost 和正常跟踪分支中生成一个命令，最后由 `cboard.send(command)` 发送。没有大 yaw 和小 yaw 的独立命令通道，也没有仲裁器。
* `io/gimbal::Gimbal::send` 的重载见 `io/gimbal/gimbal.hpp:114-121`，`Gimbal::send` 的模式编码见 `io/gimbal/gimbal.cpp:110-123`。这说明当前执行接口是单一云台命令流。
* `tasks/auto_aim/aimer.cpp:43-44` 在报告弹速低于 14 m/s 时替换为 23 m/s，这是火控结果的隐含假设，不能直接带入新平台。
* `tasks/auto_aim/shooter.cpp:19-40` 只有在 command 控制、目标存在、允许自动开火、角度变化小且 `debug_aim_point.valid` 时才返回开火。全景候选没有直接进入该接口的路径。

### 6.2 建议 ownership

设立唯一 `ControlArbiter`，所有输入都先变成带来源、优先级、有效期的请求，只有仲裁器能产生最终云台和开火命令：

1. 大 yaw 控制器负责机构指向或搜索，消费全景候选和大 yaw 自身状态。
2. 小 yaw 控制器负责主相机精确跟踪，消费主相机确认后的目标和姿态。
3. 大 yaw 与小 yaw 的命令关系由机械耦合模型确定。若大 yaw 移动会改变主瞄基座，主瞄解算必须使用同一时刻的两关节状态。
4. `fire` 只能由主相机确认、跟踪已收敛、延迟未超时、姿态和机构状态满足条件的请求产生。大 yaw 感知候选只能申请交接，不能授权开火。
5. 仲裁器对目标切换、失效、超时、急停、手动模式和裁判状态给出可记录的原因码。

### 6.3 可复用与不可直接复用

* 可复用边界：`YOLO` 检测接口、`Armor` 表示、主相机 `Tracker` 的状态机、`Solver` 的 solvePnP 和弹道相关 `Aimer`，以及 `Shooter` 的安全门槛。
* 需要扩展：`Solver` 的每相机内外参和从 `camera_primary` 到实际小 yaw 的变换，`Tracker` 的交接确认状态和来源关联，`Aimer` 的双关节角输入。
* 不应直接复用：`Decider::delta_angle` 的硬编码 mount/FOV 偏移、四路固定 `Perceptron` 构造、没有来源字段的 `DetectionResult`、单命令直接覆盖式控制。
* `Planner` 可作为带速度和加速度命令的实验参考，但 `src/sentry_test_new.cpp:60-112` 的目标队列和固定 bullet speed 不是新系统的已验证火控方案。

## 7. 通信、ROS、导航与部署风险

### 7.1 代码事实

* `io/cboard.cpp:47-66` 通过 CAN 发送单一 `Command`，配置来自 `configs/sentry.yaml:74-78`。CAN 字段没有来源、时间戳、交接状态或双关节状态。
* `io/gimbal/gimbal.hpp:114-121` 通过串口发送单一 `VisionToGimbal`，同时可发 `NavData` 和 IMU 转发。自瞄控制和导航发送存在同一 `Gimbal` 对象中的多类消息。
* ROS2 哨兵目标受 `CMakeLists.txt:127-168` 的包发现条件控制。`src/sentry.cpp:168-171` 当前还注释了目标发布，`src/sentry_multithread.cpp:118-121` 发布的是现有 `Eigen::Vector4d`，不足以承载完整交接契约。
* `autostart.sh:3-7` 使用硬编码 `/home/xtyf/RM2026-AutoAim/`，并调用 `./watchdog.sh`。仓库中存在 `watchdog2.sh`，未发现对应的 `watchdog.sh`。`watchdog2.sh:9-12` 和 `:36-42` 也使用 `/home/xtyf/...` 的构建和 ROS 工作区路径。

### 7.2 建议与风险控制

* 先明确 CAN 或串口由谁拥有最终云台命令，避免 ROS、导航线程、主瞄线程和全景线程互相覆盖。
* 交接协议若跨进程或 ROS，应定义时间基准、序列号、单位、坐标系和失效语义。不能仅发送现有四元数向量。
* 部署前把工作目录、ROS setup、二进制路径和 watchdog 名称改为配置或启动脚本参数。当前 filename/path mismatch 会造成自启动无声失败或启动错误程序。
* 记录设备枚举、udev symlink、USB 拓扑、串口、CAN、ROS topic、模型和标定版本，启动时逐项检查。

## 8. 诊断和验收标准

建议把以下项目做成启动诊断和运行指标，数值阈值由实测后冻结，不在实现前虚构：

1. **设备身份**：四台设备均显示稳定 `camera_id`、驱动、分辨率、帧率和实际设备路径，拔插后角色不交换。
2. **采集健康**：每路记录帧率、空帧、丢帧、队列满次数、最新帧年龄和重连次数。
3. **时间质量**：记录图像、检测、两关节角、IMU 和最终命令时间戳。输出相机间时间差、姿态插值跨度、候选年龄和端到端 p50/p95/max。
4. **几何质量**：每台相机单独报告内参重投影误差、手眼标定误差、零位偏置和现场静态角误差。不得把 `configs/sentry.yaml:64-72` 的旧数值当作新机构结果。
5. **候选交接**：固定目标沿各相机重叠区域移动，验证来源 ID、目标身份、角度、置信度、不确定度、freshness 和状态转换；过期候选必须被拒绝。
6. **主相机确认**：验证大 yaw 候选能触发小 yaw 指向，主相机确认后才进入 tracker，未确认时不得开火。
7. **控制安全**：同时注入主瞄、全景、导航、手动和裁判状态，确认仲裁器只有一个最终输出，失联、超时和急停均关闭 fire。
8. **部署复现**：在目标机器上从冷启动验证 ROS gated target、相机打开、CAN/串口、导航 topic、watchdog 和日志目录，不依赖开发机的绝对路径。

## 9. 分阶段最小实现路径

### 阶段 0，冻结接口和机械事实

确认四台相机身份、安装方位、FOV、帧率、USB 拓扑、两级 yaw 的零位和角度定义。画出真实机械 frame tree，确定编码器和 IMU 的所有权。此阶段不改目标跟踪策略。

### 阶段 1，3+1 采集与配置

把相机清单、udev symlink、每路图像参数、每路 `K/D` 和外参放入配置。将 `Perceptron` 从固定四路改为三路感知清单，补齐稳定 `camera_id`。为每路采集和队列增加可观测计数。主相机保持现有单路链路。

### 阶段 2，候选交接优先

把 `DetectionResult` 扩成上述交接契约。三路感知只做粗角度候选和优先级，主相机负责确认。加入按时间的新鲜度检查、空结果过滤和交接状态机。此阶段不做多相机三维融合，不允许全景候选直接开火。

### 阶段 3，双关节时间对齐与统一仲裁

提供带时间戳的 `large_yaw`、`small_yaw` 状态，和 IMU 一起对齐到图像采集时间。引入单一 `ControlArbiter`，明确搜索、交接、主瞄、导航、手动和 fire ownership。先保留现有 `Solver`、`Tracker`、`Aimer`、`Shooter` 的主相机闭环，在适配后逐一验证。

### 阶段 4，按需求决定是否三维融合

只有当重叠视场中的遮挡、距离或主相机确认延迟确实成为瓶颈，才增加跨相机三维关联。届时使用每路内外参、同步质量和协方差做关联，不能继续使用 `Decider::delta_angle` 的固定偏移。

## 10. 优先级清单

1. **P0**：确认真实机械拓扑、两级 yaw 参考系、编码器和 IMU ownership，建立 `world/imu_body/large_yaw/small_yaw/camera_i` frame tree。
2. **P0**：修复设备身份方案，使用 udev symlink 和 per-camera config，消除 `/dev/video0/2/4/6`、SDK 第一设备和 sharpness 推断。
3. **P0**：补齐三路感知和主相机的内参、畸变、手眼外参及大 yaw 到小 yaw 零位标定流程。
4. **P0**：定义带来源、时间戳、目标身份、角度或位姿、置信度、不确定度、新鲜度和交接状态的候选契约。
5. **P1**：改造 `Perceptron` 为三路配置驱动，修复空过滤结果调用 `front()` 的风险，增加 stale rejection、队列和延迟诊断。
6. **P1**：实现双关节时间对齐和单一控制仲裁器，规定大 yaw 只搜索或交接，小 yaw 确认和火控。
7. **P1**：在目标机器上验证 ROS gated targets、CAN/串口、导航与裁判门控，修复 `autostart.sh` 的 `watchdog.sh` 与 `watchdog2.sh` 不匹配及所有硬编码路径。
8. **P2**：完成静态、运动、遮挡、拔插和冷启动验收。依据实测延迟和误差，再决定是否投入多相机 3D fusion。
