# 历史归档

本目录统一存放已停用的历史代码与包，按原仓库目录结构对应，仅供对照，不再参与任何构建：

- `io/`：
  - `ros2/`：旧 ROS2 通信封装（`io::ROS2`、`Publish2Nav`、`Subscribe2Nav`、`CmdVelSubscriber`）。
  - `nav_serial.hpp` / `nav_serial.cpp`：旧视觉侧导航串口发送封装；当前导航/决策改为直连云台板导航串口（USART1）。
- `sp_msgs/`：旧 ROS2 自定义消息包（`EnemyStatusMsg`、`AutoaimTargetMsg`），已被 `io/uds` 替代。
- `src/`：旧步兵、无人机、非 MPC 调试及旧 C 板/ROS2 哨兵应用入口（原 `src/archive/`）。
- `tasks/`：
  - `sentry_decision/`：旧视觉进程内决策状态机（`SentryDecider`）；当前决策逻辑已迁出到独立的 UDS client 进程。
- `tests/`：
  - `experiments/`：历史实验测试代码。
  - `legacy_cboard/`：旧 C 板 CAN/UART 测试代码。
  - `ros2/`：ROS2 迁移前的历史测试代码。
