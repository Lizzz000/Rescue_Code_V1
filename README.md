# Rescue_omni（三轮全向救援机器人）

面向三轮 120° 全向底盘（`vx, vy, wz`）的独立工程，分为文档、Jetson 上位机与待编写 STM32 下位机接口三部分：

| 目录 | 说明 |
| --- | --- |
| [`docs/`](docs/system_architecture.md) | 系统架构图、15 状态机设计、[串口 v2 协议](docs/serial_protocol_v2.md) 与 [部署调参指南](docs/deployment_and_tuning.md) |
| [`Jetson/`](Jetson/README.md) | ROS 2 `colcon` 工作区（9 个功能包）、`Models/` 与无硬件主机自检工具 |
| [`STM32/`](STM32/README.md) | 纯 C99 接口契约（`Interface/`）与下位机分层开发规范（零 `.c` 残留） |

## 快速开始

- **赛前核对**　在 `Jetson/` 运行 `python tools/ros2_sim_harness.py --preview` 查看四条路线。用 `--zone 2 --safe-zone blue` 单独检查组合，不需要 ROS 或硬件。
- **分步上车**　构建并加载工作区后运行 `ros2 launch omni_bringup bringup.launch.py departure_zone:=2 safe_zone:=auto auto_start:=false`，核对控制台后按 START。首次上车先按[调参指南](docs/deployment_and_tuning.md)标定相机和夹爪。
- **Jetson 构建与启动**：进入 `Jetson/` 执行 `colcon build --base-paths src --packages-skip omni_recorder` 与 `ros2 launch omni_bringup bringup.launch.py profile:=autonomy use_composable:=true`。
- **宿主机测试**：在 `Jetson/` 下运行 `python tools/run_host_tests.py`。
