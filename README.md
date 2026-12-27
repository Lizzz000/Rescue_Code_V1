# Rescue_omni（三轮全向救援机器人）

面向三轮 120° 全向底盘（`vx, vy, wz`）的独立工程，基于 **ROS 2 Jazzy + `rclcpp_lifecycle` 生命周期编排**，分为文档、Jetson 上位机、STM32 下位机与离线工具四部分：

| 目录 | 说明 |
| --- | --- |
| [`docs/`](docs/system_architecture.md) | 系统架构图、14 状态机设计、[串口 v2 协议](docs/serial_protocol_v2.md) 与 [部署调参指南](docs/deployment_and_tuning.md) |
| [`Jetson/`](Jetson/README.md) | ROS 2 Jazzy `colcon` 工作区（5 个功能包）与 `models/` 模型目录 |
| [`STM32/`](STM32/README.md) | 大疆 C 板 (`STM32F407IGH6`) + CAN1 + 3 台达妙 DM-H3510，含串口 v2、分轮运动学、BMI088 航向闭环和轮速里程计，未接夹爪 |
| [`tools/`](tools/README.md) | 无硬件宿主机测试、串口 v2 工具（`protocol/`）与 2027 场地仿真（`sim/`） |

## 快速开始

- **赛前核对**　在仓库根目录运行 `python tools/sim/ros2_sim_harness.py --preview` 查看四条路线；也可在 Jetson 端运行 `ros2 launch omni_system bringup.launch.py preview:=true departure_zone:=2 safe_zone:=blue`（出发区与安全区支持数字、`zoneN`、颜色别名及大小写/短横线归一化）。用 `--zone 2 --safe-zone blue` 可在无 ROS/硬件下单独检查组合。
- **底盘调试**　构建并加载工作区后运行 `ros2 launch omni_system bringup.launch.py profile:=teleop`，打开 `http://127.0.0.1:8092`。当前固件未接夹爪，会拒绝夹爪命令，无法通过自主任务的启动检查。
- **自主联调**　准备好模型和支持夹爪的底盘后，按[调参指南](docs/deployment_and_tuning.md)完成标定。运行 `ros2 launch omni_system bringup.launch.py departure_zone:=2 safe_zone:=auto auto_start:=false enable_console:=true`，核对控制台后按 START。
- **Jetson 构建与启动**：进入 `Jetson/` 执行 `colcon build --base-paths src --packages-skip omni_recorder` 与 `ros2 launch omni_system bringup.launch.py profile:=autonomy use_composable:=true`。
- **控制与配置特性**：底盘端内置 2D 矢量加加速度限幅 S 曲线与防静摩擦最小启动速度补偿，串口层启用低延迟与重启/冻结检测；配置加载阶段按 `schema.json` 校验必填项、波特率白名单与底盘速度约束。
- **底盘标定**见[实车标定工具](Jetson/tools/chassis_calibration/README.md)。首次上电保持静止，确认 IMU 就绪。
- **宿主机测试**：在仓库根目录运行 `python tools/run_host_tests.py`。
