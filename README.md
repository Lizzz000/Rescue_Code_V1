# rescue_omni_jetson

三轮全向（`vx, vy, wz`）救援机器人 Jetson ROS 2 上位机独立工程。STM32 仅作为纯底盘执行器 + 传感器网关，通过 USB 转串口 v2（`921600 bps 8N1`）与上位机通信。

## 功能包架构

| 包名 | 职责 |
| --- | --- |
| `omni_interfaces` | 统一 ROS 2 消息、服务与共用纯 C++ 头文件（`common/`） |
| `omni_description` | 三轮 120° 全向 URDF/Xacro 模型与 TF 树 |
| `omni_driver` | `ChassisSession` + 3-DOF `VelocityArbiter`（`TELEOP > SERVO > NAV` 矢量限幅仲裁与三轮逆解） |
| `omni_vision` | GStreamer NVMM 零拷贝采集 + TensorRT YOLO Seg + CUDA/OpenCV Lab 场地几何识别 |
| `omni_tracking` | OC-SORT 多目标跟踪与安全目标选择 |
| `omni_mission` | 12 状态全向自主搬运状态机（含 `RELOCALIZE_HOME` 漂移清零与自愈 `FAULT_RECOVERY`） |
| `omni_console` | 非抢串口 Web 上位机（WASD+QE 3-DOF 遥控、MJPEG 实时预览、任务控制） |
| `omni_recorder` | 独立相机录制与回放工具 |
| `omni_bringup` | 统一配置校验与 `observe / teleop / autonomy`（支持 `use_composable:=true`）一键启动 |

## 构建与启动（Jetson 板端）

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-skip omni_recorder --cmake-args -DBUILD_TESTING=ON -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc
source install/local_setup.bash
ros2 launch omni_bringup bringup.launch.py profile:=autonomy use_composable:=true serial_device:=/dev/ttyUSB0 baudrate:=921600
```

## 宿主机无硬件验证

```bash
python tools/run_host_tests.py
```

STM32 协议契约见 [stm32_serial_protocol.md](docs/stm32_serial_protocol.md) 与 [chassis_protocol.h](docs/protocol/chassis_protocol.h)。
