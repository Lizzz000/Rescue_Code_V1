# Rescue_omni 离线工具与仿真集

所有工具脚本均在仓库根目录执行，不依赖下位机硬件。

| 路径 | 用途 |
| --- | --- |
| `tools/run_host_tests.py` | 宿主机全量自检：C99 协议测试、C++17 主机单测、OpenCV 场地测试、零遗留扫描与 Python 自检 |
| `tools/protocol/serial_codec_cli.py` | 串口 v2 协议帧编解码与 Golden Hex Vectors 自检（`self-test`） |
| `tools/protocol/mock_stm32_chassis.py` | 虚拟底盘串口模拟器（Linux/WSL2 pty 闭环；Windows 支持 `--self-test`） |
| `tools/protocol/test_stm32_c99_protocol.c` | `STM32/Interface/` 纯 C99 运动学、防静摩擦 `min_wheel_mmps`、陀螺仪零偏校准、电机故障联锁、看门狗恢复与串口编解码回归测试 |
| `tools/sim/ros2_sim_harness.py` | 2027 场地路线预览（`--preview`）、自检（`--self-test`）、ROS 2 闭环与 Gazebo Harmonic 闭环 |
| `tools/sim/gazebo_backend.py` / `gazebo_robot.py` / `gazebo_world.py` | Gazebo Sim 场地生成、三轮全向车体 SDF 与传输后端 |
| `tools/sim/gazebo_vision/` | Gazebo 虚拟相机 + ONNX Runtime CPU 推理仿真视觉节点 |

## 常用命令（仓库根目录）

```bash
python tools/run_host_tests.py
python tools/sim/ros2_sim_harness.py --preview
python tools/protocol/serial_codec_cli.py self-test
python tools/protocol/mock_stm32_chassis.py --self-test
```

宿主机脚本还会编译 OC-SORT 核心和跟踪适配层，验证框重叠、检测顺序变化和遮挡恢复。默认从 Linux 的 `/usr/include/eigen3` 或 Windows 编译器安装目录的 `include/eigen3` 读取 Eigen。其他安装位置可将 `EIGEN3_INCLUDE_DIR` 指向包含 `Eigen/Dense` 的目录。未找到头文件时，汇总会标明跳过该组。
