# Rescue_omni 离线工具与仿真集

工具脚本均在仓库根目录执行。宿主机自检与仿真路线预览需要 Python 的 PyYAML 包，不依赖下位机硬件。实车只读采集另需 pyserial。

| 路径 | 用途 |
| --- | --- |
| `tools/run_host_tests.py` | 宿主机全量自检：C99 协议测试、C++17 主机单测、OpenCV 场地测试、零遗留扫描与 Python 自检 |
| `tools/protocol/serial_codec_cli.py` | 串口 v2 协议帧编解码与 Golden Hex Vectors 自检（`self-test`） |
| `tools/protocol/motor_capture.py` | 只读记录 DAPLink 串口，离线将三轮原始反馈和同拍 IMU 解码为 CSV |
| `tools/protocol/torque_zero.py` | 从连续失能静置段分别估计三台电调的转矩反馈零点与噪声 |
| `tools/protocol/motor_report.py` | 离线比较带载轮角、速度积分和相对转矩，按各轮失能确认时刻计算回弹 |
| `tools/protocol/test_wheel_encoder.c` | 编码器解绕、三轮异步对齐、失效重建与带航向的位移积分 |
| `tools/protocol/mock_stm32_chassis.py` | 虚拟底盘串口模拟器（Linux/WSL2 pty 闭环；Windows 支持 `--self-test`） |
| `tools/protocol/test_motor_loop.cpp` | Jetson v2 回环、100 Hz MIT 位域、平移前馈、单边偏航抑制、邮箱忙恢复、失能重发与编码器回绕 |
| `tools/protocol/test_dm_h3510_protocol.c` | DM-H3510 控制帧、寄存器读写回包匹配、双缓冲快照、计时回绕、溢出恢复和离线判定 |
| `tools/protocol/test_heading.c` | 航向 ESKF 静止零偏、孤立尖峰、连续振动与慢转、重复 IMU 快照、丢采和异常航向保护 |
| `tools/protocol/uart/test_bsp_usart.c` | 模拟 USART1 DMA 环、空闲中断、收发并行、覆盖和错误恢复，核验 USART6 遥测镜像 |
| `tools/protocol/adc/test_bsp_adc.c` | 模拟 ADC1、ADC3 异步转换，检查出厂校准、分组平均、超时和异常恢复 |
| `tools/protocol/test_stm32_c99_protocol.c` | 纯 C99 运动学、IMU 校准和温控、电机故障联锁、指令看门狗与 [5 组串口 v2 标准向量](../docs/serial_protocol_v2.md) |
| `tools/sim/ros2_sim_harness.py` | 2027 场地路线预览（`--preview`）、自检（`--self-test`）、ROS 2 闭环与 Gazebo Harmonic 闭环 |
| `tools/sim/gazebo_backend.py` / `gazebo_robot.py` / `gazebo_world.py` | Gazebo Sim 场地生成、三轮全向车体 SDF 与传输后端 |
| `tools/sim/gazebo_vision/` | Gazebo 虚拟相机 + ONNX Runtime CPU 推理仿真视觉节点 |
| `tools/sim/gazebo_vision/test_frame_input.cpp` | 使用 OpenCV 验证图像行步长、缓冲区长度和任务会话切换，无需启动 Gazebo |

在 Linux 或 WSL 的 ROS 2 Jazzy 环境构建 `omni_control` 及其依赖后，从仓库根目录运行以下跨节点回归。脚本使用虚拟串口，检查任务重试、急停锁存、节点重新配置和人工恢复。请使用与实车隔离的 ROS 域。

```bash
source Jetson/install/setup.bash
ROS_DOMAIN_ID=174 python3 tools/protocol/test_estop_ros.py
ROS_DOMAIN_ID=174 python3 tools/protocol/test_estop_ros.py --no-gripper
```

第二条测试模拟当前 C 板不支持夹爪的回执，检查两次明确拒绝后任务保持故障状态，全程不使能车轮。

## 三轮原始反馈

仅在带诊断的固件运行时使用 DAPLink 对应的 USART6 调试口。下例中的 COM7 需替换为实际调试串口，目标目录需已存在。采集前先排空 DAPLink 的旧缓存，再开始计时。采集不发命令，录制与解码均拒绝覆盖旧文件。

```powershell
python -B tools/protocol/motor_capture.py capture --port COM7 --seconds 15 --output D:/Codex/motors.bin
python -B tools/protocol/motor_capture.py decode D:/Codex/motors.bin --output D:/Codex/motors.csv
python -B tools/protocol/torque_zero.py D:/Codex/motors.bin --output D:/Codex/zero.json
```

每个完整组生成三行。用 `segment`、`can_id` 分段，检查 `valid`、`fresh` 和 `dt_ms`。缺组、重启、量程变化和失效处不连续计算位置差。原码、转矩、速度设定和位置增量均保留电机方向，只有 `wheel_angle_rad` 与 `wheel_rate_rad_s` 使用逻辑轮方向。路线 A 的 `tor_set_nm` 是 MIT 前馈设定，`torque_nm` 是电调的实际反馈码换算值。旧记录使用 `correction_rad_s`，两者不能混用。详见[诊断帧定义](../docs/serial_protocol_v2.md#4-三电机调试采集)。

静置标定取三台电调均回报失能、速度目标与前馈为零、IMU 有效且静止的最长连续合格段。跳过最初 500 ms，至少保留 100 组新鲜反馈。查看 `median_code`、`mad_code` 和极差，若电调失能时始终返回同一码，无法据此判断带电噪声。路线 A 量程取自固件常量，必须先和三台电调的已保存量程逐项核对。更改 TMAX 后应重新采集失能基线。TMAX 仅供换算，绝对转矩仍需独立力矩基准。

已有带载记录时可离线运行以下命令。工具核对轮位和三项量程，保留原始反馈，同时输出按各轮静置中位码扣零的 `relative_mean_nm` 与 `relative_peak_nm`。每轮从实际回报失能起观察 200 ms，`complete=false` 表示窗口不全。纯静置记录没有使能到失能的转换，不能用于判定回弹。

```powershell
python -B tools/protocol/motor_report.py D:/Codex/loaded.bin --baseline D:/Codex/zero.json --output D:/Codex/loaded.json
```

## 常用命令（仓库根目录）

```bash
python tools/run_host_tests.py
python tools/sim/ros2_sim_harness.py --preview
python tools/protocol/serial_codec_cli.py self-test
python tools/protocol/mock_stm32_chassis.py --self-test
```

宿主机脚本还会编译 OC-SORT 核心和跟踪适配层，验证框重叠、检测顺序变化和遮挡恢复。默认从 Linux 的 `/usr/include/eigen3` 或 Windows 编译器安装目录的 `include/eigen3` 读取 Eigen。其他安装位置可将 `EIGEN3_INCLUDE_DIR` 指向包含 `Eigen/Dense` 的目录。未找到头文件时，汇总会标明跳过该组。

`tools/sim/test_pickup_loop.cpp` 由宿主机脚本编译，覆盖两种分辨率下的选块、接近、进爪和验收，并用双橙误夹与蓝块贴窗的仿真坐标做回归。

Linux 闭环为每个运行中的实例独占一个本机 ROS 域，范围为 80–99。`summary.json` 记录域编号。不同进程仍需使用不同日志目录。

ROS 2 自动搬运闭环默认达到完整裁判验收条件后结束，`--timeout-s` 是最长等待时间（默认 85 s）。检查持续搬运时使用 `--duration-s`，整个观测窗口内保持自动任务运行，到期再按投放、复位、复访及违规结果评分。两种参数互斥。提前退出的子进程或意外停机都会使验收失败。

```bash
python3 tools/sim/ros2_sim_harness.py --ros2-closed-loop --zone 3 --chassis-stress \
  --duration-s 240 --min-deliveries 3 --log-dir /tmp/omni-continuous-blue
```

`events.jsonl` 记录目标 ID 切换时的类别、置信度、归一化框中心及尺寸，保留原有状态、抓取验收和投放日志，便于定位反复换目标与抓取超时。

长时间连续供料试验只用于 ROS 2 积分仿真。开局放一块绿，正确投放且堆区清空后再补一绿一黑。补料本身不计件，投放、复访和违规判定保持不变。下面的参数用于检验超过原有时长和件数后能否继续搬运。可在 `events.jsonl` 中按 `event=release` 核对每次落点与时间。

```bash
python3 tools/sim/ros2_sim_harness.py --ros2-closed-loop --zone 1 --chassis-stress \
  --install-prefix "$PWD/Jetson/install" --continuous-feed --duration-s 223 \
  --min-deliveries 17 --log-dir /tmp/omni-continuous-feed
```
