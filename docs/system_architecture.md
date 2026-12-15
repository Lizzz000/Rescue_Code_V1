# Rescue_omni 系统架构

## 1. 硬件与软件边界

- **Jetson 端（`Jetson/`）**：负责 GStreamer NVMM 零拷贝采集、TensorRT YOLO Seg、CUDA/OpenCV Lab 场地几何识别、OC-SORT 跟踪选择、15 状态全向自主搬运状态机、3-DOF 矢量限幅速度仲裁及 Web 控制台（支持 `use_composable:=true` 单进程零拷贝容器）。
- **STM32 端（`STM32/`）**：纯底盘执行器 + 传感器网关——解析 `0x01`/`0x02` 指令、三轮 120° 全向运动学闭环、夹爪执行、250 ms 看门狗保护，以及 100 Hz 上报 `0x10` 遥测与 `0x11` 夹爪回执。

## 2. ROS 2 节点与数据流

```mermaid
flowchart LR
  CAM["USB Camera (GStreamer NVMM)"] --> VIS["omni_vision (DetectNode)"]
  VIS -->|"/detect_node/seg/detections"| TRK["omni_tracking (TrackNode -> SelectNode)"]
  VIS -->|"/detect_node/seg/detections"| MIS["omni_mission (15-State FSM)"]
  VIS -->|"/detect_node/field/results"| MIS
  TRK -->|"/select_node/target"| MIS
  MIS -->|"/cmd_vel/servo & /cmd_vel/nav"| DRV["omni_driver (3-DOF VelocityArbiter)"]
  CON["omni_console (Web Teleop + MJPEG)"] -->|"/cmd_vel/teleop (lease only)"| DRV
  DRV <-->|"USB-to-Serial v2 921600bps"| STM["STM32 Pure Actuator"]
  DRV -->|"/chassis/telemetry"| MIS
  DRV -->|"/chassis/telemetry"| CON
```

`omni_bringup` 的 `bringup.launch.py` 是唯一启动入口，profile 为 `observe`、`teleop`、`autonomy`。`autonomy` 拉起 driver、console、vision、track、select、mission。`use_composable:=true` 时后四者进入 `omni_pipeline_container`。该 launch 始终包含 `omni_description` 的 `description.launch.py`（`robot_state_publisher`）。

## 3. 15 状态全向任务状态机（`OmniMissionStateMachine`）

场地坐标以中心物块堆为原点。2027 场地尺寸、出发区和地理围栏见第 4 节。任务从本次串口连接的第一帧有效遥测开始。开局不建立场地坐标。车头朝向物块堆，车体以固定前进速度行驶指定时长。STM32 积分陀螺仪读数，任务层以出发时的航向为基准保持直行，撞散时累加相邻航向差。IMU 未就绪时按指令角速度与时间估算转角。首次抓取前在原地旋转搜索，原始轮速里程计和 IMU 继续上报。

闭爪后只统计新分割帧。ROI 票数按投放侧和补给件数分别累计。目标和场地的多帧确认也按新观测计票。

首趟运送切到场地视觉。IMU 就绪时沿最短方向转向己方，未见目标时在该方向左右各 45° 内扫描。IMU 未就绪时按出发区方向连续慢转。只看到整框时靠近整框，目标半区出现后以它的中心作平移伺服，并用远边倾斜方向调整朝向。首次对准前不按超时盲推。半区中心和朝向连续达标后，`OdometryCalibrator` 把此刻的原始位姿映射到该半区停靠点及其航向，随后才使用场地里程计。投放后退回整框，视觉复位成功才校正坐标。以后用校准后的里程计返程、巡航并前往半区。全向平移按速度向量长度同比例限速，保持斜向行驶方向。复访同一侧时，若画面显示停靠位置超差，则先视觉修正，否则沿用直接盲推流程。

暂停只把对外状态切到 `IDLE`，保留原状态、子步骤、ROI 票数和在途夹爪回执；恢复时继续缓存阶段计时并保持总比赛时钟。空闲时暂停会取消本次自动启动；重复暂停不覆盖恢复状态。`FAULT_RECOVERY` 中拒绝暂停，软件故障锁存必须先清除，遥控通道不经过状态机。

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> STARTUP_PREP: auto_start / CMD_START
  STARTUP_PREP --> TRANSIT_TO_PILE: cruise gripper ready
  STARTUP_PREP --> FAULT_RECOVERY: gripper failed twice
  TRANSIT_TO_PILE --> SCATTER_PILE: timed departure finished and scatter enabled
  TRANSIT_TO_PILE --> SEARCH_AND_SERVO_CARGO: timed departure finished
  SCATTER_PILE --> SEARCH_AND_SERVO_CARGO: timed spin finished
  SEARCH_AND_SERVO_CARGO --> GRASP_CARGO: cargo aligned
  GRASP_CARGO --> CONFIRM_CARGO_ROI: jaws closed
  GRASP_CARGO --> ROI_FAIL_RECOVERY: close timeout or rejected
  CONFIRM_CARGO_ROI --> NAV_TO_SAFE_ZONE: ROI passed
  CONFIRM_CARGO_ROI --> ROI_FAIL_RECOVERY: ROI failed or timeout
  ROI_FAIL_RECOVERY --> SEARCH_AND_SERVO_CARGO: open, retreat, close
  NAV_TO_SAFE_ZONE --> ALIGN_SAFE_HALF_ZONE: first visit or visible offset
  NAV_TO_SAFE_ZONE --> BLIND_PUSH_RELEASE_RETREAT: repeat without visible offset
  ALIGN_SAFE_HALF_ZONE --> BLIND_PUSH_RELEASE_RETREAT: first visual fix or subsequent alignment
  BLIND_PUSH_RELEASE_RETREAT --> POST_DROP_REALIGN_ODOM: push, open, retreat
  POST_DROP_REALIGN_ODOM --> RETURN_TO_CENTER: realigned or timed out, trips remain
  POST_DROP_REALIGN_ODOM --> MISSION_COMPLETE: delivery cap reached
  RETURN_TO_CENTER --> SEARCH_AND_SERVO_CARGO: back near center
  FAULT_RECOVERY --> NAV_TO_SAFE_ZONE: recovered while holding
  FAULT_RECOVERY --> RETURN_TO_CENTER: calibrated and empty
  FAULT_RECOVERY --> SEARCH_AND_SERVO_CARGO: uncalibrated at pile
  FAULT_RECOVERY --> STARTUP_PREP: interrupted departure
```

## 4. 2027 场地坐标与地理围栏

赛场 3000×3000 mm，原点在场地中心，墙在 ±1.50 m。`+X` 向前、`+Y` 向左，航向逆时针为正。官方抽签区 `zone_1` 到 `zone_4` 是四角 300×300 mm 方格，区心相对墙内收 150 mm，出发位在 ±1.35 m。颜色别名与抽签名是同一出发档案：

- `zone_1` / `left_red`（红方，不是蓝内场，`use_blue_interior` false）：起点 `[-1.35, 1.35, -45]`，停靠 `[-0.80, 0.00, 180]`
- `zone_2` / `right_red`（`use_blue_interior` false）：起点 `[-1.35, -1.35, 45]`，停靠 `[-0.80, 0.00, 180]`
- `zone_3` / `right_blue`（`use_blue_interior` true）：起点 `[1.35, 1.35, -135]`，停靠 `[0.80, 0.00, 0]`
- `zone_4` / `left_blue`（`use_blue_interior` true）：起点 `[1.35, -1.35, 135]`，停靠 `[0.80, 0.00, 0]`

默认 `active_departure_zone` 为 `left_red`，`auto_start` 为 true。所选区的 `use_blue_interior` 写入 `detect_node`，决定场地内部是红底还是蓝底。起点和物块堆位置决定初始航向，也用于计算自动直行时长。每个区均可覆盖速度或时长，详见[部署与调参指南](deployment_and_tuning.md)。

紫色安全区是 660×360 mm 的框（`vision.field_w_m` 0.66、`vision.field_h_m` 0.36）。沿纵轴，坡道唇 ±1.14 m，内侧地面 ±1.17 m 至 ±1.47 m，唇到墙 ±1.50 m 的深度是 360 mm。接近停靠 ±0.80 m，在开阔地面、坡道外。`BLIND_PUSH_RELEASE_RETREAT` 以 `drop.blind_push_speed_mps` 0.25 推 `drop.blind_push_duration_s` 1.00 s，名义行程 0.25 m。从 `|x|=0.80` 起到 `|x|=1.05`，车体中心距坡道唇的名义余量为 0.09 m。随后 0.25 m/s 退 1.10 s，即 0.275 m，退过停靠点，再做 `POST_DROP_REALIGN_ODOM`。

对方安全区地理围栏由 `clampArenaGoal` 加在导航目标上。目标先被夹进 `arena.arena_half_extent_m`（1.35 m）的正方形。`arena.avoid_opponent_safe_zone` 为 true 时再挡对方安全区：己方停靠 x 为负（红）时，不把目标放进 `x>0.85` 且 `|y|<0.50`；己方停靠 x 为正（蓝）时，不把目标放进 `x<-0.85` 且 `|y|<0.50`。0.85 与 0.50 是状态机常数，不是 yaml 键。己方仍停在 ±0.80 m，盲推向己方坡道唇。

物块堆在 `[0.00, 0.00]`，`center_search_standoff_m` 为 0.28。`SCATTER_PILE` 在 scatter 开启时原地转 360°，`wz` 2.00 rad/s，`vx` 0，超时 5 s，然后进入搜索。夹爪每次尝试等待 `gripper.wait_timeout_s` 2.5 s，失败后补发一次。

## 5. 比赛限额与配置编译

三个上限不要混用：

- `max_targets_per_trip` = 3：单趟最多携带件数。`CONFIRM_CARGO_ROI` 按这一上限拒绝超载。
- `max_supply_count` = 12：赛季补给 / 拾取预算，跨趟累计，不是单趟件数。
- `max_total_deliveries` = 16：整场成功投放件数。`CONFIRM_CARGO_ROI` 在验收时按剩余总额拒绝超限，绿色和黑色按件、单独投放橙色计一件。达到后 `POST_DROP_REALIGN_ODOM` 进入 `MISSION_COMPLETE`，不再 `RETURN_TO_CENTER`。

`first_trip_single_green` 为 true 时，首趟必须恰好一块绿；为 false 时首趟只要求至少一块绿且不能夹黑/橙，仍受单趟和总件数配额约束。`operator_clear_required` 为 false 时，启动夹爪连续失败两次会降级出发，软件锁存故障在健康保持 0.5 s 后自动恢复；为 true 时必须先清除锁存。`ClearFault` 只在 `FAULT_RECOVERY` 中接受，空闲时发送不会预存。启动夹爪失败后的第一次抓取会先确认张开。`match_duration_s` 为 180.0：离开 `IDLE` 后的 180 s 比赛时钟，到时直接 `MISSION_COMPLETE`。时钟、单趟件数、拾取预算、投放总件数是四件不同的事。

配置文件是 `Jetson/src/omni_bringup/config/robot.yaml`。`omni_bringup.config_loader` 在环境装有 PyYAML 时使用 `yaml.safe_load`；没有 PyYAML 时退回最小解析器，只接受缩进映射和一维 `[标量]` 列表。`compile_node_params` 发给 `mission_node` 的 ROS 参数名包括 `max_targets_per_trip`、`operator_clear_required`、`match_duration_s`、`arena_half_extent_m`、`avoid_opponent_safe_zone`、`gripper_wait_timeout_s`。

## 6. 闭环运行边界

在 Jetson 上使用 `ros2 launch omni_bringup bringup.launch.py`。WSL2 的模拟闭环直接启动驱动、跟踪、选择和任务节点，用模拟相机和伪串口替代设备，详见[部署指南](deployment_and_tuning.md#8-wsl2-与-jetson-闭环)。

包为 `omni_interfaces`、`omni_description`、`omni_driver`、`omni_vision`、`omni_tracking`、`omni_mission`、`omni_console`、`omni_recorder`、`omni_bringup`。Launch 只有 `Jetson/src/omni_bringup/launch/bringup.launch.py` 和 `Jetson/src/omni_description/launch/description.launch.py`。

无下位机时，Linux（WSL2 或 Jetson）用 `Jetson/tools/mock_stm32_chassis.py` 的 pty 把串口闭环接上：模拟器按 100 Hz 积分三轮里程计并回夹爪，`serial_device` 指向该从设备。Windows 没有 pty，只做内存环回自检。场地与限额是否按上面的数编译进节点，在仓库根目录执行 `python Jetson/src/omni_bringup/test/test_bringup_config.py`，期望输出 `test_bringup_config PASSED`。
