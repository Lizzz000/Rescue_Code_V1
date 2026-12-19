# Rescue_omni 系统架构

## 1. 硬件与软件边界

- **Jetson 端（`Jetson/`，ROS 2 Jazzy + `rclcpp_lifecycle`）**：
  - `omni_perception`：GStreamer NVMM 零拷贝采集、TensorRT YOLO Seg、CUDA/OpenCV Lab 场地几何识别（`DetectNode`），以及融合 OC-SORT 跟踪与安全选块的 `TargetTrackerNode`（零 ROS 跳转）。
  - `omni_control`：15 状态全向自主搬运状态机（`MissionNode`，单通道 `/cmd_vel/autonomy` + 单调时钟）、串口 v2 通信与 3-DOF 矢量限幅速度仲裁（`ChassisNode`，`Estop > Teleop > Autonomy`）。
  - `omni_system`：唯一启动入口 `bringup.launch.py`（支持 `use_composable:=true` 将全部 4 个 C++ `LifecycleNode` 放入单进程容器）、`lifecycle_manager` 有序启停编排、参数化 URDF 及 Web 控制台。
- **STM32 端（`STM32/`）**：纯底盘执行器 + 传感器网关——解析 `0x01`/`0x02` 指令、三轮 120° 全向运动学闭环、夹爪执行、250 ms 看门狗保护，以及 100 Hz 上报 `0x10` 遥测与 `0x11` 夹爪回执。

### 底盘指令的生命周期

- `ChassisNode` 仅在控制循环运行时接收速度和夹爪指令。停用节点时调用 `ChassisSession::shutdownSafe()`，清除速度、待发夹爪命令及重试状态。已经发给下位机的动作无法通过清空队列撤回。
- `VelocityArbiter` 在急停或禁用时清空遥控和自主速度，忽略期间收到的速度，恢复后等待新指令。平移速度采用 **2D 矢量加加速度限幅 S 曲线**（`max_jerk_linear_mps3`），角速度采用 1D S 曲线（`max_jerk_wz_rad_s3`），并通过**防静摩擦最小启动速度补偿**（`min_linear_mps`、`min_wz_rad_s`，零速指令保持严格为零）消除低速死区。
- `ChassisSession` 按请求 ID 匹配夹爪回执，停用后保留 ID 计数器。未受理时每隔 50 ms 重发，含首次最多发送 3 次。Idle 不算受理，Moving 停止重发并等待终态，命令超时后另留 500 ms 接收反馈；活跃夹爪事务期间忽略 `0x10` 中的滞后 `gripper_state`。同时支持 **STM32 重启检测（`stamp_ms` 回退）与时间戳冻结检测（>250 ms 无递增）**，离线时自动切回 `Disable` 并重置斜坡；POSIX 串口层禁用 `HUPCL`、开启 `ASYNC_LOW_LATENCY`，并配合 udev 规则将 FTDI `latency_timer` 设为 `1`。

## 2. ROS 2 节点与数据流

```mermaid
flowchart LR
  CAM["USB Camera (GStreamer NVMM)"] --> VIS["omni_perception::DetectNode (Lifecycle)"]
  VIS -->|"/detect_node/seg/detections"| TRK["omni_perception::TargetTrackerNode (Lifecycle)"]
  VIS -->|"/detect_node/seg/detections"| MIS["omni_control::MissionNode (Lifecycle)"]
  VIS -->|"/detect_node/field/results"| MIS
  TRK -->|"/target_tracker_node/target"| MIS
  MIS -->|"/cmd_vel/autonomy"| DRV["omni_control::ChassisNode (Lifecycle)"]
  CON["omni_system console_node (Web Teleop + JPEG)"] -->|"/cmd_vel/teleop (lease only)"| DRV
  LCM["omni_system lifecycle_manager"] -.->|"configure / activate / deactivate"| DRV & VIS & TRK & MIS
  DRV <-->|"USB-to-Serial v2 921600bps"| STM["STM32 Pure Actuator"]
  DRV -->|"/chassis/telemetry"| MIS
  DRV -->|"/chassis/telemetry"| CON
```

`omni_system` 的 `bringup.launch.py` 是唯一启动入口，profile 为 `observe`、`teleop`、`autonomy`。`autonomy` 拉起 `chassis_node`、`console_node`、`detect_node`、`target_tracker_node`、`mission_node`、`robot_state_publisher` 及 `lifecycle_manager`。`use_composable:=true` 时 4 个 C++ `LifecycleNode` 全部进入 `omni_pipeline_container`（`transient_local` 话题统一关闭进程内投递以兼容容器外订阅）。

### 2.1 模块定位

- `omni_control`：`src/mission/node/mission_node.cpp` 负责 ROS 参数/话题/服务与 **20 ms（50 Hz）** 调度（无 `use_sim_time` 时使用单调时钟免疫 NTP 跳变），支持 STM32 重启/里程计跳变触发 `odom_reset`、物块闪烁宽限与 smoothstep 横向门控；`src/mission/fsm/mission_fsm.cpp` 管状态分派、暂停/故障和通用运动；`src/mission/fsm/cargo_steps.cpp` 管物块搜索、抓取、ROI 确认与误夹恢复；`src/mission/fsm/delivery_steps.cpp` 管安全区导航/绕行、半区对准、盲推投放、同侧复位和返程；`src/driver/` 负责 `ChassisNode`、`ChassisSession` 与 `VelocityArbiter`。
- `omni_perception`：`vision/` 负责 GStreamer NVMM 采集、TensorRT 分割与 CUDA/OpenCV 场地识别；`tracking/` 负责 OC-SORT 跟踪与 `TargetSelector` 单目标选择，并在 `TargetTrackerNode` 中同步完成，不经过额外 ROS 序列化跳转。
- `omni_system`：`config_loader.py` 把 yaml 编译成各节点参数及 URDF xacro 参数（归一化出发区与安全区名称、按 `schema.json` 与波特率白名单/底盘 `min <= max` 校验参数、同步内场颜色，并向 `system_console_node` 同步 `departure_zone` 与 `safe_zone`）；`lifecycle_manager.py` 按 `chassis_node -> detect_node -> target_tracker_node -> mission_node` 顺序激活并在退出时逆序停用清理；`console_node.py` 提供 Web 控制台（含 4 Hz JPEG 快照预览、遥测与 Lifecycle 控制）。
- `tools/sim/ros2_sim_harness.py` 提供路线预览、自检和 WSL2 闭环，输出 trajectory、events 与 summary。

## 3. 15 状态全向任务状态机（`OmniMissionStateMachine`）

场地坐标以中心物块堆为原点。2027 场地尺寸、出发区和地理围栏见第 4 节。任务从本次串口连接的第一帧有效遥测开始。开局不建立场地坐标。车头朝向物块堆，车体以固定前进速度行驶指定时长。STM32 积分陀螺仪读数，任务层以出发时的航向为基准保持直行，撞散时累加相邻航向差。IMU 未就绪时按指令角速度与时间估算转角。首次抓取前在原地旋转搜索，原始轮速里程计和 IMU 继续上报。

相机采集由 `vision/camera/gstreamer/gstreamer.cpp` 管理管线、首帧、取消和 EOS。`sample_pixels.cpp` 负责校验格式、映射像素和转换 BGR，NVMM 帧保留底层映射供 CUDA 消费。AArch64 上，I420 色转合并定点移位与饱和窄化，回放上传每次处理 16 个 BGR 像素，行尾逐像素处理。

YOLO 分割由 `vision/yolo/yolo.cpp` 提交推理，`candidates.cpp` 解码 end-to-end 和 legacy 输出，按类别执行 NMS。候选数不超过检测预算时稳定排序，超出时按置信度从索引堆取框，同分按输入顺序处理。被抑制的框不占预算。`postprocess.cpp` 只为掩膜预算内的实例合成掩膜，尺寸相同时省去插值和中间复制。

场地识别由 `vision/field/opencv/score.cpp` 评估候选区，按列分批投影近墙采样点，遇到非墙区域或画外点就停止该列。通过评分后，`split.cpp` 在鸟瞰图中检测黑色分隔带。跟踪由 `tracking/tracking.cpp` 按类别管理轨迹。OC-SORT 的 `Overlap.cpp` 负责框重叠计算，`Association.cpp` 结合运动方向分配检测与轨迹。

搜索时，`tracking/selector.cpp` 先复核锁定 ID 的资格、蓝块间隙和代价。安全锁定或短暂丢失时跳过其他候选的拥挤度计算，只有无锁或解锁后才对全部候选评分。邻块评分更高时保持原目标，丢失前两帧不发旧坐标，第三帧仍未找回才重新选择。蓝块挡路、资格变化或任务状态切换时立即解锁。换 ID 后重新累计对准帧，避免把两个目标的观测合并成一次确认。

闭爪后，`rules/roi_confirmation.hpp` 只统计验收期限内、新鲜且来自分割任务的帧。帧序号允许回绕，重复、倒退及无效帧不占票数。到达超时点先进入误夹恢复，迟到的票不能触发投放。ROI 票数按投放侧和补给件数分别累计。

`rules/roi_verifier.hpp` 负责单帧判定。目标块（绿/黑/橙）必须同时在归一化像素窗口内，并满足相机投影到车体系后的物理夹区（前向 0.08–0.20 m、横向半宽 0.045 m）；蓝块和未知类仍按像素窗口中心或 25% 交叠判定。目标和场地的多帧确认也按新观测计票。

首趟运送切到场地视觉。IMU 引导车头转向己方，进入搜索扇区后只要目标半区可见，就同时转向和平移。只看到整框时先向它靠近，看到目标半区立即切换。未见目标时在己方朝向左右各 45° 内扫描，IMU 未就绪时按出发区方向慢转。

远边两端点反投影到地面后给出偏航角。`CameraProjection::dockOffset` 把实测中心和标定中心投影到地面，将标定向量旋转到当前车体系，再相减得到车心到停靠点的位移。平移速度按距离调节并沿同一方向限速。半区中心和朝向连续达标后才启用场地里程计，首次对准前不按超时盲推。

后续运送使用校准后的里程计直接前往目标半区。开启蓝块避让时，沿途用分割结果规划至多一次侧移和越过，到停靠点后切场地视觉并等新帧。本趟绕过蓝块、首次访问该侧或画面显示偏差时先视觉对准，其他复访沿用直接盲推。

投放后沿车身纵轴直退。只要同侧半区可见，就用该半区停靠点减去当前车心到停靠点的位移，得到实际车心坐标，无需横移回整框。仅整框可见时沿用整框对准。两种观测分别确认，切换时重置计数，超时不更新里程计。默认保留 IMU 航向，开启 `drop.realign_update_yaw` 后才用视觉更新航向。复位完成后直接返回物块堆附近的搜索点。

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
  NAV_TO_SAFE_ZONE --> ALIGN_SAFE_HALF_ZONE: first visit, detour or visible offset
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

- `zone_1` / `left_red`（`safe_zone: red`）：起点 `[-1.35, 1.35, -45]`，停靠 `[-0.80, 0.00, 180]`
- `zone_2` / `right_red`（`safe_zone: red`）：起点 `[-1.35, -1.35, 45]`，停靠 `[-0.80, 0.00, 180]`
- `zone_3` / `right_blue`（`safe_zone: blue`）：起点 `[1.35, 1.35, -135]`，停靠 `[0.80, 0.00, 0]`
- `zone_4` / `left_blue`（`safe_zone: blue`）：起点 `[1.35, -1.35, 135]`，停靠 `[0.80, 0.00, 0]`

默认从 `left_red` 自动开始。配置编译器按 `arena.departure_zones` 确定起点，按 `arena.safe_zones` 确定停靠位和半区偏移。`match.safe_zone: auto` 使用起点指定的颜色，手选 `red` 或 `blue` 会同步更新视觉内场颜色、导航和控制台。起点指向物块堆的向量决定初始航向和自动直行时长。每区均可覆盖速度或时长，详见[部署与调参指南](deployment_and_tuning.md)。

紫色安全区是 660×360 mm 的框（`vision.field_w_m` 0.66、`vision.field_h_m` 0.36）。沿纵轴，坡道唇 ±1.14 m，内侧地面 ±1.17 m 至 ±1.47 m，唇到墙 ±1.50 m 的深度是 360 mm。接近停靠 ±0.80 m，在开阔地面、坡道外。`BLIND_PUSH_RELEASE_RETREAT` 以 `drop.blind_push_speed_mps` 0.25 推 `drop.blind_push_duration_s` 1.00 s，名义行程 0.25 m。从 `|x|=0.80` 起到 `|x|=1.05`，车体中心距坡道唇的名义余量为 0.09 m。随后 0.25 m/s 退 1.10 s，即 0.275 m，退过停靠点，再做 `POST_DROP_REALIGN_ODOM`。

对方安全区地理围栏由 `clampArenaGoal` 加在导航目标上。目标先被夹进 `arena.arena_half_extent_m`（1.35 m）的正方形。`arena.avoid_opponent_safe_zone` 为 true 时再挡对方安全区：己方停靠 x 为负（红）时，不把目标放进 `x>0.85` 且 `|y|<0.50`；己方停靠 x 为正（蓝）时，不把目标放进 `x<-0.85` 且 `|y|<0.50`。0.85 与 0.50 是状态机常数，不是 yaml 键。己方仍停在 ±0.80 m，盲推向己方坡道唇。

物块堆在 `[0.00, 0.00]`，`center_search_standoff_m` 为 0.28。`SCATTER_PILE` 在 scatter 开启时原地转 360°，`wz` 2.00 rad/s，`vx` 0，超时 5 s，然后进入搜索。夹爪每次尝试等待 `gripper.wait_timeout_s` 2.5 s，失败后补发一次。

## 5. 比赛限额与配置编译

三个上限不要混用：

- `max_targets_per_trip` = 3：单趟最多携带件数。`CONFIRM_CARGO_ROI` 按这一上限拒绝超载。
- `max_supply_count` = 12：赛季补给 / 拾取预算，跨趟累计，不是单趟件数。
- `max_total_deliveries` = 16：整场成功投放件数。`CONFIRM_CARGO_ROI` 在验收时按剩余总额拒绝超限，绿色和黑色按件、单独投放橙色计一件。达到后 `POST_DROP_REALIGN_ODOM` 进入 `MISSION_COMPLETE`，不再 `RETURN_TO_CENTER`。

`first_trip_single_green` 为 true 时，首趟必须恰好一块绿；为 false 时首趟只要求至少一块绿且不能夹黑/橙，仍受单趟和总件数配额约束。`operator_clear_required` 为 false 时，启动夹爪连续失败两次会降级出发，软件锁存故障在健康保持 0.5 s 后自动恢复；为 true 时必须先清除锁存。`ClearFault` 只在 `FAULT_RECOVERY` 中接受，空闲时发送不会预存。启动夹爪失败后的第一次抓取会先确认张开。`match_duration_s` 为 180.0：离开 `IDLE` 后的 180 s 比赛时钟，到时直接 `MISSION_COMPLETE`。时钟、单趟件数、拾取预算、投放总件数是四件不同的事。

配置文件是 `Jetson/src/omni_system/config/robot.yaml`。`omni_system.config_loader` 在环境装有 PyYAML 时使用 `yaml.safe_load`；没有 PyYAML 时退回最小解析器，只接受缩进映射和一维 `[标量]` 列表。`schema.json` 校验包含 `match.safe_zone`、`arena.safe_zones.{red,blue}.safe_zone_standoff_xy_yaw_deg` 在内的必填项。`compile_node_params` 发给 `mission_node` 的 ROS 参数名包括 `max_targets_per_trip`、`operator_clear_required`、`match_duration_s`、`arena_half_extent_m`、`avoid_opponent_safe_zone`、`gripper_wait_timeout_s`，发给 `chassis_node` 的参数包含 `min_linear_mps`、`min_wz_rad_s`、`max_jerk_linear_mps3`、`max_jerk_wz_rad_s3` 等平滑与防静摩擦参数。

## 6. 闭环运行边界

在 Jetson 上使用 `ros2 launch omni_system bringup.launch.py`。WSL2 的模拟闭环直接启动驱动、融合跟踪选择和任务节点，用模拟相机和伪串口替代设备，详见[部署指南](deployment_and_tuning.md#8-wsl2-与-jetson-闭环)。

包为 `omni_interfaces`、`omni_perception`、`omni_control`、`omni_system`、`omni_recorder`。Launch 入口为 `Jetson/src/omni_system/launch/bringup.launch.py`。

无下位机时，Linux（WSL2 或 Jetson）在仓库根目录用 `tools/protocol/mock_stm32_chassis.py` 的 pty 把串口闭环接上：模拟器按 100 Hz 积分三轮全向里程计并回夹爪，`serial_device` 指向该从设备。Windows 没有 pty，只做内存环回自检。场地与限额是否按上面的数编译进节点，在仓库根目录执行 `python Jetson/src/omni_system/test/test_system_config.py`，期望输出 `test_system_config PASSED`。
