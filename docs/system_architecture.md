# Rescue_omni 系统架构

## 1. 硬件与软件边界

- **Jetson 端（`Jetson/`，ROS 2 Jazzy + `rclcpp_lifecycle`）**：
  - `omni_perception`：GStreamer NVMM 零拷贝采集、TensorRT YOLO Seg、CUDA/OpenCV Lab 场地几何识别（`DetectNode`），以及融合 OC-SORT 跟踪与安全选块的 `TargetTrackerNode`（零 ROS 跳转）。
  - `omni_control`：14 状态全向自主搬运状态机（`MissionNode`，单通道 `/cmd_vel/autonomy` + 单调时钟）、串口 v2 通信与 3-DOF 矢量限幅速度仲裁（`ChassisNode`，`Estop > Teleop > Autonomy`）。
  - `omni_system`：唯一启动入口 `bringup.launch.py`（支持 `use_composable:=true` 将全部 4 个 C++ `LifecycleNode` 放入单进程容器）、`lifecycle_manager` 有序启停编排、参数化 URDF 及 Web 控制台。
- **STM32 端（`STM32/`）** 通过串口 v2 接收 `0x01` 速度指令，驱动 CAN1 上的三台 DM-H3510，按电机反馈计算车体速度和里程计，通过 `0x10` 回传。BMI088 提供实测角速度，夹爪未接入。

### 三轮全向底盘

车体系 +X 向前、+Y 向左，逆时针为正。`0x12` 和 ROS 关节始终按后、右前、左前排列，安装方位角依次为 180°、−60°、60°。本车按此顺序对应 CAN ID 1、3、2，反馈 ID 为 `0x11`、`0x13`、`0x12`。固件在电机命令和反馈两端对三轮各取一次反号，正轮速沿各轮的逆时针切向。Jetson 无需再换序或反号。

每轮以滚动方向 α、有效半径 r 和等效旋臂 L 计算轮速 `(cos(α)·vx + sin(α)·vy + L·wz) / r`。名义轮心半径 115 mm、轮半径 35 mm，URDF 和仿真尺寸保持不变。实车固件暂用共同旋臂 100.4 mm，估算依据见[落地手推与手转记录](../Jetson/tools/chassis_calibration/README.md)。

STM32 将三轮实测切向速度正解为车体速度，用对齐后的编码器增量和 IMU 航向更新平移，缺失反馈时清零上报速度并暂停平移积分。Jetson 从与车体遥测配对的 0x12 帧获取三轮实测速度和累计角，关节名依次为 `wheel_rear_joint`、`wheel_front_right_joint`、`wheel_front_left_joint`。Gazebo 物理模型采用同一顺序。编码器里程计含打滑误差，无法单独判断车辆相对地面的真实位移。

### 底盘指令的生命周期

- `ChassisNode` 仅在控制循环运行时接收速度和夹爪指令。停用节点时调用 `ChassisSession::shutdownSafe()`，清除速度、待发夹爪命令及重试状态。已经发给下位机的动作无法通过清空队列撤回。
- `VelocityArbiter` 在急停或禁用时清空遥控和自主速度，忽略期间收到的速度，恢复后等待新指令。平移速度采用 **2D 矢量加加速度限幅 S 曲线**（`max_jerk_linear_mps3`），角速度采用 1D S 曲线（`max_jerk_wz_rad_s3`），并通过**防静摩擦最小启动速度补偿**（`min_linear_mps`、`min_wz_rad_s`，零速指令保持严格为零）消除低速死区。
- `ChassisSession` 在节点激活、驱动失能或解除急停后，核对失能指令的回显序号及同一时间戳的 `0x12` 三轮反馈与 `0x10` 遥测。底盘失能且连续静止 150 ms 后才接受新速度，等待期间丢弃速度指令。仅切换模式不会使能车轮。具体门限见[串口协议](serial_protocol_v2.md)。
- `ChassisSession` 按请求 ID 匹配夹爪回执，停用后保留 ID 计数器。未受理时每隔 50 ms 重发，含首次最多发送 3 次。Idle 不算受理，Moving 停止重发并等待终态，命令超时后另留 500 ms 接收反馈。活跃夹爪事务期间忽略 `0x10` 中滞后的 `gripper_state`。检测到 STM32 重启或时间戳连续 250 ms 无递增时，驱动判定离线并重置斜坡。急停已锁存时保持主动制动，其他情况下发送 `Disable`。POSIX 串口层禁用 `HUPCL`、开启 `ASYNC_LOW_LATENCY`，并配合 udev 规则将 FTDI `latency_timer` 设为 `1`。

- 控制台通过 `/chassis/set_drive_mode` 接管底盘。任务节点只通过 `/chassis/request_mission_mode` 请求 AUTO 或 DISABLE。底盘在接管期间拒绝任务请求，任务节点根据 `ChassisTelemetry.operator_override` 暂停。急停锁存保留到显式解除，同一节点重新配置时仍生效，进程重启后不保证保留。
- 跟踪输出的 `input_index` 指向过滤后的发布候选列表。任务节点对场地、目标和分割结果分别检查源时间，重复、倒序和超过 300 ms 的帧不参与更新。进入抓取确认时丢弃此前采集的检测结果。
- 每个在途 NVMM 帧只计数一次，最后一个持有者释放底层缓冲后才减计数。排队替换、推理异常和退出共用同一释放路径。

任务状态机给出自主目标速度后，`TransportFeedback` 根据 STM32 时间戳增量、主机接收间隔和反馈速度修正指令。遥测积压与末帧年龄合计超过 80 ms 时逐渐降速，积压估计按 0.5 s 时间常数衰减。只有实际遥测时间戳未推进达 200 ms 或本机时间倒退时才由反馈模块报告失联。接收端使用最新一条自主速度，手动调试保留独立入口。底盘仲裁器继续执行原有限速、S 曲线和急停。

## 2. ROS 2 节点与数据流

```mermaid
flowchart LR
  CAM["USB Camera (GStreamer NVMM)"] --> VIS["omni_perception::DetectNode (Lifecycle)"]
  VIS -->|"/detect_node/seg/detections"| TRK["omni_perception::TargetTrackerNode (Lifecycle)"]
  VIS -->|"/detect_node/seg/detections"| MIS["omni_control::MissionNode (Lifecycle)"]
  VIS -->|"/detect_node/field/results"| MIS
  TRK -->|"/target_tracker_node/target"| MIS
  MIS -->|"/cmd_vel/autonomy"| DRV["omni_control::ChassisNode (Lifecycle)"]
  CON["omni_system system_console_node (Web Teleop + JPEG)"] -->|"/cmd_vel/teleop (lease only)"| DRV
  LCM["omni_system lifecycle_manager"] -.->|"configure / activate / deactivate"| DRV & VIS & TRK & MIS
  DRV <-->|"USB-to-Serial v2 921600bps"| STM["STM32 Chassis + IMU"]
  DRV -->|"/chassis/telemetry"| MIS
  DRV -->|"/chassis/telemetry"| CON
```

`omni_system` 的 `bringup.launch.py` 是唯一启动入口，profile 为 `observe`、`teleop`、`autonomy`、`calibration`。`autonomy` 拉起 `chassis_node`、`detect_node`、`target_tracker_node`、`mission_node`、`robot_state_publisher` 及 `lifecycle_manager_node`。默认关闭控制台，使用 `enable_console:=true` 启动 `system_console_node`。`use_composable:=true` 时 4 个 C++ `LifecycleNode` 全部进入 `omni_pipeline_container`（`transient_local` 话题统一关闭进程内投递以兼容容器外订阅）。

### 2.1 模块定位

- `omni_control`：`src/mission/node/mission_node.cpp` 配合 `mission_params.cpp`、`mission_io.cpp` 负责 ROS 参数/话题/服务与 **20 ms（50 Hz）** 调度（无 `use_sim_time` 时使用单调时钟免疫 NTP 跳变），支持 STM32 重启/里程计跳变触发 `odom_reset`、物块闪烁宽限与 smoothstep 横向门控；`src/mission/fsm/mission_fsm.cpp` 管状态分派、暂停/故障和通用运动；`src/mission/fsm/cargo_steps.cpp` 管物块搜索、抓取、ROI 确认与误夹恢复；`src/mission/fsm/delivery_steps.cpp` 管安全区导航/绕行、半区对准、视觉投放、同侧复位和返程；`src/driver/` 负责 `ChassisNode`、`ChassisSession` 与 `VelocityArbiter`。
- `omni_perception`：`vision/` 负责 GStreamer NVMM 采集、TensorRT 分割与 CUDA/OpenCV 场地识别；`tracking/` 负责 OC-SORT 跟踪与 `TargetSelector` 单目标选择，并在 `TargetTrackerNode` 中同步完成，不经过额外 ROS 序列化跳转。
- `omni_system`：`config_loader.py` 把 yaml 编译成各节点参数及 URDF xacro 参数（归一化出发区与安全区名称、按 `schema.json` 与波特率白名单/底盘 `min <= max` 校验参数、同步内场颜色，并向 `system_console_node` 同步 `departure_zone` 与 `safe_zone`）；`lifecycle_manager.py` 按 `chassis_node -> detect_node -> target_tracker_node -> mission_node` 顺序激活并在退出时逆序停用清理；`console_node.py` 提供 Web 控制台（含按需 JPEG 预览、遥测与 Lifecycle 控制）。
- `tools/sim/ros2_sim_harness.py` 提供路线预览、自检和 WSL2 闭环，输出 trajectory、events 与 summary。

## 3. 14 状态全向任务状态机（`OmniMissionStateMachine`）

启用 `match.auto_start` 后，任务节点在底盘在线、位姿有效、IMU 就绪、无故障且无人接管时自动进入启动检查。任务先请求禁用底盘，确认下位机已失能后才发出夹爪命令。夹爪到位后才请求 AUTO 并进入开局直行。当前 C 板未接夹爪，两次明确返回 `REJECTED` 后，任务保持底盘失能，停在 `FAULT_RECOVERY` 并报告 `startup_gripper_failed`，等待人工清障。

场地坐标以中心物块堆为原点。2027 场地尺寸、出发区和地理围栏见第 4 节。开局不建立场地坐标。车头朝向物块堆，车体以固定前进速度行驶指定时长。STM32 积分陀螺仪读数，任务层以出发时的航向为基准保持直行，撞散时累加相邻航向差。IMU 未就绪时禁止自动运动。首次抓取前在原地旋转搜索，原始轮速里程计和 IMU 继续上报。

相机采集由 `vision/camera/gstreamer/gstreamer.cpp` 管理管线、首帧、取消和 EOS。`sample_pixels.cpp` 负责校验格式、映射像素和转换 BGR，分割直接用 NVMM 帧做 CUDA 预处理。只需要目标框或标签时不读回整帧 BGR。原图先限帧，预览与处理图按需求共享转色结果。控制台仅在浏览器拉图时订阅预览，超过 2 秒无人请求就释放订阅。AArch64 上，I420 色转合并定点移位与饱和窄化，回放上传每次处理 16 个 BGR 像素，行尾逐像素处理。

YOLO 分割由 `vision/yolo/fast_segmentor.cpp` 通过 CUDA Graph 提交推理，`candidates.cpp` 解码 end-to-end 和 legacy 输出，按类别执行 NMS。候选数不超过检测预算时稳定排序，超出时按置信度从索引堆取框，同分按输入顺序处理。被抑制的框不占预算。`postprocess.cpp` 只为掩膜预算内的实例合成掩膜，尺寸相同时省去插值和中间复制。

场地识别由 `vision/field/opencv/score.cpp` 评估候选区，按列分批投影近墙采样点，遇到非墙区域或画外点就停止该列。通过评分后，`split_measure.cpp` 在鸟瞰图中检测黑色分隔带。跟踪由 `tracking/seg_tracker.cpp` 按类别管理轨迹。OC-SORT 的 `Overlap.cpp` 负责框重叠计算，`Association.cpp` 结合运动方向分配检测与轨迹。

选块器与控制器共用相机内外参、夹口几何和抓取参考点。`tracking/target_selector.cpp` 将本帧轨迹投到物块中心平面，预测从对准到进爪结束期间哪些邻块会进入夹口。中心越过画面下沿但仍部分可见的邻块也参与判断，不能作为伺服目标。`cargo::pickupRejection` 同时用于预测和闭爪后验收。首抓混夹、橙块不独占或绿黑超容量时排除该候选。蓝块首次出现即检查接近路线和预计闭爪图像窗口，无需等 OC-SORT 确认。

在合规候选中，比较车体实际移动距离、夹口内的邻块间距和置信度加权分值。分值折算的收益最多一个夹口纵深。锁定后逐帧复核可夹性，不因相邻高分块突然出现而来回切换。失去资格时当帧重选，单纯遮挡时等待两帧且不发旧框。换 ID 后重新累计对准帧，伺服时限不会因切换目标而反复延长。

抓取伺服用车体系位置差乘 `control.servo_kp_cargo` 得到平移速度。横差大时先横移，再平滑加入前进速度。接近物块和半区时按同向轮速与延迟预留制动距离，坡前视觉投放和直退不做轮速补偿。

抓取前伺服超时保留返程闭爪事务。首趟未定位时转向重搜，已定位时沿下一巡查方向向堆外多留一段视距，取相机反投影夹取目标点的前向距离。普通巡查和返程距离保持不变。若换位期间定位失效或超过一轮伺服时限，转为原地转向。只有实际抓取失败才开爪、退让并累计失败次数。

闭爪后，`rules/roi_confirmation.hpp` 只统计验收期限内、新鲜且来自分割任务的帧。帧序号允许回绕，重复、倒退及无效帧不占票数。到达超时点先进入误夹恢复，迟到的票不能触发投放。ROI 票数按投放侧和补给件数分别累计。块心在夹区外侧、检测框仍压住夹口的绿黑块仅用于判定超载，不能增加交付件数。

`rules/roi_verifier.hpp` 负责单帧判定。目标块（绿/黑/橙）必须同时在归一化像素窗口内，并满足相机投影到车体系后的物理夹区（前向 0.08–0.20 m、横向半宽 0.045 m）；蓝块和未知类仍按像素窗口中心或 25% 交叠判定。目标和场地的多帧确认也按新观测计票。

首趟运送切到场地视觉。IMU 引导车头转向己方，进入搜索扇区后只要目标半区可见，就同时转向和平移。只看到整框时先向它靠近，看到目标半区立即切换。未见目标时在己方朝向左右各 45° 内扫描。

若外框拟合角点明显偏离本帧轮廓并向内收缩，直接拒绝该候选。远边两端点反投影到地面后给出偏航角。射线未落地或远边退化时丢弃该观测。`CameraProjection::dockOffset` 把实测中心和标定中心投影到地面，将标定向量旋转到当前车体系，再相减得到车心到停靠点的位移。平移速度按距离调节并沿同一方向限速。半区中心和朝向连续达标后才启用场地里程计，首次对准前不按超时盲推。

后续运送使用校准后的里程计直接前往目标半区。开启蓝块避让时，分割断流会停车等待新帧。沿途用分割结果规划至多一次侧移和越过，到停靠点后切场地视觉并等新帧。每趟都要视觉确认半区中心和车身平行度。复访时只看见整框就按整框纠偏，超时短退后重新导航，不能跳过检查。投放时按当前半区中心相对目标的地面位移逐帧降速，车身偏斜时暂停前进，丢失半区时停车。只有投放位置、平行度和角速度连续达标才能开爪。超时仍持货，拉开视距重新定位。退坡时保持最终确认的车身航向。

投放后沿车身纵轴直退。优先用同侧半区，其次用整框，以对应停靠点减去当前车心到停靠点的位移，得到实际车心坐标。只允许原地纠偏，丢框时停车等候，复位最多使用场地等帧时间与对准时限中较短的一项。两种观测分别确认，切换时重置计数，超时不更新里程计。默认保留 IMU 航向，开启 `drop.realign_update_yaw` 后才用视觉更新航向。复位完成后直接返回物块堆附近的搜索点。

正常任务暂停时对外显示 `IDLE`，保留恢复步骤、ROI 票数和已发出的夹爪回执，阶段计时冻结。底盘进入禁用模式后取消未发出的夹爪命令，停止重试。空闲时暂停会取消本次自动启动，重复暂停不覆盖恢复状态。`FAULT_RECOVERY` 中接受暂停并保留故障，满足恢复条件后停在 `IDLE`，等待 START。遥控通道不经过状态机。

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
  NAV_TO_SAFE_ZONE --> ALIGN_SAFE_HALF_ZONE: fresh field observation
  ALIGN_SAFE_HALF_ZONE --> VISUAL_RELEASE_RETREAT: first visual fix or subsequent alignment
  VISUAL_RELEASE_RETREAT --> POST_DROP_REALIGN_ODOM: visual approach, open, retreat
  VISUAL_RELEASE_RETREAT --> NAV_TO_SAFE_ZONE: release_reacquire
  POST_DROP_REALIGN_ODOM --> RETURN_TO_CENTER: realigned or timed out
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

紫色安全区是 660×360 mm 的框（`vision.field_w_m` 0.66、`vision.field_h_m` 0.36）。沿纵轴，坡道唇 ±1.14 m，内侧地面 ±1.17 m 至 ±1.47 m，唇到墙 ±1.50 m 的深度是 360 mm。接近停靠 ±0.80 m，在开阔地面、坡道外。`VISUAL_RELEASE_RETREAT` 按 `drop.release_advance_m` 0.25 m 计算半区目标投影，前进速度上限 `drop.release_speed_mps` 为 0.25 m/s。从 `|x|=0.80` 起到 `|x|=1.05`，车体中心距坡道唇的名义余量为 0.09 m。随后 0.25 m/s 退 1.10 s，即 0.275 m，退过停靠点，再做 `POST_DROP_REALIGN_ODOM`。

对方安全区地理围栏由 `clampArenaGoal` 加在导航目标上。目标先被夹进 `arena.arena_half_extent_m`（1.35 m）的正方形。`arena.avoid_opponent_safe_zone` 为 true 时再挡对方安全区：己方停靠 x 为负（红）时，不把目标放进 `x>0.85` 且 `|y|<0.50`；己方停靠 x 为正（蓝）时，不把目标放进 `x<-0.85` 且 `|y|<0.50`。0.85 与 0.50 是状态机常数，不是 yaml 键。己方仍停在 ±0.80 m，再根据半区视觉接近投放点。

物块堆在 `[0.00, 0.00]`，`center_search_standoff_m` 为 0.28。`SCATTER_PILE` 在 scatter 开启时原地转 360°，`wz` 2.00 rad/s，`vx` 0，超时 5 s，然后进入搜索。夹爪每次尝试等待 `gripper.wait_timeout_s` 2.5 s，失败后补发一次。

## 5. 连续搬运与配置编译

通过启动检查后，任务持续执行找块、夹取、运送、投放、复位和返程。没有可夹目标时继续搜索。累计件数仅用于显示和统计，时间、投放件数和趟数均不触发任务结束。`MissionStatus` 保留空号 13，`FAULT_RECOVERY` 仍为 14。

`match.max_targets_per_trip` 默认限制单爪绿黑合计最多 3 件。首抓默认恰好一块绿，关闭 `match.first_trip_single_green` 后首抓也只能是绿块。后续绿黑送左侧，橙色单独送右侧。蓝块和未知类别不能随车投放。每次闭爪均须通过新帧验收。

启动夹爪失败会进入故障状态。`operator_clear_required` 为真时，锁存的软件故障必须同时满足人工清除和连续健康 0.5 秒两个条件才能恢复。`ClearFault` 只在故障状态接受。急停仍须显式解除。

`omni_system.config_loader` 使用 PyYAML 读取 `robot.yaml` 和 `robot_advanced.yaml`，依照 `schema.json` 校验并向跟踪和任务节点下发同一组几何参数。旧配置迁移见[部署指南](deployment_and_tuning.md)。

## 6. 闭环运行边界

在 Jetson 上使用 `ros2 launch omni_system bringup.launch.py`。WSL2 的模拟闭环直接启动驱动、融合跟踪选择和任务节点，用模拟相机和伪串口替代设备，详见[部署指南](deployment_and_tuning.md#8-wsl2-与-jetson-闭环)。

包为 `omni_interfaces`、`omni_perception`、`omni_control`、`omni_system`、`omni_recorder`。Launch 入口为 `Jetson/src/omni_system/launch/bringup.launch.py`。

无下位机时，Linux（WSL2 或 Jetson）在仓库根目录用 `tools/protocol/mock_stm32_chassis.py` 的 pty 把串口闭环接上：模拟器按 100 Hz 积分三轮全向里程计并回夹爪，`serial_device` 指向该从设备。Windows 没有 pty，只做内存环回自检。场地与单爪容量是否按上面的数编译进节点，在仓库根目录执行 `python Jetson/src/omni_system/test/test_system_config.py`，期望输出 `test_system_config PASSED`。
