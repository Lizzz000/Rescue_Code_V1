# Rescue_omni 部署与调参指南

## 1. TensorRT 引擎准备

将训练导出的 FP16 引擎放到 [Jetson/models/](../Jetson/models/README.md) 下的 `seg.fp16.trt`（或使用 `ros2 run omni_perception vision_engine_build` 从 ONNX 构建）。

板端构建按明确指定的精度和设备执行。使用 `vision_engine_build --help` 查看参数。INT8 标定失败、缓存验收失败或指定 DLA 核不可用时直接报告错误。在线分割要求固定形状和可用的 CUDA Graph，预热后捕获失败会中止初始化。只拉取检测框时无需读回整帧图像。打开预览页才产生 JPEG 需求，停止拉图 2 秒后控制台解除订阅。

## 2. udev 固定串口别名

默认配置使用 CDC-ACM 串口 `/dev/ttyACM0`，可直接启动。规则文件 `99-omni-chassis.rules` 默认只为列出的 USB 转串口芯片创建 `/dev/omni_chassis`，并为 FTDI 串口设置 `latency_timer=1`（1 ms）。

需要固定 CDC-ACM 别名时，先用 `udevadm info --attribute-walk --name=/dev/ttyACM0` 核对底盘对应的 USB 父设备。按规则文件中的注释示例填写 VID、PID 和唯一序列号。没有唯一序列号时，用固定 USB 端口的 `KERNELS` 匹配代替序列号。启用示例前，注释掉其他创建同名别名的规则。安装后用 `readlink -f /dev/omni_chassis` 确认指向底盘，再以 `serial_device:=/dev/omni_chassis` 启动。

```bash
sudo cp Jetson/src/omni_control/udev/99-omni-chassis.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## 3. Jetson 端构建与启动

```bash
cd Jetson
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-skip omni_recorder --cmake-args -DBUILD_TESTING=ON -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc
source install/local_setup.bash

# 当前无夹爪实车先调试底盘，控制台在 http://127.0.0.1:8092/
ros2 launch omni_system bringup.launch.py profile:=teleop serial_device:=/dev/ttyACM0 baudrate:=921600
```

### 节点启动与关停

`robot_advanced.yaml` 中生命周期服务默认等待 5 秒，配置节点的响应单独等待 30 秒，给模型加载和预热留出时间。启动时检查节点实际状态，关停时按逆序逐一尝试，单个节点失败不会跳过底盘。退出时单次服务等待上限为 1.5 秒。

在 Ubuntu 上使用 `ros2 launch` 时，启动器通过 GNU Coreutils 的 `env --block-signal=INT` 暂缓直接送达的 SIGINT。管理器和控制台检查待处理信号，避免 Ctrl+C 打断 Python 导入或资源清理。正常关停时管理器逆序停用并清理节点，退出后由 launch 向独立进程或组件容器及状态发布器发送 SIGTERM。

管理器每 100 ms 通过本机 Linux 抽象域套接字发送心跳。启动器等待首个心跳最多 10 秒，此后每 100 ms 检查一次。连续 750 ms 没有心跳，或任一启动进程意外退出时，启动器请求终止受管进程并关停整组。已激活组件丢失生命周期服务时，管理器也会触发关停。

按 Ctrl+C 后若进程仍未退出，launch 从 SIGINT 升级到 SIGTERM 的等待时间为底盘进程及含底盘的容器 0.8 秒，独立检测、跟踪进程及含视觉但不含底盘的容器 2.5 秒。管理器正常退出时会立即触发 SIGTERM。实际响应还受系统调度影响。

若底盘进程或所在容器被强制杀死，无法再发送停车帧。此时由 STM32 在有效速度命令中断超过 250 ms 后锁存看门狗。调试时需区分正常关停的失能帧、急停状态的主动制动帧，以及进程崩溃后的串口断流。故障退出时保留异常及超时日志。

### 自动搬运与调试

`profile:=autonomy` 默认启用 `match.auto_start`。底盘在线、位姿有效、IMU 就绪、无故障且无人接管时，任务自动进入启动检查。先确认底盘失能，再等待夹爪到位。当前 C 板未接夹爪，两次返回 `REJECTED` 后任务保持失能，停在 `FAULT_RECOVERY` 并报告 `startup_gripper_failed`，等待人工清障。完整搬运流程可用下方虚拟底盘验证。

底盘节点激活、驱动失能或解除急停后，先等[停转确认](serial_protocol_v2.md)。三轮速度绝对值均低于 0.25 rad/s、竖直轴角速度绝对值低于 0.08 rad/s，且对应失能指令的配对反馈连续有效 150 ms 后，再发送新的速度指令。等待期间的速度指令不会排队，仅切换模式不会使能车轮。

路线 A 上板前，需将三台电调设为 `CMODE=1`，统一 `PMAX=12.5`、`VMAX=40`、`TMAX=1`，并按[本车映射](../STM32/README.md)逐台保存和读回，再核对掉电保持。旧版 C 板启动时会重新设置速度模式，避免用它核对 MIT 上电保持。路线 A 不会读写电调配置。

烧录后先架空，按[电机映射和轮速符号表](../STM32/README.md)逐轴低速核对，再做落地复测。`0x12` 和 `/joint_states` 仍按后、右前、左前读取。保留 `robot.yaml` 的名义轮心半径 0.115 m，手转估得的等效旋臂用于固件运动学和轮缘限速。落地校核时按连续 IMU 航向增量计角，逐帧处理 ±π 回绕，分别记录下发零速前、失能前和最终停稳的读数。参见[实车标定记录](../Jetson/tools/chassis_calibration/README.md)。

#### 急停和恢复

升级时一起重新构建并部署 `omni_interfaces` 及其依赖方，确保遥测消息包含 `operator_override`、`wheels_valid` 和 `command_seq`。配套 C 板固件需发送 `0x12` 三轮反馈帧。

点击 ESTOP 后，任务不能覆盖急停，清看门狗也不能解除急停。底盘停止重发夹爪命令，已下发的动作可能仍在执行。确认现场安全后点击“解除急停”，底盘保持 DISABLE。自主恢复依次点击 AUTO、START，手动操作选择 TELEOP_ONLY。

### 上车前核对路线

在仓库根目录运行第一条打印四条路线。加载 ROS 工作区后，第二条只预览配置。先用 Ctrl+C 退出此前的遥控进程，再运行第三条启动自主节点并等待控制台的 START。

```bash
python3 tools/sim/ros2_sim_harness.py --preview
ros2 launch omni_system bringup.launch.py preview:=true departure_zone:=2 safe_zone:=blue
ros2 launch omni_system bringup.launch.py profile:=autonomy use_composable:=true departure_zone:=2 safe_zone:=auto auto_start:=false enable_console:=true
```

| 想调整的项 | 临时启动参数 | [robot.yaml](../Jetson/src/omni_system/config/robot.yaml) 中的默认配置 |
| --- | --- | --- |
| 出发区 | `departure_zone:=2`，接受 `1`–`4`、`zone1`–`zone4`、`zone_1`–`zone_4` 或颜色别名（大小写/短横线自动归一化，如 `ZONE1`、`Left-Red`） | `match.active_departure_zone` |
| 安全区 | `safe_zone:=auto` 随起点，`red` 指向 −X，`blue` 指向 +X（大小写自动归一化） | `match.safe_zone` |
| 等待手动开始 | `auto_start:=false`（`preview` 与 `auto_start` 均自动去除空白并转小写） | `match.auto_start` 默认为 true |

启动参数优先，留空使用 YAML。手选安全区会同时改变搜区方向、停靠位、对方围栏和视觉内场颜色，起点与直行时长保持不变。对侧组合用于单独调试。预览中的转角相对摆车航向，实际搜区还要扣除找块时已转过的角度。Python 预览读取源码，ROS 默认读取安装目录。从仓库根目录启动时，可传 `config:="$PWD/Jetson/src/omni_system/config/robot.yaml"` 使用源码中的配置。

`profile:=observe` 只看视觉和选块，`profile:=teleop` 可单测底盘（不依赖 `omni_perception` 构建），`profile:=autonomy` 启动完整任务链路。自主模式下，`use_composable:=true` 将 `chassis_node`、`detect_node`、`target_tracker_node`、`mission_node` 放入同一容器进程并由 `lifecycle_manager` 有序激活。`serial_device` 和 `baudrate` 只有非空时才覆盖配置。

控制台连续 250 ms 未收到底盘遥测时会显示离线，释放遥控租约并丢弃上次接管期间排队的夹爪动作。任务和视觉消息不会延长底盘在线时间。

控制台默认在 `http://127.0.0.1:8092`。启动时即显示 `departure_zone` 与 `safe_zone`，顶部同时展示投放侧、已投数和 IMU，并保留最近 6 次任务步骤；视觉卡显示当前任务以及 field 的整框/左区/右区、实测边数和原因。出现停滞时，先看这些摘要，再对照 `/mission/status` 的 `state_name`、`detail`、`active_vision_task` 和对应输入。

| 现象 | 优先核对 |
| --- | --- |
| 直行偏航或不到中心 | `/chassis/telemetry` 的 `imu_ready`、`yaw_rad` 和实际直行时间 |
| 闭爪反复放开或多计 | `/detect_node/seg/detections` 的框中心、`gripper.roi.forward_range_m` / `half_width_m` 和同一帧中的爪外物块；仿真看 `events.jsonl` 的 `roi` |
| 看见安全区却不对准 | `/detect_node/active_task` 应为 `field`；`/detect_node/field/results` 的 `valid`/`committed`、整框/半区中心、`measured_edges`、`reason`/`hold_reason`；再查 `drop` 目标点和 `zone_align_*` |
| 首次定位偏航或复访漂移 | 远边两端点是否来自整框/目标半区上沿；`camera.projection` 与 `shared.image` 是否正确；`/mission/status.detail` 看 `half_aligned`、`repeat_half_align`、`half_align_timeout`；复位看 `odom_realigned` 或 `realign_timeout`，以及 `drop.realign_update_yaw` |
| 蓝块没有绕行或触发太晚 | 确认 `active_vision_task` 为 `seg`；核对 `/detect_node/seg/detections` 的蓝块框、相机投影和 `control.blue_avoid`；控制台最近步骤看 `waiting_for_seg`、`avoid_blue_side`、`avoid_blue_pass`、`safe_wait_field` |
| 仿真与实车视觉不一致 | 闭环仿真用编译后的 `mission_params`（`image_width`/`image_height`、`camera_*`、`cargo_center_height_m`）建相机，分割、场地图和 `roi` 诊断共用；现场仍需标定实际相机。 |

实车排查时，在已加载工作区的另一个终端运行以下命令，再按 START。完成一轮后用 Ctrl+C 停止记录。默认话题只记录状态、指令和视觉结果，不录原图。同步拍摄侧面视频，方便核对轮子空转、物块落点和退坡距离。

```bash
ros2 bag record /mission/status /cmd_vel/autonomy /chassis/telemetry \
  /target_tracker_node/target /detect_node/seg/detections \
  /detect_node/active_task /detect_node/field/results
```

抓取前出现 `cargo_servo_timeout` 时，未定位应原地转向，已定位应看到 `cargo_reposition` 并换到堆边下一个巡查点。若发生开爪和退让，先核对此前是否已经进入抓取或 ROI 验收。退坡后丢框时检查 `realign_seek_frame` 期间的自主平移指令是否为零。

没有下位机时，可以在 Jetson 上用虚拟串口把 14 个任务状态跑通（在仓库根目录执行模拟器）：

```bash
python3 tools/protocol/mock_stm32_chassis.py
# 终端会打印从设备路径，例如 /dev/pts/4
ros2 launch omni_system bringup.launch.py profile:=autonomy serial_device:=/dev/pts/4 enable_console:=true
```

然后打开 Web 控制台和 RViz。模拟器按 100 Hz 积分三轮全向里程计，250 ms 无速度指令会锁存看门狗，连续 3 帧 `DISABLE` 解锁；夹爪先回 `MOVING`，约 250 ms 后张开回 `REACHED`、闭合抓物回 `STALLED`。Windows 上没有 pty，用 `python tools/protocol/mock_stm32_chassis.py --self-test` 做内存环回。

## 4. 关键校准项

### 自动搬运的底盘反馈

- `control.command_delay_s` 默认 0.040 s，范围 0～0.15 s。按实车发送指令到下位机开始执行的测量值设置。三轮反馈有效时，`command_seq` 只确认下位机收到的指令序号，无法据此直接计算执行延迟。该参数为导航接近目标时的制动预留时间。
- `control.load_boost_limit` 默认 0.10，范围 0～0.15，设为 0 关闭持物速度补偿。仅在持物导航直行、反馈有效且速度稳定时补偿沿指令方向的速度缺口。接近堵转、明显侧偏、缺少 IMU 或转向打滑时取消补偿。实车先以 0 建立空载和持物基线，再按实测调高。
- 轮速角速度与陀螺仪的偏差只能提示转向滑移。三轮同时沿同一方向空转时，编码器可能仍报告正常行程。要测量这种滑移，需要独立的地面速度或视觉位移观测。


现场调参都在 `robot.yaml`。坐标以场地中心物块堆为原点，`+X` 向前、`+Y` 向左，`yaw_deg` 逆时针为正。四个出发区都要把车头朝向物块堆。

- **底盘平滑与防静摩擦启动**：`chassis.max_jerk_linear_mps3`（默认 `30.0`）与 `chassis.max_jerk_wz_rad_s3`（默认 `90.0`）控制 2D 平移/旋转 S 曲线的加加速度上限；`chassis.min_linear_mps`（默认 `0.06`）与 `chassis.min_wz_rad_s`（默认 `0.25`）用于克服轮地静摩擦死区，`0` 表示关闭且须满足 `min <= max`。零速指令仍保持严格为零。
- **开局直行**用 `control.initial_speed_mps` 和 `control.initial_duration_s`。默认速度为 0.50 m/s，时长填 0 表示启动时用起点到物块堆的距离除以速度。四个区默认都是 1.909 m，约 3.82 s。从发出第一条直行速度开始计时，暂停后继续剩余时间。需要独立标定某一区时，在 `arena.departure_zones.zone_2` 等对应条目下写入同名的速度或时长。正时长直接生效。旧配置中非空的 `transit_waypoints` 需要移除。
- **陀螺仪**只提供相对转角。把车头朝向中心后再启动，核对 `/chassis/telemetry` 的 `imu_ready`，左转时 `yaw_rad` 应增大（跨 ±π 时回绕）。直行时保持出发航向，撞散时累计实测转角，接近一圈时减速。IMU 未就绪时底盘禁止使能，检查上电静止条件、SPI 通信和数据就绪中断。实车分轮参数按[标定流程](../Jetson/tools/chassis_calibration/README.md)生成。标定脚本在底盘失能后等待首帧图像，最长 5 秒，再开始静止采样。
- **首次搜区**用初始朝向加上实测转角，沿最短方向转到己方朝向，上限为 `control.safe_search_wz_rad_s`（1.50 rad/s）。若没看到目标，用 `control.scan_wz_rad_s`（0.45 rad/s）在己方朝向两侧各 `control.safe_search_half_angle_deg`（45°）范围内往复扫描。首次定位前不使用里程计的 x、y。
- **首次定位**：进入己方搜索扇区后，目标半区可见就直接对准该半区，同时转向和靠近。只有整框时先向它靠近。首次朝向误差由整框/目标半区远边两端点经 `camera.projection` 反投影到地面 z=0 后按 `atan2(右x−左x, 左y−右y)` 求出。远边不能反投影或退化时，该帧不参与对准。相机需要能看到远处安全区，且车头正对时远边应在图像中水平。确认帧数由 `drop.zone_align_confirm_frames` 控制；首次对准前不会因超时盲推，丢失半区会重新寻找。确认后用半区停靠点建立场地坐标，后续返程和运送使用里程计。
- **紫框与红蓝内场阈值**：在 [robot_advanced.yaml](../Jetson/src/omni_system/config/robot_advanced.yaml) 的 `vision.field` 调整。紫框为 `purple_hue_range_deg` `[-80, -15]`、`purple_chroma_ratio_min` `0.5`、`purple_L_range` `[8, 96]`；红内场为 `red_hue_range_deg` `[-12, 46]`、`red_chroma_ratio_min` `0.6`、`red_L_min` `15`；蓝内场为 `blue_hue_range_deg` `[-140, -80]`、`blue_chroma_ratio_min` `0.6`、`blue_L_min` `12`。`use_blue_interior` 由出发区和安全区决定，由 `match.safe_zone` / 出发区的 `safe_zone` / launch 的 `safe_zone:=` 同步，通常不要只手改 `robot_advanced.yaml` 的 `use_blue_interior`。两种内场共用 `red_inside_min` `0.15`、`red_cells_min` `4`、`red_outside_max` `0.25`、`red_cell_min` `0.10`，提交门槛为 `min_total_score` `0.45`、`min_purple_score` `0.28`。
- **相机投影**：`camera.projection` 同时用于夹爪物理区匹配、蓝块投影和场地远边偏航，不只是视觉预览。上车后填写实测 `fx, fy, cx, cy`、镜头相对底盘中心的前左上坐标、向下俯角和物块中心高度；图像尺寸应与 `shared.image` 一致，切换分辨率时同步换算内参。先在已知距离核对投影，再调 `control.cargo_target_xy` 和 `control.cargo_align_tol_xy`。闭环仿真也读取同一组编译后的 `mission_params` 建相机，分割、场地图和 `roi` 诊断共用；无参 `--self-test` 保留独立基准。现场仍需标定实际相机。
- **夹取物理区**：闭爪后把检测框中心投影到车体，目标块的前向范围由 `gripper.roi.forward_range_m`（仿真相机标定 8–20 cm）限定，横向视觉半宽由 `half_width_m`（默认 4.5 cm）限定。仿真物理夹取横向只有 ±3.5 cm，而三块夹紧后展示在 ±4 cm，所以识别半宽取 4.5 cm，不能直接用 3.5 cm；夹爪前方的块（例如投影前向约 0.201 m）在物理区外，不应计件。仿真的机械夹位、夹取区和裁判规则是物理真值，不随相机投影配置改变。
- **蓝块避让与到点切帧**：`control.blue_avoid` 中 `enabled` 开关避让，`clearance_m` 是车心到块心的间距（默认 0.25 m，含车体与物块半径），`lookahead_m` 是前视距离（1.20 m），`min_confidence` 是蓝块检测门槛。已校准的运送保持 seg，断流时停车等新帧。在去半区停靠点的直线前方发现阻挡蓝块时，每趟最多绕行一次：先侧移到间距外的横向位置，再沿原方向越过，之后继续用 seg 到停靠点。到停靠点后才切 field，并等待一帧新的场地观测；本趟绕过蓝块时到点必须视觉对准，不能直接盲推。关闭 `enabled` 时该段直接用 field 前往停靠点。
- **安全区视觉目标**：`drop.whole_target_xy` 对准整框 `whole_center`；`drop.left_half_target_xy` / `drop.right_half_target_xy` 用于首次停靠和复访时的偏差修正。对准容差 `drop.zone_align_tol_xy` 按画幅归一化，横向 0.020，纵向 0.012。远处或斜视时可能只看到整框。后续已校准运送到停靠点切 field 后，必须等 `field_seq` 前进一帧再判定：每趟都需要看见目标半区。以反投影到地面的横边判断车头横边是否平行，偏差不超过 `drop.zone_parallel_tol_deg`（默认 2°）且角速度不超过 0.10 rad/s，半区中心也在容差内，连续 2 帧达标才从停靠点接近投放点。复访丢失目标半区但仍看到整框时，依整框回正。对准超时后以不超过 0.16 m/s 后退最多 0.70 s，重新找到半区即可提前结束退让。先核对红蓝内场、黑带和远边，再在实测停靠点标定半区目标。平移误差由相机反投影换算成米，转向引起的图像偏移会被扣除。`control.servo_kp_zone` 现按地面距离调速，配置值为 2.20 /s，合速度上限为 0.30 m/s。沿用旧配置时请重新核对增益。
- **视觉投放与后退**。移除旧配置中的 `drop.blind_push_speed_mps`、`drop.blind_push_duration_s`。按停靠点与实际投放点的前向距离设置 `drop.release_advance_m`（默认 0.25 m），`drop.release_speed_mps` 限制前进速度（默认 0.25 m/s）。在实车上确认从停靠到投放都能观测到目标半区。半区消失时停车，姿态偏斜时停止前进，位置与平行度连续达标才开爪。超过 `drop.zone_align_timeout_s` 仍未到位会带货重新定位，日志为 `release_reacquire`。从停靠 `|x|=0.80` 起，车体中心预计停在 `|x|=1.05`，距坡道唇 `|x|=1.14` 约 0.09 m。现场要同时核对刹停位置和物块落点。后退用 `drop.retreat_speed_mps` 0.25 与 `drop.retreat_duration_s` 1.10，退 0.275 m，会退过停靠点。退坡保持开爪前确认的航向。释放后沿原半区直退，观察 `realign_half` 和 `odom_realigned`。看到同侧半区时直接从半区中心反算车身位置。只见整框时 `realign_whole` 也直接反算车身位置，不横移回中心。无观测时 `realign_seek_frame` 原地等帧。复位默认最多 0.80 s，超时沿用现有校准返程。默认 `drop.realign_update_yaw` 为 false，保留 IMU 航向。开启后同时用视觉更新航向。`realign_timeout` 表示本趟未写回校准。
- **夹爪 ROI**：`gripper.roi.xywh_norm` 是源图像归一化框（x 向右、y 向下，宽高分别除以图像宽高）；默认 `[0.35, 0.66, 0.30, 0.32]` 对应 1920×1080 的 x 672–1248、y 713–1058。绿/黑/橙目标必须同时满足像素框中心在窗口内、且框中心投影落在物理夹区；蓝块和未知类按“中心在窗口内或与窗口交集占自身面积 ≥25%”判定，因此蓝块贴边仍会判失败。`confirm_frames` 是闭爪后采样的新帧数，同一投放侧和补给件数的票数达到 `min_pass_frames` 即可提前通过。误夹后先张开、后退并横移，再按 `gripper.roi_fail_recovery.turn_away_deg` 转开 45°，减少重复夹回同一组物块。`gripper.wait_timeout_s` 为 2.5，每次尝试最多等 2.5 s，失败后补发一次；编译到 `mission_node` 的参数名是 `gripper_wait_timeout_s`。
- **现场调试观察点**：先看控制台的路线、最近步骤和 field 面板，再看 `/mission/status` 的 `state_name`/`detail`、`active_vision_task`、`drop_side`、计数和 `arena_*`。场地定位只认 `/detect_node/field/results` 中 `valid && committed` 的结果：核对整框/左/右中心、远边两端点、`measured_edges`、`edge_states`、`reason`/`hold_reason`。首次定位看仿真 summary 的 `first_search_duration_s`/`first_fix_error_m` 与任务 `half_aligned`；运送观察 `waiting_for_seg`、`avoid_blue_side`/`avoid_blue_pass`、`safe_wait_field`、`waiting_for_field_safe`；复位观察 `odom_realigned`/`realign_timeout`。仿真复盘用 `--log-dir` 生成的 `trajectory.csv`、`events.jsonl`、`summary.json`；`event=roi` 在进入 `CONFIRM_CARGO_ROI` 时记录 `held`（已夹物块 class 列表）和 `loose`（按像素 ROI 抓到的爪外物块，含 `class_id/body_m/image_norm`）；`loose` 只作诊断，计件仍看“像素窗口+物理夹区”双条件。
- **暂停与继续**　普通暂停显示 `IDLE`，保留恢复步骤、ROI 票数和已发出的夹爪回执，阶段计时冻结。禁用底盘时取消未发出的夹爪命令，停止重试。空闲时暂停会取消本次自动启动，再次暂停不覆盖已保存的恢复状态。在 `FAULT_RECOVERY` 中按 PAUSE 会保留故障，满足恢复条件后停在 `IDLE`，需按 START 才会继续。遥控通道不受暂停影响。

## 5. 2027 场地、出发区与地理围栏

赛场 3000×3000 mm，原点在场地中心，墙在 ±1.50 m。官方抽签区 `zone_1` 到 `zone_4` 是四角 300×300 mm 方格，区心相对每面墙内收 150 mm，出发位因此在 ±1.35 m。在 `arena.departure_zones` 中只维护抽签编号，颜色别名与编号共用同一份配置。航向由 `start_xy_m` 指向 `pile_scatter_xy_m` 自动计算，旧版 `start_xy_yaw_deg` 只取前两项。

| 出发区 | 别名 | 起点 (m) | 摆车航向 | 己方停靠点 (m) | 己方朝向 | 回到出发航向后搜区 |
| --- | --- | --- | ---: | --- | ---: | --- |
| `zone_1` | `left_red` | (−1.35, +1.35) | −45° | (−0.80, 0) | 180° | 右转 135° |
| `zone_2` | `right_red` | (−1.35, −1.35) | +45° | (−0.80, 0) | 180° | 左转 135° |
| `zone_3` | `right_blue` | (+1.35, +1.35) | −135° | (+0.80, 0) | 0° | 左转 135° |
| `zone_4` | `left_blue` | (+1.35, −1.35) | +135° | (+0.80, 0) | 0° | 右转 135° |

`match.active_departure_zone` 默认 `left_red`，`match.auto_start` 为 true。抓取前若已转动，实际搜区方向和角度会随当前航向变化。面对己方安全区时，绿、黑投左半区，橙投右半区。

紫色安全区是 660×360 mm 的框（`vision.field_w_m` 0.66、`vision.field_h_m` 0.36）。沿纵轴，坡道唇在 ±1.14 m，内侧地面从 ±1.17 m 到 ±1.47 m，唇到墙 ±1.50 m 的深度是 360 mm。接近停靠在 ±0.80 m，位于开阔地面、坡道外侧。己方投放仍走这条停靠，再按第 4 节视觉投放；不要把停靠点设到坡道上。

对方安全区地理围栏由 `clampArenaGoal` 加在导航目标上。目标先被夹进 `arena.arena_half_extent_m`（1.35 m）的正方形。`arena.avoid_opponent_safe_zone` 为 true 时再挡对方安全区：己方停靠 x 为负（红）时，不把目标放进 `x>0.85` 且 `|y|<0.50`；己方停靠 x 为正（蓝）时，不把目标放进 `x<-0.85` 且 `|y|<0.50`。0.85 与 0.50 是状态机常数，不是 yaml 键。己方仍停在 ±0.80 m，再根据半区视觉接近投放点。

物块堆在 `arena.pile_scatter_xy_m` `[0.00, 0.00]`，`arena.center_search_standoff_m` 为 0.28。撞散默认开启：`scatter.enabled` true，`scatter.spin_angle_deg` 360，`scatter.spin_wz_rad_s` 2.00，`scatter.spin_vx_mps` 0，`scatter.timeout_s` 5。

## 6. 连续运行与配置迁移

通过启动检查后，自动模式持续搬运，可用 PAUSE 暂停、START 继续。找不到可夹块时继续巡查。累计投放只做统计。`match.max_targets_per_trip` 默认是单爪绿黑容量 3 件，首抓默认只夹一块绿。后续绿黑可同夹，橙色必须单独夹。闭爪后必须验收。

从旧配置升级时同步更新接口、跟踪、控制和系统包并重新构建。删除 `match` 或 `mission` 中的 `max_supply_count`、`max_total_deliveries`、`match_duration_s`，删除 `gripper.roi.enabled`。用 `control.servo_kp_cargo` 替换旧的 `servo_kp_cargo_x` 和 `servo_kp_cargo_y`。旧键会触发配置错误，防止把有时限的任务无提示地切成持续运行。原 `blue_min_distance_ratio` 和锁定切换裕量已停用。

实车先标定画幅、内外参、夹口和进爪行程。选块器用这些量预测夹入的物块组合、接近路线和蓝块入窗风险。物块伺服按车体系距离控制，`control.servo_kp_cargo` 默认 1.80 /s，合速度上限 0.35 m/s。横差大时先侧移，接近时结合底盘同向速度和延迟收速。现场可用 `cargo_servo_timeout`、`roi_passed` 和误夹原因判断偏差出现在接近阶段还是闭爪之后。

## 7. 配置加载与 mission_node 参数

配置路径是 `Jetson/src/omni_system/config/robot.yaml`。`omni_system.config_loader` 依赖 PyYAML（Ubuntu 包 `python3-yaml`），统一用 `yaml.safe_load` 解析。仓库配置约定不写空列表，编译阶段也会拒绝展开后的空列表。`schema.json` 强制校验 `match.safe_zone` 与 `arena.safe_zones.{red,blue}.safe_zone_standoff_xy_yaw_deg` 等必填项；`compile_node_params` 额外校验串口波特率白名单（`115200` / `230400` / `460800` / `921600` / `1000000` / `2000000`）、正数几何尺寸/循环频率/超时、`min_linear_mps <= max_linear_mps`、`min_wz_rad_s <= max_wz_rad_s`，并在 `mission_node` 端校验 `gripper.cmd_timeout_ms` 位于 `[0, 65535]`。

编译进 `mission_node` 的 ROS 参数名（不是 yaml 里的点分路径）包括：`max_targets_per_trip`、`operator_clear_required`、`arena_half_extent_m`、`avoid_opponent_safe_zone`、`gripper_wait_timeout_s`。对应的 yaml 键是 `match.max_targets_per_trip`、`match.operator_clear_required`、`arena.arena_half_extent_m`、`arena.avoid_opponent_safe_zone`、`gripper.wait_timeout_s`。

相机/ROI/蓝块参数由 loader 一起编译：`image_width`/`image_height` 来自 `shared.image`；`camera_fx_px`、`camera_fy_px`、`camera_cx_px`、`camera_cy_px`、`camera_x_m`、`camera_y_m`、`camera_z_m`、`camera_pitch_rad`、`cargo_center_height_m` 来自 `camera.projection`；`gripper_roi_x_min_m`/`gripper_roi_x_max_m`/`gripper_roi_half_width_m` 来自 `gripper.roi.forward_range_m`/`half_width_m`；`blue_avoid_enabled`/`blue_avoid_clearance_m`/`blue_avoid_lookahead_m`/`blue_avoid_min_confidence` 来自 `control.blue_avoid`。

## 8. WSL2 与 Jetson 闭环

Jetson 实车按第 3 节启动。WSL2 Ubuntu 24.04 或 Linux 上可在仓库根目录与 `Jetson/` 下使用 ROS 2 Jazzy 单独验证闭环，无需相机、TensorRT 和实体底盘。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths Jetson/src --build-base Jetson/build --install-base Jetson/install --packages-up-to omni_control omni_perception omni_system --cmake-args -DOMNI_ENABLE_VISION=OFF
source Jetson/install/setup.bash
# 默认：裁判通过后提前结束
python3 tools/sim/ros2_sim_harness.py --ros2-closed-loop --zone 2 --safe-zone auto \
  --install-prefix "$PWD/Jetson/install" --log-dir /tmp/omni-zone2
# 自动搬运压力测试，保留原打滑模型，叠加 40 ms 指令延迟、50 ms 一阶响应、夹持时 10% 平移衰减
python3 tools/sim/ros2_sim_harness.py --ros2-closed-loop --chassis-stress --zone 1 \
  --install-prefix "$PWD/Jetson/install" --log-dir /tmp/omni-zone1-stress
# 连续观察 210 秒，到时仅结束仿真并评分
python3 tools/sim/ros2_sim_harness.py --ros2-closed-loop --zone 2 --safe-zone blue --duration-s 210 \
  --install-prefix "$PWD/Jetson/install" --log-dir /tmp/omni-zone2-blue
# Gazebo Harmonic，带窗口运行时在 --gazebo 后加 --gui
python3 tools/sim/ros2_sim_harness.py --gazebo --zone 2 --safe-zone auto \
  --install-prefix "$PWD/Jetson/install" --log-dir /tmp/omni-gz-zone2
```

Gazebo 模式需要 Jazzy 环境中的 `gz sim`、`gz.transport13` 和 `gz.msgs10`。默认无头，`--gui` 需要可用的图形桌面或 WSLg。脚本在独立分区启动场地，等车体位姿和速度通道就绪后启动比赛，结束时关闭本次 Gazebo。比赛使用墙钟计时，运行期间请保持 Gazebo 实时播放。日志目录另存 `rescue_field.sdf` 和 `gz_sim.log`。单独打开 SDF 只能看初始场地，完整任务请用上面的命令。

`summary.json` 中 `motion_backend=gazebo` 表示车体速度由 Gazebo 的 VelocityControl 执行。相机投影和裁判使用 Gazebo 回传的世界位姿，串口模拟器独立计算原始里程计。GUI 同步显示夹持和地面物块。撞散、夹取、释放仍由 Python 规则计算，未模拟轮地接触、夹爪受力或真实图像识别。默认 `--ros2-closed-loop` 继续使用本地积分和打滑模型，无需安装 Gazebo。

要检查轮地接触、夹爪碰撞和虚拟相机，可在上述 ROS 环境中单独构建仿真视觉程序。需要 Gazebo Transport 13、OpenCV 和 ONNX Runtime 的 C++ 开发文件。将 `ORT_ROOT` 指向含 `include/` 和 `lib/` 的目录，`MODEL` 指向已有的静态输入 YOLO26-seg 模型，首个输出形状为 `[1,300,38]`。

```bash
cmake -S tools/sim/gazebo_vision -B Jetson/build/gazebo_vision \
  -DORT_ROOT="$ORT_ROOT" -DCMAKE_BUILD_TYPE=Release
cmake --build Jetson/build/gazebo_vision -j4
python3 tools/sim/ros2_sim_harness.py --onnx "$MODEL" --zone 1 --safe-zone red \
  --duration-s 210 --install-prefix "$PWD/Jetson/install" --log-dir /tmp/omni-gz-physical
```

`--onnx` 启用 `gazebo_wheels`，三轮由独立关节驱动，轴向低摩擦近似全向轮滚子。夹爪和物块由接触力推动，航向来自仿真 IMU。相机图像经 CPU 推理，复用实车后处理和场地识别。查 `camera.csv` 和每十帧保存的图像可对照 `events.jsonl` 中的目标切换。裁判按开爪时的物块位置计分。

车体质量、摩擦和夹爪力为估值。仿真单独缩放相机分辨率和内参，设相机前偏 0.115 m、夹口中心 0.217 m，不写回实车配置。计时仍用墙钟，`gazebo_real_time_factor` 偏低时，定时直行和退坡会在物理世界中少走一段。应先核对仿真时间和投放坐标，再用实车实测行程标定。

基础闭环启动伪串口和三个 C++ 节点（`chassis_node`、融合 `target_tracker_node`、`mission_node`）及仿真环境节点。`--zone` 接受 `1`–`4`、`zone_1`–`zone_4` 或颜色别名，省略时用 `robot.yaml` 的 `match.active_departure_zone`；`--safe-zone` 接受 `auto`/`red`/`blue`，省略时用 yaml，`auto` 跟随出发区。换 `--safe-zone` 会同步停靠位、搜区方向、对方围栏、`detect_node` 内场颜色和控制台，但不改起点和直行时长；对侧组合用于单独调试。`--preview` 只打印生效路线，不启动节点。

默认仿真在满足裁判条件时提前结束，限时 85 秒。需要正确投放至少 `--min-deliveries` 指定的件数（默认 3 件）、双方计数一致、已进入后续阶段、完成投放后视觉校准和同侧复访且无违规。`--duration-s` 指定连续观察时长，与 `--timeout-s` 互斥。两者仅控制测试进程。加 `--continuous-feed` 可以在积分仿真里持续补充绿黑物块，详见[工具说明](../tools/README.md)。每个出发区使用独立的 `--log-dir`。相对路径按运行命令时的当前目录解析。

传入 `--log-dir` 时生成 `trajectory.csv`、`events.jsonl`、`summary.json`。`trajectory.csv` 记录仿真真值、航向和速度，首次定位前场地里程计列留空；`events.jsonl` 记录 `event=state`（状态转换与投放坐标）、`release`、`roi` 和 `blocks`。`blocks` 在物块位置变化时记录场地坐标（米）、类别和夹爪内物块，供离线回放。`roi` 在进入 `CONFIRM_CARGO_ROI` 时记录一次：`held` 是已夹物块 class 列表，`loose` 是按 `roi_x/y/w/h` 像素窗口列出的爪外物块（每项含 `class_id`、`body_m`、`image_norm`）；`loose` 只用于核对画面，计件以“像素窗口+物理夹区”双条件为准。`summary.json` 可对照首次搜区用时、首次定位误差、总路程、裁判 `deliveries` 与任务 `mission_deliveries`、`last_state`/`last_detail`/`elapsed_s`、投放后视觉校准和同侧复访标记；第一条违规附带 `elapsed_s`、`state`、`detail` 和 `robot_pose`，便于按轨迹回放定位。投放组合按整爪判罚，误夹开爪释放不计投放。

闭环仿真用编译后的 `mission_params` 中的 `image_width`/`image_height`、`camera_*` 和 `cargo_center_height_m` 构造同一个相机，供分割、场地观测与 `roi` 诊断共用；改 `camera.projection` 或 `shared.image` 后模拟画面会同步变化。无参 `--self-test` 仍使用独立基准；仿真机械夹位、夹取区和裁判规则不随视觉配置改变。现场仍需标定实际相机。

`Jetson/src/` 里的包是 `omni_interfaces`、`omni_perception`、`omni_control`、`omni_system`、`omni_recorder`。Launch 文件只有 `Jetson/src/omni_system/launch/bringup.launch.py`。

无下位机时的闭环只在 Linux 上成立（WSL2 或 Jetson）：先跑 `tools/protocol/mock_stm32_chassis.py`，把它打印的 pty 从设备填进 `serial_device`。这个脚本只模拟底盘，验证视觉闭环需要真实视觉输入或上面的场地仿真。Windows 没有 pty，不能做这套串口闭环。

主机配置测试在仓库根目录执行：

```bash
python Jetson/src/omni_system/test/test_system_config.py
```

期望最后一行是 `test_system_config PASSED`。
