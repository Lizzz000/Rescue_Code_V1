# Jetson 上位机架构与排障索引

本页以仓库中的 `Jetson/` 为起点。现场先看第 3 节预检，再按第 6 节定位故障。
消息和服务定义在 `src/omni_interfaces/`，底盘串口遵循仓库根目录的 v2 协议。
比赛入口为 `ros2 launch omni_system bringup.launch.py`。各档案的角色组合由 `profiles.py` 决定。

## 1. 四层架构与数据流

```mermaid
flowchart TD
  subgraph L1["配置与生命周期"]
    CONFIG["robot.yaml / robot_advanced.yaml / override"] --> LAUNCH["bringup.launch.py"]
    LAUNCH --> LM["lifecycle_manager_node"]
  end
  subgraph L2["感知与目标选择"]
    CAM["相机"] --> DET["DetectNode"]
    DET -->|分割检测| TRK["TargetTrackerNode"]
  end
  subgraph L3["任务与运动决策"]
    TRK -->|目标| MIS["MissionNode"]
    DET -->|场地观测与原始检测| MIS
    MIS -->|视觉任务切换| DET
    MIS -->|任务状态| TRK
  end
  subgraph L4["底盘与执行器"]
    MIS -->|速度与夹爪请求| DRV["ChassisNode"]
    DRV -->|串口 v2| MCU["STM32"]
    MCU -->|遥测与回执| DRV
    DRV -->|位姿与故障| MIS
  end
  LM -.-> DRV
  LM -.-> DET
  LM -.-> TRK
  LM -.-> MIS
  DET -.->|预览| WEB["system_console_node"]
  WEB -.->|遥控| DRV
  DRV -.->|轮速与 IMU| CAL["底盘标定"]
  DET -.->|原图| CAL
  CAM -.-> REC["独立录像"]
```

- 配置层合并参数、选择角色和装配 URDF。生命周期管理器只管理本次启用的核心节点。
- 感知层一次只运行当前视觉任务。分割阶段识别类别，场地阶段测量整区和左右半区。
- 任务层按 20 ms 周期消费最新有效观测。抓取前用跟踪目标伺服，闭爪后用原始检测验收。
- 执行层裁决速度来源、处理串口超时和夹爪回执。急停优先于遥控和自主指令。
- 控制台按需启动。录像独立使用相机，先确认采集设备的占用情况。

## 2. 功能包与目录导航

| 功能包 | 角色 | 节点 | 入口 |
| --- | --- | --- | --- |
| `omni_control` | driver | `chassis_node` | `src/driver/chassis_node.cpp` |
| `omni_perception` | vision | `detect_node` | `vision/node/detect_node.cpp` |
| `omni_perception` | tracker | `target_tracker_node` | `tracking/node/target_tracker_node.cpp` |
| `omni_control` | mission | `mission_node` | `src/mission/node/mission_node.cpp` |
| `omni_system` | console | `system_console_node` | `omni_system/console_node.py` |
| `omni_system` | 生命周期管理 | `lifecycle_manager_node` | `omni_system/lifecycle_manager.py` |
| `omni_interfaces` | 接口 | 无独立节点 | `msg/`、`srv/`、`common/` |
| `omni_recorder` | 独立录像 | 无生命周期节点 | `src/app/` |

表中路径相对于各包根目录。C++ 核心和 ROS 入口分开，宿主机测试可直接链接核心。

| 目录 | 职责 |
| --- | --- |
| `omni_control/src/driver/transport/` | POSIX 串口读写与设备错误 |
| `omni_control/src/driver/control/` | 速度仲裁、矢量限幅、加速度与加加速度约束 |
| `omni_control/src/driver/chassis_session.cpp` | 连接、遥测、看门狗、夹爪重试与回执 |
| `omni_control/src/mission/node/` | 参数加载、消息准入、周期调度、异步服务 |
| `omni_control/src/mission/fsm/` | 开局、抓取、运送、投放、回程与故障恢复 |
| `omni_control/include/omni_control/mission/field/` | 地面投影、平行判定、二维里程计标定 |
| `omni_control/include/omni_control/mission/rules/` | 装载规则与多帧 ROI 验收 |
| `omni_control/include/omni_control/mission/vision/` | 观测窗口与蓝块避障 |

速度只经底盘仲裁下发。任务核心只产生意图，串口帧由底盘会话维护。
夹爪服务返回请求号，完成状态取自匹配该号的遥测。

| 目录 | 职责 |
| --- | --- |
| `vision/camera/` | 设备参数、自动 GStreamer 管线、NVMM 和 I420 转色 |
| `vision/runtime/` | 采集、串行推理、结果发布、最新帧邮箱和阶段隔离 |
| `vision/node/` | 生命周期、配置、推理后端装配、ROS 消息与图传 |
| `vision/yolo/` | TensorRT 推理、候选解码、NMS 与掩膜 |
| `vision/field/` | 颜色、候选搜索、跟踪历史、鸟瞰输出和分区 |
| `vision/field/opencv/` | 外沿、内沿、黑带、可见半区和评分 |
| `vision/field/cuda/` | Lab 掩膜与形态学计算 |
| `tracking/node/` | 消息转换、任务切换、超时清空输出 |
| `tracking/` | 分类别跟踪和抓取目标选择 |
| `tracking/third_party/ocsort/` | OC-SORT 与本地补丁说明 |

原始帧和推理结果携带阶段代次及相机会话。切换任务或重连后，旧帧不得进入新阶段。
场地跟踪只决定搜索范围和跳变确认。发布的四边形与中线都需要当前帧证据。
蓝块首次出现即可参与路径检查。跟踪确认帧数只影响轨迹准入。

## 3. 三层配置与出发区

优先级从高到低为 `launch > override > robot.yaml > robot_advanced.yaml`。

| 层 | 位置 | 适用场景 |
| --- | --- | --- |
| A | `robot.yaml` 的 `match`、可选覆盖文件、启动参数 | 切换场次、出发区、阵营与自动启动 |
| B | `robot.yaml` 主体 | 车体尺寸、串口、相机、投放、场地与控制标定 |
| C | `robot_advanced.yaml` | 色域、形态学、跟踪、生命周期超时、话题与调试参数 |

配置位于 `src/omni_system/config/`。复制 `local_override.example.yaml` 后只填写需要覆盖的键。
覆盖文件通过 `override:=` 指定。映射递归合并，列表整体替换。
`config_validators.py` 检查未知键、必填项、值类型与范围。
`zone_compiler.py` 生成 `ZoneSelection`，`node_compilers.py` 将其编译为节点参数。
`config_loader.py` 负责装配流程，`config_preview.py` 生成预检与仿真摘要。

原点在物块堆中心。+X 朝蓝区，+Y 朝图上方，航向相对 +X 逆时针为正。

```text
                        +Y
           zone_1        ↑        zone_3
        (-1.35,+1.35)    │     (+1.35,+1.35)
                         │
  红区 ← 停靠 -0.80 ──── 堆心 ──── 停靠 +0.80 → 蓝区  +X
                         │
           zone_2        │        zone_4
        (-1.35,-1.35)    │     (+1.35,-1.35)
```

| 编号 | 别名 | 起点 (m) | 默认航向 | 安全区 |
| --- | --- | --- | --- | --- |
| zone_1 | left_red | (-1.35, +1.35) | -45° | red |
| zone_2 | right_red | (-1.35, -1.35) | +45° | red |
| zone_3 | right_blue | (+1.35, +1.35) | -135° | blue |
| zone_4 | left_blue | (+1.35, -1.35) | +135° | blue |

`safe_zone:=auto` 按出发区配置选阵营。手动覆盖会同步停靠位置、航向和内场颜色，并在预检中提示。
默认直行速度为 0.50 m/s。时长为 0 时按到堆心的距离换算，单区覆盖优先。
半区偏移沿车体横向，左侧 +0.155 m，右侧 -0.155 m。红区车头朝 -X，蓝区车头朝 +X。

```bash
ros2 launch omni_system bringup.launch.py preview:=true departure_zone:=zone_1
ros2 launch omni_system bringup.launch.py preview:=true departure_zone:=right_blue override:=/path/to/local_override.yaml
ros2 launch omni_system bringup.launch.py profile:=autonomy departure_zone:=zone_1 safe_zone:=auto use_composable:=true
ros2 launch omni_system bringup.launch.py profile:=calibration
```

预检只打印编译后的配置。核对起点、行驶距离、停靠航向、对方禁区、串口和模型。
默认 `auto_start` 为 true。联调时可传 `auto_start:=false`，再通过任务服务启动。
`autonomy` 默认关闭控制台，联调加 `enable_console:=true`。遥控档案默认开启控制台。
`observe` 只启用检测与跟踪。标定只使用底盘和相机，分割引擎和任务机不参与。

## 4. ROS 2 接口与生命周期

以下为默认名称。感知帧采用 SensorDataQoS，任务状态和视觉任务采用可靠、瞬态本地持久化。
`~` 表示节点私有名称。组合容器内按 DDS 与进程内订阅计数的较大值判定发布需求。

| 话题 | 发布者 → 消费者 | QoS | 频率 |
| --- | --- | --- | --- |
| `/detect_node/seg/detections` | 检测 → 跟踪、任务 | SensorData，深度 1 | 分割帧，默认上限 100 Hz |
| `/detect_node/field/results` | 检测 → 任务 | SensorData，深度 1 | 场地帧，默认上限 100 Hz |
| `/detect_node/active_task` | 检测 → 跟踪、任务 | 瞬态本地，深度 1 | 切换时发布及定时刷新 |
| `/detect_node/status` | 检测 → 监控 | SensorData | 1 Hz 及启停时 |
| `/detect_node/preview` | 检测 → 控制台 | SensorData，深度 1 | 有订阅时最高 30 Hz |
| `/detect_node/calibration_gray` | 检测 → 底盘标定 | SensorData，深度 1 | 标定按需发布半宽半高 mono8，上限 30 Hz |
| `/detect_node/image_raw` | 检测 → 调试或旧版标定工具 | SensorData，深度 1 | 原尺寸 BGR8，默认关闭，标定上限 30 Hz |
| `/detect_node/image_processed`、`/detect_node/seg/masks` | 检测 → 调试工具 | SensorData，深度 1 | 按帧，默认关闭 |
| `/target_tracker_node/seg/tracks` | 跟踪 → 调试工具 | SensorData，深度 1 | 分割帧与清空事件 |
| `/target_tracker_node/target` | 跟踪 → 任务 | SensorData，深度 1 | 分割帧与清空事件 |
| `/mission/status` | 任务 → 跟踪、控制台 | 瞬态本地，深度 10 | 状态变化或每 50 ms |
| `/cmd_vel/autonomy` | 任务 → 底盘 | 可靠，深度 1 | 运动时 50 Hz，停机发零速 |
| `/cmd_vel/teleop` | 控制台 → 底盘 | 可靠，深度 10 | 遥控租约有效时 |
| `/chassis/telemetry` | 底盘 → 任务、控制台、标定 | 可靠，深度 20 | 遥测更新及状态变更 |
| `/odom`、`/joint_states`、`/imu/chassis` | 底盘 → 定位、模型、标定 | 可靠，深度 20/20/50 | 随有效遥测 |
| `/system/lifecycle_status` | 管理器 → 控制台 | 瞬态本地，深度 1 | 1 Hz 及控制操作后 |

`DetectorStatus.failure_message` 保存首次工作线程错误。发生故障后两项 active 标志为 false。
检测节点停止工作线程后继续按 1 Hz 上报错误，便于后来加入的监控订阅者定位故障。
`VisionTaskState.epoch` 标识视觉会话。任务切换、相机重连或分割推理异常导致会话更新时，跟踪和任务机清除旧观测，等新会话的有效帧。合法空检测仍代表本帧未发现物体。分割失败不会发布空检测。

| 服务 | 提供者 | 用途 |
| --- | --- | --- |
| `/detect_node/set_field` | 检测 | SetBool，true 为 field，false 为 seg |
| `/mission/control` | 任务 | 启动、暂停、复位、清故障 |
| `/chassis/set_drive_mode` | 底盘 | 人工模式切换与急停 |
| `/chassis/request_mission_mode` | 底盘 | 任务申请模式，受人工接管与急停约束 |
| `/chassis/gripper_command` | 底盘 | 开闭爪并返回请求号 |
| `/chassis/clear_watchdog` | 底盘 | 请求看门狗解锁，等待遥测确认 |
| `/chassis/clear_estop` | 底盘 | 清除急停后回到禁用模式 |
| `/system/lifecycle_command` | 管理器 | 管理本次启用的节点 |
| `/<节点>/get_state`、`/<节点>/change_state` | 四个核心节点 | 状态查询与转换 |

## 5. 代码与命名

文件名、普通变量与命名空间使用 snake_case。类名用 PascalCase，成员函数沿用现有 lowerCamelCase。
私有成员使用尾下划线，公开参数结构体字段使用普通字段名。ROS 消息转换文件以 `_ros_convert` 结尾。

| 命名空间 | 边界 |
| --- | --- |
| `omni_control` | 底盘与任务 ROS 节点 |
| `omni_control_driver` | 底盘会话和控制 |
| `omni_control_mission` | 状态机、任务桥接与规则 |
| `omni_control_mission::field_geometry` | 任务侧场地几何 |
| `omni_perception` | 检测与跟踪 ROS 节点 |
| `vision_camera`、`vision_field::detail` | 采集与场地算法 |
| `rescue`、`rescue::qos` | 公共投影、配置与 ROS 工具 |

| 后缀 | 单位 | 示例 |
| --- | --- | --- |
| `_m`、`_mps`、`_mps2`、`_mps3` | 米、速度、加速度、加加速度 | `max_linear_mps` |
| `_deg`、`_rad`、`_rad_s` | 度、弧度、弧度每秒 | `zone_parallel_tol_rad` |
| `_s`、`_ms`、`_ns` | 秒、毫秒、纳秒 | `gripper_wait_timeout_s` |
| `_px`、`_px_per_m` | 像素、每米像素 | `bev_px_per_m` |
| `_norm`、`_frac` | 归一化坐标、比例 | `cargo_lateral_gate_norm` |

### 四节点启停顺序

1. 配置和激活按底盘 → 检测 → 跟踪 → 任务执行。失败时回滚已启动的节点。
2. `on_configure` 读取并校验参数，创建资源与接口。配置错误在这里报告。
3. `on_activate` 先激活生命周期发布器，再启动工作线程或定时器。
4. 关停按任务 → 跟踪 → 检测 → 底盘执行。先停止工作，再上报终态，最后清理资源。
5. 析构路径负责停车及资源回收。ROS 上下文失效时跳过发布。底盘仍执行串口安全停机。

## 6. 按故障现象定位

| 现象 | 先看什么 | 文件与函数 |
| --- | --- | --- |
| 车不动 | 模式、速度来源、遥控租约、IMU 就绪 | `driver/chassis_session.cpp` 的 `step`，`driver/control/velocity_arbiter.cpp` 的 `sample` |
| 串口断联 | 设备、波特率、遥测时间戳 | `driver/transport/posix_serial_port.cpp`，`chassis_session.cpp` 的 `closePortOnError` |
| 看门狗持续锁存 | 解锁帧及后续遥测，锁存期间应为 Disable | `chassis_session.cpp` 的 `requestClearWatchdog` 与 `step` |
| 出发走偏或阵营反 | 预检起点、朝向、内场颜色 | `zone_compiler.py` 的 `resolve_zone`，`startup_steps.cpp` 的 `prepareStart` |
| 里程计重启后重复复位 | STM32 时间戳与位姿跳变 | `odom_reset_monitor.hpp` 的 `observe`，`mission_fsm.cpp` 的 `step` |
| 夹爪等待超时 | 请求号、ACK、急停和人工覆盖 | `gripper_bridge.hpp` 的 `apply`，`chassis_session.cpp` 的 `serviceGripper` |
| 夹不到或错抓 | 目标中心、夹口投影、闭爪后多帧验收 | `cargo_steps.cpp` 的 `graspCargo`、`confirmCargo`，`roi_verifier.hpp` |
| 蓝块误拦或漏拦 | 首帧置信度、接近轨迹、前伸长度 | `target_selector.cpp` 的 `blockedByBlue`，`blue_avoidance.hpp` 的 `planBlueDetour` |
| 有框无目标 | 视觉阶段、跟踪超时、类别和装载规则 | `target_tracker_node.cpp` 的 `detectionsCallback`，`target_selector.cpp` 的 `pickupCost` |
| 找不到安全区 | 内场颜色、紫框评分、内沿实测边数 | `field_search.cpp` 的 `searchRegion`，`opencv/score.cpp` 的 `rejectCandidate` |
| 外框跳变 | 旧角点、保持预算、假整框撤销 | `field_tracking.cpp` 的 `updateTracking`、`commitCandidate` |
| 中线偏移或分区缺失 | 鸟瞰黑带、远墙投影与半区证据 | `split_measure.cpp` 的 `measureSplit`，`split_far_wall.cpp` 的 `confirmedOnFarWall`，`field.cpp` 的 `recognizeRegions` |
| 坡前对不准 | 平行误差、半区中心、近墙裁切 | `delivery_steps.cpp` 的 `alignSafeHalf`，`halves.cpp` 的 `clippedGroundEdge` |
| 退坡提前关爪 | 车体沿安全区法向退出停靠点的距离 | `delivery_steps.cpp` 的 `releaseAndRetreat`、`returnToCenter` |
| 检测停更 | `failure_message`、相机重连和推理后端 | `detect_runtime.cpp`、`worker_group.hpp`、`detect_node.cpp` 的 `on_activate` |
| 参数错误 | YAML 完整键名、覆盖优先级、节点范围 | `config_validators.py`、`node_compilers.py`、`mission_params.cpp`、`detect_params.cpp` |
| 节点起不来或关停慢 | 生命周期转换、服务可达性、退出码 | `lifecycle_manager.py` 的 `bring_up`、`bring_down`、`shutdown_managed` |

投放后 1.10 s 计时后退只负责离开墙面。正常返程和故障恢复都要沿停靠航向反向退出至少 0.25 m 才关爪。
红区阈值为 x ≤ -0.55 m，蓝区为 x ≥ +0.55 m。左右半区的横向偏移不参与这个距离。

## 7. 回归与板端验收

### 宿主机

在仓库根目录运行。Windows 使用 MSYS2 UCRT64 编译器与 OpenCV，Eigen3 路径应包含 `Eigen/`。

```powershell
$env:NO_PROXY='127.0.0.1,localhost'
$env:HTTP_PROXY=''
$env:HTTPS_PROXY=''
$env:EIGEN3_INCLUDE_DIR='D:/path/to/eigen3'
python tools/protocol/serial_codec_cli.py self-test
python tools/run_host_tests.py
```

完整门禁应出现 `ALL Rescue_omni HOST TESTS PASSED.`，同时确认 OC-SORT 和视觉组实际运行。
任务测试在 `omni_control/test/host/` 分为 cargo、delivery、fault_pause 三组。
场地测试在 `omni_perception/test/field/`，涵盖合成矩阵、序列、现场回放和单项几何。

### Jetson 编译与冒烟

从 `Jetson/` 执行。先准备 ROS 2 Jazzy、OpenCV、GStreamer、CUDA、TensorRT 和对应板端引擎。
将分割引擎放在 `models/seg.fp16.trt`，模型生成入口见 [模型说明](models/README.md)。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DOMNI_ENABLE_VISION=ON
source install/setup.bash
colcon test --packages-select omni_control omni_perception
colcon test-result --verbose
ros2 launch omni_system bringup.launch.py preview:=true departure_zone:=zone_1
ros2 launch omni_system bringup.launch.py profile:=calibration preview:=true
ros2 launch omni_system bringup.launch.py profile:=autonomy use_composable:=true auto_start:=false
```

- 检查五个包的构建结果和 `DetectorStatus` 消息更新。确认 `test_field_cuda` 与 `test_nvmm_runtime` 已执行。
- 校验标定横幅和比赛预检中的模型绝对路径。按需用 `ros2 topic echo /detect_node/status` 观察故障状态。
- 组合模式下分别切换到 seg 和 field，检查同容器订阅者能接收检测结果与场地观测。
- 激活后按 Ctrl+C，检查四个节点退出时无 SIGABRT，生命周期管理器在 5 秒内自行退出。
- 实车确认急停、锁存解锁、遥测恢复、左右半区投放与回程关爪。仿真不能验证实际执行器反馈。
