# Rescue_omni 系统架构

## 1. 硬件与软件边界

- **Jetson 端（`Jetson/`）**：负责 GStreamer NVMM 零拷贝采集、TensorRT YOLO Seg、CUDA/OpenCV Lab 场地几何识别、OC-SORT 跟踪选择、12 状态全向自主搬运状态机、3-DOF 矢量限幅速度仲裁及 Web 控制台（支持 `use_composable:=true` 单进程零拷贝容器）。
- **STM32 端（`STM32/`）**：纯底盘执行器 + 传感器网关——解析 `0x01`/`0x02` 指令、三轮 120° 全向运动学闭环、夹爪执行、250 ms 看门狗保护，以及 100 Hz 上报 `0x10` 遥测与 `0x11` 夹爪回执。

## 2. ROS 2 节点与数据流

```mermaid
flowchart LR
  CAM["USB Camera (GStreamer NVMM)"] --> VIS["omni_vision (DetectNode)"]
  VIS -->|"/detect_node/seg/detections"| TRK["omni_tracking (TrackNode -> SelectNode)"]
  VIS -->|"/detect_node/field/results"| MIS["omni_mission (12-State FSM)"]
  TRK -->|"/select_node/target"| MIS
  MIS -->|"/cmd_vel/servo & /cmd_vel/nav"| DRV["omni_driver (3-DOF VelocityArbiter)"]
  CON["omni_console (Web Teleop + MJPEG)"] -->|"/cmd_vel/teleop (lease only)"| DRV
  DRV <-->|"USB-to-Serial v2 921600bps"| STM["STM32 Pure Actuator"]
  DRV -->|"/chassis/telemetry"| MIS
  DRV -->|"/chassis/telemetry"| CON
```

## 3. 12 状态全向任务状态机（`OmniMissionStateMachine`）

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> STARTUP_PREP: auto_start / CMD_START
  STARTUP_PREP --> ALIGN_HOME_ZONE: Gripper Opened
  ALIGN_HOME_ZONE --> TURN_TO_ARENA: Whole Zone Aligned
  TURN_TO_ARENA --> SEARCH_AND_SERVO_CARGO: Turn 180 Done
  SEARCH_AND_SERVO_CARGO --> GRASP_CARGO: Cargo Aligned
  GRASP_CARGO --> HOLONOMIC_RETURN_HOME: REACHED or STALLED
  GRASP_CARGO --> SEARCH_AND_SERVO_CARGO: TIMEOUT / REJECTED (Retreat)
  HOLONOMIC_RETURN_HOME --> STRAFE_AND_ALIGN_DROP: Home Reached
  STRAFE_AND_ALIGN_DROP --> PUSH_RELEASE_RETREAT: Strafe Done
  PUSH_RELEASE_RETREAT --> RELOCALIZE_HOME: Next Trip
  PUSH_RELEASE_RETREAT --> MISSION_COMPLETE: All Trips Done
  RELOCALIZE_HOME --> TURN_TO_ARENA: Drift Cleared
  HOLONOMIC_RETURN_HOME --> FAULT_RECOVERY: Watchdog / MotorFault
  FAULT_RECOVERY --> HOLONOMIC_RETURN_HOME: Recovered (holding_cargo)
  FAULT_RECOVERY --> SEARCH_AND_SERVO_CARGO: Recovered (empty)
```
