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

## 3. 15 状态全向任务状态机（`OmniMissionStateMachine`）

场地坐标以中心物块堆为原点。开局用 `OdometryCalibrator` 把 STM32 原始里程计锚到所选出发区。夹爪闭合后，`MissionNode` 订阅 `/detect_node/seg/detections`，只对进入 `CONFIRM_CARGO_ROI` 之后的新帧做 `RoiVerifier::verifyGripperRoi` 计票。

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> STARTUP_PREP: auto_start / CMD_START
  STARTUP_PREP --> TRANSIT_TO_PILE: cruise gripper ready
  STARTUP_PREP --> FAULT_RECOVERY: gripper failed twice
  TRANSIT_TO_PILE --> SCATTER_PILE: at pile and scatter enabled
  TRANSIT_TO_PILE --> SEARCH_AND_SERVO_CARGO: at pile
  SCATTER_PILE --> SEARCH_AND_SERVO_CARGO: spun one turn or timeout
  SEARCH_AND_SERVO_CARGO --> GRASP_CARGO: cargo aligned
  GRASP_CARGO --> CONFIRM_CARGO_ROI: jaws closed
  GRASP_CARGO --> ROI_FAIL_RECOVERY: close timeout or rejected
  CONFIRM_CARGO_ROI --> NAV_TO_SAFE_ZONE: ROI passed
  CONFIRM_CARGO_ROI --> ROI_FAIL_RECOVERY: ROI failed or timeout
  ROI_FAIL_RECOVERY --> SEARCH_AND_SERVO_CARGO: open, retreat, close
  NAV_TO_SAFE_ZONE --> ALIGN_SAFE_HALF_ZONE: first visit to that half
  NAV_TO_SAFE_ZONE --> BLIND_PUSH_RELEASE_RETREAT: repeat visit
  ALIGN_SAFE_HALF_ZONE --> BLIND_PUSH_RELEASE_RETREAT: aligned or timeout
  BLIND_PUSH_RELEASE_RETREAT --> POST_DROP_REALIGN_ODOM: push, open, retreat
  POST_DROP_REALIGN_ODOM --> RETURN_TO_CENTER: odom updated, trips remain
  POST_DROP_REALIGN_ODOM --> MISSION_COMPLETE: delivery cap reached
  RETURN_TO_CENTER --> SEARCH_AND_SERVO_CARGO: back near center
  FAULT_RECOVERY --> NAV_TO_SAFE_ZONE: recovered while holding
  FAULT_RECOVERY --> RETURN_TO_CENTER: recovered empty
```
