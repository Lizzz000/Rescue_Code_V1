# rescue_omni_jetson 系统架构

## 话题与控制链路

1. **驱动与 3-DOF 速度仲裁（`omni_driver`）**：
   - 订阅 `/cmd_vel/teleop`（优先级 3）、`/cmd_vel/servo`（优先级 2）、`/cmd_vel/nav`（优先级 1）。
   - 对平移合速度 `hypot(vx, vy)` 进行矢量限幅，100 Hz 发布 `/odom`、`/imu/chassis`、`/joint_states`（三轮 120° 逆解）与 `/chassis/telemetry`。
2. **感知与跟踪选择（`omni_vision` + `omni_tracking`）**：
   - `DetectNode` 根据 `/detect_node/set_field` 切换 `seg` / `field`，发布 `/detect_node/active_task`、`/detect_node/seg/detections`、`/detect_node/field/results` 与 `/detect_node/preview`。
   - `TrackNode` + `SelectNode` 输出 `/select_node/target`。
3. **全向任务状态机（`omni_mission`）**：
   - 单一 12 状态机 `OmniMissionStateMachine` 统筹 `STARTUP_PREP -> ALIGN_HOME_ZONE -> TURN_TO_ARENA -> SEARCH_AND_SERVO_CARGO -> GRASP_CARGO -> HOLONOMIC_RETURN_HOME -> STRAFE_AND_ALIGN_DROP -> PUSH_RELEASE_RETREAT -> RELOCALIZE_HOME -> MISSION_COMPLETE` 与自愈 `FAULT_RECOVERY`。
