#include "omni_control/mission/fsm/mission_fsm.hpp"

#include <algorithm>
#include <cmath>

namespace omni_control_mission
{

void OmniMissionStateMachine::prepareStart(const MissionInput & in, MissionOutput & out)
{
  out.desired_vision_task = "seg";
  out.desired_drive_mode = 0U;
  if (!in.chassis_disabled) {
    out.detail = "waiting_for_disable";
    return;
  }
  const auto result = runGripper(out, in, !cfg_.keep_closed_while_moving);
  if (result == GripperWait::Success) {
    out.desired_drive_mode = 2U;
    gripper_.is_closed = cfg_.keep_closed_while_moving;
    gripper_.requires_open = false;
    enterState(MissionState::TransitToPile, in.now_s);
    out.detail = "transit_to_pile";
  } else if (result == GripperWait::Failed) {
    // 两次明确拒绝表示当前无法执行。等人工清障，避免无夹爪时反复自动下发。
    // 丢回执或超时仍按现场配置选择自动或人工恢复。
    fault_.startup_rejected = gripper_.rejected_attempts >= 2U;
    latchFault(out, "startup_gripper_failed");
  } else {
    out.detail = cfg_.keep_closed_while_moving ? "closing_gripper" : "opening_gripper";
  }
}

void OmniMissionStateMachine::transitToPile(const MissionInput & in, MissionOutput & out, double yaw_change)
{
  out.desired_vision_task = "seg";
  out.publish_twist = true;
  if (last_transit_s_ >= 0.0) {
    const double dt = in.now_s - last_transit_s_;
    if (dt > 0.0) {
      initial_elapsed_s_ += dt;
    }
  }
  last_transit_s_ = in.now_s;
  if (initial_elapsed_s_ < cfg_.initial_duration_s) {
    out.twist.vx = cfg_.initial_speed_mps;
    out.twist.wz = clampAbs(-cfg_.nav_kp_yaw * yaw_change, cfg_.nav_max_wz_rad_s);
    out.detail = "transit_to_pile";
    return;
  }
  reached_pile_ = true;
  if (cfg_.scatter_enabled) {
    enterState(MissionState::ScatterPile, in.now_s);
    out.detail = "scatter_pile";
  } else {
    enterState(MissionState::SearchAndServoCargo, in.now_s);
    out.detail = "searching_cargo";
  }
}

void OmniMissionStateMachine::scatterPile(const MissionInput & in, MissionOutput & out, const Pose2D & raw)
{
  out.desired_vision_task = "seg";
  // 累计相邻读数的有向差，一圈经过 ±π 时仍能正确减速收尾。
  if (!scatter_inited_) {
    phase_start_s_ = in.now_s;
    scatter_inited_ = true;
    turn_yaw_synced_ = true;
    accum_turn_rad_ = 0.0;
    last_turn_yaw_ = raw.yaw_rad;
  } else if (!turn_yaw_synced_) {
    turn_yaw_synced_ = true;
    last_turn_yaw_ = raw.yaw_rad;
  }
  const double elapsed = in.now_s - phase_start_s_;
  accum_turn_rad_ += wrapAngle(raw.yaw_rad - last_turn_yaw_);
  last_turn_yaw_ = raw.yaw_rad;
  const double rate = cfg_.scatter_spin_wz_rad_s;
  const double remaining = cfg_.scatter_spin_angle_rad -
    (rate < 0.0 ? -accum_turn_rad_ : accum_turn_rad_);
  const bool spun = remaining <= cfg_.nav_yaw_tol_rad;
  out.publish_twist = true;
  if (spun || elapsed >= cfg_.scatter_timeout_s) {
    enterState(MissionState::SearchAndServoCargo, in.now_s);
    out.detail = spun ? "scatter_done" : "scatter_timeout";
  } else {
    out.twist.vx = cfg_.scatter_spin_vx_mps;
    out.twist.wz = std::copysign(std::min(std::fabs(rate), cfg_.nav_kp_yaw * remaining), rate);
    out.detail = "scattering";
  }
}

}  // namespace omni_control_mission
