#include "omni_mission/fsm/omni_mission_fsm.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace omni_mission
{

OmniMissionStateMachine::OmniMissionStateMachine(MissionConfig cfg)
: cfg_(std::move(cfg))
{
}

double OmniMissionStateMachine::wrapAngle(double rad)
{
  while (rad > kPi) {
    rad -= 2.0 * kPi;
  }
  while (rad < -kPi) {
    rad += 2.0 * kPi;
  }
  return rad;
}

double OmniMissionStateMachine::clampAbs(double v, double limit)
{
  if (!std::isfinite(v) || !(limit > 0.0)) {
    return 0.0;
  }
  return std::max(-limit, std::min(limit, v));
}

Pose2D OmniMissionStateMachine::resolvedRaw(const MissionInput & in) const
{
  if (in.raw_robot_pose.valid) {
    return in.raw_robot_pose;
  }
  if (in.robot_pose.valid) {
    return in.robot_pose;
  }
  return {};
}

Twist2D OmniMissionStateMachine::holonomic(
  double dx, double dy, double yaw, double dyaw) const
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double ex_b = c * dx + s * dy;
  const double ey_b = -s * dx + c * dy;
  // 同比例限速，避免斜向移动时两个分量分别饱和，把直线路径拉成弧线。
  const double distance = std::hypot(dx, dy);
  double gain = cfg_.nav_kp_xy;
  if (gain * distance > cfg_.nav_max_speed_mps) {
    gain = cfg_.nav_max_speed_mps / distance;
  }
  return {gain * ex_b, gain * ey_b, clampAbs(cfg_.nav_kp_yaw * dyaw, cfg_.nav_max_wz_rad_s)};
}

bool OmniMissionStateMachine::driveTo(
  MissionOutput & out, const Pose2D & pose, double x, double y, double yaw, bool require_yaw) const
{
  if (!pose.valid) {
    return false;
  }
  const double dx = x - pose.x_m;
  const double dy = y - pose.y_m;
  const double dyaw = wrapAngle(yaw - pose.yaw_rad);
  const bool pos_ok = std::hypot(dx, dy) <= cfg_.nav_pos_tol_m;
  const bool yaw_ok = !require_yaw || std::fabs(dyaw) <= cfg_.nav_yaw_tol_rad;
  out.publish_nav_twist = true;
  if (pos_ok && yaw_ok) {
    out.twist = {};
    return true;
  }
  out.twist = holonomic(dx, dy, pose.yaw_rad, require_yaw ? dyaw : 0.0);
  return false;
}

void OmniMissionStateMachine::beginGripper(bool open, double now_s)
{
  ++gripper_seq_;
  ++gripper_attempts_;
  gripper_waiting_ = true;
  gripper_wants_open_ = open;
  gripper_cmd_start_s_ = now_s;
}

void OmniMissionStateMachine::clampArenaGoal(double & x, double & y) const
{
  const double extent = cfg_.arena_half_extent_m;
  if (std::isfinite(extent) && extent > 0.0) {
    x = std::max(-extent, std::min(extent, x));
    y = std::max(-extent, std::min(extent, y));
  }
  if (!cfg_.avoid_opponent_safe_zone || !cfg_.safe_zone_pose.valid) {
    return;
  }
  // 对方安全区贴在场地纵轴中段。红方不进入 x>0.85，蓝方不进入 x<-0.85。
  constexpr double kOpponentX = 0.85;
  constexpr double kOpponentHalfY = 0.50;
  if (cfg_.safe_zone_pose.x_m < 0.0) {
    if (x > kOpponentX && std::fabs(y) < kOpponentHalfY) {
      x = kOpponentX;
    }
  } else if (cfg_.safe_zone_pose.x_m > 0.0) {
    if (x < -kOpponentX && std::fabs(y) < kOpponentHalfY) {
      x = -kOpponentX;
    }
  }
}

void OmniMissionStateMachine::publishGripper(MissionOutput & out) const
{
  if (!gripper_waiting_) {
    return;
  }
  out.gripper_cmd_seq = gripper_seq_;
  out.request_gripper_open = gripper_wants_open_;
  out.request_gripper_close = !gripper_wants_open_;
}

void OmniMissionStateMachine::clearGripper(MissionOutput & out) const
{
  out.gripper_cmd_seq = 0U;
  out.request_gripper_open = false;
  out.request_gripper_close = false;
}

OmniMissionStateMachine::GripperWait OmniMissionStateMachine::runGripper(
  MissionOutput & out, const MissionInput & in, bool open)
{
  if (!gripper_waiting_) {
    beginGripper(open, in.now_s);
  }
  publishGripper(out);
  bool success = false;
  bool failed = false;
  if (in.gripper_ack_seq == gripper_seq_) {
    const bool reached = in.gripper_state == GripperFeedback::Reached;
    const bool stalled = in.gripper_state == GripperFeedback::Stalled;
    // 闭合时堵转表示夹到物块。张开时堵转表示爪子没打开，不能当成投放成功。
    if (reached || (stalled && !open)) {
      success = true;
    } else if (stalled ||
      in.gripper_state == GripperFeedback::Timeout ||
      in.gripper_state == GripperFeedback::Rejected)
    {
      failed = true;
    }
  }
  const bool timed_out = cfg_.gripper_wait_timeout_s > 0.0 &&
    gripper_cmd_start_s_ >= 0.0 &&
    (in.now_s - gripper_cmd_start_s_) >= cfg_.gripper_wait_timeout_s;
  if (!success && timed_out) {
    failed = true;
  }
  if (success) {
    gripper_waiting_ = false;
    clearGripper(out);
    return GripperWait::Success;
  }
  if (!failed) {
    return GripperWait::Pending;
  }
  if (gripper_attempts_ >= 2U) {
    gripper_waiting_ = false;
    clearGripper(out);
    return GripperWait::Failed;
  }
  beginGripper(open, in.now_s);
  publishGripper(out);
  return GripperWait::Pending;
}

void OmniMissionStateMachine::latchFault(MissionOutput & out, const char * why)
{
  latched_software_fault_ = true;
  fault_healthy_since_s_ = -1.0;
  gripper_waiting_ = false;
  state_ = MissionState::FaultRecovery;
  clearGripper(out);
  out.desired_drive_mode = 0U;
  out.detail = why;
}

void OmniMissionStateMachine::enterState(MissionState next, double now_s)
{
  state_ = next;
  phase_start_s_ = now_s;
  align_streak_ = 0U;
  last_align_seq_ = 0U;
  if (next == MissionState::StartupPrep) {
    gripper_attempts_ = 0U;
    gripper_waiting_ = false;
  } else if (next == MissionState::TransitToPile) {
    last_transit_s_ = -1.0;
  } else if (next == MissionState::ScatterPile) {
    scatter_inited_ = false;
  } else if (next == MissionState::NavToSafeZone) {
    safe_scan_dir_ = 0;
  } else if (next == MissionState::GraspCargo) {
    grasp_step_ = GraspStep::OpenBeforeGrasp;
    // 返程那次闭爪可能还没回执。留着等它完成，再张开吃入物块。
    if (!(gripper_waiting_ && !gripper_wants_open_)) {
      gripper_attempts_ = 0U;
      gripper_waiting_ = false;
    }
  } else if (next == MissionState::SearchAndServoCargo) {
    patrol_active_ = false;
    scan_idle_start_s_ = -1.0;
    servo_lock_start_s_ = -1.0;
  } else if (next == MissionState::RoiFailRecovery) {
    ++consecutive_roi_failures_;
    recover_step_ = RecoverStep::OpenJaws;
    gripper_attempts_ = 0U;
    gripper_waiting_ = false;
    turn_inited_ = false;
    accum_turn_rad_ = 0.0;
  } else if (next == MissionState::BlindPushReleaseRetreat) {
    release_step_ = ReleaseStep::BlindPush;
    gripper_attempts_ = 0U;
    gripper_waiting_ = false;
  } else if (next == MissionState::ReturnToCenter) {
    return_close_finished_ = !cfg_.keep_closed_while_moving || gripper_is_closed_;
    if (!return_close_finished_) {
      gripper_attempts_ = 0U;
      gripper_waiting_ = false;
    }
  }
}

void OmniMissionStateMachine::shiftActiveTimers(double paused_s)
{
  if (!(paused_s > 0.0)) {
    return;
  }
  phase_start_s_ += paused_s;
  if (last_transit_s_ >= 0.0) {
    last_transit_s_ += paused_s;
  }
  if (gripper_cmd_start_s_ >= 0.0) {
    gripper_cmd_start_s_ += paused_s;
  }
  if (servo_lock_start_s_ >= 0.0) {
    servo_lock_start_s_ += paused_s;
  }
  if (scan_idle_start_s_ >= 0.0) {
    scan_idle_start_s_ += paused_s;
  }
}

void OmniMissionStateMachine::acceptCargo(
  DropSide side, std::uint32_t supply_delta, double now_s)
{
  holding_cargo_ = true;
  drop_side_ = side;
  confirmed_supply_delta_ = supply_delta;
  consecutive_roi_failures_ = 0U;
  enterState(MissionState::NavToSafeZone, now_s);
}

void OmniMissionStateMachine::finishRecoveryToSearch(double now_s)
{
  holding_cargo_ = false;
  drop_side_ = DropSide::None;
  locked_cargo_.clear();
  confirmed_supply_delta_ = 0U;
  enterState(MissionState::SearchAndServoCargo, now_s);
}

double OmniMissionStateMachine::arenaFacingYaw() const
{
  const double dx = cfg_.pile_x_m - cfg_.safe_zone_pose.x_m;
  const double dy = cfg_.pile_y_m - cfg_.safe_zone_pose.y_m;
  if (std::hypot(dx, dy) > 1e-6) {
    return std::atan2(dy, dx);
  }
  return wrapAngle(cfg_.safe_zone_pose.yaw_rad + kPi);
}

void OmniMissionStateMachine::patrolGoal(double & x, double & y, double & yaw) const
{
  const double facing = arenaFacingYaw();
  const double radius = std::max(cfg_.center_search_standoff_m, 0.25);
  const double offsets[3] = {0.9, -0.9, 0.0};
  const double azimuth = facing + offsets[patrol_slot_ % 3U];
  x = cfg_.pile_x_m - radius * std::cos(azimuth);
  y = cfg_.pile_y_m - radius * std::sin(azimuth);
  yaw = wrapAngle(azimuth);
  clampArenaGoal(x, y);
}

void OmniMissionStateMachine::applyCargoScan(MissionOutput & out, const Pose2D & pose)
{
  out.publish_servo_twist = true;
  out.twist.vx = 0.0;
  out.twist.vy = 0.0;
  if (!(cfg_.safe_zone_pose.valid && pose.valid)) {
    out.twist.wz = cfg_.scan_wz_rad_s;
    return;
  }
  // 朝向物块堆，只在扇区内往复，不转回出发区。
  const double arena_yaw = arenaFacingYaw();
  const double rel = wrapAngle(pose.yaw_rad - arena_yaw);
  if (rel > cfg_.scan_half_sector_rad) {
    scan_dir_ = -1.0;
  } else if (rel < -cfg_.scan_half_sector_rad) {
    scan_dir_ = 1.0;
  }
  out.twist.wz = scan_dir_ * cfg_.scan_wz_rad_s;
}

void OmniMissionStateMachine::servoImage(
  MissionOutput & out, double ex, double ey, double yaw_err, bool cargo) const
{
  out.publish_servo_twist = true;
  if (cargo) {
    out.twist.vy = clampAbs(-cfg_.servo_kp_cargo_x * ex, cfg_.servo_max_cargo_mps);
    // 还要往前吃、但横向还没对准时先停住 vx，避免夹爪侧面把物块撞飞。
    if (ey > 0.0 && std::fabs(ex) > cfg_.cargo_lateral_gate_norm) {
      out.twist.vx = 0.0;
    } else {
      out.twist.vx = clampAbs(cfg_.servo_kp_cargo_y * ey, cfg_.servo_max_cargo_mps);
    }
    out.twist.wz = 0.0;
    return;
  }
  out.twist.vx = clampAbs(cfg_.servo_kp_zone * ey, cfg_.servo_max_zone_mps);
  out.twist.vy = clampAbs(-cfg_.servo_kp_zone * ex, cfg_.servo_max_zone_mps);
  out.twist.wz = clampAbs(cfg_.nav_kp_yaw * yaw_err, cfg_.nav_max_wz_rad_s);
}

double OmniMissionStateMachine::holdYaw(const Pose2D & pose) const
{
  if (!pose.valid || !cfg_.safe_zone_pose.valid) {
    return 0.0;
  }
  return wrapAngle(cfg_.safe_zone_pose.yaw_rad - pose.yaw_rad);
}

void OmniMissionStateMachine::halfGoal(double & x, double & y, double & yaw) const
{
  const double lateral = drop_side_ == DropSide::Right ?
    cfg_.right_half_lateral_offset_m : cfg_.left_half_lateral_offset_m;
  const double psi = cfg_.safe_zone_pose.yaw_rad;
  x = cfg_.safe_zone_pose.x_m - lateral * std::sin(psi);
  y = cfg_.safe_zone_pose.y_m + lateral * std::cos(psi);
  yaw = psi;
}

void OmniMissionStateMachine::centerGoal(double & x, double & y, double & yaw) const
{
  const double dx = cfg_.safe_zone_pose.x_m - cfg_.pile_x_m;
  const double dy = cfg_.safe_zone_pose.y_m - cfg_.pile_y_m;
  const double length = std::hypot(dx, dy);
  double ux = std::cos(cfg_.safe_zone_pose.yaw_rad);
  double uy = std::sin(cfg_.safe_zone_pose.yaw_rad);
  if (length > 1e-6) {
    ux = dx / length;
    uy = dy / length;
  }
  x = cfg_.pile_x_m + ux * cfg_.center_search_standoff_m;
  y = cfg_.pile_y_m + uy * cfg_.center_search_standoff_m;
  yaw = arenaFacingYaw();
  clampArenaGoal(x, y);
}

bool OmniMissionStateMachine::confirmAlignment(std::uint64_t seq, std::uint32_t required)
{
  // 控制循环可以复用最近的测量来伺服，但一帧只能确认一次。
  if (seq == last_align_seq_) {
    return false;
  }
  last_align_seq_ = seq;
  return ++align_streak_ >= required;
}

bool OmniMissionStateMachine::alignedNorm(double ex, double ey) const
{
  return std::fabs(ex) <= cfg_.zone_align_tol_x && std::fabs(ey) <= cfg_.zone_align_tol_y;
}

const char * OmniMissionStateMachine::stateName() const noexcept
{
  switch (state_) {
    case MissionState::Idle: return "IDLE";
    case MissionState::StartupPrep: return "STARTUP_PREP";
    case MissionState::TransitToPile: return "TRANSIT_TO_PILE";
    case MissionState::ScatterPile: return "SCATTER_PILE";
    case MissionState::SearchAndServoCargo: return "SEARCH_AND_SERVO_CARGO";
    case MissionState::GraspCargo: return "GRASP_CARGO";
    case MissionState::ConfirmCargoRoi: return "CONFIRM_CARGO_ROI";
    case MissionState::RoiFailRecovery: return "ROI_FAIL_RECOVERY";
    case MissionState::NavToSafeZone: return "NAV_TO_SAFE_ZONE";
    case MissionState::AlignSafeHalfZone: return "ALIGN_SAFE_HALF_ZONE";
    case MissionState::BlindPushReleaseRetreat: return "BLIND_PUSH_RELEASE_RETREAT";
    case MissionState::PostDropRealignOdom: return "POST_DROP_REALIGN_ODOM";
    case MissionState::ReturnToCenter: return "RETURN_TO_CENTER";
    case MissionState::MissionComplete: return "MISSION_COMPLETE";
    case MissionState::FaultRecovery: return "FAULT_RECOVERY";
  }
  return "UNKNOWN";
}

bool OmniMissionStateMachine::handleControl(MissionControlCmd cmd, double now_s)
{
  switch (cmd) {
    case MissionControlCmd::Start:
      if (state_ != MissionState::Idle) {
        return false;
      }
      auto_start_consumed_ = true;
      if (paused_) {
        shiftActiveTimers(now_s - paused_at_s_);
        state_ = resume_state_;
        resume_state_ = MissionState::Idle;
        paused_ = false;
        paused_at_s_ = -1.0;
        return true;
      }
      if (holding_cargo_) {
        enterState(MissionState::NavToSafeZone, phase_start_s_);
      } else if (reached_pile_) {
        enterState(MissionState::SearchAndServoCargo, phase_start_s_);
      } else {
        enterState(MissionState::StartupPrep, phase_start_s_);
      }
      return true;
    case MissionControlCmd::Pause:
      if (state_ == MissionState::MissionComplete || state_ == MissionState::FaultRecovery ||
        latched_software_fault_)
      {
        return false;
      }
      if (state_ == MissionState::Idle) {
        // 启动前或已暂停时再次暂停：只取消本次自动启动，不覆盖已保存的恢复状态。
        auto_start_consumed_ = true;
        return true;
      }
      // 只切到 Idle 显示暂停，原状态、子步骤、夹爪在途回执和阶段计时都保留。
      paused_ = true;
      resume_state_ = state_;
      paused_at_s_ = now_s;
      auto_start_consumed_ = true;
      state_ = MissionState::Idle;
      return true;
    case MissionControlCmd::Reset:
      state_ = MissionState::Idle;
      trip_phase_ = TripPhase::First;
      drop_side_ = DropSide::None;
      locked_cargo_.clear();
      delivered_supply_count_ = 0U;
      delivered_total_count_ = 0U;
      confirmed_supply_delta_ = 0U;
      left_half_visits_ = 0U;
      right_half_visits_ = 0U;
      holding_cargo_ = false;
      gripper_is_closed_ = false;
      calibrator_.reset();
      anchored_pose_ = {};
      arena_pose_ = {};
      gripper_attempts_ = 0U;
      gripper_waiting_ = false;
      initial_elapsed_s_ = 0.0;
      last_transit_s_ = -1.0;
      reached_pile_ = false;
      align_streak_ = 0U;
      scatter_inited_ = false;
      turn_inited_ = false;
      accum_turn_rad_ = 0.0;
      roi_entry_det_seq_ = 0U;
      roi_counted_seq_ = 0U;
      roi_sampled_ = 0U;
      roi_pass_votes_.clear();
      return_close_finished_ = false;
      fault_healthy_since_s_ = -1.0;
      scan_dir_ = 1.0;
      servo_lock_start_s_ = -1.0;
      scan_idle_start_s_ = -1.0;
      patrol_active_ = false;
      patrol_slot_ = 0U;
      consecutive_roi_failures_ = 0U;
      clear_fault_requested_ = false;
      auto_start_consumed_ = true;
      latched_software_fault_ = false;
      match_start_s_ = -1.0;
      gripper_cmd_start_s_ = -1.0;
      paused_ = false;
      resume_state_ = MissionState::Idle;
      paused_at_s_ = -1.0;
      gripper_requires_open_ = false;
      return true;
    case MissionControlCmd::ClearFault:
      if (state_ != MissionState::FaultRecovery) {
        return false;
      }
      clear_fault_requested_ = true;
      return true;
  }
  return false;
}

MissionOutput OmniMissionStateMachine::step(const MissionInput & in)
{
  MissionOutput out;
  const Pose2D raw = resolvedRaw(in);
  const bool online = in.link_online && raw.valid;
  arena_pose_ = calibrator_.anchored() && online ? calibrator_.toArenaPose(raw) : Pose2D{};

  // 到时后保持终态。持续的故障不能在下一拍重新触发恢复流程。
  if (state_ == MissionState::MissionComplete) {
    out.desired_drive_mode = 0U;
    out.detail = "mission_complete";
    return out;
  }
  if (cfg_.match_duration_s > 0.0 && match_start_s_ >= 0.0 &&
    in.now_s - match_start_s_ >= cfg_.match_duration_s)
  {
    out.desired_drive_mode = 0U;
    out.publish_servo_twist = true;
    out.publish_nav_twist = true;
    gripper_waiting_ = false;
    paused_ = false;
    resume_state_ = MissionState::Idle;
    paused_at_s_ = -1.0;
    enterState(MissionState::MissionComplete, in.now_s);
    out.detail = "match_time_up";
    return out;
  }

  const bool fault = in.watchdog_latched || in.motor_fault;
  if (state_ == MissionState::Idle && cfg_.auto_start && !auto_start_consumed_ &&
    online && !fault)
  {
    auto_start_consumed_ = true;
    enterState(MissionState::StartupPrep, in.now_s);
  }
  // 空闲和暂停时没有需要恢复的任务，不能因清故障而自动出发。
  if (state_ == MissionState::Idle) {
    if (fault) {
      out.desired_drive_mode = 0U;
      out.request_clear_watchdog = in.watchdog_latched;
      out.detail = in.motor_fault ? "motor_fault" : "watchdog_latched";
    }
    return out;
  }
  if (!online && state_ == MissionState::StartupPrep) {
    out.detail = "waiting_for_telemetry";
    return out;
  }
  if ((!online || fault) && state_ != MissionState::FaultRecovery) {
    state_ = MissionState::FaultRecovery;
    fault_healthy_since_s_ = -1.0;
    gripper_waiting_ = false;
    out.request_clear_watchdog = in.watchdog_latched;
    out.desired_drive_mode = 0U;
    out.detail = !online ? "link_offline" : (in.motor_fault ? "motor_fault" : "watchdog_latched");
    return out;
  }
  if (match_start_s_ < 0.0 && state_ != MissionState::FaultRecovery) {
    match_start_s_ = in.now_s;
    // STM32 已对陀螺仪角速度积分。减去出发时的初始航向，不引入 x/y。
    departure_raw_yaw_ = raw.yaw_rad;
  }
  const double yaw_change = wrapAngle(raw.yaw_rad - departure_raw_yaw_);
  const double heading = wrapAngle(cfg_.start_pose.yaw_rad + yaw_change);

  switch (state_) {
    case MissionState::Idle:
    case MissionState::MissionComplete:
      break;

    case MissionState::StartupPrep: {
      out.desired_vision_task = "seg";
      const auto result = runGripper(out, in, !cfg_.keep_closed_while_moving);
      if (result == GripperWait::Success) {
        gripper_is_closed_ = cfg_.keep_closed_while_moving;
        gripper_requires_open_ = false;
        enterState(MissionState::TransitToPile, in.now_s);
        out.detail = "transit_to_pile";
      } else if (result == GripperWait::Failed) {
        // 比赛中出发区里夹爪失败不能把车锁死，降级后仍驶向物块堆。
        if (!cfg_.operator_clear_required) {
          gripper_is_closed_ = false;
          gripper_requires_open_ = true;
          gripper_waiting_ = false;
          enterState(MissionState::TransitToPile, in.now_s);
          out.detail = "startup_gripper_degraded";
        } else {
          latchFault(out, "startup_gripper_failed");
        }
      } else {
        out.detail = cfg_.keep_closed_while_moving ? "closing_gripper" : "opening_gripper";
      }
      break;
    }

    case MissionState::TransitToPile: {
      out.desired_vision_task = "seg";
      out.publish_nav_twist = true;
      if (last_transit_s_ >= 0.0) {
        initial_elapsed_s_ += in.now_s - last_transit_s_;
      }
      last_transit_s_ = in.now_s;
      if (initial_elapsed_s_ < cfg_.initial_duration_s) {
        out.twist.vx = cfg_.initial_speed_mps;
        if (in.imu_ready) {
          out.twist.wz = clampAbs(-cfg_.nav_kp_yaw * yaw_change, cfg_.nav_max_wz_rad_s);
        }
        out.detail = "transit_to_pile";
        break;
      }
      reached_pile_ = true;
      if (cfg_.scatter_enabled) {
        enterState(MissionState::ScatterPile, in.now_s);
        out.detail = "scatter_pile";
      } else {
        enterState(MissionState::SearchAndServoCargo, in.now_s);
        out.detail = "searching_cargo";
      }
      break;
    }

    case MissionState::ScatterPile: {
      out.desired_vision_task = "seg";
      // 累计相邻读数的有向差，一圈经过 ±π 时仍能正确减速收尾。
      if (!scatter_inited_) {
        phase_start_s_ = in.now_s;
        scatter_inited_ = true;
        accum_turn_rad_ = 0.0;
        last_turn_yaw_ = raw.yaw_rad;
      }
      const double elapsed = in.now_s - phase_start_s_;
      accum_turn_rad_ += wrapAngle(raw.yaw_rad - last_turn_yaw_);
      last_turn_yaw_ = raw.yaw_rad;
      const double rate = cfg_.scatter_spin_wz_rad_s;
      const double remaining = cfg_.scatter_spin_angle_rad -
        (rate < 0.0 ? -accum_turn_rad_ : accum_turn_rad_);
      const bool spun = in.imu_ready ? remaining <= cfg_.nav_yaw_tol_rad :
        elapsed * std::fabs(rate) >= cfg_.scatter_spin_angle_rad;
      out.publish_servo_twist = true;
      if (spun || elapsed >= cfg_.scatter_timeout_s) {
        enterState(MissionState::SearchAndServoCargo, in.now_s);
        out.detail = spun ? "scatter_done" : "scatter_timeout";
      } else {
        out.twist.vx = cfg_.scatter_spin_vx_mps;
        out.twist.wz = in.imu_ready ?
          std::copysign(std::min(std::fabs(rate), cfg_.nav_kp_yaw * remaining), rate) : rate;
        out.detail = "scattering";
      }
      break;
    }

    case MissionState::SearchAndServoCargo: {
      out.desired_vision_task = "seg";
      const bool vision_ready = in.active_vision_task == "seg" && in.target_valid;
      CargoDecision decision{};
      if (vision_ready) {
        decision = evaluateCargoPolicy(
          in.target_class_id, cfg_.cargo_ids, trip_phase_,
          delivered_supply_count_, cfg_.max_supply_count);
      }
      if (!vision_ready || !decision.accepted) {
        align_streak_ = 0U;
        servo_lock_start_s_ = -1.0;
        if (patrol_active_) {
          double goal_x = 0.0;
          double goal_y = 0.0;
          double goal_yaw = 0.0;
          patrolGoal(goal_x, goal_y, goal_yaw);
          if (driveTo(out, arena_pose_, goal_x, goal_y, goal_yaw, true)) {
            patrol_active_ = false;
            scan_idle_start_s_ = in.now_s;
            patrol_slot_ = (patrol_slot_ + 1U) % 3U;
            out.twist = {};
            out.detail = "patrol_arrived";
          } else {
            out.detail = "search_patrol";
          }
          break;
        }
        if (scan_idle_start_s_ < 0.0) {
          scan_idle_start_s_ = in.now_s;
        }
        if (arena_pose_.valid && (in.now_s - scan_idle_start_s_) >= cfg_.search_patrol_period_s) {
          patrol_active_ = true;
          out.detail = "search_patrol";
          break;
        }
        applyCargoScan(out, arena_pose_);
        out.detail = vision_ready ? "skipping_ineligible" : "scanning";
        break;
      }
      patrol_active_ = false;
      scan_idle_start_s_ = -1.0;
      locked_cargo_ = in.target_class_id;
      drop_side_ = decision.drop_side;
      const double ex = in.target_norm_x - cfg_.cargo_target_x;
      const double ey = cfg_.cargo_target_y - in.target_norm_y;
      const bool aligned = std::fabs(ex) <= cfg_.cargo_align_tol_x &&
        std::fabs(ey) <= cfg_.cargo_align_tol_y;
      if (aligned) {
        servo_lock_start_s_ = -1.0;
        if (confirmAlignment(in.target_seq, cfg_.cargo_align_confirm_frames)) {
          enterState(MissionState::GraspCargo, in.now_s);
          out.publish_servo_twist = true;
          out.twist = {};
          out.detail = "cargo_aligned";
          break;
        }
        out.publish_servo_twist = true;
        out.twist = {};
        break;
      }
      align_streak_ = 0U;
      if (servo_lock_start_s_ < 0.0) {
        servo_lock_start_s_ = in.now_s;
      }
      if ((in.now_s - servo_lock_start_s_) >= cfg_.cargo_servo_timeout_s) {
        enterState(MissionState::RoiFailRecovery, in.now_s);
        out.publish_servo_twist = true;
        out.twist = {};
        out.detail = "cargo_servo_timeout";
        break;
      }
      servoImage(out, ex, ey, 0.0, true);
      break;
    }

    case MissionState::GraspCargo: {
      out.desired_vision_task = "seg";
      if (grasp_step_ == GraspStep::OpenBeforeGrasp) {
        if (gripper_waiting_ && !gripper_wants_open_) {
          const auto cruise = runGripper(out, in, false);
          if (cruise == GripperWait::Success) {
            gripper_is_closed_ = true;
            gripper_attempts_ = 0U;
            gripper_waiting_ = false;
          } else if (cruise == GripperWait::Failed) {
            gripper_is_closed_ = false;
            gripper_attempts_ = 0U;
            gripper_waiting_ = false;
          } else {
            out.detail = "closing_for_cruise";
            break;
          }
        }
        if (!gripper_is_closed_ && !gripper_requires_open_) {
          grasp_step_ = GraspStep::AdvanceIngest;
          phase_start_s_ = in.now_s;
          gripper_attempts_ = 0U;
          gripper_waiting_ = false;
        } else {
          const auto result = runGripper(out, in, true);
          if (result == GripperWait::Success) {
            gripper_is_closed_ = false;
            gripper_requires_open_ = false;
            grasp_step_ = GraspStep::AdvanceIngest;
            phase_start_s_ = in.now_s;
            gripper_attempts_ = 0U;
            gripper_waiting_ = false;
            out.detail = "grasp_advance";
          } else if (result == GripperWait::Failed) {
            latchFault(out, "grasp_open_failed");
          } else {
            out.detail = "opening_before_grasp";
          }
          break;
        }
      }
      if (grasp_step_ == GraspStep::AdvanceIngest) {
        if (cfg_.grasp_advance_duration_s > 0.0 &&
          (in.now_s - phase_start_s_) < cfg_.grasp_advance_duration_s)
        {
          out.publish_servo_twist = true;
          out.twist.vx = cfg_.grasp_advance_speed_mps;
          out.detail = "grasp_advance";
          break;
        }
        grasp_step_ = GraspStep::CloseJaws;
        gripper_attempts_ = 0U;
        gripper_waiting_ = false;
      }
      if (grasp_step_ == GraspStep::CloseJaws) {
        const auto result = runGripper(out, in, false);
        if (result == GripperWait::Success) {
          gripper_is_closed_ = true;
          enterState(MissionState::ConfirmCargoRoi, in.now_s);
          roi_entry_det_seq_ = in.raw_detections_seq;
          roi_counted_seq_ = in.raw_detections_seq;
          roi_sampled_ = 0U;
          roi_pass_votes_.clear();
          out.detail = "confirm_roi";
        } else if (result == GripperWait::Failed) {
          clearGripper(out);
          enterState(MissionState::RoiFailRecovery, in.now_s);
          out.detail = "grasp_close_failed";
        } else {
          out.detail = "closing_gripper";
        }
      }
      break;
    }

    case MissionState::ConfirmCargoRoi: {
      out.desired_vision_task = "seg";
      out.detail = "confirm_roi";
      if (!cfg_.roi_enabled) {
        std::uint32_t delta = 0U;
        if (locked_cargo_ == cfg_.cargo_ids.green || locked_cargo_ == cfg_.cargo_ids.black) {
          delta = 1U;
        }
        acceptCargo(drop_side_, delta, in.now_s);
        out.detail = "roi_bypassed";
        break;
      }
      if (in.raw_detections_seq > roi_entry_det_seq_ &&
        in.raw_detections_seq != roi_counted_seq_)
      {
        roi_counted_seq_ = in.raw_detections_seq;
        ++roi_sampled_;
        const NormalizedRoi roi{cfg_.roi_x, cfg_.roi_y, cfg_.roi_w, cfg_.roi_h};
        const RoiVerdict verdict = RoiVerifier::verifyGripperRoi(
          in.raw_detections, roi, cfg_.roi_min_confidence, cfg_.cargo_ids, trip_phase_,
          cfg_.first_trip_single_green, delivered_supply_count_, cfg_.max_supply_count,
          cfg_.max_targets_per_trip, delivered_total_count_, cfg_.max_total_deliveries);
        if (verdict.reason != nullptr && std::string(verdict.reason) == "blue in ROI") {
          enterState(MissionState::RoiFailRecovery, in.now_s);
          out.detail = "blue in ROI";
          break;
        }
        if (verdict.passed) {
          auto & votes = roi_pass_votes_[{verdict.drop_side, verdict.supply_count}];
          ++votes;
          if (cfg_.roi_min_pass_frames > 0U && votes >= cfg_.roi_min_pass_frames) {
            acceptCargo(verdict.drop_side, verdict.supply_count, in.now_s);
            out.detail = "roi_passed";
            break;
          }
        }
        if (roi_sampled_ >= cfg_.roi_confirm_frames) {
          enterState(MissionState::RoiFailRecovery, in.now_s);
          out.detail = verdict.reason != nullptr ? verdict.reason : "roi_rejected";
          break;
        }
      }
      if ((in.now_s - phase_start_s_) >= cfg_.roi_timeout_s) {
        enterState(MissionState::RoiFailRecovery, in.now_s);
        out.detail = "roi_timeout";
      }
      break;
    }

    case MissionState::RoiFailRecovery: {
      out.desired_vision_task = "seg";
      if (recover_step_ == RecoverStep::OpenJaws) {
        const auto result = runGripper(out, in, true);
        if (result == GripperWait::Success) {
          gripper_is_closed_ = false;
          recover_step_ = RecoverStep::Retreat;
          phase_start_s_ = in.now_s;
          gripper_attempts_ = 0U;
          gripper_waiting_ = false;
          out.detail = "roi_fail_retreat";
        } else if (result == GripperWait::Failed) {
          latchFault(out, "roi_recover_open_failed");
        } else {
          out.detail = "roi_fail_open";
        }
        break;
      }
      if (recover_step_ == RecoverStep::Retreat) {
        out.publish_servo_twist = true;
        if ((in.now_s - phase_start_s_) >= cfg_.roi_fail_retreat_duration_s) {
          out.twist = {};
          recover_step_ = RecoverStep::CloseJaws;
          gripper_attempts_ = 0U;
          gripper_waiting_ = false;
          out.detail = "roi_fail_close";
        } else {
          const double side = (consecutive_roi_failures_ % 2U == 1U) ? 1.0 : -1.0;
          out.twist.vx = -cfg_.roi_fail_retreat_speed_mps;
          out.twist.vy = side * cfg_.roi_fail_strafe_speed_mps;
          out.detail = "roi_fail_retreat";
        }
        break;
      }
      if (recover_step_ == RecoverStep::CloseJaws) {
        if (!cfg_.keep_closed_while_moving) {
          gripper_is_closed_ = false;
          recover_step_ = RecoverStep::TurnAway;
          turn_inited_ = false;
          accum_turn_rad_ = 0.0;
          phase_start_s_ = in.now_s;
          out.detail = "roi_fail_turn";
        } else {
          const auto result = runGripper(out, in, false);
          if (result == GripperWait::Success) {
            gripper_is_closed_ = true;
            recover_step_ = RecoverStep::TurnAway;
            turn_inited_ = false;
            accum_turn_rad_ = 0.0;
            phase_start_s_ = in.now_s;
            gripper_waiting_ = false;
            out.detail = "roi_fail_turn";
          } else if (result == GripperWait::Failed) {
            latchFault(out, "roi_recover_close_failed");
          } else {
            out.detail = "roi_fail_close";
          }
          break;
        }
      }
      if (recover_step_ == RecoverStep::TurnAway) {
        if (std::fabs(cfg_.roi_fail_turn_away_rad) <= 1e-3) {
          finishRecoveryToSearch(in.now_s);
          out.detail = "roi_fail_search";
          break;
        }
        if (!turn_inited_) {
          last_turn_yaw_ = raw.yaw_rad;
          accum_turn_rad_ = 0.0;
          turn_inited_ = true;
          phase_start_s_ = in.now_s;
        } else {
          accum_turn_rad_ += wrapAngle(raw.yaw_rad - last_turn_yaw_);
          last_turn_yaw_ = raw.yaw_rad;
        }
        const double rate = cfg_.scan_wz_rad_s > 0.2 ? cfg_.scan_wz_rad_s : 0.2;
        if (!calibrator_.anchored() && !in.imu_ready) {
          out.publish_servo_twist = true;
          if ((in.now_s - phase_start_s_) * rate >= std::fabs(cfg_.roi_fail_turn_away_rad)) {
            finishRecoveryToSearch(in.now_s);
            out.detail = "roi_fail_search";
          } else {
            out.twist.wz = std::copysign(rate, cfg_.roi_fail_turn_away_rad);
            out.detail = "roi_fail_turn";
          }
          break;
        }
        const double err = cfg_.roi_fail_turn_away_rad - accum_turn_rad_;
        const double needed = std::fabs(cfg_.roi_fail_turn_away_rad) / rate + 0.4;
        const double limit = needed > 1.0 ? needed : 1.0;
        const bool timed = (in.now_s - phase_start_s_) >= limit;
        out.publish_servo_twist = true;
        if (std::fabs(err) <= cfg_.nav_yaw_tol_rad || timed) {
          out.twist = {};
          finishRecoveryToSearch(in.now_s);
          out.detail = "roi_fail_search";
        } else {
          out.twist.wz = clampAbs(cfg_.nav_kp_yaw * err, cfg_.nav_max_wz_rad_s);
          out.detail = "roi_fail_turn";
        }
      }
      break;
    }

    case MissionState::NavToSafeZone: {
      out.desired_vision_task = "field";
      if (!calibrator_.anchored()) {
        // 先按陀螺仪沿最短方向转向己方，避免把背向时看到的色框当作投放区。
        out.publish_servo_twist = true;
        const double error = wrapAngle(cfg_.safe_zone_pose.yaw_rad - heading);
        const double max_rate = std::min(cfg_.safe_search_wz_rad_s, cfg_.nav_max_wz_rad_s);
        if (safe_scan_dir_ == 0) {
          if (in.imu_ready && std::fabs(error) > cfg_.nav_yaw_tol_rad) {
            out.twist.wz = clampAbs(cfg_.nav_kp_yaw * error, max_rate);
            out.detail = "turn_to_safe_zone";
            break;
          }
          // 粗转完成后由画面修正摆车偏差，不再反复拉回名义航向。
          safe_scan_dir_ = drop_side_ == DropSide::Left ? 1 : -1;
        }
        const bool have_half = drop_side_ == DropSide::Left ? in.left_valid : in.right_valid;
        if (in.active_vision_task != "field") {
          out.detail = "waiting_for_field";
        } else if (have_half) {
          enterState(MissionState::AlignSafeHalfZone, in.now_s);
          out.detail = "align_half";
        } else if (in.whole_valid) {
          servoImage(out, in.whole_norm_x - cfg_.whole_target_x,
            cfg_.whole_target_y - in.whole_norm_y, in.field_yaw_error_rad, false);
          out.detail = "approach_whole";
        } else {
          // 左半区在面向己方时的左侧，右半区相反。未见色框时在两侧往复扫描。
          if (in.imu_ready) {
            if (error <= -cfg_.safe_search_half_angle_rad) {
              safe_scan_dir_ = -1;
            } else if (error >= cfg_.safe_search_half_angle_rad) {
              safe_scan_dir_ = 1;
            }
          } else {
            const double turn = wrapAngle(cfg_.safe_zone_pose.yaw_rad - cfg_.start_pose.yaw_rad);
            safe_scan_dir_ = turn < 0.0 ? -1 : 1;
          }
          out.twist.wz = safe_scan_dir_ * std::min(cfg_.scan_wz_rad_s, max_rate);
          out.detail = "seek_safe_zone";
        }
        break;
      }
      double goal_x = 0.0;
      double goal_y = 0.0;
      double goal_yaw = 0.0;
      halfGoal(goal_x, goal_y, goal_yaw);
      if (driveTo(out, arena_pose_, goal_x, goal_y, goal_yaw, true)) {
        const std::uint32_t visits = drop_side_ == DropSide::Right ?
          right_half_visits_ : left_half_visits_;
        out.twist = {};
        out.publish_nav_twist = true;
        // 复访时若画面已显示明显漂移，按半区中心修正后再推。
        const bool right = drop_side_ == DropSide::Right;
        const bool visible = in.active_vision_task == "field" &&
          (right ? in.right_valid : in.left_valid);
        const bool offset = right ?
          !alignedNorm(in.right_norm_x - cfg_.right_half_target_x,
            in.right_norm_y - cfg_.right_half_target_y) :
          !alignedNorm(in.left_norm_x - cfg_.left_half_target_x,
            in.left_norm_y - cfg_.left_half_target_y);
        if (visits == 0U || (visible && offset)) {
          enterState(MissionState::AlignSafeHalfZone, in.now_s);
          out.detail = visits == 0U ? "align_half" : "repeat_half_align";
        } else {
          enterState(MissionState::BlindPushReleaseRetreat, in.now_s);
          out.detail = "repeat_half_push";
        }
      } else {
        out.detail = "nav_safe_zone";
      }
      break;
    }

    case MissionState::AlignSafeHalfZone: {
      out.desired_vision_task = "field";
      const bool first_fix = !calibrator_.anchored();
      const bool right = drop_side_ == DropSide::Right;
      const bool have_half = right ? in.right_valid : in.left_valid;
      const double yaw_err = first_fix ? in.field_yaw_error_rad : holdYaw(arena_pose_);
      out.publish_servo_twist = true;
      if (in.active_vision_task != "field" || !have_half) {
        align_streak_ = 0U;
        if (first_fix) {
          enterState(MissionState::NavToSafeZone, in.now_s);
          out.detail = "seek_safe_zone";
        } else {
          out.twist.wz = clampAbs(cfg_.nav_kp_yaw * yaw_err, cfg_.nav_max_wz_rad_s);
        }
      } else {
        const double ex = right ? in.right_norm_x - cfg_.right_half_target_x :
          in.left_norm_x - cfg_.left_half_target_x;
        const double ey = right ? cfg_.right_half_target_y - in.right_norm_y :
          cfg_.left_half_target_y - in.left_norm_y;
        if (!alignedNorm(ex, ey) || std::fabs(yaw_err) > cfg_.nav_yaw_tol_rad) {
          align_streak_ = 0U;
          servoImage(out, ex, ey, yaw_err, false);
          out.detail = "align_half";
        } else if (confirmAlignment(in.field_seq, cfg_.zone_align_confirm_frames)) {
          if (first_fix) {
            // 此时车在半区停靠点。只有退回整框后，才使用安全区中心的坐标。
            halfGoal(anchored_pose_.x_m, anchored_pose_.y_m, anchored_pose_.yaw_rad);
            anchored_pose_.valid = true;
            calibrator_.anchorFullPose(raw, anchored_pose_);
            arena_pose_ = anchored_pose_;
          }
          enterState(MissionState::BlindPushReleaseRetreat, in.now_s);
          const auto visits = right ? right_half_visits_ : left_half_visits_;
          out.detail = visits == 0U ? "half_aligned" : "repeat_half_aligned";
          break;
        }
      }
      // 首次接近包含从场地中心行驶的时间，不能在未定位时超时盲推。
      if (!first_fix && in.now_s - phase_start_s_ >= cfg_.zone_align_timeout_s) {
        out.twist = {};
        enterState(MissionState::BlindPushReleaseRetreat, in.now_s);
        out.detail = "half_align_timeout";
      }
      break;
    }

    case MissionState::BlindPushReleaseRetreat: {
      out.desired_vision_task = "field";
      if (release_step_ == ReleaseStep::BlindPush) {
        out.publish_servo_twist = true;
        if ((in.now_s - phase_start_s_) >= cfg_.blind_push_duration_s) {
          out.twist = {};
          release_step_ = ReleaseStep::OpenGripper;
          gripper_attempts_ = 0U;
          gripper_waiting_ = false;
          out.detail = "opening_to_release";
        } else {
          out.twist.vx = cfg_.blind_push_speed_mps;
          out.twist.wz = clampAbs(cfg_.nav_kp_yaw * holdYaw(arena_pose_), cfg_.nav_max_wz_rad_s);
          out.detail = "blind_push";
        }
        break;
      }
      if (release_step_ == ReleaseStep::OpenGripper) {
        const auto result = runGripper(out, in, true);
        if (result == GripperWait::Success) {
          gripper_is_closed_ = false;
          holding_cargo_ = false;
          if (drop_side_ == DropSide::Right) {
            ++right_half_visits_;
          } else {
            ++left_half_visits_;
          }
          delivered_supply_count_ += confirmed_supply_delta_;
          // 绿/黑按确认件数累加。橙色确认增量是 0，仍算 1 件投放。
          delivered_total_count_ += (confirmed_supply_delta_ > 0U ? confirmed_supply_delta_ : 1U);
          trip_phase_ = TripPhase::Subsequent;
          release_step_ = ReleaseStep::Retreat;
          phase_start_s_ = in.now_s;
          gripper_waiting_ = false;
          out.detail = "released";
        } else if (result == GripperWait::Failed) {
          latchFault(out, "release_failed");
        } else {
          out.detail = "opening_to_release";
        }
        break;
      }
      out.publish_servo_twist = true;
      if ((in.now_s - phase_start_s_) >= cfg_.retreat_duration_s) {
        out.twist = {};
        enterState(MissionState::PostDropRealignOdom, in.now_s);
        out.detail = "post_drop_realign";
      } else {
        out.twist.vx = -cfg_.retreat_speed_mps;
        out.twist.wz = clampAbs(cfg_.nav_kp_yaw * holdYaw(arena_pose_), cfg_.nav_max_wz_rad_s);
        if (cfg_.retreat_duration_s > 0.1) {
          const double lateral = drop_side_ == DropSide::Right ?
            cfg_.right_half_lateral_offset_m : cfg_.left_half_lateral_offset_m;
          out.twist.vy = clampAbs(
            -lateral / cfg_.retreat_duration_s, cfg_.servo_max_zone_mps);
        }
        out.detail = "drop_retreat";
      }
      break;
    }

    case MissionState::PostDropRealignOdom: {
      out.desired_vision_task = "field";
      const double yaw_err = holdYaw(arena_pose_);
      bool confirmed = false;
      if (in.active_vision_task == "field" && in.whole_valid) {
        const double ex = in.whole_norm_x - cfg_.whole_target_x;
        const double ey = cfg_.whole_target_y - in.whole_norm_y;
        if (alignedNorm(ex, ey) && std::fabs(yaw_err) <= cfg_.nav_yaw_tol_rad) {
          if (confirmAlignment(in.field_seq, cfg_.zone_align_confirm_frames)) {
            confirmed = true;
          } else {
            out.publish_servo_twist = true;
            out.twist = {};
          }
        } else {
          align_streak_ = 0U;
          servoImage(out, ex, ey, yaw_err, false);
        }
      } else if (in.active_vision_task == "field" && arena_pose_.valid) {
        align_streak_ = 0U;
        driveTo(
          out, arena_pose_, cfg_.safe_zone_pose.x_m, cfg_.safe_zone_pose.y_m,
          cfg_.safe_zone_pose.yaw_rad, true);
        out.detail = "realign_seek_frame";
      } else {
        align_streak_ = 0U;
      }
      const bool timed = (in.now_s - phase_start_s_) >= cfg_.zone_align_timeout_s;
      if (!confirmed && !timed) {
        break;
      }
      if (confirmed && raw.valid) {
        if (cfg_.realign_update_yaw) {
          Pose2D known = cfg_.safe_zone_pose;
          known.valid = true;
          calibrator_.anchorFullPose(raw, known);
        } else {
          calibrator_.recalibratePosition(
            raw, cfg_.safe_zone_pose.x_m, cfg_.safe_zone_pose.y_m);
        }
        anchored_pose_ = cfg_.safe_zone_pose;
        arena_pose_ = calibrator_.toArenaPose(raw);
      }
      out.publish_servo_twist = true;
      out.twist = {};
      if (delivered_total_count_ >= cfg_.max_total_deliveries) {
        enterState(MissionState::MissionComplete, in.now_s);
        out.detail = "mission_complete";
      } else {
        enterState(MissionState::ReturnToCenter, in.now_s);
        out.detail = confirmed ? "odom_realigned" : "realign_timeout";
      }
      break;
    }

    case MissionState::ReturnToCenter: {
      out.desired_vision_task = "seg";
      if (!return_close_finished_) {
        const auto result = runGripper(out, in, false);
        if (result == GripperWait::Success) {
          gripper_is_closed_ = true;
          return_close_finished_ = true;
        } else if (result == GripperWait::Failed) {
          return_close_finished_ = true;
        }
      }
      double goal_x = 0.0;
      double goal_y = 0.0;
      double goal_yaw = 0.0;
      centerGoal(goal_x, goal_y, goal_yaw);
      if (driveTo(out, arena_pose_, goal_x, goal_y, goal_yaw, true)) {
        out.twist = {};
        out.publish_nav_twist = true;
        enterState(MissionState::SearchAndServoCargo, in.now_s);
        out.detail = "search_next_trip";
      } else {
        out.detail = "return_to_center";
      }
      break;
    }

    case MissionState::FaultRecovery: {
      out.desired_drive_mode = 0U;
      out.desired_vision_task = holding_cargo_ ? "field" : "seg";
      if (in.watchdog_latched) {
        out.request_clear_watchdog = true;
        fault_healthy_since_s_ = -1.0;
      } else if (online && !in.motor_fault) {
        if (fault_healthy_since_s_ < 0.0) {
          fault_healthy_since_s_ = in.now_s;
        }
        const bool hold_done = (in.now_s - fault_healthy_since_s_) >= cfg_.fault_clear_hold_s;
        const bool may_leave = clear_fault_requested_ ||
          ((!latched_software_fault_ || !cfg_.operator_clear_required) && hold_done);
        if (may_leave) {
          clear_fault_requested_ = false;
          latched_software_fault_ = false;
          fault_healthy_since_s_ = -1.0;
          out.desired_drive_mode = 2U;
          if (holding_cargo_) {
            enterState(MissionState::NavToSafeZone, in.now_s);
          } else if (calibrator_.anchored()) {
            enterState(MissionState::ReturnToCenter, in.now_s);
          } else if (reached_pile_) {
            enterState(MissionState::SearchAndServoCargo, in.now_s);
          } else {
            enterState(MissionState::StartupPrep, in.now_s);
          }
          out.detail = "recovered";
        }
      } else {
        fault_healthy_since_s_ = -1.0;
      }
      break;
    }
  }

  return out;
}

}  // namespace omni_mission
