#include "omni_control/mission/fsm/mission_fsm.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace omni_control_mission
{

OmniMissionStateMachine::OmniMissionStateMachine(MissionConfig cfg)
: cfg_(std::move(cfg))
{
}

double OmniMissionStateMachine::wrapAngle(double rad)
{
  if (!std::isfinite(rad)) {
    return 0.0;
  }
  return std::remainder(rad, 2.0 * kPi);
}

double OmniMissionStateMachine::clampAbs(double v, double limit)
{
  if (!std::isfinite(v) || !(limit > 0.0)) {
    return 0.0;
  }
  return std::max(-limit, std::min(limit, v));
}

Twist2D OmniMissionStateMachine::holonomic(
  double dx, double dy, double yaw, double dyaw) const
{
  const double wz = clampAbs(cfg_.nav_kp_yaw * dyaw, cfg_.nav_max_wz_rad_s);
  if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(yaw)) {
    return {0.0, 0.0, wz};
  }
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double ex_b = c * dx + s * dy;
  const double ey_b = -s * dx + c * dy;
  // 同比例限速，避免斜向移动时两个分量分别饱和，把直线路径拉成弧线。
  const double distance = std::hypot(dx, dy);
  if (!std::isfinite(distance)) {
    return {0.0, 0.0, wz};
  }
  double gain = cfg_.nav_kp_xy;
  if (distance > 0.0 && gain * distance > cfg_.nav_max_speed_mps) {
    gain = std::max(0.0, cfg_.nav_max_speed_mps) / distance;
  }
  return {gain * ex_b, gain * ey_b, wz};
}

bool OmniMissionStateMachine::driveTo(
  MissionOutput & out, const Pose2D & pose, double x, double y, double yaw, bool require_yaw) const
{
  if (!pose.valid || !std::isfinite(pose.x_m) || !std::isfinite(pose.y_m) ||
    !std::isfinite(pose.yaw_rad) || !std::isfinite(x) || !std::isfinite(y) ||
    !std::isfinite(yaw))
  {
    out.twist = {};
    return false;
  }
  const double dx = x - pose.x_m;
  const double dy = y - pose.y_m;
  const double dyaw = require_yaw ? wrapAngle(yaw - pose.yaw_rad) : 0.0;
  const double dist = std::hypot(dx, dy);
  if (!std::isfinite(dist)) {
    out.twist = {};
    return false;
  }
  const bool pos_ok = dist <= cfg_.nav_pos_tol_m;
  const bool yaw_ok = !require_yaw || std::fabs(dyaw) <= cfg_.nav_yaw_tol_rad;
  out.publish_twist = true;
  if (pos_ok && yaw_ok) {
    out.twist = {};
    return true;
  }
  out.twist = holonomic(dx, dy, pose.yaw_rad, dyaw);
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
  const auto previous = state_;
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
    turn_yaw_synced_ = false;
  } else if (next == MissionState::NavToSafeZone) {
    safe_scan_dir_ = 0;
    safe_step_ = SafeStep::Approach;
    detour_ = {};
    safe_field_seq_ = 0U;
  } else if (next == MissionState::AlignSafeHalfZone) {
    align_lost_since_s_ = -1.0;
  } else if (next == MissionState::GraspCargo) {
    grasp_step_ = GraspStep::OpenBeforeGrasp;
    // 返程那次闭爪可能还没回执。留着等它完成，再张开吃入物块。
    if (!(gripper_waiting_ && !gripper_wants_open_)) {
      gripper_attempts_ = 0U;
      gripper_waiting_ = false;
    }
  } else if (next == MissionState::SearchAndServoCargo) {
    servo_track_id_.clear();
    patrol_active_ = false;
    scan_idle_start_s_ = -1.0;
    servo_lock_start_s_ = -1.0;
    cargo_lost_since_s_ = -1.0;
  } else if (next == MissionState::RoiFailRecovery) {
    if (previous == MissionState::SearchAndServoCargo) {
      // 尚未抓取，保留返程闭爪事务。定位后从堆边换视角，避免连续转向越搜越远。
      recover_step_ = arena_pose_.valid ? RecoverStep::Reposition : RecoverStep::TurnAway;
    } else {
      ++consecutive_roi_failures_;
      recover_step_ = RecoverStep::OpenJaws;
      gripper_attempts_ = 0U;
      gripper_waiting_ = false;
    }
    turn_inited_ = false;
    turn_yaw_synced_ = false;
    accum_turn_rad_ = 0.0;
  } else if (next == MissionState::VisualReleaseRetreat) {
    release_step_ = ReleaseStep::VisualApproach;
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
  if (cargo_lost_since_s_ >= 0.0) {
    cargo_lost_since_s_ += paused_s;
  }
  if (align_lost_since_s_ >= 0.0) {
    align_lost_since_s_ += paused_s;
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
  double radius = std::max(cfg_.center_search_standoff_m, 0.25);
  if (state_ == MissionState::RoiFailRecovery) {
    // 对准失败后从堆边向外留出夹取视距，让近侧物块重新进入画面。
    double forward, left;
    if (cfg_.camera.imageToBody(cfg_.cargo_target_x, cfg_.cargo_target_y, forward, left)) {
      radius += std::max(0.0, forward);
    }
  }
  const double offsets[3] = {0.9, -0.9, 0.0};
  const double azimuth = facing + offsets[patrol_slot_ % 3U];
  x = cfg_.pile_x_m - radius * std::cos(azimuth);
  y = cfg_.pile_y_m - radius * std::sin(azimuth);
  yaw = wrapAngle(azimuth);
  clampArenaGoal(x, y);
}

void OmniMissionStateMachine::applyCargoScan(MissionOutput & out, const Pose2D & pose)
{
  out.publish_twist = true;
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
    case MissionState::VisualReleaseRetreat: return "VISUAL_RELEASE_RETREAT";
    case MissionState::PostDropRealignOdom: return "POST_DROP_REALIGN_ODOM";
    case MissionState::ReturnToCenter: return "RETURN_TO_CENTER";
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
        enterState(MissionState::NavToSafeZone, now_s);
      } else if (reached_pile_) {
        enterState(MissionState::SearchAndServoCargo, now_s);
      } else {
        enterState(MissionState::StartupPrep, now_s);
      }
      return true;
    case MissionControlCmd::Pause:
      if (state_ == MissionState::FaultRecovery) {
        // 保留故障和清除条件。故障解除后再冻结恢复步骤，不能因接管结束自行启动。
        paused_ = true;
        return true;
      }
      if (state_ == MissionState::Idle) {
        // 启动前或已暂停时再次暂停：只取消本次自动启动，不覆盖已保存的恢复状态。
        auto_start_consumed_ = true;
        return true;
      }
      // 暂停会打断连续观测。开爪指令尚未发出时必须重新确认，已发出的事务继续等待回执。
      align_streak_ = 0U;
      if (state_ == MissionState::VisualReleaseRetreat &&
        release_step_ == ReleaseStep::OpenGripper && gripper_attempts_ == 0U)
      {
        release_step_ = ReleaseStep::VisualApproach;
      }
      paused_ = true;
      turn_yaw_synced_ = false;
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
      servo_track_id_.clear();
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
      turn_yaw_synced_ = false;
      accum_turn_rad_ = 0.0;
      roi_confirmation_.reset(0U);
      return_close_finished_ = false;
      fault_healthy_since_s_ = -1.0;
      scan_dir_ = 1.0;
      servo_lock_start_s_ = -1.0;
      scan_idle_start_s_ = -1.0;
      cargo_lost_since_s_ = -1.0;
      patrol_active_ = false;
      patrol_slot_ = 0U;
      consecutive_roi_failures_ = 0U;
      clear_fault_requested_ = false;
      auto_start_consumed_ = true;
      latched_software_fault_ = false;
      departure_yaw_set_ = false;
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
  const auto & raw = in.raw_robot_pose;
  if (in.odom_reset) {
    patrol_active_ = false;
    if (state_ == MissionState::Idle && paused_) {
      // 保持 Idle。下次 START 按持物和到堆状态重新进入导航或搜索，弃用失效的子步骤。
      paused_ = false;
      resume_state_ = MissionState::Idle;
      paused_at_s_ = -1.0;
    }
    if (gripper_waiting_) {
      gripper_requires_open_ = true;
    }
    gripper_waiting_ = false;
    calibrator_.reset();
    anchored_pose_ = {};
    arena_pose_ = {};
    if (raw.valid) {
      departure_raw_yaw_ = raw.yaw_rad;
      departure_yaw_set_ = true;
    } else {
      departure_yaw_set_ = false;
    }
    if (state_ != MissionState::Idle && state_ != MissionState::FaultRecovery) {
      state_ = MissionState::FaultRecovery;
      fault_healthy_since_s_ = -1.0;
      out.desired_drive_mode = 0U;
      out.detail = "stm32_odom_reset";
      return out;
    }
  }
  const bool online = in.link_online && raw.valid;
  arena_pose_ = calibrator_.anchored() && online ? calibrator_.toArenaPose(raw) : Pose2D{};

  if (in.operator_override) {
    handleControl(MissionControlCmd::Pause, in.now_s);
    out.desired_drive_mode = 0U;
    out.desired_vision_task = in.active_vision_task;
    out.detail = "operator_override";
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
    out.desired_vision_task = in.active_vision_task.empty() ?
      std::string("seg") : in.active_vision_task;
    if (fault) {
      out.desired_drive_mode = 0U;
      out.request_clear_watchdog = in.watchdog_latched;
      out.detail = in.motor_fault ? "motor_fault" : "watchdog_latched";
    }
    return out;
  }
  if (!online && !fault && state_ == MissionState::StartupPrep) {
    out.detail = "waiting_for_telemetry";
    return out;
  }
  if ((!online || fault) && state_ != MissionState::FaultRecovery) {
    state_ = MissionState::FaultRecovery;
    fault_healthy_since_s_ = -1.0;
    if (gripper_waiting_) {gripper_requires_open_ = true;}
    gripper_waiting_ = false;
    out.request_clear_watchdog = in.watchdog_latched;
    out.desired_drive_mode = 0U;
    out.detail = !online ? "link_offline" : (in.motor_fault ? "motor_fault" : "watchdog_latched");
    return out;
  }
  if (!departure_yaw_set_ && online) {
    departure_yaw_set_ = true;
    // STM32 已对陀螺仪角速度积分。减去出发时的初始航向，不引入 x/y。
    departure_raw_yaw_ = raw.yaw_rad;
  }
  const double yaw_change = wrapAngle(raw.yaw_rad - departure_raw_yaw_);
  const double heading = wrapAngle(cfg_.start_pose.yaw_rad + yaw_change);

  switch (state_) {
    case MissionState::Idle:
      break;

    case MissionState::StartupPrep:
      prepareStart(in, out);
      break;
    case MissionState::TransitToPile:
      transitToPile(in, out, yaw_change);
      break;
    case MissionState::ScatterPile:
      scatterPile(in, out, raw);
      break;
    case MissionState::SearchAndServoCargo:
      searchCargo(in, out);
      break;
    case MissionState::GraspCargo:
      graspCargo(in, out);
      break;
    case MissionState::ConfirmCargoRoi:
      confirmCargo(in, out);
      break;
    case MissionState::RoiFailRecovery:
      recoverGrasp(in, out, raw);
      break;
    case MissionState::NavToSafeZone:
      navigateToSafeZone(in, out, heading);
      break;
    case MissionState::AlignSafeHalfZone:
      alignSafeHalf(in, out, raw);
      break;
    case MissionState::VisualReleaseRetreat:
      releaseAndRetreat(in, out);
      break;
    case MissionState::PostDropRealignOdom:
      realignOdometry(in, out, raw);
      break;
    case MissionState::ReturnToCenter:
      returnToCenter(in, out);
      break;
    case MissionState::FaultRecovery:
      recoverFault(in, out, online);
      break;
  }

  return out;
}

void OmniMissionStateMachine::prepareStart(const MissionInput & in, MissionOutput & out)
{
  out.desired_vision_task = "seg";
  const auto result = runGripper(out, in, !cfg_.keep_closed_while_moving);
  if (result == GripperWait::Success) {
    gripper_is_closed_ = cfg_.keep_closed_while_moving;
    gripper_requires_open_ = false;
    enterState(MissionState::TransitToPile, in.now_s);
    out.detail = "transit_to_pile";
  } else if (result == GripperWait::Failed) {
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
    if (in.imu_ready) {
      out.twist.wz = clampAbs(-cfg_.nav_kp_yaw * yaw_change, cfg_.nav_max_wz_rad_s);
    }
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
  const bool spun = in.imu_ready ? remaining <= cfg_.nav_yaw_tol_rad :
    elapsed * std::fabs(rate) >= cfg_.scatter_spin_angle_rad;
  out.publish_twist = true;
  if (spun || elapsed >= cfg_.scatter_timeout_s) {
    enterState(MissionState::SearchAndServoCargo, in.now_s);
    out.detail = spun ? "scatter_done" : "scatter_timeout";
  } else {
    out.twist.vx = cfg_.scatter_spin_vx_mps;
    out.twist.wz = in.imu_ready ?
      std::copysign(std::min(std::fabs(rate), cfg_.nav_kp_yaw * remaining), rate) : rate;
    out.detail = "scattering";
  }
}

void OmniMissionStateMachine::recoverFault(const MissionInput & in, MissionOutput & out, bool online)
{
  out.desired_drive_mode = 0U;
  if (holding_cargo_) {
    out.desired_vision_task = (calibrator_.anchored() && cfg_.blue_avoid_enabled) ? "seg" : "field";
  } else {
    out.desired_vision_task = "seg";
  }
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
      if (paused_) {
        handleControl(MissionControlCmd::Pause, in.now_s);
        out.desired_drive_mode = 0U;
        out.detail = "paused_after_fault";
      } else {
        out.detail = "recovered";
      }
    }
  } else {
    fault_healthy_since_s_ = -1.0;
  }
}

}  // namespace omni_control_mission
