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

void OmniMissionStateMachine::resetVisionConfirmation(std::uint32_t detections_seq)
{
  // 同一控制周期内可能已经收到故障后的正常帧，仍需隔开前后两次会话的投票。
  delivery_.align_confirm_count = 0U;
  roi_confirmation_.reset(detections_seq);
  if (delivery_.release_step == ReleaseStep::OpenGripper && gripper_.attempts == 0U) {
    delivery_.release_step = ReleaseStep::VisualApproach;
  }
}

void OmniMissionStateMachine::latchFault(MissionOutput & out, const char * why)
{
  fault_.software_fault = why;
  fault_.fault_healthy_since_s = -1.0;
  gripper_.waiting = false;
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
  delivery_.align_confirm_count = 0U;
  delivery_.last_align_seq = 0U;
  if (next == MissionState::StartupPrep) {
    gripper_.attempts = 0U;
    gripper_.waiting = false;
  } else if (next == MissionState::TransitToPile) {
    last_transit_s_ = -1.0;
  } else if (next == MissionState::ScatterPile) {
    scatter_inited_ = false;
    turn_yaw_synced_ = false;
  } else if (next == MissionState::NavToSafeZone) {
    delivery_.safe_scan_dir = 0;
    delivery_.safe_seek_start_s = -1.0;
    delivery_.reacquire_min_elapsed = false;
    delivery_.safe_step = SafeStep::Approach;
    delivery_.detour = {};
    delivery_.safe_field_seq = 0U;
  } else if (next == MissionState::AlignSafeHalfZone) {
    delivery_.align_lost_since_s = -1.0;
  } else if (next == MissionState::GraspCargo) {
    gripper_.grasp_step = GraspStep::OpenBeforeGrasp;
    // 返程那次闭爪可能还没回执。留着等它完成，再张开吃入物块。
    if (gripper_.waiting && !gripper_.wants_open) {
      gripper_.attempts = 2U;
    } else {
      gripper_.attempts = 0U;
      gripper_.waiting = false;
    }
  } else if (next == MissionState::SearchAndServoCargo) {
    gripper_.pending_post_drop_clear = false;
    search_.servo_track_id.clear();
    search_.patrol_active = false;
    search_.scan_idle_start_s = -1.0;
    search_.servo_lock_start_s = -1.0;
    search_.cargo_lost_since_s = -1.0;
  } else if (next == MissionState::RoiFailRecovery) {
    if (previous == MissionState::SearchAndServoCargo) {
      // 尚未抓取，保留返程闭爪事务。定位后从堆边换视角，避免连续转向越搜越远。
      search_.recover_step = arena_pose_.valid ? RecoverStep::Reposition : RecoverStep::TurnAway;
    } else {
      ++search_.consecutive_roi_failures;
      search_.recover_step = RecoverStep::OpenJaws;
      gripper_.attempts = 0U;
      gripper_.waiting = false;
    }
    turn_inited_ = false;
    turn_yaw_synced_ = false;
    accum_turn_rad_ = 0.0;
  } else if (next == MissionState::VisualReleaseRetreat) {
    delivery_.release_step = ReleaseStep::VisualApproach;
    gripper_.attempts = 0U;
    gripper_.waiting = false;
  } else if (next == MissionState::ReturnToCenter) {
    delivery_.drop_side = DropSide::None;
    locked_cargo_.clear();
    delivery_.confirmed_supply_delta = 0U;
    gripper_.return_close_finished = !cfg_.keep_closed_while_moving || gripper_.is_closed;
    if (!gripper_.return_close_finished) {
      gripper_.attempts = 0U;
      gripper_.waiting = false;
    }
  }
}

void OmniMissionStateMachine::shiftActiveTimers(double paused_s)
{
  if (!(paused_s > 0.0)) {
    return;
  }
  phase_start_s_ += paused_s;
  gripper_.shiftTimers(paused_s);
  search_.shiftTimers(paused_s);
  delivery_.shiftTimers(paused_s);
  fault_.shiftTimers(paused_s);
  if (last_transit_s_ >= 0.0) {last_transit_s_ += paused_s;}

}

void OmniMissionStateMachine::acceptCargo(
  DropSide side, std::uint32_t supply_delta, double now_s)
{
  gripper_.unverified_grasp = false;
  holding_cargo_ = true;
  delivery_.drop_side = side;
  delivery_.confirmed_supply_delta = supply_delta;
  search_.consecutive_roi_failures = 0U;
  enterState(MissionState::NavToSafeZone, now_s);
}

void OmniMissionStateMachine::finishRecoveryToSearch(double now_s)
{
  holding_cargo_ = false;
  delivery_.drop_side = DropSide::None;
  locked_cargo_.clear();
  delivery_.confirmed_supply_delta = 0U;
  enterState(MissionState::SearchAndServoCargo, now_s);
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
      if (fault_.paused) {
        shiftActiveTimers(now_s - fault_.pause_started_s);
        state_ = fault_.resume_state;
        fault_.resume_state = MissionState::Idle;
        fault_.paused = false;
        fault_.pause_started_s = -1.0;
        return true;
      }
      if (holding_cargo_) {
        enterState(MissionState::NavToSafeZone, now_s);
      } else if (gripper_.unverified_grasp) {
        enterState(MissionState::RoiFailRecovery, now_s);
      } else if (reached_pile_) {
        enterState(MissionState::SearchAndServoCargo, now_s);
      } else {
        enterState(MissionState::StartupPrep, now_s);
      }
      return true;
    case MissionControlCmd::Pause:
      if (state_ == MissionState::FaultRecovery) {
        // 保留故障和清除条件。故障解除后再冻结恢复步骤，不能因接管结束自行启动。
        fault_.paused = true;
        return true;
      }
      if (state_ == MissionState::Idle) {
        // 启动前或已暂停时再次暂停：只取消本次自动启动，不覆盖已保存的恢复状态。
        auto_start_consumed_ = true;
        return true;
      }
      // 暂停会打断连续观测。开爪指令尚未发出时必须重新确认，已发出的事务继续等待回执。
      delivery_.align_confirm_count = 0U;
      if (state_ == MissionState::VisualReleaseRetreat &&
        delivery_.release_step == ReleaseStep::OpenGripper && gripper_.attempts == 0U)
      {
        delivery_.release_step = ReleaseStep::VisualApproach;
      }
      fault_.paused = true;
      turn_yaw_synced_ = false;
      fault_.resume_state = state_;
      fault_.pause_started_s = now_s;
      auto_start_consumed_ = true;
      state_ = MissionState::Idle;
      return true;
    case MissionControlCmd::Reset: {
      state_ = MissionState::Idle;
      const auto last_seq = gripper_.cmd_seq;
      gripper_.reset();
      gripper_.cmd_seq = last_seq;
      search_.reset();
      delivery_.reset();
      fault_.reset();
      trip_phase_ = TripPhase::First;
      locked_cargo_.clear();
      delivered_supply_count_ = 0U;
      delivered_total_count_ = 0U;
      left_half_visits_ = 0U;
      right_half_visits_ = 0U;
      holding_cargo_ = false;
      calibrator_.reset();
      anchored_pose_ = {};
      arena_pose_ = {};
      initial_elapsed_s_ = 0.0;
      last_transit_s_ = -1.0;
      reached_pile_ = false;
      scatter_inited_ = false;
      turn_inited_ = false;
      turn_yaw_synced_ = false;
      accum_turn_rad_ = 0.0;
      roi_confirmation_.reset(0U);
      auto_start_consumed_ = true;
      departure_yaw_set_ = false;
      return true;
    }
    case MissionControlCmd::ClearFault:
      if (state_ != MissionState::FaultRecovery) {
        return false;
      }
      fault_.clear_fault_requested = true;
      return true;
  }
  return false;
}

MissionOutput OmniMissionStateMachine::step(const MissionInput & in)
{
  MissionOutput out;
  const auto & raw = in.raw_robot_pose;
  if (in.odom_reset) {
    search_.patrol_active = false;
    if (state_ == MissionState::Idle && fault_.paused) {
      // 保持 Idle。下次 START 按持物和到堆状态重新进入导航或搜索，弃用失效的子步骤。
      fault_.paused = false;
      fault_.resume_state = MissionState::Idle;
      fault_.pause_started_s = -1.0;
    }
    if (gripper_.waiting) {
      gripper_.requires_open = true;
    }
    gripper_.waiting = false;
    calibrator_.reset();
    delivery_.heading_ref_lost = true;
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
      fault_.fault_healthy_since_s = -1.0;
      out.desired_drive_mode = 0U;
      out.desired_vision_task = faultVisionTask();
      out.detail = "stm32_odom_reset";
      return out;
    }
  }
  const bool online = in.link_online && raw.valid;
  arena_pose_ = calibrator_.anchored() && online ? calibrator_.toArenaPose(raw) : Pose2D{};

  if (in.operator_override) {
    handleControl(MissionControlCmd::Pause, in.now_s);
    fault_.fault_healthy_since_s = -1.0;
    out.desired_drive_mode = 0U;
    out.desired_vision_task = in.active_vision_task.empty() ? "seg" : in.active_vision_task;
    out.detail = "operator_override";
    return out;
  }

  const bool fault = in.watchdog_latched || in.motor_fault || (online && !in.imu_ready);
  const char * fault_detail = in.motor_fault ? "motor_fault" :
    (in.watchdog_latched ? "watchdog_latched" : "imu_unavailable");
  if (state_ == MissionState::Idle && cfg_.auto_start && !auto_start_consumed_ &&
    online && !fault)
  {
    auto_start_consumed_ = true;
    enterState(MissionState::StartupPrep, in.now_s);
  }
  // 空闲和暂停时没有需要恢复的任务，不能因清故障而自动出发。
  if (state_ == MissionState::Idle) {
    out.desired_drive_mode = 0U;
    out.desired_vision_task = in.active_vision_task.empty() ?
      std::string("seg") : in.active_vision_task;
    if (fault) {
      out.request_clear_watchdog = in.watchdog_latched;
      out.detail = fault_detail;
    }
    return out;
  }
  if (!online && !fault && state_ == MissionState::StartupPrep) {
    out.desired_drive_mode = 0U;
    out.desired_vision_task = "seg";
    out.detail = "waiting_for_telemetry";
    return out;
  }
  if ((!online || fault) && state_ != MissionState::FaultRecovery) {
    state_ = MissionState::FaultRecovery;
    fault_.fault_healthy_since_s = -1.0;
    if (gripper_.waiting) {gripper_.requires_open = true;}
    gripper_.waiting = false;
    out.request_clear_watchdog = in.watchdog_latched;
    out.desired_drive_mode = 0U;
    out.desired_vision_task = faultVisionTask();
    out.detail = !online ? "link_offline" : fault_detail;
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
      if (!online || fault) {
        out.detail = !online ? "link_offline" : fault_detail;
      } else {
        out.detail = fault_.software_fault.empty() ? "waiting_for_recovery" : fault_.software_fault;
      }
      recoverFault(in, out, online);
      break;
  }

  return out;
}

const char * OmniMissionStateMachine::faultVisionTask() const
{
  const bool avoid_blue = calibrator_.anchored() && cfg_.blue_avoid_enabled;
  return holding_cargo_ && !avoid_blue ? "field" : "seg";
}

void OmniMissionStateMachine::recoverFault(const MissionInput & in, MissionOutput & out, bool online)
{
  out.desired_drive_mode = 0U;
  out.desired_vision_task = faultVisionTask();
  if (in.watchdog_latched) {
    out.request_clear_watchdog = true;
    fault_.fault_healthy_since_s = -1.0;
  } else if (online && in.imu_ready && !in.motor_fault) {
    if (fault_.fault_healthy_since_s < 0.0) {
      fault_.fault_healthy_since_s = in.now_s;
    }
    const bool hold_done = (in.now_s - fault_.fault_healthy_since_s) >= cfg_.fault_clear_hold_s;
    const bool needs_clear = fault_.startup_rejected ||
      (!fault_.software_fault.empty() && cfg_.operator_clear_required);
    const bool may_leave = needs_clear ? (fault_.clear_fault_requested && hold_done) :
      (fault_.clear_fault_requested || hold_done);
    if (may_leave) {
      fault_.clear_fault_requested = false;
      fault_.startup_rejected = false;
      fault_.software_fault.clear();
      fault_.fault_healthy_since_s = -1.0;
      out.desired_drive_mode = 2U;
      if (holding_cargo_) {
        enterState(MissionState::NavToSafeZone, in.now_s);
      } else if (gripper_.unverified_grasp) {
        enterState(MissionState::RoiFailRecovery, in.now_s);
      } else if (calibrator_.anchored()) {
        enterState(MissionState::ReturnToCenter, in.now_s);
      } else if (reached_pile_) {
        enterState(MissionState::SearchAndServoCargo, in.now_s);
      } else {
        enterState(MissionState::StartupPrep, in.now_s);
        out.desired_drive_mode = 0U;
      }
      if (fault_.paused) {
        handleControl(MissionControlCmd::Pause, in.now_s);
        out.desired_drive_mode = 0U;
        out.detail = "paused_after_fault";
      } else {
        out.detail = "recovered";
      }
    }
  } else {
    fault_.fault_healthy_since_s = -1.0;
  }
}

}  // namespace omni_control_mission
