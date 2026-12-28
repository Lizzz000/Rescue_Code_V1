#include "omni_control/mission/fsm/mission_fsm.hpp"

#include <algorithm>
#include <cmath>

namespace omni_control_mission
{

bool OmniMissionStateMachine::driveToPatrolPoint(MissionOutput & out)
{
  double x, y, yaw;
  patrolGoal(x, y, yaw);
  if (!driveTo(out, arena_pose_, x, y, yaw, true)) {
    return false;
  }
  search_.patrol_slot = (search_.patrol_slot + 1U) % 3U;
  return true;
}

void OmniMissionStateMachine::searchCargo(const MissionInput & in, MissionOutput & out)
{
  out.desired_vision_task = "seg";
  const auto stale_servo_lock = [&]() {
    if (search_.servo_lock_start_s < 0.0 || search_.cargo_lost_since_s < 0.0) {
      return false;
    }
    const double lost_for = in.now_s - search_.cargo_lost_since_s;
    return lost_for >= cfg_.cargo_servo_timeout_s ||
           (lost_for >= 1.0 && (in.now_s - search_.servo_lock_start_s) >= cfg_.cargo_servo_timeout_s);
  };
  const bool vision_ready = in.active_vision_task == "seg" && in.raw_detections_fresh && in.target_valid;
  CargoDecision decision{};
  if (vision_ready) {
    decision = evaluateCargoPolicy(in.target_class_id, cfg_.cargo_ids, trip_phase_);
  }
  if (!vision_ready || !decision.accepted) {
    delivery_.align_confirm_count = 0U;
    // 空检测帧仍可巡查。相机断流时停车，恢复后先在当前位置重新观察。
    if (in.active_vision_task != "seg" || !in.raw_detections_fresh) {
      search_.patrol_active = false;
      search_.scan_idle_start_s = -1.0;
      search_.servo_lock_start_s = -1.0;
      search_.cargo_lost_since_s = -1.0;
      out.publish_twist = true;
      out.detail = "waiting_for_seg";
      return;
    }
    if (!search_.patrol_active && search_.servo_lock_start_s >= 0.0) {
      if (search_.cargo_lost_since_s < 0.0) {
        search_.cargo_lost_since_s = in.now_s;
      }
      if ((in.now_s - search_.cargo_lost_since_s) < 0.15) {
        out.publish_twist = true;
        out.twist = {};
        out.detail = "cargo_lost_grace";
        return;
      }
      // 结束停车等待后可以扫描。持续丢失满一轮或失锁 >= 1 s 且总锁定已超限时放弃本次计时，避免新目标触发假超时。
      if (stale_servo_lock()) {
        search_.servo_lock_start_s = -1.0;
        search_.cargo_lost_since_s = -1.0;
      }
    }
    if (!arena_pose_.valid) {search_.patrol_active = false;}
    if (!search_.patrol_active) {
      if (search_.scan_idle_start_s < 0.0) {search_.scan_idle_start_s = in.now_s;}
      if (arena_pose_.valid && in.now_s - search_.scan_idle_start_s >= cfg_.search_patrol_period_s) {
        search_.servo_lock_start_s = -1.0;
        search_.cargo_lost_since_s = -1.0;
        search_.patrol_active = true;
        search_.patrol_start_s = in.now_s;
      }
    }
    if (search_.patrol_active) {
      if (in.now_s - search_.patrol_start_s >= cfg_.cargo_servo_timeout_s) {
        search_.patrol_active = false;
        search_.patrol_slot = (search_.patrol_slot + 1U) % 3U;
        search_.scan_idle_start_s = in.now_s;
        applyCargoScan(out, arena_pose_);
        out.detail = "patrol_timeout";
      } else if (driveToPatrolPoint(out)) {
        search_.patrol_active = false;
        search_.scan_idle_start_s = in.now_s;
        out.detail = "patrol_arrived";
      } else {
        out.detail = "search_patrol";
      }
      return;
    }
    applyCargoScan(out, arena_pose_);
    out.detail = vision_ready ? "skipping_ineligible" : "scanning";
    return;
  }
  search_.patrol_active = false;
  search_.scan_idle_start_s = -1.0;
  if (stale_servo_lock()) {
    search_.servo_lock_start_s = -1.0;
  }
  search_.cargo_lost_since_s = -1.0;
  // 换轨只清空连续对准帧。交替追逐相邻目标时不能反复延长本轮伺服时限。
  if (search_.servo_track_id != in.target_track_id) {
    search_.servo_track_id = in.target_track_id;
    delivery_.align_confirm_count = 0U;
  }
  // 第一帧就落在容差内时也已开始锁定，短暂遮挡不能马上转入旋转搜索。
  if (search_.servo_lock_start_s < 0.0) {
    search_.servo_lock_start_s = in.now_s;
  }
  locked_cargo_ = in.target_class_id;
  delivery_.drop_side = decision.drop_side;
  const double ex = in.target_norm_x - cfg_.cargo_target_x;
  const double ey = cfg_.cargo_target_y - in.target_norm_y;
  const bool aligned = std::fabs(ex) <= cfg_.cargo_align_tol_x &&
    std::fabs(ey) <= cfg_.cargo_align_tol_y;
  if (aligned && confirmAlignment(in.target_seq, cfg_.cargo_align_confirm_frames)) {
    enterState(MissionState::GraspCargo, in.now_s);
    out.publish_twist = true;
    out.twist = {};
    out.detail = "cargo_aligned";
    return;
  }
  if ((in.now_s - search_.servo_lock_start_s) >= cfg_.cargo_servo_timeout_s) {
    enterState(MissionState::RoiFailRecovery, in.now_s);
    out.publish_twist = true;
    out.twist = {};
    out.detail = "cargo_servo_timeout";
    return;
  }
  out.publish_twist = true;
  out.detail = aligned ? "confirm_cargo_align" : "cargo_servo";
  if (aligned) {
    out.twist = {};
    return;
  }
  delivery_.align_confirm_count = 0U;
  // 物块与夹取参考点在同一高度平面。以米为单位闭环，远近处的相同横移用同一增益。
  double forward, left, target_forward, target_left;
  if (!cfg_.camera.imageToBody(in.target_norm_x, in.target_norm_y, forward, left) ||
    !cfg_.camera.imageToBody(cfg_.cargo_target_x, cfg_.cargo_target_y, target_forward, target_left))
  {
    out.detail = "waiting_for_cargo_projection";
    return;
  }
  double vx = cfg_.servo_kp_cargo * (forward - target_forward);
  double vy = cfg_.servo_kp_cargo * (left - target_left);
  // 横差大时先侧移，接近中心后平滑加入前进分量。后退不会把物块推远。
  const double gate = cfg_.cargo_lateral_gate_norm;
  if (vx > 0.0 && std::isfinite(gate) && gate > 0.0) {
    if (std::fabs(ex) >= gate) {
      vx = 0.0;
    } else {
      const double u = std::clamp((gate - std::fabs(ex)) / (0.35 * gate), 0.0, 1.0);
      vx *= u * u * (3.0 - 2.0 * u);
    }
  }
  const double speed = std::hypot(vx, vy);
  if (speed > cfg_.servo_max_cargo_mps && speed > 1e-9) {
    const double s = cfg_.servo_max_cargo_mps / speed;
    vx *= s;
    vy *= s;
  }
  out.twist.vx = vx;
  out.twist.vy = vy;
}

void OmniMissionStateMachine::graspCargo(const MissionInput & in, MissionOutput & out)
{
  out.desired_vision_task = "seg";
  // 已发出的夹爪事务继续等回执。失去分割输入后，下一次进爪必须重新锁定。
  if ((in.active_vision_task != "seg" || !in.raw_detections_fresh) && !gripper_.waiting) {
    enterState(MissionState::SearchAndServoCargo, in.now_s);
    out.publish_twist = true;
    out.detail = "waiting_for_seg";
    return;
  }
  if (gripper_.grasp_step == GraspStep::OpenBeforeGrasp) {
    if (gripper_.waiting && !gripper_.wants_open) {
      const auto cruise = runGripper(out, in, false);
      if (cruise == GripperWait::Success) {
        gripper_.is_closed = true;
        gripper_.attempts = 0U;
        gripper_.waiting = false;
      } else if (cruise == GripperWait::Failed) {
        gripper_.is_closed = false;
        gripper_.requires_open = true;
        gripper_.attempts = 0U;
        gripper_.waiting = false;
      } else {
        out.detail = "closing_for_cruise";
        return;
      }
    }
    if (!gripper_.is_closed && !gripper_.requires_open) {
      gripper_.grasp_step = GraspStep::AdvanceIngest;
      phase_start_s_ = in.now_s;
      gripper_.attempts = 0U;
      gripper_.waiting = false;
    } else {
      const auto result = runGripper(out, in, true);
      if (result == GripperWait::Success) {
        gripper_.is_closed = false;
        gripper_.requires_open = false;
        gripper_.grasp_step = GraspStep::AdvanceIngest;
        phase_start_s_ = in.now_s;
        gripper_.attempts = 0U;
        gripper_.waiting = false;
        out.detail = "grasp_advance";
      } else if (result == GripperWait::Failed) {
        latchFault(out, "grasp_open_failed");
      } else {
        out.detail = "opening_before_grasp";
      }
      return;
    }
  }
  if (gripper_.grasp_step == GraspStep::AdvanceIngest) {
    if (cfg_.grasp_advance_duration_s > 0.0 &&
      (in.now_s - phase_start_s_) < cfg_.grasp_advance_duration_s)
    {
      out.publish_twist = true;
      out.twist.vx = cfg_.grasp_advance_speed_mps;
      out.detail = "grasp_advance";
      return;
    }
    gripper_.grasp_step = GraspStep::CloseJaws;
    gripper_.attempts = 0U;
    gripper_.waiting = false;
  }
  if (gripper_.grasp_step == GraspStep::CloseJaws) {
    gripper_.unverified_grasp = true;
    const auto result = runGripper(out, in, false);
    if (result == GripperWait::Success) {
      gripper_.is_closed = true;
      enterState(MissionState::ConfirmCargoRoi, in.now_s);
      roi_confirmation_.reset(in.raw_detections_seq);
      out.detail = "confirm_roi";
    } else if (result == GripperWait::Failed) {
      clearGripper(out);
      enterState(MissionState::RoiFailRecovery, in.now_s);
      out.detail = "grasp_close_failed";
    } else {
      out.detail = "closing_gripper";
    }
  }
}

void OmniMissionStateMachine::confirmCargo(const MissionInput & in, MissionOutput & out)
{
  out.desired_vision_task = "seg";
  out.detail = "confirm_roi";
  if ((in.now_s - phase_start_s_) >= cfg_.roi_timeout_s) {
    enterState(MissionState::RoiFailRecovery, in.now_s);
    out.detail = "roi_timeout";
    return;
  }
  const bool usable = in.raw_detections_fresh && in.active_vision_task == "seg";
  if (!roi_confirmation_.takeFrame(in.raw_detections_seq, usable)) {
    return;
  }
  const RoiVerdict verdict = RoiVerifier::verifyGripperRoi(
    in.raw_detections, cfg_.roi, cfg_.camera, cfg_.gripper_region, cfg_.roi_min_confidence,
    cfg_.cargo_ids, trip_phase_, cfg_.first_trip_single_green, cfg_.max_targets_per_trip);
  if (verdict.blue_present) {
    enterState(MissionState::RoiFailRecovery, in.now_s);
    out.detail = verdict.reason;
    return;
  }
  if (roi_confirmation_.recordVote(verdict, cfg_.roi_min_pass_frames)) {
    acceptCargo(verdict.drop_side, verdict.supply_count, in.now_s);
    out.detail = "roi_passed";
    return;
  }
  if (roi_confirmation_.sampled() >= cfg_.roi_confirm_frames) {
    enterState(MissionState::RoiFailRecovery, in.now_s);
    out.detail = verdict.reason != nullptr ? verdict.reason : "roi_rejected";
  }
}

void OmniMissionStateMachine::recoverGrasp(const MissionInput & in, MissionOutput & out, const Pose2D & raw)
{
  out.desired_vision_task = "seg";
  if ((in.active_vision_task != "seg" || !in.raw_detections_fresh) && !gripper_.waiting) {
    out.publish_twist = true;
    out.detail = "waiting_for_seg";
    return;
  }
  if (search_.recover_step == RecoverStep::Reposition) {
    if (arena_pose_.valid && in.now_s - phase_start_s_ < cfg_.cargo_servo_timeout_s) {
      out.detail = "cargo_reposition";
      if (driveToPatrolPoint(out)) {
        finishRecoveryToSearch(in.now_s);
        out.detail = "patrol_arrived";
      }
      return;
    }
    search_.recover_step = RecoverStep::TurnAway;
  }
  if (search_.recover_step == RecoverStep::OpenJaws) {
    const auto result = runGripper(out, in, true);
    if (result == GripperWait::Success) {
      gripper_.is_closed = false;
      gripper_.requires_open = false;
      gripper_.unverified_grasp = false;
      search_.recover_step = RecoverStep::Retreat;
      phase_start_s_ = in.now_s;
      gripper_.attempts = 0U;
      gripper_.waiting = false;
      out.detail = "roi_fail_retreat";
    } else if (result == GripperWait::Failed) {
      latchFault(out, "roi_recover_open_failed");
    } else {
      out.detail = "roi_fail_open";
    }
    return;
  }
  if (search_.recover_step == RecoverStep::Retreat) {
    out.publish_twist = true;
    if ((in.now_s - phase_start_s_) >= cfg_.roi_fail_retreat_duration_s) {
      out.twist = {};
      search_.recover_step = RecoverStep::CloseJaws;
      gripper_.attempts = 0U;
      gripper_.waiting = false;
      out.detail = "roi_fail_close";
    } else {
      const double side = (search_.consecutive_roi_failures % 2U == 1U) ? 1.0 : -1.0;
      out.twist.vx = -cfg_.roi_fail_retreat_speed_mps;
      out.twist.vy = side * cfg_.roi_fail_strafe_speed_mps;
      out.detail = "roi_fail_retreat";
    }
    return;
  }
  if (search_.recover_step == RecoverStep::CloseJaws) {
    if (!cfg_.keep_closed_while_moving) {
      gripper_.is_closed = false;
      search_.recover_step = RecoverStep::TurnAway;
      turn_inited_ = false;
      accum_turn_rad_ = 0.0;
      phase_start_s_ = in.now_s;
      out.detail = "roi_fail_turn";
    } else {
      const auto result = runGripper(out, in, false);
      if (result == GripperWait::Success) {
        gripper_.is_closed = true;
        search_.recover_step = RecoverStep::TurnAway;
        turn_inited_ = false;
        accum_turn_rad_ = 0.0;
        phase_start_s_ = in.now_s;
        gripper_.waiting = false;
        out.detail = "roi_fail_turn";
      } else if (result == GripperWait::Failed) {
        gripper_.is_closed = false;
        gripper_.requires_open = true;
        latchFault(out, "roi_recover_close_failed");
      } else {
        out.detail = "roi_fail_close";
      }
      return;
    }
  }
  if (search_.recover_step == RecoverStep::TurnAway) {
    if (std::fabs(cfg_.roi_fail_turn_away_rad) <= 1e-3) {
      finishRecoveryToSearch(in.now_s);
      out.detail = "roi_fail_search";
      return;
    }
    if (!turn_inited_) {
      last_turn_yaw_ = raw.yaw_rad;
      accum_turn_rad_ = 0.0;
      turn_inited_ = true;
      turn_yaw_synced_ = true;
      phase_start_s_ = in.now_s;
    } else {
      if (!turn_yaw_synced_) {
        last_turn_yaw_ = raw.yaw_rad;
        turn_yaw_synced_ = true;
      }
      accum_turn_rad_ += wrapAngle(raw.yaw_rad - last_turn_yaw_);
      last_turn_yaw_ = raw.yaw_rad;
    }
    const double rate = cfg_.scan_wz_rad_s > 0.2 ? cfg_.scan_wz_rad_s : 0.2;
    const double err = cfg_.roi_fail_turn_away_rad - accum_turn_rad_;
    const double needed = std::fabs(cfg_.roi_fail_turn_away_rad) / rate + 0.4;
    const double limit = needed > 1.0 ? needed : 1.0;
    const bool timed = (in.now_s - phase_start_s_) >= limit;
    out.publish_twist = true;
    if (std::fabs(err) <= cfg_.nav_yaw_tol_rad || timed) {
      out.twist = {};
      finishRecoveryToSearch(in.now_s);
      out.detail = "roi_fail_search";
    } else {
      out.twist.wz = clampAbs(cfg_.nav_kp_yaw * err, cfg_.nav_max_wz_rad_s);
      out.detail = "roi_fail_turn";
    }
  }
}

}  // namespace omni_control_mission
