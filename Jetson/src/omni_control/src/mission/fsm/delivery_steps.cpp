#include "omni_control/mission/fsm/mission_fsm.hpp"
#include "omni_control/mission/rules/transport_policy.hpp"
#include "omni_control/mission/vision/blue_avoidance.hpp"

#include <algorithm>
#include <cmath>

namespace omni_control_mission
{
namespace
{
struct ZoneCenter
{
  bool visible;
  double x, y;
  double target_x, target_y;
};

ZoneCenter selectedHalf(const MissionInput & in, const MissionConfig & cfg, DropSide side)
{
  if (side == DropSide::Right) {
    return {in.right_valid, in.right_norm_x, in.right_norm_y,
      cfg.right_half_target_x, cfg.right_half_target_y};
  }
  return {in.left_valid, in.left_norm_x, in.left_norm_y,
    cfg.left_half_target_x, cfg.left_half_target_y};
}

ZoneCenter wholeZone(const MissionInput & in, const MissionConfig & cfg)
{
  return {in.whole_valid, in.whole_norm_x, in.whole_norm_y, cfg.whole_target_x, cfg.whole_target_y};
}

void approachZone(
  MissionOutput & out, const MissionConfig & cfg, const ZoneCenter & zone, double yaw_error)
{
  out.publish_twist = true;
  double forward, left;
  if (!cfg.camera.dockOffset(zone.x, zone.y, zone.target_x, zone.target_y, yaw_error, forward, left)) {
    // 远处射线未落到地面时仍可按原图像误差靠近。
    forward = zone.target_y - zone.y;
    left = zone.target_x - zone.x;
  }
  double gain = cfg.servo_kp_zone;
  const double distance = std::hypot(forward, left);
  if (gain * distance > cfg.servo_max_zone_mps) {
    gain = cfg.servo_max_zone_mps / distance;
  }
  out.twist.vx = gain * forward;
  out.twist.vy = gain * left;
  out.twist.wz = std::clamp(cfg.nav_kp_yaw * yaw_error, -cfg.nav_max_wz_rad_s, cfg.nav_max_wz_rad_s);
}
}  // namespace

void OmniMissionStateMachine::seekFirstSafeZone(const MissionInput & in, MissionOutput & out, double heading)
{
  out.desired_vision_task = "field";
  // 先按陀螺仪沿最短方向转向己方，避免把背向时看到的色框当作投放区。
  out.publish_twist = true;
  const double error = wrapAngle(cfg_.safe_zone_pose.yaw_rad - heading);
  const double max_rate = std::min(cfg_.safe_search_wz_rad_s, cfg_.nav_max_wz_rad_s);
  const auto half = selectedHalf(in, cfg_, drop_side_);
  const bool field = in.active_vision_task == "field";
  // 进入己方搜索扇区后看到目标半区，就让视觉同时处理转向和平移。
  const bool direct = field && half.visible && std::fabs(error) <= cfg_.safe_search_half_angle_rad;
  if (safe_scan_dir_ == 0) {
    if (in.imu_ready && !direct && std::fabs(error) > cfg_.nav_yaw_tol_rad) {
      out.twist.wz = clampAbs(cfg_.nav_kp_yaw * error, max_rate);
      out.detail = "turn_to_safe_zone";
      return;
    }
    // 粗转完成后由画面修正摆车偏差，不再反复拉回名义航向。
    safe_scan_dir_ = drop_side_ == DropSide::Left ? 1 : -1;
  }
  if (!field) {
    out.detail = "waiting_for_field";
  } else if (half.visible) {
    enterState(MissionState::AlignSafeHalfZone, in.now_s);
    out.detail = "align_half";
  } else if (in.whole_valid) {
    approachZone(out, cfg_, wholeZone(in, cfg_), in.field_yaw_error_rad);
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
}

void OmniMissionStateMachine::navigateToSafeZone(const MissionInput & in, MissionOutput & out, double heading)
{
  if (!calibrator_.anchored()) {
    seekFirstSafeZone(in, out, heading);
    return;
  }

  double goal_x = 0.0;
  double goal_y = 0.0;
  double goal_yaw = 0.0;
  halfGoal(goal_x, goal_y, goal_yaw);
  out.publish_twist = true;
  if (safe_step_ != SafeStep::WaitField) {
    out.desired_vision_task = (cfg_.blue_avoid_enabled && !safe_seg_skipped_) ? "seg" : "field";
    if (cfg_.blue_avoid_enabled && !safe_seg_skipped_ && !detour_.active) {
      if (in.active_vision_task != "seg" || !in.raw_detections_fresh) {
        if (safe_wait_since_s_ < 0.0) {
          safe_wait_since_s_ = in.now_s;
        }
        if ((in.now_s - safe_wait_since_s_) < cfg_.safe_wait_seg_timeout_s) {
          out.detail = "waiting_for_seg";
          return;
        }
        safe_seg_skipped_ = true;
        safe_wait_since_s_ = -1.0;
      } else {
        safe_wait_since_s_ = -1.0;
        detour_ = planBlueDetour(cfg_.camera, in.raw_detections, cfg_.cargo_ids.blue,
          cfg_.blue_avoid_min_confidence, arena_pose_, goal_x, goal_y, goal_yaw,
          cfg_.blue_avoid_clearance_m, cfg_.blue_avoid_lookahead_m, cfg_.arena_half_extent_m);
        if (detour_.active) {
          clampArenaGoal(detour_.side_step.x_m, detour_.side_step.y_m);
          clampArenaGoal(detour_.pass.x_m, detour_.pass.y_m);
          safe_step_ = SafeStep::SideStep;
        }
      }
    }

    // 每趟最多绕行一次。越过蓝块后继续导航到停靠点，避免提前消耗视觉对准时间。
    if (safe_step_ == SafeStep::SideStep || safe_step_ == SafeStep::PassBlue) {
      const bool side = safe_step_ == SafeStep::SideStep;
      const auto & waypoint = side ? detour_.side_step : detour_.pass;
      out.detail = side ? "avoid_blue_side" : "avoid_blue_pass";
      if (driveTo(out, arena_pose_, waypoint.x_m, waypoint.y_m, waypoint.yaw_rad, true)) {
        safe_step_ = side ? SafeStep::PassBlue : SafeStep::Approach;
      }
      return;
    }
    if (!driveTo(out, arena_pose_, goal_x, goal_y, goal_yaw, true)) {
      out.detail = "nav_safe_zone";
      return;
    }
    safe_step_ = SafeStep::WaitField;
    safe_field_seq_ = in.field_seq;
    safe_wait_since_s_ = in.now_s;
    out.desired_vision_task = "field";
    out.detail = "safe_wait_field";
    return;
  }

  out.desired_vision_task = "field";
  if (in.active_vision_task != "field" || in.field_seq == safe_field_seq_) {
    if (safe_wait_since_s_ < 0.0) {
      safe_wait_since_s_ = in.now_s;
    }
    if ((in.now_s - safe_wait_since_s_) >= cfg_.safe_wait_field_timeout_s) {
      enterState(MissionState::AlignSafeHalfZone, in.now_s);
      out.detail = "align_half";
      return;
    }
    out.detail = "waiting_for_field_safe";
    return;
  }
  safe_wait_since_s_ = -1.0;
  const bool right = drop_side_ == DropSide::Right;
  const auto visits = right ? right_half_visits_ : left_half_visits_;
  const auto half = selectedHalf(in, cfg_, drop_side_);
  const bool offset = !alignedNorm(half.x - half.target_x, half.y - half.target_y);
  const SafeArrivalDecision arrival = decideSafeArrival(
    detour_.active, visits, half.visible, offset);
  if (arrival.align) {
    enterState(MissionState::AlignSafeHalfZone, in.now_s);
  } else {
    enterState(MissionState::BlindPushReleaseRetreat, in.now_s);
  }
  out.detail = arrival.detail;
}

void OmniMissionStateMachine::alignSafeHalf(const MissionInput & in, MissionOutput & out, const Pose2D & raw)
{
  out.desired_vision_task = "field";
  const bool first_fix = !calibrator_.anchored();
  const bool right = drop_side_ == DropSide::Right;
  const auto half = selectedHalf(in, cfg_, drop_side_);
  const double yaw_err = first_fix ? in.field_yaw_error_rad : holdYaw(arena_pose_);
  out.publish_twist = true;
  if (in.active_vision_task != "field" || !half.visible) {
    align_streak_ = 0U;
    if (first_fix) {
      if (align_lost_since_s_ < 0.0) {
        align_lost_since_s_ = in.now_s;
      }
      if ((in.now_s - align_lost_since_s_) >= cfg_.align_lost_grace_s) {
        enterState(MissionState::NavToSafeZone, in.now_s);
        out.twist = {};
        out.detail = "seek_safe_zone";
      } else if (in.active_vision_task == "field" && in.whole_valid) {
        approachZone(out, cfg_, wholeZone(in, cfg_), in.field_yaw_error_rad);
        out.detail = "align_half_grace";
      } else {
        out.twist = {};
        out.detail = "align_half_grace";
      }
    } else {
      out.twist.wz = clampAbs(cfg_.nav_kp_yaw * yaw_err, cfg_.nav_max_wz_rad_s);
    }
  } else {
    align_lost_since_s_ = -1.0;
    out.detail = "align_half";
    if (!alignedNorm(half.x - half.target_x, half.y - half.target_y) ||
      std::fabs(yaw_err) > cfg_.nav_yaw_tol_rad)
    {
      align_streak_ = 0U;
      approachZone(out, cfg_, half, yaw_err);
    } else if (confirmAlignment(in.field_seq, cfg_.zone_align_confirm_frames)) {
      if (first_fix) {
        // 初次定位使用本侧停靠点，左右偏移随安全区航向旋转。
        halfGoal(anchored_pose_.x_m, anchored_pose_.y_m, anchored_pose_.yaw_rad);
        anchored_pose_.valid = true;
        calibrator_.anchorFullPose(raw, anchored_pose_);
        arena_pose_ = anchored_pose_;
      }
      enterState(MissionState::BlindPushReleaseRetreat, in.now_s);
      const auto visits = right ? right_half_visits_ : left_half_visits_;
      out.detail = visits == 0U ? "half_aligned" : "repeat_half_aligned";
      return;
    }
  }
  // 首次接近包含从场地中心行驶的时间，不能在未定位时超时盲推。
  if (!first_fix && in.now_s - phase_start_s_ >= cfg_.zone_align_timeout_s) {
    out.twist = {};
    enterState(MissionState::BlindPushReleaseRetreat, in.now_s);
    out.detail = "half_align_timeout";
  }
}

void OmniMissionStateMachine::releaseAndRetreat(const MissionInput & in, MissionOutput & out)
{
  out.desired_vision_task = "field";
  if (release_step_ == ReleaseStep::BlindPush) {
    out.publish_twist = true;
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
    return;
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
    return;
  }
  out.publish_twist = true;
  if ((in.now_s - phase_start_s_) >= cfg_.retreat_duration_s) {
    out.twist = {};
    realigning_half_ = false;
    enterState(MissionState::PostDropRealignOdom, in.now_s);
    last_align_seq_ = in.field_seq;
    out.detail = "post_drop_realign";
  } else {
    out.twist.vx = -cfg_.retreat_speed_mps;
    out.twist.wz = clampAbs(cfg_.nav_kp_yaw * holdYaw(arena_pose_), cfg_.nav_max_wz_rad_s);
    out.detail = "drop_retreat";
  }
}

void OmniMissionStateMachine::realignOdometry(const MissionInput & in, MissionOutput & out, const Pose2D & raw)
{
  out.desired_vision_task = "field";
  const auto half = selectedHalf(in, cfg_, drop_side_);
  const bool field = in.active_vision_task == "field";
  const bool use_half = field && half.visible;
  if (use_half != realigning_half_) {
    realigning_half_ = use_half;
    align_streak_ = 0U;
  }

  const double yaw_err = cfg_.realign_update_yaw ? in.field_yaw_error_rad : holdYaw(arena_pose_);
  const bool yaw_ok = std::fabs(yaw_err) <= cfg_.nav_yaw_tol_rad;
  bool confirmed = false;
  Pose2D known{};
  halfGoal(known.x_m, known.y_m, known.yaw_rad);
  if (use_half) {
    // 直退后不必挪回停靠点，直接用同侧地标反算当前车心。
    out.publish_twist = true;
    out.detail = "realign_half";
    double forward, left;
    if (!yaw_ok || !cfg_.camera.dockOffset(
        half.x, half.y, half.target_x, half.target_y, yaw_err, forward, left))
    {
      align_streak_ = 0U;
      out.twist.wz = clampAbs(cfg_.nav_kp_yaw * yaw_err, cfg_.nav_max_wz_rad_s);
    } else if (confirmAlignment(in.field_seq, cfg_.zone_align_confirm_frames)) {
      const double yaw = wrapAngle(known.yaw_rad - yaw_err);
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      known.x_m -= c * forward - s * left;
      known.y_m -= s * forward + c * left;
      known.yaw_rad = yaw;
      known.valid = true;
      confirmed = true;
    }
  } else if (field && in.whole_valid) {
    const auto whole = wholeZone(in, cfg_);
    out.publish_twist = true;
    out.detail = "realign_whole";
    if (alignedNorm(whole.x - whole.target_x, whole.y - whole.target_y) && yaw_ok) {
      confirmed = confirmAlignment(in.field_seq, cfg_.zone_align_confirm_frames);
      known = cfg_.safe_zone_pose;
      known.valid = true;
    } else {
      align_streak_ = 0U;
      approachZone(out, cfg_, whole, yaw_err);
    }
  } else {
    align_streak_ = 0U;
    if (field && arena_pose_.valid) {
      driveTo(out, arena_pose_, known.x_m, known.y_m, known.yaw_rad, true);
      out.detail = "realign_seek_frame";
    }
  }
  const bool timed = (in.now_s - phase_start_s_) >= cfg_.zone_align_timeout_s;
  if (!confirmed && !timed) {
    return;
  }
  if (confirmed && raw.valid) {
    if (cfg_.realign_update_yaw) {
      calibrator_.anchorFullPose(raw, known);
    } else {
      calibrator_.recalibratePosition(raw, known.x_m, known.y_m);
    }
    anchored_pose_ = known;
    arena_pose_ = calibrator_.toArenaPose(raw);
  }
  out.publish_twist = true;
  out.twist = {};
  if (delivered_total_count_ >= cfg_.max_total_deliveries) {
    enterState(MissionState::MissionComplete, in.now_s);
    out.detail = "mission_complete";
  } else {
    enterState(MissionState::ReturnToCenter, in.now_s);
    out.detail = confirmed ? "odom_realigned" : "realign_timeout";
  }
}

void OmniMissionStateMachine::returnToCenter(const MissionInput & in, MissionOutput & out)
{
  if (!holding_cargo_ && delivered_total_count_ >= cfg_.max_total_deliveries) {
    enterState(MissionState::MissionComplete, in.now_s);
    out.detail = "mission_complete";
    return;
  }
  out.desired_vision_task = "seg";
  if (!return_close_finished_) {
    const auto result = runGripper(out, in, false);
    if (result == GripperWait::Success) {
      gripper_is_closed_ = true;
      return_close_finished_ = true;
    } else if (result == GripperWait::Failed) {
      gripper_is_closed_ = false;
      gripper_requires_open_ = true;
      return_close_finished_ = true;
    }
  }
  double goal_x = 0.0;
  double goal_y = 0.0;
  double goal_yaw = 0.0;
  centerGoal(goal_x, goal_y, goal_yaw);
  if (driveTo(out, arena_pose_, goal_x, goal_y, goal_yaw, true)) {
    out.twist = {};
    out.publish_twist = true;
    enterState(MissionState::SearchAndServoCargo, in.now_s);
    out.detail = "search_next_trip";
  } else {
    out.detail = "return_to_center";
  }
}

}  // namespace omni_control_mission
