#include "omni_control/mission/fsm/mission_fsm.hpp"
#include "omni_control/mission/field/field_geometry.hpp"
#include "omni_control/mission/vision/blue_avoidance.hpp"

#include <algorithm>
#include <cmath>

namespace omni_control_mission
{
namespace
{
constexpr double kReacquireMinRetreatS = 0.35;
constexpr double kReacquireMaxRetreatS = 0.70;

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

double clampAbs(double v, double limit)
{
  if (!std::isfinite(v) || !(limit > 0.0)) {
    return 0.0;
  }
  return std::max(-limit, std::min(limit, v));
}

void applyZoneApproach(
  MissionOutput & out, const MissionConfig & cfg,
  double seen_norm_x, double seen_norm_y,
  double ref_x, double ref_y,
  double yaw_error, bool deadband_yaw)
{
  out.publish_twist = true;
  double seen_x = 0.0;
  double seen_y = 0.0;
  if (!std::isfinite(yaw_error) || !std::isfinite(ref_x) || !std::isfinite(ref_y) ||
    !cfg.camera.imageToBodyAt(seen_norm_x, seen_norm_y, 0.0, seen_x, seen_y))
  {
    out.twist = {};
    out.detail = "waiting_for_ground_projection";
    return;
  }
  const double c = std::cos(yaw_error);
  const double s = std::sin(yaw_error);
  const double forward = seen_x - (c * ref_x - s * ref_y);
  const double left = seen_y - (s * ref_x + c * ref_y);
  if (!std::isfinite(forward) || !std::isfinite(left)) {
    out.twist = {};
    out.detail = "waiting_for_ground_projection";
    return;
  }
  double gain = std::isfinite(cfg.servo_kp_zone) ? cfg.servo_kp_zone : 0.0;
  const double distance = std::hypot(forward, left);
  if (distance > 0.0 && gain * distance > cfg.servo_max_zone_mps) {
    gain = std::max(0.0, cfg.servo_max_zone_mps) / distance;
  }
  out.twist.vx = gain * forward;
  out.twist.vy = gain * left;
  out.twist.wz = (deadband_yaw && std::abs(yaw_error) <= cfg.zone_parallel_tol_rad) ?
    0.0 : clampAbs(cfg.nav_kp_yaw * yaw_error, cfg.nav_max_wz_rad_s);
}

void approachZone(
  MissionOutput & out, const MissionConfig & cfg, const ZoneCenter & zone,
  double yaw_error, bool deadband_yaw)
{
  out.publish_twist = true;
  double ref_x = 0.0;
  double ref_y = 0.0;
  if (!cfg.camera.imageToBodyAt(zone.target_x, zone.target_y, 0.0, ref_x, ref_y)) {
    out.twist = {};
    out.detail = "waiting_for_ground_projection";
    return;
  }
  applyZoneApproach(out, cfg, zone.x, zone.y, ref_x, ref_y, yaw_error, deadband_yaw);
}
}  // namespace

void OmniMissionStateMachine::seekFirstSafeZone(const MissionInput & in, MissionOutput & out, double heading)
{
  out.desired_vision_task = "field";
  // 先按陀螺仪沿最短方向转向己方，避免把背向时看到的色框当作投放区。
  out.publish_twist = true;
  const double error = wrapAngle(cfg_.safe_zone_pose.yaw_rad - heading);
  const double max_rate = std::min(cfg_.safe_search_wz_rad_s, cfg_.nav_max_wz_rad_s);
  const auto half = selectedHalf(in, cfg_, delivery_.drop_side);
  const bool field = in.active_vision_task == "field";
  if (!field || !in.field_frame_fresh) {
    out.detail = "waiting_for_field";
    return;
  }
  // 进入己方搜索扇区后看到目标半区，就让视觉同时处理转向和平移。
  const bool direct = half.visible && std::fabs(error) <= cfg_.safe_search_half_angle_rad;
  if (delivery_.safe_scan_dir == 0) {
    if (!delivery_.heading_ref_lost && !direct && std::fabs(error) > cfg_.nav_yaw_tol_rad) {
      out.twist.wz = clampAbs(cfg_.nav_kp_yaw * error, max_rate);
      out.detail = "turn_to_safe_zone";
      return;
    }
    // 粗转完成后由画面修正摆车偏差，不再反复拉回名义航向。
    delivery_.safe_scan_dir = delivery_.drop_side == DropSide::Left ? 1 : -1;
  }
  if (half.visible) {
    enterState(MissionState::AlignSafeHalfZone, in.now_s);
    out.detail = "align_half";
  } else if (in.whole_valid) {
    approachZone(out, cfg_, wholeZone(in, cfg_), in.field_yaw_error_rad, false);
    out.detail = "approach_whole";
  } else {
    // 左半区在面向己方时的左侧，右半区相反。未见色框时在两侧往复扫描。
    if (delivery_.safe_seek_start_s < 0.0) {delivery_.safe_seek_start_s = in.now_s;}
    const bool full_scan = delivery_.heading_ref_lost ||
      in.now_s - delivery_.safe_seek_start_s >= std::max(4.0, cfg_.zone_align_timeout_s);
    if (full_scan) {
      out.twist.wz = delivery_.safe_scan_dir * std::min(cfg_.scan_wz_rad_s, max_rate);
      out.detail = "seek_safe_zone_full";
      return;
    }
    if (error <= -cfg_.safe_search_half_angle_rad) {
      delivery_.safe_scan_dir = -1;
    } else if (error >= cfg_.safe_search_half_angle_rad) {
      delivery_.safe_scan_dir = 1;
    }
    out.twist.wz = delivery_.safe_scan_dir * std::min(cfg_.scan_wz_rad_s, max_rate);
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
  if (delivery_.safe_step == SafeStep::Reacquire) {
    out.desired_vision_task = "field";
    if (!in.field_frame_fresh) {
      out.detail = "waiting_for_field";
      return;
    }
    const double elapsed = in.now_s - phase_start_s_;
    if (elapsed < kReacquireMaxRetreatS) {
      if (in.active_vision_task != "field") {
        out.detail = "waiting_for_field";
        return;
      }
      // 以到达最短退距时的帧号为基准，只接受之后采集的画面。
      if (!delivery_.reacquire_min_elapsed && elapsed >= kReacquireMinRetreatS) {
        delivery_.safe_field_seq = in.field_seq;
        delivery_.reacquire_min_elapsed = true;
      }
      if (delivery_.reacquire_min_elapsed && in.active_vision_task == "field" &&
        in.field_seq != delivery_.safe_field_seq && selectedHalf(in, cfg_, delivery_.drop_side).visible)
      {
        enterState(MissionState::AlignSafeHalfZone, in.now_s);
        out.detail = "align_half";
        return;
      }
      out.twist.vx = -std::min(0.16, cfg_.retreat_speed_mps);
      out.detail = "reacquire_half";
      return;
    }
    delivery_.safe_step = SafeStep::Approach;
  }
  if (delivery_.safe_step != SafeStep::WaitField) {
    out.desired_vision_task = cfg_.blue_avoid_enabled ? "seg" : "field";
    if (cfg_.blue_avoid_enabled) {
      if (in.active_vision_task != "seg" || !in.raw_detections_fresh) {
        out.detail = "waiting_for_seg";
        return;
      }
      if (!delivery_.detour.active) {
        delivery_.detour = planBlueDetour(cfg_.camera, in.raw_detections, cfg_.cargo_ids.blue,
          cfg_.blue_avoid_min_confidence, arena_pose_, goal_x, goal_y, goal_yaw,
          cfg_.blue_avoid_clearance_m, cfg_.blue_avoid_lookahead_m, cfg_.arena_half_extent_m);
        if (delivery_.detour.blocked) {
          out.detail = "blue_path_blocked";
          return;
        }
        if (delivery_.detour.active) {
          clampArenaGoal(delivery_.detour.side_step.x_m, delivery_.detour.side_step.y_m);
          clampArenaGoal(delivery_.detour.pass.x_m, delivery_.detour.pass.y_m);
          delivery_.safe_step = SafeStep::SideStep;
        }
      }
    }

    // 每趟最多绕行一次。越过蓝块后继续导航到停靠点，避免提前消耗视觉对准时间。
    if (delivery_.safe_step == SafeStep::SideStep || delivery_.safe_step == SafeStep::PassBlue) {
      const bool side = delivery_.safe_step == SafeStep::SideStep;
      const auto & waypoint = side ? delivery_.detour.side_step : delivery_.detour.pass;
      out.detail = side ? "avoid_blue_side" : "avoid_blue_pass";
      if (driveTo(out, arena_pose_, waypoint.x_m, waypoint.y_m, waypoint.yaw_rad, true)) {
        delivery_.safe_step = side ? SafeStep::PassBlue : SafeStep::Approach;
      }
      return;
    }
    if (!driveTo(out, arena_pose_, goal_x, goal_y, goal_yaw, true)) {
      out.detail = "nav_safe_zone";
      return;
    }
    delivery_.safe_step = SafeStep::WaitField;
    phase_start_s_ = in.now_s;
    delivery_.safe_field_seq = in.field_seq;
    out.desired_vision_task = "field";
    out.detail = "safe_wait_field";
    return;
  }

  out.desired_vision_task = "field";
  if (in.active_vision_task != "field" || !in.field_frame_fresh ||
    in.field_seq == delivery_.safe_field_seq)
  {
    if (in.now_s - phase_start_s_ >= cfg_.safe_wait_field_timeout_s) {
      delivery_.safe_step = SafeStep::Reacquire;
      phase_start_s_ = in.now_s;
      delivery_.reacquire_min_elapsed = false;
      out.detail = "field_wait_timeout";
      return;
    }
    out.detail = "waiting_for_field_safe";
    return;
  }
  const bool right = delivery_.drop_side == DropSide::Right;
  const auto visits = right ? right_half_visits_ : left_half_visits_;
  enterState(MissionState::AlignSafeHalfZone, in.now_s);
  out.detail = visits == 0U ? "align_half" : "repeat_half_align";
}

void OmniMissionStateMachine::alignSafeHalf(const MissionInput & in, MissionOutput & out, const Pose2D & raw)
{
  out.desired_vision_task = "field";
  const bool first_fix = !calibrator_.anchored();
  const bool right = delivery_.drop_side == DropSide::Right;
  const auto half = selectedHalf(in, cfg_, delivery_.drop_side);
  // 每趟都用安全区实际横边纠偏，避免里程计漂移被误认为已经平行。
  const double yaw_err = in.field_yaw_error_rad;
  out.publish_twist = true;
  if (!in.field_frame_fresh) {
    delivery_.align_confirm_count = 0U;
    out.detail = "waiting_for_field";
    return;
  }
  if (in.active_vision_task != "field" || !half.visible) {
    delivery_.align_confirm_count = 0U;
    if (first_fix) {
      if (delivery_.align_lost_since_s < 0.0) {
        delivery_.align_lost_since_s = in.now_s;
      }
      if ((in.now_s - delivery_.align_lost_since_s) >= cfg_.align_lost_grace_s) {
        enterState(MissionState::NavToSafeZone, in.now_s);
        out.twist = {};
        out.detail = "seek_safe_zone";
      } else if (in.active_vision_task == "field" && in.whole_valid) {
        approachZone(out, cfg_, wholeZone(in, cfg_), in.field_yaw_error_rad, false);
        out.detail = "align_half_grace";
      } else {
        out.twist = {};
        out.detail = "align_half_grace";
      }
    } else if (in.active_vision_task == "field" && in.whole_valid) {
      approachZone(out, cfg_, wholeZone(in, cfg_), in.field_yaw_error_rad, false);
      out.detail = "recenter_whole";
    } else {
      out.twist = {};
      out.detail = "waiting_for_half";
    }
  } else {
    delivery_.align_lost_since_s = -1.0;
    out.detail = "align_half";
    if (!alignedNorm(half.x - half.target_x, half.y - half.target_y) ||
      !parallelToZone(yaw_err, in.yaw_rate_rad_s, cfg_.zone_parallel_tol_rad))
    {
      delivery_.align_confirm_count = 0U;
      approachZone(out, cfg_, half, yaw_err, true);
    } else if (confirmAlignment(in.field_seq, cfg_.zone_align_confirm_frames)) {
      if (first_fix) {
        // 初次定位使用本侧停靠点，左右偏移随安全区航向旋转。
        halfGoal(anchored_pose_.x_m, anchored_pose_.y_m, anchored_pose_.yaw_rad);
        anchored_pose_.valid = true;
        calibrator_.anchorFullPose(raw, anchored_pose_);
        delivery_.heading_ref_lost = false;
        arena_pose_ = anchored_pose_;
      }
      enterState(MissionState::VisualReleaseRetreat, in.now_s);
      delivery_.last_align_seq = in.field_seq;
      const auto visits = right ? right_half_visits_ : left_half_visits_;
      out.detail = visits == 0U ? "half_aligned" : "repeat_half_aligned";
      return;
    }
  }
  // 超时回到停靠点重新获取画面，不能跳过视觉平行检查。
  if (!first_fix && in.now_s - phase_start_s_ >= cfg_.zone_align_timeout_s) {
    out.twist = {};
    enterState(MissionState::NavToSafeZone, in.now_s);
    delivery_.safe_step = SafeStep::Reacquire;
    delivery_.safe_field_seq = in.field_seq;
    out.detail = "half_align_timeout";
  }
}

void OmniMissionStateMachine::releaseAndRetreat(const MissionInput & in, MissionOutput & out)
{
  out.desired_vision_task = "field";
  if ((delivery_.release_step == ReleaseStep::VisualApproach ||
    (delivery_.release_step == ReleaseStep::OpenGripper && gripper_.attempts == 0U)) &&
    (!in.field_frame_fresh || in.active_vision_task != "field"))
  {
    delivery_.release_step = ReleaseStep::VisualApproach;
    delivery_.align_confirm_count = 0U;
    out.publish_twist = true;
    out.detail = "waiting_for_field";
    return;
  }
  if (delivery_.release_step == ReleaseStep::VisualApproach) {
    out.publish_twist = true;
    if (in.now_s - phase_start_s_ >= cfg_.zone_align_timeout_s) {
      // 打滑时轮速和时间都不代表到位。带货拉开视距，重新获取投放半区。
      enterState(MissionState::NavToSafeZone, in.now_s);
      delivery_.safe_step = SafeStep::Reacquire;
      delivery_.safe_field_seq = in.field_seq;
      out.detail = "release_reacquire";
      return;
    }
    const auto half = selectedHalf(in, cfg_, delivery_.drop_side);
    double forward = 0.0;
    double left = 0.0;
    double release_target_x = 0.0;
    double release_target_y = 0.0;
    const bool have_half = in.active_vision_task == "field" && half.visible &&
      cfg_.camera.imageToBodyAt(half.target_x, half.target_y, 0.0, forward, left);
    const double ref_x = forward - cfg_.release_advance_m;
    const double ref_y = left;
    if (!have_half ||
      !cfg_.camera.bodyToImageAt(ref_x, ref_y, 0.0, release_target_x, release_target_y))
    {
      delivery_.align_confirm_count = 0U;
      out.detail = "waiting_for_release_half";
      return;
    }
    const double yaw_err = in.field_yaw_error_rad;
    const bool parallel = parallelToZone(yaw_err, in.yaw_rate_rad_s, cfg_.zone_parallel_tol_rad);
    if (!parallel || !alignedNorm(half.x - release_target_x, half.y - release_target_y)) {
      delivery_.align_confirm_count = 0U;
      out.detail = "release_approach";
      applyZoneApproach(out, cfg_, half.x, half.y, ref_x, ref_y, yaw_err, true);
      out.twist.vx = parallel ? clampAbs(out.twist.vx, cfg_.release_speed_mps) : 0.0;
      return;
    }
    out.detail = "confirm_release";
    if (confirmAlignment(in.field_seq, cfg_.zone_align_confirm_frames)) {
      delivery_.retreat_heading_rad = in.raw_robot_pose.yaw_rad;
      delivery_.release_step = ReleaseStep::OpenGripper;
      gripper_.attempts = 0U;
      gripper_.waiting = false;
      out.detail = "opening_to_release";
    }
    return;
  }
  if (delivery_.release_step == ReleaseStep::OpenGripper) {
    const auto result = runGripper(out, in, true);
    if (result == GripperWait::Success) {
      gripper_.is_closed = false;
      holding_cargo_ = false;
      gripper_.pending_post_drop_clear = true;
      if (delivery_.drop_side == DropSide::Right) {
        ++right_half_visits_;
      } else {
        ++left_half_visits_;
      }
      delivered_supply_count_ += delivery_.confirmed_supply_delta;
      // 绿/黑按确认件数累加。橙色确认增量是 0，仍算 1 件投放。
      delivered_total_count_ += (delivery_.confirmed_supply_delta > 0U ? delivery_.confirmed_supply_delta : 1U);
      trip_phase_ = TripPhase::Subsequent;
      delivery_.release_step = ReleaseStep::Retreat;
      phase_start_s_ = in.now_s;
      gripper_.waiting = false;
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
    delivery_.realigning_half = false;
    enterState(MissionState::PostDropRealignOdom, in.now_s);
    delivery_.last_align_seq = in.field_seq;
    out.detail = "post_drop_realign";
  } else {
    out.twist.vx = -cfg_.retreat_speed_mps;
    out.twist.wz = clampAbs(cfg_.nav_kp_yaw *
        wrapAngle(delivery_.retreat_heading_rad - in.raw_robot_pose.yaw_rad), cfg_.nav_max_wz_rad_s);
    out.detail = "drop_retreat";
  }
}

void OmniMissionStateMachine::realignOdometry(const MissionInput & in, MissionOutput & out, const Pose2D & raw)
{
  out.desired_vision_task = "field";
  out.publish_twist = true;
  out.twist = {};
  const auto half = selectedHalf(in, cfg_, delivery_.drop_side);
  const bool field = in.active_vision_task == "field";
  const bool use_half = field && half.visible;
  if (use_half != delivery_.realigning_half) {
    delivery_.realigning_half = use_half;
    delivery_.align_confirm_count = 0U;
  }

  // 退坡后轮速里程可能偏大。只在当前位置取景，不再按里程或整框中心驶回坡前。
  const auto zone = use_half ? half : wholeZone(in, cfg_);
  Pose2D known = cfg_.safe_zone_pose;
  if (use_half) {
    halfGoal(known.x_m, known.y_m, known.yaw_rad);
  }
  bool confirmed = false;
  const bool update_yaw = cfg_.realign_update_yaw || !calibrator_.anchored();
  if (field && zone.visible) {
    out.detail = use_half ? "realign_half" : "realign_whole";
    const double yaw_err = update_yaw ? in.field_yaw_error_rad : holdYaw(arena_pose_);
    double forward, left;
    if (std::fabs(yaw_err) > cfg_.nav_yaw_tol_rad) {
      delivery_.align_confirm_count = 0U;
      out.twist.wz = clampAbs(cfg_.nav_kp_yaw * yaw_err, cfg_.nav_max_wz_rad_s);
    } else if (!cfg_.camera.dockOffset(
        zone.x, zone.y, zone.target_x, zone.target_y, yaw_err, forward, left))
    {
      delivery_.align_confirm_count = 0U;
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
  } else {
    delivery_.align_confirm_count = 0U;
    out.detail = "realign_seek_frame";
  }
  const double wait_s = std::min(cfg_.zone_align_timeout_s, cfg_.safe_wait_field_timeout_s);
  const bool timed = (in.now_s - phase_start_s_) >= wait_s;
  if (!confirmed && !timed) {
    return;
  }
  if (confirmed && raw.valid) {
    if (update_yaw) {
      calibrator_.anchorFullPose(raw, known);
      delivery_.heading_ref_lost = false;
    } else {
      calibrator_.recalibratePosition(raw, known.x_m, known.y_m);
    }
    anchored_pose_ = known;
    arena_pose_ = calibrator_.toArenaPose(raw);
  }
  out.twist = {};
  enterState(MissionState::ReturnToCenter, in.now_s);
  out.detail = confirmed ? "odom_realigned" : "realign_timeout";
}

void OmniMissionStateMachine::returnToCenter(const MissionInput & in, MissionOutput & out)
{
  out.desired_vision_task = "seg";
  if (!arena_pose_.valid) {
    enterState(MissionState::SearchAndServoCargo, in.now_s);
    out.detail = "search_without_anchor";
    return;
  }
  constexpr double kPostDropClearanceM = 0.25;
  const auto & dock = cfg_.safe_zone_pose;
  const double retreat_m =
    -(arena_pose_.x_m - dock.x_m) * std::cos(dock.yaw_rad) -
    (arena_pose_.y_m - dock.y_m) * std::sin(dock.yaw_rad);
  if (gripper_.pending_post_drop_clear && retreat_m + 1e-9 >= kPostDropClearanceM) {
    gripper_.pending_post_drop_clear = false;
  }
  if (!gripper_.pending_post_drop_clear && !gripper_.return_close_finished) {
    const auto result = runGripper(out, in, false);
    if (result == GripperWait::Success) {
      gripper_.is_closed = true;
      gripper_.return_close_finished = true;
    } else if (result == GripperWait::Failed) {
      gripper_.is_closed = false;
      gripper_.requires_open = true;
      gripper_.return_close_finished = true;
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
