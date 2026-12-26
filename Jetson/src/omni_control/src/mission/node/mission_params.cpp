// 任务参数从 ROS 声明和读取，校验成功后交给状态机。
#include "omni_control/mission/node/mission_params.hpp"
#include <omni_interfaces/common/ros/ros.hpp>
#include <limits>
#include <cmath>

namespace omni_control
{
void loadMissionNodeParams(rclcpp_lifecycle::LifecycleNode & node, MissionNodeParams & params)
{
  // 声明并加载必填任务参数（与 config_loader.py 双向校验一致）
  const auto checkedCount = [](std::int64_t value, const char * name, int minimum) {
    if (value < minimum || value > std::numeric_limits<std::uint32_t>::max()) {
      throw rescue::ConfigurationError(std::string(name) + " out of range");
    }
    return static_cast<std::uint32_t>(value);
  };
  const auto checkedDouble = [&node](const char * name, double lower, double upper) {
    const double value = rescue::declareRequired<double>(node, name);
    if (!std::isfinite(value) || value < lower || value > upper) {
      throw rescue::ConfigurationError(std::string(name) + " out of range");
    }
    return value;
  };
  constexpr double limit = std::numeric_limits<double>::max();
  auto & cfg = params.config;
  cfg.auto_start = rescue::declareRequired<bool>(node, "auto_start");
  cfg.max_targets_per_trip = checkedCount(
    rescue::declareRequired<int>(node, "max_targets_per_trip"), "max_targets_per_trip", 0);
  cfg.first_trip_single_green = rescue::declareRequired<bool>(node, "first_trip_single_green");
  cfg.operator_clear_required = rescue::declareRequired<bool>(node, "operator_clear_required");
  cfg.gripper_wait_timeout_s = checkedDouble("gripper_wait_timeout_s", 0.0, limit);
  cfg.arena_half_extent_m = checkedDouble("arena_half_extent_m", 0.0, limit);
  cfg.avoid_opponent_safe_zone = rescue::declareRequired<bool>(
    node, "avoid_opponent_safe_zone");
  cfg.cargo_ids.green = std::to_string(rescue::declareRequired<int>(node, "green_class_id"));
  cfg.cargo_ids.blue = std::to_string(rescue::declareRequired<int>(node, "blue_class_id"));
  cfg.cargo_ids.black = std::to_string(rescue::declareRequired<int>(node, "black_class_id"));
  cfg.cargo_ids.orange = std::to_string(rescue::declareRequired<int>(node, "orange_class_id"));
  cfg.start_pose.x_m = checkedDouble("start_x_m", -limit, limit);
  cfg.start_pose.y_m = checkedDouble("start_y_m", -limit, limit);
  cfg.start_pose.yaw_rad = checkedDouble("start_yaw_rad", -limit, limit);
  cfg.start_pose.valid = true;
  cfg.initial_speed_mps = checkedDouble("initial_speed_mps", 0.0, limit);
  cfg.initial_duration_s = checkedDouble("initial_duration_s", 0.0, limit);
  cfg.pile_x_m = checkedDouble("pile_x_m", -limit, limit);
  cfg.pile_y_m = checkedDouble("pile_y_m", -limit, limit);
  cfg.center_search_standoff_m = checkedDouble("center_search_standoff_m", 0.0, limit);
  cfg.safe_zone_pose.x_m = checkedDouble("safe_zone_x_m", -limit, limit);
  cfg.safe_zone_pose.y_m = checkedDouble("safe_zone_y_m", -limit, limit);
  cfg.safe_zone_pose.yaw_rad = checkedDouble("safe_zone_yaw_rad", -limit, limit);
  cfg.safe_zone_pose.valid = true;
  cfg.left_half_lateral_offset_m = checkedDouble("left_half_lateral_offset_m", 0.0, limit);
  cfg.right_half_lateral_offset_m = checkedDouble("right_half_lateral_offset_m", -limit, limit);
  cfg.scatter_enabled = rescue::declareRequired<bool>(node, "scatter_enabled");
  cfg.scatter_spin_angle_rad = checkedDouble("scatter_spin_angle_rad", -limit, limit);
  cfg.scatter_spin_wz_rad_s = checkedDouble("scatter_spin_wz_rad_s", -limit, limit);
  cfg.scatter_spin_vx_mps = checkedDouble("scatter_spin_vx_mps", -limit, limit);
  cfg.scatter_timeout_s = checkedDouble("scatter_timeout_s", 0.0, limit);
  params.gripper_open_deg = checkedDouble("gripper_open_deg", -limit, limit);
  params.gripper_close_deg = checkedDouble("gripper_close_deg", -limit, limit);
  const int gripper_cmd_timeout_ms = rescue::declareRequired<int>(node, "gripper_cmd_timeout_ms");
  if (gripper_cmd_timeout_ms < 0 || gripper_cmd_timeout_ms > 65535) {
    throw rescue::ConfigurationError("gripper_cmd_timeout_ms must be in [0, 65535]");
  }
  params.gripper_timeout_ms = static_cast<std::uint16_t>(gripper_cmd_timeout_ms);
  cfg.keep_closed_while_moving = rescue::declareRequired<bool>(
    node, "keep_closed_while_moving");
  cfg.grasp_advance_speed_mps = checkedDouble("grasp_advance_speed_mps", 0.0, limit);
  cfg.grasp_advance_duration_s = checkedDouble("grasp_advance_duration_s", 0.0, limit);
  rescue::declarePickupGeometry(node, cfg.camera, cfg.gripper_region, cfg.roi);
  cfg.blue_avoid_enabled = rescue::declareRequired<bool>(node, "blue_avoid_enabled");
  cfg.blue_avoid_clearance_m = checkedDouble("blue_avoid_clearance_m", 0.0, limit);
  cfg.blue_avoid_lookahead_m = checkedDouble("blue_avoid_lookahead_m", 0.0, limit);
  cfg.blue_avoid_min_confidence = checkedDouble("blue_avoid_min_confidence", 0.0, 1.0);
  cfg.roi_min_confidence = checkedDouble("roi_min_confidence", 0.0, 1.0);
  cfg.roi_confirm_frames = checkedCount(
    rescue::declareRequired<int>(node, "roi_confirm_frames"), "roi_confirm_frames", 1);
  cfg.roi_min_pass_frames = checkedCount(
    rescue::declareRequired<int>(node, "roi_min_pass_frames"), "roi_min_pass_frames", 1);
  if (cfg.roi_min_pass_frames > cfg.roi_confirm_frames) {
    throw rescue::ConfigurationError("roi_min_pass_frames exceeds roi_confirm_frames");
  }
  cfg.roi_timeout_s = checkedDouble("roi_timeout_s", 0.0, limit);
  cfg.roi_fail_retreat_speed_mps = checkedDouble("roi_fail_retreat_speed_mps", 0.0, limit);
  cfg.roi_fail_retreat_duration_s = checkedDouble("roi_fail_retreat_duration_s", 0.0, limit);
  cfg.roi_fail_turn_away_rad = checkedDouble("roi_fail_turn_away_rad", -limit, limit);
  cfg.whole_target_x = checkedDouble("whole_target_x", 0.0, 1.0);
  cfg.whole_target_y = checkedDouble("whole_target_y", 0.0, 1.0);
  cfg.left_half_target_x = checkedDouble("left_half_target_x", 0.0, 1.0);
  cfg.left_half_target_y = checkedDouble("left_half_target_y", 0.0, 1.0);
  cfg.right_half_target_x = checkedDouble("right_half_target_x", 0.0, 1.0);
  cfg.right_half_target_y = checkedDouble("right_half_target_y", 0.0, 1.0);
  cfg.zone_align_tol_x = checkedDouble("zone_align_tol_x", 0.0, 1.0);
  cfg.zone_align_tol_y = checkedDouble("zone_align_tol_y", 0.0, 1.0);
  cfg.zone_align_confirm_frames = checkedCount(
    rescue::declareRequired<std::int64_t>(node, "zone_align_confirm_frames"), "zone_align_confirm_frames", 1);
  cfg.zone_parallel_tol_rad = checkedDouble("zone_parallel_tol_rad", 0.0, limit);
  if (!(cfg.zone_parallel_tol_rad > 0.0 && cfg.zone_parallel_tol_rad <= 0.174533)) {
    throw rescue::ConfigurationError("zone_parallel_tol_rad must be in (0, 10 degrees]");
  }
  cfg.zone_align_timeout_s = checkedDouble("zone_align_timeout_s", 0.0, limit);
  cfg.release_speed_mps = checkedDouble("release_speed_mps", 0.0, limit);
  cfg.release_advance_m = checkedDouble("release_advance_m", 0.0, limit);
  cfg.retreat_speed_mps = checkedDouble("retreat_speed_mps", 0.0, limit);
  cfg.retreat_duration_s = checkedDouble("retreat_duration_s", 0.0, limit);
  cfg.realign_update_yaw = rescue::declareRequired<bool>(node, "realign_update_yaw");
  cfg.nav_kp_xy = checkedDouble("nav_kp_xy", 0.0, limit);
  cfg.command_delay_s = checkedDouble("command_delay_s", 0.0, limit);
  cfg.load_boost_limit = checkedDouble("load_boost_limit", 0.0, limit);
  if (!(cfg.command_delay_s >= 0.0 && cfg.command_delay_s <= 0.15 &&
    cfg.load_boost_limit >= 0.0 && cfg.load_boost_limit <= 0.15))
  {
    throw rescue::ConfigurationError("command_delay_s and load_boost_limit must be in [0, 0.15]");
  }
  cfg.nav_max_speed_mps = checkedDouble("nav_max_speed_mps", 0.0, limit);
  cfg.nav_kp_yaw = checkedDouble("nav_kp_yaw", 0.0, limit);
  cfg.nav_max_wz_rad_s = checkedDouble("nav_max_wz_rad_s", 0.0, limit);
  cfg.nav_pos_tol_m = checkedDouble("nav_pos_tol_m", 0.0, limit);
  cfg.nav_yaw_tol_rad = checkedDouble("nav_yaw_tol_rad", 0.0, limit);
  cfg.cargo_target_x = checkedDouble("cargo_target_x", 0.0, 1.0);
  cfg.cargo_target_y = checkedDouble("cargo_target_y", 0.0, 1.0);
  cfg.cargo_align_tol_x = checkedDouble("cargo_align_tol_x", 0.0, 1.0);
  cfg.cargo_align_tol_y = checkedDouble("cargo_align_tol_y", 0.0, 1.0);
  cfg.cargo_align_confirm_frames = checkedCount(
    rescue::declareRequired<int>(node, "cargo_align_confirm_frames"), "cargo_align_confirm_frames", 1);
  cfg.servo_kp_zone = checkedDouble("servo_kp_zone", 0.0, limit);
  cfg.servo_max_zone_mps = checkedDouble("servo_max_zone_mps", 0.0, limit);
  cfg.servo_kp_cargo = checkedDouble("servo_kp_cargo", 0.0, limit);
  cfg.servo_max_cargo_mps = checkedDouble("servo_max_cargo_mps", 0.0, limit);
  cfg.safe_search_half_angle_rad = checkedDouble("safe_search_half_angle_rad", 0.0, limit);
  cfg.safe_search_wz_rad_s = checkedDouble("safe_search_wz_rad_s", 0.0, limit);
  cfg.scan_wz_rad_s = checkedDouble("scan_wz_rad_s", 0.0, limit);
  cfg.scan_half_sector_rad = checkedDouble("scan_half_sector_rad", 0.0, limit);
  cfg.cargo_lateral_gate_norm = checkedDouble("cargo_lateral_gate_norm", 0.0, 1.0);
  cfg.cargo_servo_timeout_s = checkedDouble("cargo_servo_timeout_s", 0.0, limit);
  cfg.search_patrol_period_s = checkedDouble("search_patrol_period_s", 0.0, limit);
  cfg.roi_fail_strafe_speed_mps = checkedDouble("roi_fail_strafe_speed_mps", 0.0, limit);
  params.departure_zone = rescue::declareRequired<std::string>(node, "active_departure_zone");
  params.image_width = rescue::declareRequired<int>(node, "image_width");
  params.image_height = rescue::declareRequired<int>(node, "image_height");
  if (params.image_width <= 0 || params.image_height <= 0) {
    throw rescue::ConfigurationError("image_width and image_height must be positive");
  }
  cfg.camera.image_width_px = static_cast<double>(params.image_width);
  cfg.camera.image_height_px = static_cast<double>(params.image_height);
  if (cfg.arena_half_extent_m <= 0 || cfg.left_half_lateral_offset_m <= 0 ||
    cfg.right_half_lateral_offset_m >= 0 || cfg.camera.fx_px <= 0 || cfg.camera.fy_px <= 0 ||
    cfg.camera.z_m <= 0 || cfg.gripper_region.half_width_m <= 0 ||
    cfg.gripper_region.x_max_m <= cfg.gripper_region.x_min_m ||
    !std::isfinite(cfg.camera.x_m) || !std::isfinite(cfg.camera.y_m) ||
    !std::isfinite(cfg.camera.z_m) || !std::isfinite(cfg.camera.pitch_rad) ||
    !std::isfinite(cfg.camera.fx_px) || !std::isfinite(cfg.camera.fy_px) ||
    !std::isfinite(cfg.camera.cx_px) || !std::isfinite(cfg.camera.cy_px) ||
    !std::isfinite(cfg.camera.plane_z_m) || !std::isfinite(cfg.gripper_region.x_min_m) ||
    !std::isfinite(cfg.gripper_region.x_max_m) || !std::isfinite(cfg.gripper_region.half_width_m) ||
    !std::isfinite(cfg.roi.x) || !std::isfinite(cfg.roi.y) || !std::isfinite(cfg.roi.width) ||
    !std::isfinite(cfg.roi.height) || cfg.roi.x < 0 || cfg.roi.y < 0 ||
    cfg.roi.width <= 0 || cfg.roi.height <= 0 || cfg.roi.x + cfg.roi.width > 1 ||
    cfg.roi.y + cfg.roi.height > 1)
  {
    throw rescue::ConfigurationError("invalid arena, camera, gripper or ROI geometry");
  }
  params.task_topic = rescue::declareRequired<std::string>(node, "vision_task_topic");
  params.field_topic = rescue::declareRequired<std::string>(node, "field_topic");
  params.target_topic = rescue::declareRequired<std::string>(node, "target_topic");
  params.vision_srv = rescue::declareRequired<std::string>(node, "vision_service");
  params.detections_topic = rescue::declareRequired<std::string>(node, "detections_topic");
}
}  // namespace omni_control
