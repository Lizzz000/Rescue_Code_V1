// 从标定相机投影、轨迹选择、底盘接近到闭爪验收。使用真实算法，不依赖 ROS。
#include "omni_control/mission/fsm/mission_fsm.hpp"
#include "tracking/target_selector.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

namespace
{
using namespace omni_control_mission;

RecognitionDetection observe(
  const rescue::CameraProjection & camera, std::size_t id, const char * category,
  double forward, double left)
{
  double x, y;
  assert(camera.bodyToImage(forward, left, x, y));
  RecognitionDetection result;
  result.id = std::to_string(id);
  result.input_index = id;
  result.box = {x * camera.image_width_px, y * camera.image_height_px, 40.0, 40.0, 0.0};
  result.hypothesis = RecognitionHypothesis{category, 0.95};
  return result;
}

// 复现带载仿真中两次误夹。用同一套相机投影生成轨迹框和验收框。
void checkIngress()
{
  const SelectionPolicy policy;
  const auto & camera = policy.camera;
  TargetSelector selector(1920, 1080, {0, 2, 3}, 1, policy);
  const auto orange = observe(camera, 0, "3", 0.163, 0.003);
  const auto other = observe(camera, 1, "3", 0.103, 0.002);
  assert(!selector.select({orange, other}));

  auto blue = observe(camera, 1, "1", 0.258, 0.058);
  const double size = camera.fx_px * 0.05 / camera.opticalDepth(0.258, camera.plane_z_m);
  blue.box.width = blue.box.height = size;
  assert(!selector.select({orange, blue}));
  assert(selector.select({orange}) == 0U);
}

void runPickup(double image_scale)
{
  MissionConfig cfg;
  cfg.initial_duration_s = 0.0;
  cfg.scatter_enabled = false;
  auto & camera = cfg.camera;
  camera.image_width_px *= image_scale;
  camera.image_height_px *= image_scale;
  camera.fx_px *= image_scale;
  camera.fy_px *= image_scale;
  camera.cx_px *= image_scale;
  camera.cy_px *= image_scale;

  SelectionPolicy policy;
  policy.camera = camera;
  policy.roi = cfg.roi;
  policy.gripper = cfg.gripper_region;
  policy.advance_m = cfg.grasp_advance_duration_s * cfg.grasp_advance_speed_mps;
  TargetSelector selector(camera.image_width_px, camera.image_height_px, {0, 2, 3}, 1, policy);
  selector.setLaterTransports(false);
  OmniMissionStateMachine fsm(cfg);
  MissionInput in;
  in.link_online = true;
  in.imu_ready = true;
  in.chassis_disabled = true;
  in.raw_detections_fresh = true;
  in.raw_robot_pose.valid = true;
  const auto ack = [&](const MissionOutput & cmd) {
      assert(cmd.gripper_cmd_seq != 0);
      in.gripper_ack_seq = cmd.gripper_cmd_seq;
      in.gripper_state = GripperFeedback::Reached;
      fsm.step(in);
    };
  ack(fsm.step(in));
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);

  // 最近绿块会夹到黑块，另一侧绿块可以单独夹取。按实际速度更新下一帧投影。
  double forward = 0.41, left = 0.14;
  constexpr double dt = 0.02;
  for (int frame = 0; frame < 250 && fsm.state() == MissionState::SearchAndServoCargo; ++frame) {
    const RecognitionDetections tracks{
      observe(camera, 0, "0", forward - 0.12, left - 0.14),
      observe(camera, 1, "2", forward - 0.10, left - 0.12),
      observe(camera, 2, "0", forward, left)};
    const auto selected = selector.select(tracks);
    assert(selected == 2U);
    const auto & target = tracks[*selected];
    in.target_valid = true;
    in.target_class_id = target.hypothesis->class_id;
    in.target_track_id = target.id;
    in.target_norm_x = target.box.center_x / camera.image_width_px;
    in.target_norm_y = target.box.center_y / camera.image_height_px;
    ++in.target_seq;
    const auto out = fsm.step(in);
    assert(std::hypot(out.twist.vx, out.twist.vy) <= cfg.servo_max_cargo_mps + 1e-9);
    forward -= dt * out.twist.vx;
    left -= dt * out.twist.vy;
    in.now_s += dt;
  }
  assert(fsm.state() == MissionState::GraspCargo);
  const auto open = fsm.step(in);
  assert(open.request_gripper_open);
  ack(open);
  const auto advance = fsm.step(in);
  assert(advance.twist.vx > 0);
  forward -= advance.twist.vx * cfg.grasp_advance_duration_s;
  in.now_s += cfg.grasp_advance_duration_s + dt;
  const auto close = fsm.step(in);
  assert(close.request_gripper_close);
  ack(close);
  assert(fsm.state() == MissionState::ConfirmCargoRoi);
  assert(cfg.gripper_region.contains(forward, left));
  double x, y;
  assert(camera.bodyToImage(forward, left, x, y));
  in.raw_detections = {{x, y, 0.05, 0.1, "0", 0.95}};
  in.raw_detections_fresh = true;
  for (unsigned i = 0; i < cfg.roi_min_pass_frames; ++i) {
    ++in.raw_detections_seq;
    in.now_s += dt;
    fsm.step(in);
  }
  assert(fsm.holdingCargo());
  assert(fsm.state() == MissionState::NavToSafeZone);
}

// 多块混合风险 + 蓝块中途挡路回归：
// 1) 首趟使用 setFirstClass("00") 验证类别规范化；
// 2) 邻近黑块的绿块因混夹风险被排除；
// 3) 原先锁定的最近绿块在伺服途中出现蓝块挡路，选择器当帧切换至安全绿块并完成抓取验收。
void runBlueObstacleMultiBlockPickup()
{
  MissionConfig cfg;
  cfg.initial_duration_s = 0.0;
  cfg.scatter_enabled = false;
  const auto & camera = cfg.camera;

  SelectionPolicy policy;
  policy.camera = camera;
  policy.roi = cfg.roi;
  policy.gripper = cfg.gripper_region;
  policy.advance_m = cfg.grasp_advance_duration_s * cfg.grasp_advance_speed_mps;
  TargetSelector selector(
    camera.image_width_px, camera.image_height_px, {0, 2, 3}, 1, policy, {5.0, 10.0, 15.0});
  selector.setFirstClass("00");
  selector.setLaterTransports(false);

  OmniMissionStateMachine fsm(cfg);
  MissionInput in;
  in.link_online = true;
  in.imu_ready = true;
  in.chassis_disabled = true;
  in.raw_detections_fresh = true;
  in.raw_robot_pose.valid = true;
  const auto ack = [&](const MissionOutput & cmd) {
      assert(cmd.gripper_cmd_seq != 0);
      in.gripper_ack_seq = cmd.gripper_cmd_seq;
      in.gripper_state = GripperFeedback::Reached;
      fsm.step(in);
    };
  ack(fsm.step(in));
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);

  double robot_x = 0.0, robot_y = 0.0;
  constexpr double green0_x = 0.42, green0_y = 0.02;
  constexpr double green1_x = 0.44, green1_y = 0.24;
  constexpr double black1_x = 0.45, black1_y = 0.25;
  constexpr double green2_x = 0.48, green2_y = -0.18;
  constexpr double blue_x = 0.28, blue_y = 0.02;
  constexpr double dt = 0.02;

  bool saw_initial_lock = false;
  bool switched_to_safe = false;
  for (int frame = 0; frame < 300 && fsm.state() == MissionState::SearchAndServoCargo; ++frame) {
    const RecognitionDetections tracks{
      observe(camera, 0, "0", green0_x - robot_x, green0_y - robot_y),
      observe(camera, 1, "0", green1_x - robot_x, green1_y - robot_y),
      observe(camera, 2, "2", black1_x - robot_x, black1_y - robot_y),
      observe(camera, 3, "0", green2_x - robot_x, green2_y - robot_y)};
    std::vector<PixelBox> fresh_blues;
    if (frame >= 5) {
      const auto blue_det = observe(camera, 99, "1", blue_x - robot_x, blue_y - robot_y);
      fresh_blues.push_back(blue_det.box);
    }
    const auto selected = selector.select(tracks, fresh_blues);
    assert(selected.has_value());
    if (frame < 5) {
      assert(*selected == 0U);
      saw_initial_lock = true;
    } else {
      assert(*selected == 3U);
      switched_to_safe = true;
    }
    const auto & target = tracks[*selected];
    in.target_valid = true;
    in.target_class_id = target.hypothesis->class_id;
    in.target_track_id = target.id;
    in.target_norm_x = target.box.center_x / camera.image_width_px;
    in.target_norm_y = target.box.center_y / camera.image_height_px;
    ++in.target_seq;
    const auto out = fsm.step(in);
    assert(std::hypot(out.twist.vx, out.twist.vy) <= cfg.servo_max_cargo_mps + 1e-9);
    robot_x += dt * out.twist.vx;
    robot_y += dt * out.twist.vy;
    in.now_s += dt;
  }
  assert(saw_initial_lock && switched_to_safe);
  assert(fsm.state() == MissionState::GraspCargo);

  const auto open = fsm.step(in);
  assert(open.request_gripper_open);
  ack(open);
  const auto advance = fsm.step(in);
  assert(advance.twist.vx > 0);
  robot_x += advance.twist.vx * cfg.grasp_advance_duration_s;
  in.now_s += cfg.grasp_advance_duration_s + dt;
  const auto close = fsm.step(in);
  assert(close.request_gripper_close);
  ack(close);
  assert(fsm.state() == MissionState::ConfirmCargoRoi);

  const double rel_fwd = green2_x - robot_x;
  const double rel_left = green2_y - robot_y;
  assert(cfg.gripper_region.contains(rel_fwd, rel_left));
  double x = 0.0, y = 0.0;
  assert(camera.bodyToImage(rel_fwd, rel_left, x, y));
  in.raw_detections = {{x, y, 0.05, 0.1, "0", 0.95}};
  in.raw_detections_fresh = true;
  for (unsigned i = 0; i < cfg.roi_min_pass_frames; ++i) {
    ++in.raw_detections_seq;
    in.now_s += dt;
    fsm.step(in);
  }
  assert(fsm.holdingCargo());
  assert(fsm.state() == MissionState::NavToSafeZone);
}
}  // namespace

int main()
{
  checkIngress();
  runPickup(1.0);
  runPickup(0.5);
  runBlueObstacleMultiBlockPickup();
  std::cout << "test_pickup_loop PASSED\n";
}
