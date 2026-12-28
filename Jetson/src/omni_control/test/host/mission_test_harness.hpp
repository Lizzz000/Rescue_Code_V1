#pragma once
// 任务机宿主机测试共用的模拟位姿、检测帧与夹爪应答。
// 各场景独立构造状态机，使用同一套原始里程计和场地坐标换算。
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

#include "omni_control/mission/field/field_geometry.hpp"
#include "omni_control/mission/field/odometry_calibrator.hpp"
#include "omni_control/mission/fsm/mission_fsm.hpp"
#include "omni_control/mission/fsm/transport_feedback.hpp"
#include "omni_control/mission/node/gripper_bridge.hpp"
#include "omni_control/mission/node/odom_reset_monitor.hpp"
#include "omni_control/mission/vision/observation_window.hpp"
#include "omni_control/mission/rules/roi_verifier.hpp"
#include "omni_control/mission/vision/blue_avoidance.hpp"
#include <omni_interfaces/common/core/camera_projection.hpp>

namespace mission_test
{
using namespace omni_control_mission;
constexpr double kDt = 0.05;

struct Pt { double x{0.0}; double y{0.0}; double z{0.0}; };
struct Ctr { bool valid{false}; double x{0.0}; double y{0.0}; };
struct MockObs
{
  bool valid{false};
  bool committed{false};
  int bev_width{400};
  int bev_height{200};
  std::vector<Pt> corners;
  std::vector<Pt> left_region;
  std::vector<Pt> right_region;
  std::vector<Pt> split_line;
  Ctr whole_center;
  Ctr left_center;
  Ctr right_center;
};

struct Sim
{
  double raw_x{0.0};
  double raw_y{0.0};
  double raw_yaw{0.0};
  double unwrapped{0.0};
  double dpsi{0.0};
  double dx{0.0};
  double dy{0.0};
};

inline const NormalizedRoi kTestRoi{0.35, 0.66, 0.30, 0.32};

inline double wrap(double rad)
{
  while (rad > kPi) {
    rad -= 2.0 * kPi;
  }
  while (rad < -kPi) {
    rad += 2.0 * kPi;
  }
  return rad;
}

inline double deg(double value)
{
  return value * kPi / 180.0;
}

inline bool near(double a, double b, double tol = 1e-6)
{
  return std::fabs(a - b) <= tol;
}

inline void anchorSim(Sim & sim, const Pose2D & known)
{
  sim.dpsi = wrap(known.yaw_rad - sim.raw_yaw);
  const double c = std::cos(sim.dpsi);
  const double s = std::sin(sim.dpsi);
  sim.dx = known.x_m - (c * sim.raw_x - s * sim.raw_y);
  sim.dy = known.y_m - (s * sim.raw_x + c * sim.raw_y);
}

inline void syncTranslation(Sim & sim, double arena_x, double arena_y)
{
  const double c = std::cos(sim.dpsi);
  const double s = std::sin(sim.dpsi);
  sim.dx = arena_x - (c * sim.raw_x - s * sim.raw_y);
  sim.dy = arena_y - (s * sim.raw_x + c * sim.raw_y);
}

inline Pose2D arenaOf(const Sim & sim)
{
  const double c = std::cos(sim.dpsi);
  const double s = std::sin(sim.dpsi);
  Pose2D pose;
  pose.x_m = c * sim.raw_x - s * sim.raw_y + sim.dx;
  pose.y_m = s * sim.raw_x + c * sim.raw_y + sim.dy;
  pose.yaw_rad = wrap(sim.raw_yaw + sim.dpsi);
  pose.valid = true;
  return pose;
}

inline void writeRaw(MissionInput & in, const Sim & sim)
{
  in.raw_robot_pose = {sim.raw_x, sim.raw_y, sim.raw_yaw, true};
}

inline void integrate(Sim & sim, const Twist2D & twist, double dt)
{
  const double yaw = sim.raw_yaw;
  sim.raw_x += (std::cos(yaw) * twist.vx - std::sin(yaw) * twist.vy) * dt;
  sim.raw_y += (std::sin(yaw) * twist.vx + std::cos(yaw) * twist.vy) * dt;
  sim.unwrapped += twist.wz * dt;
  sim.raw_yaw = wrap(sim.raw_yaw + twist.wz * dt);
}

inline void place(Sim & sim, double x, double y, double yaw)
{
  const double xr = x - sim.dx;
  const double yr = y - sim.dy;
  const double c = std::cos(sim.dpsi);
  const double s = std::sin(sim.dpsi);
  sim.raw_x = c * xr + s * yr;
  sim.raw_y = -s * xr + c * yr;
  sim.raw_yaw = wrap(yaw - sim.dpsi);
}

inline void presetTask(const OmniMissionStateMachine & fsm, MissionInput & in)
{
  switch (fsm.state()) {
    case MissionState::NavToSafeZone:
      in.active_vision_task = fsm.homePose().valid ? "seg" : "field";
      break;
    case MissionState::AlignSafeHalfZone:
    case MissionState::VisualReleaseRetreat:
    case MissionState::PostDropRealignOdom:
    case MissionState::Idle:
      in.active_vision_task = "field";
      break;
    default:
      in.active_vision_task = "seg";
      break;
  }
}

inline MissionOutput commandThenAck(
  OmniMissionStateMachine & fsm, MissionInput & in, bool open)
{
  const auto first = fsm.step(in);
  assert(open ? first.request_gripper_open : first.request_gripper_close);
  assert(first.gripper_cmd_seq != 0U);
  const auto held = fsm.state();
  const auto stale = fsm.step(in);
  assert(stale.gripper_cmd_seq == first.gripper_cmd_seq);
  assert(fsm.state() == held);
  in.gripper_ack_seq = first.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Reached;
  return fsm.step(in);
}

inline NormDetection box(const char * class_id, double cx, double cy, double w = 0.08, double h = 0.08)
{
  NormDetection det;
  det.cx = cx;
  det.cy = cy;
  det.w = w;
  det.h = h;
  det.class_id = class_id;
  det.score = 0.90;
  return det;
}

inline NormDetection bodyBox(const char * class_id, double x_m, double y_m)
{
  const rescue::CameraProjection camera;
  double cx = 0.0;
  double cy = 0.0;
  assert(camera.bodyToImage(x_m, y_m, cx, cy));
  return box(class_id, cx, cy);
}

inline RoiVerdict verifyRoi(
  const std::vector<NormDetection> & dets,
  TripPhase phase,
  bool first_single,
  std::uint32_t max_targets)
{
  return RoiVerifier::verifyGripperRoi(
    dets, kTestRoi, rescue::CameraProjection{}, rescue::GripperRegion{}, 0.25, CargoIds{}, phase,
    first_single, max_targets);
}

inline MissionInput freshInput()
{
  MissionInput in;
  in.link_online = true;
  in.chassis_disabled = true;
  in.field_frame_fresh = true;
  in.imu_ready = true;
  in.raw_robot_pose = {0.0, 0.0, 0.0, true};
  in.active_vision_task = "seg";
  in.raw_detections_fresh = true;
  return in;
}

inline void closeAndReach(OmniMissionStateMachine & fsm, MissionInput & in, MissionState expected)
{
  const auto opened = fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);
  assert(opened.request_gripper_close);
  assert(opened.gripper_cmd_seq != 0U);
  fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);
  in.gripper_ack_seq = opened.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Reached;
  fsm.step(in);
  assert(fsm.state() == expected);
}

inline void bootToSearch(OmniMissionStateMachine & fsm, MissionInput & in)
{
  closeAndReach(fsm, in, MissionState::TransitToPile);
  presetTask(fsm, in);
  fsm.step(in);
  in.now_s += MissionConfig{}.initial_duration_s + kDt;
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  assert(!fsm.homePose().valid);
}

inline void alignCargo(OmniMissionStateMachine & fsm, MissionInput & in, const char * class_id)
{
  in.target_valid = true;
  in.target_class_id = class_id;
  in.target_norm_x = 0.50;
  in.target_norm_y = 0.80;
  in.active_vision_task = "seg";
  ++in.target_seq;
  fsm.step(in);
  // 同一目标帧被定时器重复读取，不能凑成两帧。
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  ++in.target_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::GraspCargo);
}

inline void ackOutput(
  OmniMissionStateMachine & fsm, MissionInput & in, const MissionOutput & first)
{
  const auto held = fsm.state();
  const auto stale = fsm.step(in);
  assert(stale.gripper_cmd_seq == first.gripper_cmd_seq);
  assert(fsm.state() == held);
  in.gripper_ack_seq = first.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Reached;
  fsm.step(in);
}

inline void graspLoadedCargo(
  OmniMissionStateMachine & fsm, MissionInput & in, const MissionConfig & cfg)
{
  bool saw_open = false;
  bool saw_advance = false;
  for (int i = 0; i < 40; ++i) {
    if (fsm.state() == MissionState::ConfirmCargoRoi) {
      assert(saw_open && saw_advance);
      return;
    }
    const auto out = fsm.step(in);
    if (out.request_gripper_close && !saw_open) {
      ackOutput(fsm, in, out);
      continue;
    }
    if (out.request_gripper_open) {
      saw_open = true;
      ackOutput(fsm, in, out);
      continue;
    }
    if (out.request_gripper_close) {
      assert(saw_advance);
      ackOutput(fsm, in, out);
      assert(fsm.state() == MissionState::ConfirmCargoRoi);
      return;
    }
    if (out.twist.vx > 0.05) {
      saw_advance = true;
      assert(near(out.twist.vx, cfg.grasp_advance_speed_mps, 1e-9));
    }
    in.now_s += kDt;
  }
  assert(false);
}

inline void nextDetectionFrame(MissionInput & in)
{
  ++in.raw_detections_seq;
  in.raw_detections_fresh = true;
}

inline void passRoi(
  OmniMissionStateMachine & fsm, MissionInput & in, const std::vector<NormDetection> & dets)
{
  assert(fsm.state() == MissionState::ConfirmCargoRoi);
  in.raw_detections = dets;
  fsm.step(in);
  assert(fsm.state() == MissionState::ConfirmCargoRoi);
  nextDetectionFrame(in);
  fsm.step(in);
  assert(fsm.state() == MissionState::ConfirmCargoRoi);
  nextDetectionFrame(in);
  fsm.step(in);
}

inline void showReleaseHalf(
  const OmniMissionStateMachine & fsm, MissionInput & in, const MissionConfig & cfg, double travel_m)
{
  const bool right = fsm.dropSide() == DropSide::Right;
  in.active_vision_task = "field";
  in.left_valid = !right;
  in.right_valid = right;
  double x, y;
  assert(cfg.camera.imageToBodyAt(
    right ? cfg.right_half_target_x : cfg.left_half_target_x,
    right ? cfg.right_half_target_y : cfg.left_half_target_y, 0.0, x, y));
  assert(cfg.camera.bodyToImageAt(x - travel_m, y, 0.0,
    right ? in.right_norm_x : in.left_norm_x, right ? in.right_norm_y : in.left_norm_y));
  ++in.field_seq;
}

inline void confirmRelease(OmniMissionStateMachine & fsm, MissionInput & in, const MissionConfig & cfg)
{
  showReleaseHalf(fsm, in, cfg, 0.0);
  const auto approach = fsm.step(in);
  assert(approach.twist.vx > 0.0 && approach.twist.vx <= cfg.release_speed_mps);
  assert(!approach.request_gripper_open);
  showReleaseHalf(fsm, in, cfg, cfg.release_advance_m);
  assert(!fsm.step(in).request_gripper_open);
  assert(!fsm.step(in).request_gripper_open);  // 重复帧不能放行
  ++in.field_seq;
  const auto armed = fsm.step(in);
  assert(armed.detail == std::string("opening_to_release"));
  assert(near(armed.twist.vx, 0.0) && !armed.request_gripper_open);
}

inline void approachThenOpen(OmniMissionStateMachine & fsm, MissionInput & in, const MissionConfig & cfg)
{
  confirmRelease(fsm, in, cfg);
  const auto out = fsm.step(in);
  assert(out.request_gripper_open);
  fsm.step(in);
  assert(fsm.state() == MissionState::VisualReleaseRetreat);
  in.gripper_ack_seq = out.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Reached;
  fsm.step(in);
  in.left_valid = in.right_valid = false;
}

inline void retreatToRealign(OmniMissionStateMachine & fsm, MissionInput & in, double duration)
{
  const double t0 = in.now_s;
  bool saw_back = false;
  while (fsm.state() == MissionState::VisualReleaseRetreat) {
    const auto out = fsm.step(in);
    assert(!out.request_gripper_close);
    if (out.twist.vx < -0.1) {
      saw_back = true;
    }
    assert(near(out.twist.vy, 0.0));
    in.now_s += kDt;
    assert(in.now_s - t0 < duration + 1.0);
  }
  assert(saw_back);
  assert(in.now_s - t0 >= duration - 1e-9);
  assert(fsm.state() == MissionState::PostDropRealignOdom);
}

inline void confirmHalf(OmniMissionStateMachine & fsm, MissionInput & in, const MissionConfig & cfg)
{
  in.active_vision_task = "field";
  in.left_valid = fsm.dropSide() == DropSide::Left;
  in.right_valid = fsm.dropSide() == DropSide::Right;
  in.left_norm_x = cfg.left_half_target_x;
  in.left_norm_y = cfg.left_half_target_y;
  in.right_norm_x = cfg.right_half_target_x;
  in.right_norm_y = cfg.right_half_target_y;
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::AlignSafeHalfZone);
  ++in.field_seq;
  fsm.step(in);
  fsm.step(in);
  assert(fsm.state() == MissionState::AlignSafeHalfZone);
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::VisualReleaseRetreat);
  in.left_valid = false;
  in.right_valid = false;
}

inline void realignAndLeave(
  OmniMissionStateMachine & fsm, MissionInput & in, Sim & sim, const MissionConfig & cfg)
{
  const bool right = fsm.dropSide() == DropSide::Right;
  const double lateral = right ? cfg.right_half_lateral_offset_m :
    cfg.left_half_lateral_offset_m;
  const double psi = cfg.safe_zone_pose.yaw_rad;
  const double half_x = cfg.safe_zone_pose.x_m - lateral * std::sin(psi);
  const double half_y = cfg.safe_zone_pose.y_m + lateral * std::cos(psi);
  const auto before = fsm.arenaPose();
  sim.raw_x += 0.12;
  writeRaw(in, sim);
  in.active_vision_task = "field";
  in.left_valid = !right;
  in.right_valid = right;
  in.left_norm_x = cfg.left_half_target_x;
  in.left_norm_y = cfg.left_half_target_y;
  in.right_norm_x = cfg.right_half_target_x;
  in.right_norm_y = cfg.right_half_target_y;
  in.whole_valid = true;
  in.whole_norm_x = 0.20;
  in.whole_norm_y = 0.20;
  in.field_yaw_error_rad = 0.0;
  ++in.field_seq;
  fsm.step(in);
  const auto drifted = fsm.arenaPose();
  assert(std::hypot(drifted.x_m - before.x_m, drifted.y_m - before.y_m) > 0.05);
  assert(fsm.state() == MissionState::PostDropRealignOdom);
  fsm.step(in);
  assert(fsm.state() == MissionState::PostDropRealignOdom);
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::ReturnToCenter);
  in.left_valid = false;
  in.right_valid = false;
  in.whole_valid = false;
  syncTranslation(sim, half_x, half_y);
  const auto fixed = fsm.arenaPose();
  assert(near(fixed.x_m, half_x));
  assert(near(fixed.y_m, half_y));
  const auto sim_pose = arenaOf(sim);
  assert(near(sim_pose.x_m, fixed.x_m, 1e-4));
  assert(near(sim_pose.y_m, fixed.y_m, 1e-4));
}

inline void recoverAfterBadRoi(OmniMissionStateMachine & fsm, MissionInput & in, const MissionConfig & cfg)
{
  assert(fsm.state() == MissionState::RoiFailRecovery);
  const auto supply_before = fsm.deliveredSupplyCount();
  const auto total_before = fsm.deliveredTotalCount();
  commandThenAck(fsm, in, true);
  const double t0 = in.now_s;
  bool saw_back = false;
  MissionOutput out;
  for (int i = 0; i < 20; ++i) {
    out = fsm.step(in);
    if (out.request_gripper_close) {
      break;
    }
    if (out.twist.vx < -0.05) {
      saw_back = true;
    }
    in.now_s += kDt;
  }
  assert(saw_back);
  assert(in.now_s - t0 >= cfg.roi_fail_retreat_duration_s - 1e-9);
  assert(out.request_gripper_close);
  fsm.step(in);
  in.gripper_ack_seq = out.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Reached;
  fsm.step(in);
  assert(fsm.state() == MissionState::RoiFailRecovery);
  const auto turn = fsm.step(in);
  if (cfg.roi_fail_turn_away_rad != 0.0) {
    assert(fsm.state() == MissionState::RoiFailRecovery);
    assert(turn.twist.wz * cfg.roi_fail_turn_away_rad > 0.0);
    // 模拟转向完成的航向反馈，负角转动同样需要正确回绕。
    in.now_s += std::fabs(cfg.roi_fail_turn_away_rad / turn.twist.wz) + kDt;
    in.raw_robot_pose.yaw_rad = wrap(in.raw_robot_pose.yaw_rad + cfg.roi_fail_turn_away_rad);
    fsm.step(in);
  }
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  assert(!fsm.holdingCargo());
  assert(fsm.deliveredSupplyCount() == supply_before);
  assert(fsm.deliveredTotalCount() == total_before);
}

inline std::vector<NormDetection> greenBlocks(int count)
{
  assert(count >= 1 && count <= 4);
  const double y[4] = {-0.036, -0.012, 0.012, 0.036};
  std::vector<NormDetection> dets;
  for (int i = 0; i < count; ++i) {
    dets.push_back(bodyBox("0", 0.159, y[i]));
  }
  return dets;
}

inline MissionConfig originPileConfig()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  cfg.start_pose = {0.0, 0.0, 0.0, true};
  cfg.pile_x_m = 0.0;
  cfg.pile_y_m = 0.0;
  cfg.grasp_advance_duration_s = 0.12;
  cfg.grasp_advance_speed_mps = 0.18;
  cfg.release_advance_m = 0.30;
  cfg.release_speed_mps = 0.25;
  cfg.retreat_duration_s = 0.30;
  cfg.retreat_speed_mps = 0.25;
  cfg.first_trip_single_green = true;
  cfg.max_targets_per_trip = 3U;
  cfg.roi_confirm_frames = 3U;
  cfg.roi_min_pass_frames = 2U;
  return cfg;
}

inline void loadUntilVisualApproach(
  OmniMissionStateMachine & fsm,
  MissionInput & in,
  Sim & sim,
  const MissionConfig & cfg,
  const std::vector<NormDetection> & dets)
{
  alignCargo(fsm, in, "0");
  graspLoadedCargo(fsm, in, cfg);
  passRoi(fsm, in, dets);
  assert(fsm.state() == MissionState::NavToSafeZone);

  const double lateral = cfg.left_half_lateral_offset_m;
  const double psi = cfg.safe_zone_pose.yaw_rad;
  const double half_x = cfg.safe_zone_pose.x_m - lateral * std::sin(psi);
  const double half_y = cfg.safe_zone_pose.y_m + lateral * std::cos(psi);
  place(sim, half_x, half_y, psi);
  writeRaw(in, sim);
  presetTask(fsm, in);
  if (fsm.homePose().valid) {
    in.active_vision_task = "seg";
    in.raw_detections_fresh = true;
    in.raw_detections.clear();
    fsm.step(in);
    assert(fsm.state() == MissionState::NavToSafeZone);
  }
  confirmHalf(fsm, in, cfg);
  assert(fsm.state() == MissionState::VisualReleaseRetreat);
}

inline void deliverBlocksAndReturn(
  OmniMissionStateMachine & fsm,
  MissionInput & in,
  Sim & sim,
  const MissionConfig & cfg,
  const std::vector<NormDetection> & dets,
  std::uint32_t expect_total)
{
  loadUntilVisualApproach(fsm, in, sim, cfg, dets);
  approachThenOpen(fsm, in, cfg);
  assert(fsm.deliveredTotalCount() == expect_total);
  retreatToRealign(fsm, in, cfg.retreat_duration_s);
  realignAndLeave(fsm, in, sim, cfg);
  assert(fsm.state() == MissionState::ReturnToCenter);

  const double dx = cfg.safe_zone_pose.x_m - cfg.pile_x_m;
  const double dy = cfg.safe_zone_pose.y_m - cfg.pile_y_m;
  const double length = std::hypot(dx, dy);
  const double back_x = cfg.pile_x_m + (dx / length) * cfg.center_search_standoff_m;
  const double back_y = cfg.pile_y_m + (dy / length) * cfg.center_search_standoff_m;
  const double back_yaw = std::atan2(
    cfg.pile_y_m - cfg.safe_zone_pose.y_m, cfg.pile_x_m - cfg.safe_zone_pose.x_m);
  place(sim, back_x, back_y, back_yaw);
  writeRaw(in, sim);
  presetTask(fsm, in);
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
}

inline void deliverFirstToPostDrop(
  OmniMissionStateMachine & fsm, MissionInput & in, Sim & sim, const MissionConfig & cfg)
{
  loadUntilVisualApproach(fsm, in, sim, cfg, greenBlocks(1));
  approachThenOpen(fsm, in, cfg);
  retreatToRealign(fsm, in, cfg.retreat_duration_s);
  assert(fsm.state() == MissionState::PostDropRealignOdom);
}

inline void setWholeField(
  MissionInput & in, const MissionConfig & cfg, double yaw_error_rad)
{
  in.active_vision_task = "field";
  in.left_valid = false;
  in.right_valid = false;
  in.whole_valid = true;
  in.whole_norm_x = cfg.whole_target_x;
  in.whole_norm_y = cfg.whole_target_y;
  in.field_yaw_error_rad = yaw_error_rad;
  ++in.field_seq;
}

void runCargoTests();
void runDeliveryTests();
void runFaultPauseTests();
}  // namespace mission_test
