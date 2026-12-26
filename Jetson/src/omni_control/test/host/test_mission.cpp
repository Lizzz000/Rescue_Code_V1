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
#include "omni_control/mission/vision/observation_window.hpp"
#include "omni_control/mission/rules/roi_verifier.hpp"
#include "omni_control/mission/rules/transport_policy.hpp"
#include "omni_control/mission/vision/blue_avoidance.hpp"
#include <omni_interfaces/common/core/camera_projection.hpp>

using namespace omni_control_mission;

namespace
{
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

double wrap(double rad)
{
  while (rad > kPi) {
    rad -= 2.0 * kPi;
  }
  while (rad < -kPi) {
    rad += 2.0 * kPi;
  }
  return rad;
}

double deg(double value)
{
  return value * kPi / 180.0;
}

bool near(double a, double b, double tol = 1e-6)
{
  return std::fabs(a - b) <= tol;
}

void anchorSim(Sim & sim, const Pose2D & known)
{
  sim.dpsi = wrap(known.yaw_rad - sim.raw_yaw);
  const double c = std::cos(sim.dpsi);
  const double s = std::sin(sim.dpsi);
  sim.dx = known.x_m - (c * sim.raw_x - s * sim.raw_y);
  sim.dy = known.y_m - (s * sim.raw_x + c * sim.raw_y);
}

void syncTranslation(Sim & sim, double arena_x, double arena_y)
{
  const double c = std::cos(sim.dpsi);
  const double s = std::sin(sim.dpsi);
  sim.dx = arena_x - (c * sim.raw_x - s * sim.raw_y);
  sim.dy = arena_y - (s * sim.raw_x + c * sim.raw_y);
}

Pose2D arenaOf(const Sim & sim)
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

void writeRaw(MissionInput & in, const Sim & sim)
{
  in.raw_robot_pose = {sim.raw_x, sim.raw_y, sim.raw_yaw, true};
}

void integrate(Sim & sim, const Twist2D & twist, double dt)
{
  const double yaw = sim.raw_yaw;
  sim.raw_x += (std::cos(yaw) * twist.vx - std::sin(yaw) * twist.vy) * dt;
  sim.raw_y += (std::sin(yaw) * twist.vx + std::cos(yaw) * twist.vy) * dt;
  sim.unwrapped += twist.wz * dt;
  sim.raw_yaw = wrap(sim.raw_yaw + twist.wz * dt);
}

void place(Sim & sim, double x, double y, double yaw)
{
  const double xr = x - sim.dx;
  const double yr = y - sim.dy;
  const double c = std::cos(sim.dpsi);
  const double s = std::sin(sim.dpsi);
  sim.raw_x = c * xr + s * yr;
  sim.raw_y = -s * xr + c * yr;
  sim.raw_yaw = wrap(yaw - sim.dpsi);
}

void presetTask(const OmniMissionStateMachine & fsm, MissionInput & in)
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

MissionOutput commandThenAck(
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

NormDetection box(const char * class_id, double cx, double cy, double w = 0.08, double h = 0.08)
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

NormDetection bodyBox(const char * class_id, double x_m, double y_m)
{
  const rescue::CameraProjection camera;
  double cx = 0.0;
  double cy = 0.0;
  assert(camera.bodyToImage(x_m, y_m, cx, cy));
  return box(class_id, cx, cy);
}

const NormalizedRoi kTestRoi{0.35, 0.66, 0.30, 0.32};

RoiVerdict verifyRoi(
  const std::vector<NormDetection> & dets,
  TripPhase phase,
  bool first_single,
  std::uint32_t max_targets)
{
  return RoiVerifier::verifyGripperRoi(
    dets, kTestRoi, rescue::CameraProjection{}, rescue::GripperRegion{}, 0.25, CargoIds{}, phase,
    first_single, max_targets);
}

void testFieldGeometry()
{
  MockObs obs;
  obs.valid = true;
  obs.committed = true;
  obs.corners = {{0, 0, 0}, {100, 0, 0}, {100, 50, 0}, {0, 50, 0}};
  obs.whole_center = {true, 0.5, 0.5};
  assert(field_geometry::validObservation(obs));
  field_geometry::sanitizeCenters(obs);
  assert(obs.whole_center.valid && !obs.left_center.valid);
}

void testFieldYawProjection()
{
  const rescue::CameraProjection camera;
  const double half_width_m = 0.30;
  const auto cornersFor = [&](double offset_rad, double distance_m, Pt & left, Pt & right) {
    // 远边在场地正前方 distance_m 处；机器人相对场地方向偏 offset_rad。
    const double c = std::cos(offset_rad);
    const double s = std::sin(offset_rad);
    double norm_x = 0.0;
    double norm_y = 0.0;
    assert(camera.bodyToImageAt(
      c * distance_m + s * half_width_m, -s * distance_m + c * half_width_m, 0.0,
      norm_x, norm_y));
    left = {norm_x, norm_y, 0.0};
    assert(camera.bodyToImageAt(
      c * distance_m - s * half_width_m, -s * distance_m - c * half_width_m, 0.0,
      norm_x, norm_y));
    right = {norm_x, norm_y, 0.0};
  };

  for (const double offset_deg : {-10.0, 10.0}) {
    const double offset = deg(offset_deg);
    for (const double distance : {0.67, 1.47}) {
      Pt left;
      Pt right;
      cornersFor(offset, distance, left, right);
      // 对应仿真 FieldLandmark 的场中 1.47 m 与停靠点 0.67 m；旧像素斜率只有 2.02°/3.94°。
      const auto projected = field_geometry::farEdgeYawErrorRad(camera, left, right);
      assert(projected && near(*projected, -offset, 1e-9));
      const double pixel = std::atan2(
        (left.y - right.y) * camera.image_height_px, (right.x - left.x) * camera.image_width_px);
      const double expected_pixel = -(offset_deg / 10.0) * (distance < 1.0 ? 3.943 : 2.017);
      assert(near(pixel, deg(expected_pixel), deg(0.01)));
    }
  }

  // 光线不落地或远边退化时，不允许把像素斜率传给底盘。
  rescue::CameraProjection horizontal = camera;
  horizontal.pitch_rad = 0.0;
  Pt left;
  Pt right;
  cornersFor(deg(-10.0), 1.47, left, right);
  assert(!field_geometry::farEdgeYawErrorRad(horizontal, left, right));
  assert(!field_geometry::farEdgeYawErrorRad(camera, left, left));
  right.x = std::numeric_limits<double>::quiet_NaN();
  assert(!field_geometry::farEdgeYawErrorRad(camera, left, right));
}

void testCalibratorMath()
{
  OdometryCalibrator cal;
  const Pose2D raw{0.0, 0.0, 0.0, true};
  const Pose2D known{-1.20, 0.85, deg(-35.0), true};
  assert(!cal.toArenaPose(raw).valid);
  cal.anchorFullPose(raw, known);
  const auto arena = cal.toArenaPose(raw);
  assert(near(arena.x_m, known.x_m));
  assert(near(arena.y_m, known.y_m));
  assert(near(arena.yaw_rad, known.yaw_rad));

  Pose2D drifted = raw;
  drifted.x_m = 0.12;
  const auto before = cal.toArenaPose(drifted);
  cal.recalibratePosition(drifted, -1.15, 0.0);
  const auto fixed = cal.toArenaPose(drifted);
  assert(near(fixed.x_m, -1.15));
  assert(near(fixed.y_m, 0.0));
  assert(near(fixed.yaw_rad, before.yaw_rad));
  assert(std::hypot(before.x_m + 1.15, before.y_m) > 0.05);
  cal.reset();
  assert(!cal.toArenaPose(drifted).valid);
  cal.anchorFullPose({0.4, 0.2, deg(170), true}, {0.8, 0.0, deg(-100), true});
  const auto turned = cal.toArenaPose({0.5, 0.2, deg(-170), true});
  assert(near(turned.x_m, 0.8) && near(turned.y_m, 0.1));
  assert(near(turned.yaw_rad, deg(-80)));
}

void testRoiRules()
{
  const auto green = verifyRoi(
    {box("0", 0.50, 0.82)}, TripPhase::First, true, 3U);
  assert(green.passed);
  assert(green.drop_side == DropSide::Left);
  assert(green.supply_count == 1U);

  const auto edge_blue = verifyRoi(
    {box("1", 0.30, 0.80, 0.20, 0.20)}, TripPhase::First, true, 3U);
  assert(!edge_blue.passed);
  assert(std::string(edge_blue.reason) == "blue in ROI");

  const auto edge_green = verifyRoi(
    {box("0", 0.30, 0.80, 0.20, 0.20)}, TripPhase::First, true, 3U);
  assert(!edge_green.passed);
  assert(std::string(edge_green.reason) == "empty ROI");

  const auto mixed = verifyRoi(
    {box("0", 0.50, 0.80), box("3", 0.55, 0.84)},
    TripPhase::Subsequent, true, 3U);
  assert(!mixed.passed);
  assert(std::string(mixed.reason) == "orange must be exactly one and alone");
}

void testCameraProjectionAndRoiBoundaries()
{
  const rescue::CameraProjection camera;
  double norm_x = 0.0;
  double norm_y = 0.0;
  assert(camera.bodyToImage(0.201194, 0.000532, norm_x, norm_y));
  assert(near(norm_x, 0.503014, 1e-5));
  assert(near(norm_y, 0.685903, 1e-5));
  double body_x = 0.0;
  double body_y = 0.0;
  assert(camera.imageToBody(norm_x, norm_y, body_x, body_y));
  assert(near(body_x, 0.201194, 1e-6));
  assert(near(body_y, 0.000532, 1e-6));

  // 三块夹紧时仿真展示在 ±0.04，仍在投影后的夹爪匹配区内。
  const auto three = verifyRoi({
    bodyBox("0", 0.159, -0.04), bodyBox("0", 0.159, 0.0), bodyBox("0", 0.159, 0.04)
  }, TripPhase::Subsequent, true, 3U);
  assert(three.passed);
  assert(three.supply_count == 3U);

  // 闭爪后四块横排，外侧两块的中心已被挤出夹区，框仍压在夹口上。
  std::vector<NormDetection> crowded{
    bodyBox("2", 0.159, -0.06), bodyBox("0", 0.159, -0.02),
    bodyBox("0", 0.159, 0.02), bodyBox("0", 0.159, 0.06)
  };
  for (auto & det : crowded) {
    det.w = 0.05 * camera.fx_px / (camera.opticalDepth(0.159, camera.plane_z_m) * camera.image_width_px);
  }
  const auto overfilled = verifyRoi(crowded, TripPhase::Subsequent, true, 3U);
  assert(!overfilled.passed && overfilled.supply_count == 0U);
  assert(std::string(overfilled.reason) == "per-trip target limit exceeded");
  crowded.pop_back();
  const auto adjacent = verifyRoi(crowded, TripPhase::Subsequent, true, 3U);
  assert(adjacent.passed && adjacent.supply_count == 2U);
  crowded.push_back(bodyBox("0", 0.159, 0.09));
  const auto clear = verifyRoi(crowded, TripPhase::Subsequent, true, 3U);
  assert(clear.passed && clear.supply_count == 2U);

  // 只夹到 1 个黑块，另一颗在夹爪前 0.201194 m 的黑块不能被投影窗口多算。
  const auto one_black = verifyRoi({
    bodyBox("2", 0.159, 0.0), bodyBox("2", 0.201194, 0.000532)
  }, TripPhase::Subsequent, true, 3U);
  assert(one_black.passed);
  assert(one_black.supply_count == 1U);

  const auto outside = verifyRoi({
    bodyBox("2", 0.0799, 0.0)
  }, TripPhase::Subsequent, true, 3U);
  assert(!outside.passed);
  assert(std::string(outside.reason) == "empty ROI");

  // 目标块即使物理上在夹区，像素窗口不包含也不能计件。
  const NormalizedRoi narrow{0.0, 0.0, 0.10, 0.10};
  const auto pixel_rejected = RoiVerifier::verifyGripperRoi(
    {bodyBox("2", 0.159, 0.0)}, narrow, camera, rescue::GripperRegion{}, 0.25, CargoIds{},
    TripPhase::Subsequent, true, 3U);
  assert(!pixel_rejected.passed);
  assert(std::string(pixel_rejected.reason) == "empty ROI");
}

void testBlueDetourPlan()
{
  const rescue::CameraProjection camera;
  const Pose2D robot{0.0, 0.0, 0.0, true};
  const auto detour = planBlueDetour(
    camera, {bodyBox("1", 0.5, 0.03)}, "1", 0.25, robot, 1.0, 0.0, 0.0, 0.25, 1.2);
  assert(detour.active);
  assert(near(detour.side_step.x_m, 0.0));
  assert(near(detour.side_step.y_m, -0.22));
  assert(near(detour.pass.x_m, 0.75));
  assert(near(detour.pass.y_m, -0.22));

  const auto clear = planBlueDetour(
    camera, {bodyBox("1", 0.5, 0.30)}, "1", 0.25, robot, 1.0, 0.0, 0.0, 0.25, 1.2);
  assert(!clear.active);
  const Pose2D turned{0.0, 0.0, kPi, true};
  const auto behind = planBlueDetour(
    camera, {bodyBox("1", 0.5, 0.0)}, "1", 0.25, turned, 1.0, 0.0, 0.0, 0.25, 1.2);
  assert(!behind.active);
  const auto beyond = planBlueDetour(
    camera, {bodyBox("1", 1.4, 0.0)}, "1", 0.25, robot, 1.0, 0.0, 0.0, 0.25, 1.2);
  assert(!beyond.active);
}

void testSafeArrivalPolicy()
{
  assert(parallelToZone(deg(1.9), 0.09, deg(2)));
  assert(!parallelToZone(deg(-2.1), 0.0, deg(2)));
  assert(!parallelToZone(0.0, -0.11, deg(2)));
  assert(!parallelToZone(std::numeric_limits<double>::quiet_NaN(), 0.0, deg(2)));
}

MissionInput freshInput()
{
  MissionInput in;
  in.link_online = true;
  in.imu_ready = true;
  in.raw_robot_pose = {0.0, 0.0, 0.0, true};
  in.active_vision_task = "seg";
  in.raw_detections_fresh = true;
  return in;
}

void closeAndReach(OmniMissionStateMachine & fsm, MissionInput & in, MissionState expected)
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

void testStartupRequiresTelemetry()
{
  for (bool automatic : {true, false}) {
    MissionConfig cfg;
    cfg.auto_start = automatic;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in;
    if (!automatic) {
      assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
    }
    // 串口打开但尚未收到里程计，以及断线后的历史位姿，均不能触发开局。
    in.link_online = true;
    const auto waiting = fsm.step(in);
    assert(waiting.gripper_cmd_seq == 0U);
    assert(!fsm.homePose().valid);
    in = freshInput();
    in.link_online = false;
    const auto offline = fsm.step(in);
    assert(offline.gripper_cmd_seq == 0U);
    in.link_online = true;
    closeAndReach(fsm, in, MissionState::TransitToPile);
  }
}

void testTakeoverDuringFault()
{
  MissionConfig cfg;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  closeAndReach(fsm, in, MissionState::TransitToPile);
  in.motor_fault = true;
  fsm.step(in);
  assert(fsm.state() == MissionState::FaultRecovery);
  in.operator_override = true;
  in.motor_fault = false;
  fsm.step(in);
  in.operator_override = false;
  fsm.step(in);
  in.now_s += cfg.fault_clear_hold_s + kDt;
  fsm.step(in);
  assert(fsm.state() == MissionState::Idle);
  const auto idle = fsm.step(in);
  assert(!idle.request_gripper_close && !idle.request_gripper_open);
  assert(near(idle.twist.vx, 0.0) && near(idle.twist.wz, 0.0));
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  assert(fsm.state() == MissionState::StartupPrep);
}

void testIdlePauseCancelsAutoStart()
{
  OmniMissionStateMachine fsm;
  MissionInput offline;
  offline.now_s = 0.0;
  fsm.step(offline);
  assert(fsm.state() == MissionState::Idle);
  assert(fsm.handleControl(MissionControlCmd::Pause, offline.now_s));
  assert(fsm.handleControl(MissionControlCmd::Pause, offline.now_s + 1.0));

  MissionInput online = freshInput();
  online.now_s = 2.0;
  const auto out = fsm.step(online);
  assert(fsm.state() == MissionState::Idle);
  assert(out.gripper_cmd_seq == 0U);
}

void testDepartureSpin(const Pose2D & start)
{
  MissionConfig cfg;
  cfg.start_pose = start;
  cfg.initial_speed_mps = 0.36;
  cfg.initial_duration_s = 2.5;
  cfg.scatter_enabled = true;
  cfg.scatter_spin_angle_rad = 2.0 * kPi;
  cfg.scatter_spin_wz_rad_s = 2.20;
  cfg.scatter_spin_vx_mps = 0.0;
  cfg.scatter_timeout_s = 8.0;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  // 直行保持初始航向，旋转阶段按测得的航向闭环减速。
  in.raw_robot_pose = {2.0, -1.2, 0.81, true};
  closeAndReach(fsm, in, MissionState::TransitToPile);
  assert(!fsm.homePose().valid);

  // 夹爪应答到第一条速度指令之间的延迟不能扣掉直行时间。
  const double first_command_s = 1.0;
  for (double elapsed : {0.0, cfg.initial_duration_s - 0.01}) {
    in.now_s = first_command_s + elapsed;
    const auto out = fsm.step(in);
    assert(fsm.state() == MissionState::TransitToPile);
    assert(out.publish_twist);
    assert(near(out.twist.vx, cfg.initial_speed_mps));
    assert(near(out.twist.vy, 0.0));
    assert(near(out.twist.wz, 0.0));
  }
  in.now_s = first_command_s + cfg.initial_duration_s;
  const auto stop = fsm.step(in);
  assert(near(stop.twist.vx, 0.0));
  assert(fsm.state() == MissionState::ScatterPile);

  const double dt = 0.02;
  double rotation = 0.0;
  for (int i = 0; i < 500 && fsm.state() == MissionState::ScatterPile; ++i) {
    const auto out = fsm.step(in);
    if (fsm.state() == MissionState::ScatterPile) {
      assert(out.twist.wz > 0 && out.twist.wz <= cfg.scatter_spin_wz_rad_s);
      assert(near(out.twist.vx, 0.0, 1e-9));
    }
    rotation += out.twist.wz * dt;
    in.raw_robot_pose.yaw_rad = std::remainder(0.81 + rotation, 2 * kPi);
    in.now_s += dt;
  }
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  assert(!fsm.homePose().valid);
  assert(near(rotation, cfg.scatter_spin_angle_rad, cfg.nav_yaw_tol_rad));
  in.imu_ready = false;
  const auto lost = fsm.step(in);
  assert(fsm.state() == MissionState::FaultRecovery);
  assert(lost.detail == "imu_unavailable" && lost.desired_drive_mode == 0U);
  in.now_s += 2;
  fsm.step(in);
  assert(fsm.state() == MissionState::FaultRecovery);
}

void bootToSearch(OmniMissionStateMachine & fsm, MissionInput & in)
{
  closeAndReach(fsm, in, MissionState::TransitToPile);
  presetTask(fsm, in);
  fsm.step(in);
  in.now_s += MissionConfig{}.initial_duration_s + kDt;
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  assert(!fsm.homePose().valid);
}

void alignCargo(OmniMissionStateMachine & fsm, MissionInput & in, const char * class_id)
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

void ackOutput(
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

// 返程可能先补一次闭爪。张开、微进，再闭合，停在确认状态。
void graspLoadedCargo(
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

void nextDetectionFrame(MissionInput & in)
{
  ++in.raw_detections_seq;
  in.raw_detections_fresh = true;
}

void passRoi(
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

void testGyroDeparture()
{
  for (double sign : {-1.0, 1.0}) {
    MissionConfig cfg;
    cfg.initial_duration_s = 1.0;
    cfg.scatter_enabled = true;
    cfg.scatter_spin_angle_rad = 2.0 * kPi;
    cfg.scatter_spin_wz_rad_s = sign * 2.0;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    in.imu_ready = true;
    Sim sim;
    sim.raw_yaw = deg(179.0);
    writeRaw(in, sim);
    closeAndReach(fsm, in, MissionState::TransitToPile);

    sim.raw_yaw = deg(-175.0);
    writeRaw(in, sim);
    in.now_s = 1.0;
    const auto straight = fsm.step(in);
    assert(near(straight.twist.vx, cfg.initial_speed_mps));
    assert(near(straight.twist.wz, -cfg.nav_kp_yaw * deg(6.0)));
    in.now_s += cfg.initial_duration_s;
    fsm.step(in);
    // 故意让实测角速度慢于指令，超过名义时间也要等到转满一圈。
    for (int i = 0; i < 8; ++i) {
      assert(fsm.step(in).twist.wz * sign > 0.0);
      assert(!fsm.arenaPose().valid);
      sim.raw_yaw = wrap(sim.raw_yaw + sign * deg(45.0));
      writeRaw(in, sim);
      in.now_s += 0.5;
    }
    assert(fsm.step(in).detail == "scatter_done");
    assert(fsm.state() == MissionState::SearchAndServoCargo);
  }
}

void testConfirmSameTrack()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  OmniMissionStateMachine fsm(cfg);
  auto in = freshInput();
  in.imu_ready = true;
  bootToSearch(fsm, in);
  in.active_vision_task = "seg";
  in.target_valid = true;
  in.target_class_id = "0";
  in.target_norm_x = cfg.cargo_target_x;
  in.target_norm_y = cfg.cargo_target_y;
  in.target_track_id = "12";
  ++in.target_seq;
  fsm.step(in);
  in.target_track_id = "13";
  ++in.target_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  ++in.target_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::GraspCargo);
}

void testDockOffset()
{
  rescue::CameraProjection camera;
  camera.y_m = 0.018;
  // 向左转时同一个地标会向右移。真值由车体系中的刚体变换给出。
  for (const double yaw : {deg(-33), 0.0, deg(28)}) {
    for (const double y : {-0.03, 0.04}) {
      double u, v, target_u, target_v, forward, left;
      assert(camera.bodyToImageAt(0.52, y, 0, target_u, target_v));
      for (const double dx : {0.0, 0.45}) {
        const double dy = -0.3 * dx;
        const double x_now = dx + std::cos(yaw) * 0.52 - std::sin(yaw) * y;
        const double y_now = dy + std::sin(yaw) * 0.52 + std::cos(yaw) * y;
        assert(camera.bodyToImageAt(x_now, y_now, 0, u, v));
        assert(camera.dockOffset(u, v, target_u, target_v, yaw, forward, left));
        assert(near(forward, dx) && near(left, dy));
      }
    }
  }
}

void testDirectHalfApproach()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  cfg.start_pose.yaw_rad = -deg(30);
  cfg.safe_zone_pose = {0.80, 0.0, 0.0, true};
  cfg.servo_kp_zone = 2.20;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  in.imu_ready = true;
  bootToSearch(fsm, in);
  alignCargo(fsm, in, "0");
  graspLoadedCargo(fsm, in, cfg);
  passRoi(fsm, in, {box("0", 0.5, 0.8)});
  in.active_vision_task = "field";
  in.whole_valid = in.left_valid = true;
  in.whole_norm_x = cfg.whole_target_x + 0.15;
  in.whole_norm_y = cfg.whole_target_y;
  in.field_yaw_error_rad = deg(30);
  double ref_x, ref_y;
  assert(cfg.camera.imageToBodyAt(cfg.left_half_target_x, cfg.left_half_target_y, 0, ref_x, ref_y));
  const double c = std::cos(in.field_yaw_error_rad);
  const double s = std::sin(in.field_yaw_error_rad);
  assert(cfg.camera.bodyToImageAt(
    0.45 + c * ref_x - s * ref_y, 0.15 + s * ref_x + c * ref_y, 0,
    in.left_norm_x, in.left_norm_y));
  ++in.field_seq;
  assert(fsm.step(in).detail == "align_half");
  ++in.field_seq;
  const auto approach = fsm.step(in);
  assert(approach.twist.vx > 0 && approach.twist.vy > 0 && approach.twist.wz > 0);
  assert(near(approach.twist.vx, 3.0 * approach.twist.vy));
  assert(near(std::hypot(approach.twist.vx, approach.twist.vy), cfg.servo_max_zone_mps));
  assert(!fsm.arenaPose().valid);
}

void testSafeZoneBearing()
{
  for (const double start_deg : {-45.0, 45.0, -135.0, 135.0}) {
    MissionConfig cfg;
    cfg.scatter_enabled = false;
    cfg.start_pose.yaw_rad = deg(start_deg);
    cfg.safe_zone_pose.yaw_rad = std::fabs(start_deg) < 90.0 ? kPi : 0.0;
    const double turn = wrap(cfg.safe_zone_pose.yaw_rad - cfg.start_pose.yaw_rad);
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    in.imu_ready = true;
    Sim sim;
    sim.raw_yaw = deg(173.0);
    writeRaw(in, sim);
    bootToSearch(fsm, in);
    alignCargo(fsm, in, "0");
    graspLoadedCargo(fsm, in, cfg);
    passRoi(fsm, in, {box("0", 0.5, 0.8)});
    presetTask(fsm, in);

    // 开机角非零，经过 ±π 也应向最近的己方方向转。未定位时不得使用平移里程计。
    // 抓取中已转过半圈时，最短转向应与初始摆车推算相反。
    sim.raw_yaw = wrap(deg(173.0) + kPi);
    writeRaw(in, sim);
    assert(fsm.step(in).twist.wz * turn < 0.0);
    sim.raw_yaw = deg(173.0);
    writeRaw(in, sim);
    const auto seek = fsm.step(in);
    assert(seek.twist.wz * turn > 0.0);
    assert(std::fabs(seek.twist.wz) <= cfg.safe_search_wz_rad_s);
    in.left_valid = true;
    in.left_norm_x = cfg.left_half_target_x;
    in.left_norm_y = cfg.left_half_target_y;
    ++in.field_seq;
    fsm.step(in);
    assert(fsm.state() == MissionState::NavToSafeZone);
    in.left_valid = false;
    // 到达己方朝向后，整框伺服应能修正摆车误差，避免和最初的陀螺仪目标抢控制。
    sim.raw_yaw = wrap(deg(173.0) + turn);
    sim.unwrapped = turn;
    writeRaw(in, sim);
    in.whole_valid = true;
    in.whole_norm_x = cfg.whole_target_x;
    in.whole_norm_y = cfg.whole_target_y - 0.10;
    in.field_yaw_error_rad = deg(6.0);
    assert(fsm.step(in).detail == "approach_whole");
    sim.raw_yaw = wrap(sim.raw_yaw + deg(5.0));
    sim.unwrapped += deg(5.0);
    writeRaw(in, sim);
    const auto approach = fsm.step(in);
    assert(approach.twist.vx > 0.0 && approach.twist.wz > 0.0);
    assert(!fsm.arenaPose().valid);
    in.whole_valid = false;
    bool left = false;
    bool right = false;
    for (int i = 0; i < 360; ++i) {
      writeRaw(in, sim);
      const auto out = fsm.step(in);
      assert(near(out.twist.vx, 0.0) && near(out.twist.vy, 0.0));
      assert(!fsm.arenaPose().valid);
      integrate(sim, out.twist, kDt);
      in.now_s += kDt;
      if (i > 70) {
        const double rel = wrap(sim.unwrapped - turn);
        assert(std::fabs(rel) < cfg.safe_search_half_angle_rad + 0.05);
        left |= rel > 0.35;
        right |= rel < -0.35;
      }
    }
    assert(left && right);
  }
}

void showReleaseHalf(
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

void confirmRelease(OmniMissionStateMachine & fsm, MissionInput & in, const MissionConfig & cfg)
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

void approachThenOpen(OmniMissionStateMachine & fsm, MissionInput & in, const MissionConfig & cfg)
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

void retreatToRealign(OmniMissionStateMachine & fsm, MissionInput & in, double duration)
{
  const double t0 = in.now_s;
  bool saw_back = false;
  while (fsm.state() == MissionState::VisualReleaseRetreat) {
    const auto out = fsm.step(in);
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

void confirmHalf(OmniMissionStateMachine & fsm, MissionInput & in, const MissionConfig & cfg)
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

void realignAndLeave(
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

void testFullDeliveryFlow()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  cfg.grasp_advance_duration_s = 0.12;
  cfg.grasp_advance_speed_mps = 0.18;
  cfg.release_advance_m = 0.30;
  cfg.release_speed_mps = 0.25;
  cfg.retreat_duration_s = 0.30;
  cfg.retreat_speed_mps = 0.25;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);

  alignCargo(fsm, in, "0");
  commandThenAck(fsm, in, true);
  const double advance_t0 = in.now_s;
  MissionOutput closing;
  while (true) {
    closing = fsm.step(in);
    if (closing.request_gripper_close) {
      break;
    }
    assert(near(closing.twist.vx, cfg.grasp_advance_speed_mps, 1e-9));
    in.now_s += kDt;
  }
  assert(in.now_s - advance_t0 >= cfg.grasp_advance_duration_s - 1e-9);
  fsm.step(in);
  assert(fsm.state() == MissionState::GraspCargo);
  in.gripper_ack_seq = closing.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Stalled;
  fsm.step(in);
  assert(fsm.state() == MissionState::ConfirmCargoRoi);

  passRoi(fsm, in, {box("0", 0.50, 0.82)});
  assert(fsm.state() == MissionState::NavToSafeZone);
  assert(fsm.holdingCargo());
  assert(fsm.dropSide() == DropSide::Left);
  assert(fsm.deliveredSupplyCount() == 0U);

  double half_x = 0.0;
  double half_y = 0.0;
  double half_yaw = 0.0;
  {
    const double lateral = cfg.left_half_lateral_offset_m;
    const double psi = cfg.safe_zone_pose.yaw_rad;
    half_x = cfg.safe_zone_pose.x_m - lateral * std::sin(psi);
    half_y = cfg.safe_zone_pose.y_m + lateral * std::cos(psi);
    half_yaw = psi;
  }
  // 首次搬运使用视觉找安全区。原始位姿与已知半区位姿刻意不同。
  sim.raw_x = 1.38;
  sim.raw_y = -0.34;
  sim.raw_yaw = 0.75;
  writeRaw(in, sim);
  presetTask(fsm, in);
  const auto seek = fsm.step(in);
  assert(fsm.state() == MissionState::NavToSafeZone);
  assert(std::fabs(seek.twist.wz) > 0.0);
  assert(near(seek.twist.vx, 0.0));
  assert(near(seek.twist.vy, 0.0));
  // 先按闭环转向指令更新 IMU 航向，再让安全区进入画面。
  auto turn = seek;
  for (int i = 0; i < 100 && turn.detail == "turn_to_safe_zone"; ++i) {
    integrate(sim, turn.twist, kDt);
    writeRaw(in, sim);
    in.now_s += kDt;
    turn = fsm.step(in);
  }
  assert(near(wrap(cfg.start_pose.yaw_rad + sim.raw_yaw - half_yaw), 0.0, cfg.nav_yaw_tol_rad));
  in.whole_valid = true;
  in.whole_norm_x = cfg.whole_target_x;
  in.whole_norm_y = cfg.whole_target_y - 0.12;
  ++in.field_seq;
  const auto approach = fsm.step(in);
  assert(approach.twist.vx > 0.0);
  assert(!fsm.homePose().valid);
  in.whole_valid = false;
  confirmHalf(fsm, in, cfg);
  assert(fsm.homePose().valid);
  assert(near(fsm.arenaPose().x_m, half_x));
  assert(near(fsm.arenaPose().y_m, half_y));
  assert(near(wrap(fsm.arenaPose().yaw_rad - half_yaw), 0.0));
  anchorSim(sim, {half_x, half_y, half_yaw, true});

  approachThenOpen(fsm, in, cfg);
  assert(fsm.deliveredSupplyCount() == 1U);
  assert(fsm.deliveredTotalCount() == 1U);
  assert(fsm.leftHalfVisits() == 1U);
  assert(!fsm.holdingCargo());
  assert(fsm.tripPhase() == TripPhase::Subsequent);
  retreatToRealign(fsm, in, cfg.retreat_duration_s);
  realignAndLeave(fsm, in, sim, cfg);
  assert(fsm.state() == MissionState::ReturnToCenter);

  double back_x = 0.0;
  double back_y = 0.0;
  const double sx = cfg.safe_zone_pose.x_m - cfg.pile_x_m;
  const double sy = cfg.safe_zone_pose.y_m - cfg.pile_y_m;
  const double length = std::hypot(sx, sy);
  back_x = cfg.pile_x_m + (sx / length) * cfg.center_search_standoff_m;
  back_y = cfg.pile_y_m + (sy / length) * cfg.center_search_standoff_m;
  // 斜向返程也要沿目标方向限速，旋转车身不应改变世界坐标下的行驶方向。
  place(sim, back_x - 0.80, back_y + 0.40, deg(35.0));
  writeRaw(in, sim);
  presetTask(fsm, in);
  const auto velocity = fsm.step(in).twist;
  const double vx = std::cos(deg(35.0)) * velocity.vx - std::sin(deg(35.0)) * velocity.vy;
  const double vy = std::sin(deg(35.0)) * velocity.vx + std::cos(deg(35.0)) * velocity.vy;
  assert(near(std::hypot(vx, vy), cfg.nav_max_speed_mps));
  assert(vx > 0.0 && near(vx + 2.0 * vy, 0.0));
  place(sim, back_x, back_y, wrap(cfg.safe_zone_pose.yaw_rad + kPi));
  writeRaw(in, sim);
  presetTask(fsm, in);
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  assert(near(back_x, -0.20, 1e-9));
  assert(near(back_y, 0.0, 1e-9));

  // 里程计已到复访点，但画面显示还没到，仍应修正偏差。
  alignCargo(fsm, in, "2");
  graspLoadedCargo(fsm, in, cfg);
  passRoi(fsm, in, {box("2", 0.48, 0.80)});
  assert(fsm.dropSide() == DropSide::Left);
  place(sim, half_x, half_y, half_yaw);
  writeRaw(in, sim);
  presetTask(fsm, in);
  in.active_vision_task = "seg";
  in.raw_detections_fresh = true;
  in.raw_detections.clear();
  fsm.step(in);
  assert(fsm.state() == MissionState::NavToSafeZone);
  in.active_vision_task = "field";
  in.left_valid = true;
  in.left_norm_x = cfg.left_half_target_x;
  in.left_norm_y = cfg.left_half_target_y - 0.08;
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::AlignSafeHalfZone);
  assert(fsm.step(in).twist.vx > 0.0);
  in.left_norm_y = cfg.left_half_target_y;
  ++in.field_seq;
  fsm.step(in);
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::VisualReleaseRetreat);
  in.left_valid = false;
  approachThenOpen(fsm, in, cfg);
  assert(fsm.leftHalfVisits() == 2U);
  assert(fsm.deliveredSupplyCount() == 2U);
  assert(fsm.rightHalfVisits() == 0U);
  retreatToRealign(fsm, in, cfg.retreat_duration_s);
  realignAndLeave(fsm, in, sim, cfg);
  place(sim, back_x, back_y, wrap(cfg.safe_zone_pose.yaw_rad + kPi));
  writeRaw(in, sim);
  presetTask(fsm, in);
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);

  // 第 1 次进右半区仍要对准 right_center。
  alignCargo(fsm, in, "3");
  graspLoadedCargo(fsm, in, cfg);
  passRoi(fsm, in, {box("3", 0.52, 0.84)});
  assert(fsm.state() == MissionState::NavToSafeZone);
  assert(fsm.dropSide() == DropSide::Right);
  const double right_lateral = cfg.right_half_lateral_offset_m;
  const double psi = cfg.safe_zone_pose.yaw_rad;
  const double right_x = cfg.safe_zone_pose.x_m - right_lateral * std::sin(psi);
  const double right_y = cfg.safe_zone_pose.y_m + right_lateral * std::cos(psi);
  place(sim, right_x, right_y, psi);
  writeRaw(in, sim);
  in.active_vision_task = "seg";
  in.raw_detections_fresh = true;
  in.raw_detections.clear();
  fsm.step(in);
  assert(fsm.state() == MissionState::NavToSafeZone);
  confirmHalf(fsm, in, cfg);
  approachThenOpen(fsm, in, cfg);
  assert(fsm.rightHalfVisits() == 1U);
  assert(fsm.deliveredSupplyCount() == 2U);
  retreatToRealign(fsm, in, cfg.retreat_duration_s);
  realignAndLeave(fsm, in, sim, cfg);
  place(sim, back_x, back_y, wrap(cfg.safe_zone_pose.yaw_rad + kPi));
  writeRaw(in, sim);
  presetTask(fsm, in);
  fsm.step(in);

  // 复访时即使里程计到位，缺帧、车身偏斜或仍在转动都不能盲推。
  alignCargo(fsm, in, "3");
  graspLoadedCargo(fsm, in, cfg);
  passRoi(fsm, in, {box("3", 0.51, 0.83)});
  place(sim, right_x, right_y, psi);
  writeRaw(in, sim);
  presetTask(fsm, in);
  in.active_vision_task = "seg";
  in.raw_detections_fresh = true;
  in.raw_detections.clear();
  fsm.step(in);
  assert(fsm.state() == MissionState::NavToSafeZone);
  in.active_vision_task = "field";
  in.whole_valid = false;
  in.left_valid = false;
  in.right_valid = false;
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::AlignSafeHalfZone);
  in.whole_valid = true;
  in.whole_norm_x = cfg.whole_target_x + 0.08;
  in.whole_norm_y = cfg.whole_target_y;
  ++in.field_seq;
  const auto correction = fsm.step(in);
  assert(correction.detail == "recenter_whole" && std::abs(correction.twist.vy) > 0.001);
  in.whole_valid = false;
  in.now_s += cfg.zone_align_timeout_s + kDt;
  assert(fsm.step(in).detail == "half_align_timeout");
  in.now_s += kDt;
  const auto retreat = fsm.step(in);
  assert(retreat.detail == "reacquire_half" && retreat.twist.vx < 0.0);
  in.now_s += 0.75;
  assert(fsm.state() == MissionState::NavToSafeZone && fsm.holdingCargo());
  in.active_vision_task = "seg";
  fsm.step(in);
  in.active_vision_task = "field";
  in.right_valid = true;
  in.right_norm_x = cfg.right_half_target_x;
  in.right_norm_y = cfg.right_half_target_y;
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::AlignSafeHalfZone);
  in.field_yaw_error_rad = deg(-6);
  ++in.field_seq;
  assert(fsm.step(in).twist.wz < 0.0);
  in.field_yaw_error_rad = 0;
  in.yaw_rate_rad_s = 0.3;
  ++in.field_seq;
  fsm.step(in);
  in.yaw_rate_rad_s = 0;
  in.right_valid = false;  // 无地面投影的半区不能贡献确认帧。
  ++in.field_seq;
  fsm.step(in);
  in.right_valid = true;
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::AlignSafeHalfZone);
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::VisualReleaseRetreat);
  in.right_valid = false;
  assert(fsm.rightHalfVisits() == 1U);
  // 半区消失立即停车。轮子空转、原地等待超过旧定时时间，都不能触发开爪。
  const auto lost = fsm.step(in);
  assert(near(lost.twist.vx, 0.0) && !lost.request_gripper_open);
  in.now_s += 1.2;
  showReleaseHalf(fsm, in, cfg, 0.0);
  const auto ramp = fsm.step(in);
  assert(ramp.twist.vx > 0.0 && !ramp.request_gripper_open);
  in.field_yaw_error_rad = 0.12;
  showReleaseHalf(fsm, in, cfg, cfg.release_advance_m);
  const auto skew = fsm.step(in);
  assert(near(skew.twist.vx, 0.0) && skew.twist.wz > 0.0 && !skew.request_gripper_open);
  in.field_yaw_error_rad = 0.0;
  approachThenOpen(fsm, in, cfg);
  retreatToRealign(fsm, in, cfg.retreat_duration_s);
  // 已锚定后丢失整框，超时应保留现有校准并返程。
  const auto previous = fsm.homePose();
  in.now_s += cfg.zone_align_timeout_s;
  const auto timeout = fsm.step(in);
  assert(timeout.detail == "realign_timeout");
  assert(fsm.state() == MissionState::ReturnToCenter);
  assert(near(fsm.homePose().x_m, previous.x_m));
  assert(near(fsm.homePose().y_m, previous.y_m));
}

void recoverAfterBadRoi(OmniMissionStateMachine & fsm, MissionInput & in, const MissionConfig & cfg)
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

void testRoiFailRecovery()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  cfg.start_pose = {0.0, 0.0, 0.0, true};
  cfg.pile_x_m = 0.0;
  cfg.pile_y_m = 0.0;
  cfg.grasp_advance_duration_s = 0.0;
  cfg.roi_fail_retreat_duration_s = 0.20;
  cfg.roi_fail_retreat_speed_mps = 0.22;
  cfg.roi_fail_turn_away_rad = 0.0;
  cfg.roi_timeout_s = 0.65;
  cfg.roi_confirm_frames = 3U;

  const auto run_case = [&](const std::vector<NormDetection> & dets, bool by_timeout) {
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    bootToSearch(fsm, in);
    alignCargo(fsm, in, "0");
    commandThenAck(fsm, in, true);
    const auto closing = fsm.step(in);
    assert(closing.request_gripper_close);
    fsm.step(in);
    in.gripper_ack_seq = closing.gripper_cmd_seq;
    in.gripper_state = GripperFeedback::Reached;
    fsm.step(in);
    assert(fsm.state() == MissionState::ConfirmCargoRoi);
    if (by_timeout) {
      in.raw_detections = dets;
      in.now_s += 1.0;
      fsm.step(in);
    } else {
      for (int i = 0; i < 3; ++i) {
        nextDetectionFrame(in);
        in.raw_detections = dets;
        fsm.step(in);
      }
    }
    assert(fsm.state() == MissionState::RoiFailRecovery);
    recoverAfterBadRoi(fsm, in, cfg);
  };

  run_case({box("0", 0.50, 0.82)}, true);
  run_case({box("1", 0.50, 0.82)}, false);
  cfg.roi_fail_turn_away_rad = -deg(25.0);
  run_case({box("0", 0.48, 0.80), box("3", 0.55, 0.84)}, false);
}

void testPauseDuringDeparture()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  cfg.initial_duration_s = 3.0;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  closeAndReach(fsm, in, MissionState::TransitToPile);
  fsm.step(in);
  in.now_s = 1.0;
  fsm.step(in);
  assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
  assert(fsm.state() == MissionState::Idle);
  in.now_s = 10.0;
  const auto paused = fsm.step(in);
  assert(fsm.state() == MissionState::Idle);
  assert(!paused.request_gripper_open && !paused.request_gripper_close);
  assert(paused.gripper_cmd_seq == 0U);
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  assert(fsm.state() == MissionState::TransitToPile);
  const auto resumed = fsm.step(in);
  assert(near(resumed.twist.vx, cfg.initial_speed_mps));
  in.now_s = 11.9;
  const auto driving = fsm.step(in);
  assert(near(driving.twist.vx, cfg.initial_speed_mps));
  in.now_s = 12.0;
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
}

void testFaultDoesNotStartMission()
{
  MissionConfig cfg;
  cfg.auto_start = false;
  cfg.scatter_enabled = false;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  const auto check_idle = [&]() {
    in.motor_fault = true;
    fsm.step(in);
    in.motor_fault = false;
    in.now_s += kDt;
    fsm.step(in);
    in.now_s += cfg.fault_clear_hold_s + kDt;
    const auto recovered = fsm.step(in);
    assert(fsm.state() == MissionState::Idle);
    assert(recovered.gripper_cmd_seq == 0U);
  };
  check_idle();
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  bootToSearch(fsm, in);
  assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
  check_idle();
  // 未锚定的搜索阶段暂停后继续，不应重走开局直线。
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  const auto resumed = fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  assert(near(resumed.twist.vx, 0.0));
}

void testPauseAndResetStayIdle()
{
  OmniMissionStateMachine paused;
  MissionInput in = freshInput();
  paused.step(in);
  assert(paused.state() == MissionState::StartupPrep);
  assert(paused.handleControl(MissionControlCmd::Pause, in.now_s));
  assert(paused.state() == MissionState::Idle);
  for (int i = 0; i < 5; ++i) {
    in.now_s = static_cast<double>(i);
    const auto out = paused.step(in);
    assert(paused.state() == MissionState::Idle);
    assert(!out.request_gripper_open);
    assert(!out.request_gripper_close);
    assert(out.gripper_cmd_seq == 0U);
  }

  OmniMissionStateMachine reset;
  MissionInput reset_in = freshInput();
  reset.step(reset_in);
  assert(reset.state() == MissionState::StartupPrep);
  assert(reset.handleControl(MissionControlCmd::Reset, reset_in.now_s));
  assert(reset.state() == MissionState::Idle);
  for (int i = 0; i < 5; ++i) {
    const auto out = reset.step(reset_in);
    assert(reset.state() == MissionState::Idle);
    assert(!out.request_gripper_open);
    assert(out.gripper_cmd_seq == 0U);
  }

  MissionConfig cfg;
  cfg.scatter_enabled = false;
  cfg.grasp_advance_duration_s = 0.0;
  cfg.start_pose = {0.0, 0.0, 0.0, true};
  OmniMissionStateMachine holding(cfg);
  MissionInput cargo = freshInput();
  bootToSearch(holding, cargo);
  alignCargo(holding, cargo, "0");
  commandThenAck(holding, cargo, true);
  const auto closing = holding.step(cargo);
  assert(closing.request_gripper_close);
  holding.step(cargo);
  cargo.gripper_ack_seq = closing.gripper_cmd_seq;
  cargo.gripper_state = GripperFeedback::Reached;
  holding.step(cargo);
  assert(holding.state() == MissionState::ConfirmCargoRoi);
  passRoi(holding, cargo, {bodyBox("0", 0.159, 0.0)});
  assert(holding.state() == MissionState::NavToSafeZone);
  assert(holding.holdingCargo());

  cargo.watchdog_latched = true;
  cargo.now_s += kDt;
  const auto faulted = holding.step(cargo);
  assert(holding.state() == MissionState::FaultRecovery);
  assert(faulted.request_clear_watchdog);
  cargo.watchdog_latched = false;
  cargo.now_s += 0.1;
  holding.step(cargo);
  cargo.now_s += 0.6;
  holding.step(cargo);
  assert(holding.state() == MissionState::NavToSafeZone);

  assert(holding.handleControl(MissionControlCmd::Pause, cargo.now_s));
  assert(holding.state() == MissionState::Idle);
  assert(holding.holdingCargo());
  for (int i = 0; i < 4; ++i) {
    const auto out = holding.step(cargo);
    assert(holding.state() == MissionState::Idle);
    assert(!out.request_gripper_open);
    assert(!out.request_gripper_close);
  }
  assert(holding.handleControl(MissionControlCmd::Start, cargo.now_s));
  assert(holding.state() == MissionState::NavToSafeZone);
}

void testPauseKeepsGripperAck()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  const auto first = fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);
  assert(first.request_gripper_close);
  assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
  assert(fsm.state() == MissionState::Idle);

  in.now_s = 1.0;
  assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
  assert(fsm.state() == MissionState::Idle);
  in.now_s = 2.0;
  const auto paused = fsm.step(in);
  assert(fsm.state() == MissionState::Idle);
  assert(paused.gripper_cmd_seq == 0U);
  assert(!paused.request_gripper_open && !paused.request_gripper_close);

  // 暂停期间收到在途夹爪回执，继续后要处理这条回执而不是重发命令。
  in.gripper_ack_seq = first.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Reached;
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  assert(fsm.state() == MissionState::StartupPrep);
  const auto resumed = fsm.step(in);
  assert(fsm.state() == MissionState::TransitToPile);
  assert(!resumed.request_gripper_close && !resumed.request_gripper_open);
}

void testScanStaysInSector(
  OmniMissionStateMachine & fsm, MissionInput & in, Sim & sim, const MissionConfig & cfg)
{
  assert(fsm.homePose().valid);
  in.target_valid = false;
  in.active_vision_task = "seg";
  bool saw_positive = false;
  bool saw_negative = false;
  const double center = wrap(cfg.safe_zone_pose.yaw_rad + kPi);
  for (int i = 0; i < 400; ++i) {
    writeRaw(in, sim);
    const auto out = fsm.step(in);
    assert(fsm.state() == MissionState::SearchAndServoCargo);
    const double rel = wrap(fsm.arenaPose().yaw_rad - center);
    assert(std::fabs(rel) < cfg.scan_half_sector_rad + 0.08);
    if (out.twist.wz > 0.1) {
      saw_positive = true;
    }
    if (out.twist.wz < -0.1) {
      saw_negative = true;
    }
    integrate(sim, out.twist, kDt);
    in.now_s += kDt;
  }
  assert(saw_positive && saw_negative);
}

void testMotionGuards()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  cfg.grasp_advance_duration_s = 0.0;
  cfg.start_pose = {0.0, 0.0, 0.0, true};
  cfg.pile_x_m = 0.0;
  cfg.pile_y_m = 0.0;
  cfg.cargo_lateral_gate_norm = 0.10;

  OmniMissionStateMachine servo(cfg);
  MissionInput servo_in = freshInput();
  bootToSearch(servo, servo_in);
  servo_in.active_vision_task = "seg";
  servo_in.target_valid = true;
  servo_in.target_class_id = "0";
  servo_in.target_norm_x = 0.70;
  servo_in.target_norm_y = 0.70;
  ++servo_in.target_seq;
  const auto gated = servo.step(servo_in);
  assert(servo.state() == MissionState::SearchAndServoCargo);
  assert(gated.twist.vx == 0.0);
  assert(gated.twist.vy != 0.0);

  OmniMissionStateMachine half(cfg);
  MissionInput half_in = freshInput();
  Sim sim;
  bootToSearch(half, half_in);
  alignCargo(half, half_in, "0");
  commandThenAck(half, half_in, true);
  const auto closing = half.step(half_in);
  assert(closing.request_gripper_close);
  half.step(half_in);
  half_in.gripper_ack_seq = closing.gripper_cmd_seq;
  half_in.gripper_state = GripperFeedback::Reached;
  half.step(half_in);
  assert(half.state() == MissionState::ConfirmCargoRoi);
  passRoi(half, half_in, {bodyBox("0", 0.159, 0.0)});
  assert(half.state() == MissionState::NavToSafeZone);
  const double psi = cfg.safe_zone_pose.yaw_rad;
  const double half_x = cfg.safe_zone_pose.x_m - cfg.left_half_lateral_offset_m * std::sin(psi);
  const double half_y = cfg.safe_zone_pose.y_m + cfg.left_half_lateral_offset_m * std::cos(psi);
  place(sim, half_x, half_y, psi);
  writeRaw(half_in, sim);
  half_in.active_vision_task = "field";
  half_in.left_valid = true;
  half_in.left_norm_x = cfg.left_half_target_x;
  half_in.left_norm_y = cfg.left_half_target_y;
  half_in.field_yaw_error_rad = 0.25;
  ++half_in.field_seq;
  half.step(half_in);
  assert(half.state() == MissionState::AlignSafeHalfZone);
  ++half_in.field_seq;
  const auto correct_left = half.step(half_in);
  assert(correct_left.twist.wz > 0.0);
  half_in.field_yaw_error_rad = -0.25;
  half_in.now_s += cfg.zone_align_timeout_s + kDt;
  ++half_in.field_seq;
  const auto correct_right = half.step(half_in);
  assert(half.state() == MissionState::AlignSafeHalfZone);
  assert(correct_right.twist.wz < 0.0);
  assert(!half.homePose().valid);
  half_in.field_yaw_error_rad = 0.0;
  half_in.left_valid = false;
  half_in.whole_valid = true;
  half_in.whole_norm_x = 0.20;
  half_in.whole_norm_y = 0.80;
  ++half_in.field_seq;
  half.step(half_in);
  assert(half.state() == MissionState::AlignSafeHalfZone);
  half_in.now_s += cfg.align_lost_grace_s + kDt;
  ++half_in.field_seq;
  const auto waiting = half.step(half_in);
  assert(half.state() == MissionState::NavToSafeZone);
  assert(waiting.twist.vx == 0.0);
  assert(waiting.twist.vy == 0.0);
  assert(!waiting.request_gripper_open);

  MissionConfig release_cfg = cfg;
  release_cfg.retreat_duration_s = 0.40;
  OmniMissionStateMachine release(release_cfg);
  MissionInput release_in = freshInput();
  Sim release_sim;
  bootToSearch(release, release_in);
  alignCargo(release, release_in, "0");
  commandThenAck(release, release_in, true);
  const auto release_close = release.step(release_in);
  release.step(release_in);
  release_in.gripper_ack_seq = release_close.gripper_cmd_seq;
  release_in.gripper_state = GripperFeedback::Reached;
  release.step(release_in);
  passRoi(release, release_in, {bodyBox("0", 0.159, 0.0)});
  assert(release.state() == MissionState::NavToSafeZone);
  place(release_sim, half_x, half_y, psi);
  writeRaw(release_in, release_sim);
  confirmHalf(release, release_in, release_cfg);
  confirmRelease(release, release_in, release_cfg);
  const auto opening = release.step(release_in);
  assert(opening.request_gripper_open);
  release.step(release_in);
  release_in.gripper_ack_seq = opening.gripper_cmd_seq;
  release_in.gripper_state = GripperFeedback::Reached;
  release.step(release_in);
  const auto backing = release.step(release_in);
  assert(release.state() == MissionState::VisualReleaseRetreat);
  assert(backing.twist.vx < 0.0);
  assert(near(backing.twist.vy, 0.0));

  MissionConfig roi_cfg = cfg;
  roi_cfg.roi_fail_turn_away_rad = 0.0;
  roi_cfg.roi_fail_retreat_duration_s = 0.30;
  roi_cfg.roi_fail_strafe_speed_mps = 0.18;
  OmniMissionStateMachine roi(roi_cfg);
  MissionInput roi_in = freshInput();
  bootToSearch(roi, roi_in);
  alignCargo(roi, roi_in, "0");
  commandThenAck(roi, roi_in, true);
  const auto roi_close = roi.step(roi_in);
  assert(roi_close.request_gripper_close);
  roi.step(roi_in);
  roi_in.gripper_ack_seq = roi_close.gripper_cmd_seq;
  roi_in.gripper_state = GripperFeedback::Reached;
  roi.step(roi_in);
  assert(roi.state() == MissionState::ConfirmCargoRoi);
  nextDetectionFrame(roi_in);
  roi_in.raw_detections = {box("1", 0.50, 0.82)};
  roi.step(roi_in);
  assert(roi.state() == MissionState::RoiFailRecovery);
  commandThenAck(roi, roi_in, true);
  const auto strafe = roi.step(roi_in);
  assert(strafe.twist.vx < 0.0);
  assert(strafe.twist.vy != 0.0);

  MissionConfig patrol_cfg = cfg;
  patrol_cfg.search_patrol_period_s = 0.50;
  OmniMissionStateMachine patrol(patrol_cfg);
  MissionInput patrol_in = freshInput();
  bootToSearch(patrol, patrol_in);
  patrol_in.active_vision_task = "seg";
  patrol.step(patrol_in);
  patrol_in.now_s += 0.60;
  patrol.step(patrol_in);
  const auto patrol_out = patrol.step(patrol_in);
  assert(patrol.state() == MissionState::SearchAndServoCargo);
  assert(patrol_out.publish_twist);
  assert(near(patrol_out.twist.vx, 0.0));
  assert(near(patrol_out.twist.vy, 0.0));
  assert(std::fabs(patrol_out.twist.wz) > 0.0);
}

void testStartupLatchNeedsClear()
{
  OmniMissionStateMachine fsm;
  MissionInput in = freshInput();
  // 空闲时不会消耗或预存清除请求，之后的故障仍必须等操作员清除。
  assert(!fsm.handleControl(MissionControlCmd::ClearFault, in.now_s));
  const auto first = fsm.step(in);
  assert(first.request_gripper_close);
  in.gripper_ack_seq = first.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Timeout;
  const auto second = fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);
  assert(second.request_gripper_close);
  assert(second.gripper_cmd_seq != first.gripper_cmd_seq);
  in.gripper_ack_seq = second.gripper_cmd_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::FaultRecovery);
  in.now_s = 3.0;
  fsm.step(in);
  assert(fsm.state() == MissionState::FaultRecovery);
  // 软件故障锁存期间不能靠暂停/继续绕过清除。
  assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
  assert(!fsm.handleControl(MissionControlCmd::Start, in.now_s));
  assert(fsm.state() == MissionState::FaultRecovery);
  assert(fsm.handleControl(MissionControlCmd::ClearFault, in.now_s));
  fsm.step(in);
  assert(fsm.state() == MissionState::Idle);
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  assert(fsm.state() == MissionState::StartupPrep);
}

std::vector<NormDetection> greenBlocks(int count)
{
  assert(count >= 1 && count <= 4);
  const double y[4] = {-0.036, -0.012, 0.012, 0.036};
  std::vector<NormDetection> dets;
  for (int i = 0; i < count; ++i) {
    dets.push_back(bodyBox("0", 0.159, y[i]));
  }
  return dets;
}

MissionConfig originPileConfig()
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

void loadUntilVisualApproach(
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

void testReleaseNeedsVisualProgress()
{
  const MissionConfig cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  loadUntilVisualApproach(fsm, in, sim, cfg, greenBlocks(1));

  // 轮子走完名义距离，视觉仍停留在停靠点。即使超时也要带货重新定位。
  in.raw_robot_pose.x_m += cfg.release_advance_m * std::cos(in.raw_robot_pose.yaw_rad);
  in.raw_robot_pose.y_m += cfg.release_advance_m * std::sin(in.raw_robot_pose.yaw_rad);
  showReleaseHalf(fsm, in, cfg, 0.0);
  in.now_s += cfg.zone_align_timeout_s + kDt;
  const auto timeout = fsm.step(in);
  assert(fsm.state() == MissionState::NavToSafeZone);
  assert(near(timeout.twist.vx, 0.0) && !timeout.request_gripper_open);
  assert(fsm.holdingCargo() && fsm.deliveredTotalCount() == 0U);
  const auto retreat = fsm.step(in);
  assert(retreat.twist.vx < 0.0 && !retreat.request_gripper_open);
  confirmHalf(fsm, in, cfg);
  confirmRelease(fsm, in, cfg);
  assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
  in.now_s += 30.0;
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  in.left_valid = false;
  const auto resumed = fsm.step(in);
  assert(near(resumed.twist.vx, 0.0) && !resumed.request_gripper_open);
  assert(fsm.holdingCargo());
  approachThenOpen(fsm, in, cfg);
  assert(!fsm.holdingCargo() && fsm.deliveredTotalCount() == 1U);
}

void deliverBlocksAndReturn(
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

void deliverFirstToPostDrop(
  OmniMissionStateMachine & fsm, MissionInput & in, Sim & sim, const MissionConfig & cfg)
{
  loadUntilVisualApproach(fsm, in, sim, cfg, greenBlocks(1));
  approachThenOpen(fsm, in, cfg);
  retreatToRealign(fsm, in, cfg.retreat_duration_s);
  assert(fsm.state() == MissionState::PostDropRealignOdom);
}

void setWholeField(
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

void testPostDropRealignYaw()
{
  // 默认仍信任 IMU：IMU 偏 +10° 时按 -10° 纠偏，视觉偏航不参与。
  {
    const MissionConfig cfg = originPileConfig();
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    Sim sim;
    bootToSearch(fsm, in);
    deliverFirstToPostDrop(fsm, in, sim, cfg);
    sim.raw_yaw = wrap(sim.raw_yaw + deg(10.0));
    writeRaw(in, sim);
    setWholeField(in, cfg, 0.0);
    const auto out = fsm.step(in);
    assert(fsm.state() == MissionState::PostDropRealignOdom);
    assert(out.twist.wz < 0.0);
  }

  // 开启后视觉偏航真正参与伺服，正负方向都应跟随视觉误差。
  {
    MissionConfig cfg = originPileConfig();
    cfg.realign_update_yaw = true;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    Sim sim;
    bootToSearch(fsm, in);
    deliverFirstToPostDrop(fsm, in, sim, cfg);
    setWholeField(in, cfg, 0.20);
    const auto left = fsm.step(in);
    assert(fsm.state() == MissionState::PostDropRealignOdom);
    assert(left.twist.wz > 0.0);
    setWholeField(in, cfg, -0.20);
    const auto right = fsm.step(in);
    assert(fsm.state() == MissionState::PostDropRealignOdom);
    assert(right.twist.wz < 0.0);
  }

  // 开启后视觉显示已对齐，即使 IMU 航向偏 +10° 也应确认并用整框重标定航向。
  {
    MissionConfig cfg = originPileConfig();
    cfg.realign_update_yaw = true;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    Sim sim;
    bootToSearch(fsm, in);
    deliverFirstToPostDrop(fsm, in, sim, cfg);
    sim.raw_yaw = wrap(sim.raw_yaw + deg(10.0));
    writeRaw(in, sim);
    setWholeField(in, cfg, 0.0);
    fsm.step(in);
    assert(fsm.state() == MissionState::PostDropRealignOdom);
    assert(near(wrap(fsm.arenaPose().yaw_rad - cfg.safe_zone_pose.yaw_rad), deg(10.0), 1e-9));
    setWholeField(in, cfg, 0.0);
    fsm.step(in);
    assert(fsm.state() == MissionState::ReturnToCenter);
    assert(near(wrap(fsm.arenaPose().yaw_rad - cfg.safe_zone_pose.yaw_rad), 0.0, 1e-9));
    assert(near(fsm.arenaPose().x_m, cfg.safe_zone_pose.x_m));
    assert(near(fsm.arenaPose().y_m, cfg.safe_zone_pose.y_m));
  }

  // 默认 false、只见整框且对准时，沿用整框复位到安全区中心。
  {
    const MissionConfig cfg = originPileConfig();
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    Sim sim;
    bootToSearch(fsm, in);
    deliverFirstToPostDrop(fsm, in, sim, cfg);
    in.active_vision_task = "field";
    in.left_valid = false;
    in.right_valid = false;
    in.whole_valid = true;
    in.whole_norm_x = cfg.whole_target_x;
    in.whole_norm_y = cfg.whole_target_y;
    in.field_yaw_error_rad = 0.0;
    ++in.field_seq;
    fsm.step(in);
    assert(fsm.state() == MissionState::PostDropRealignOdom);
    ++in.field_seq;
    const auto done = fsm.step(in);
    assert(fsm.state() == MissionState::ReturnToCenter);
    assert(done.detail == "odom_realigned");
    assert(near(fsm.arenaPose().x_m, cfg.safe_zone_pose.x_m));
    assert(near(fsm.arenaPose().y_m, cfg.safe_zone_pose.y_m));
  }
}

void testPostDropHalfRealign()
{
  const MissionConfig cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  deliverFirstToPostDrop(fsm, in, sim, cfg);
  assert(fsm.dropSide() == DropSide::Left);

  const double psi = cfg.safe_zone_pose.yaw_rad;
  const double lateral = cfg.left_half_lateral_offset_m;
  const double half_x = cfg.safe_zone_pose.x_m - lateral * std::sin(psi);
  const double half_y = cfg.safe_zone_pose.y_m + lateral * std::cos(psi);
  const auto before = fsm.arenaPose();
  const double obs_x = cfg.left_half_target_x + 0.06;
  const double obs_y = cfg.left_half_target_y - 0.03;
  double obs_bx = 0.0;
  double obs_by = 0.0;
  double target_bx = 0.0;
  double target_by = 0.0;
  assert(cfg.camera.imageToBodyAt(obs_x, obs_y, 0.0, obs_bx, obs_by));
  assert(cfg.camera.imageToBodyAt(
    cfg.left_half_target_x, cfg.left_half_target_y, 0.0, target_bx, target_by));
  const double c = std::cos(before.yaw_rad);
  const double s = std::sin(before.yaw_rad);
  const double dx_body = target_bx - obs_bx;
  const double dy_body = target_by - obs_by;
  const double expected_x = half_x + c * dx_body - s * dy_body;
  const double expected_y = half_y + s * dx_body + c * dy_body;
  assert(std::hypot(expected_x - half_x, expected_y - half_y) > 0.02);

  in.active_vision_task = "field";
  in.left_valid = true;
  in.right_valid = false;
  in.left_norm_x = obs_x;
  in.left_norm_y = obs_y;
  in.whole_valid = true;
  in.whole_norm_x = cfg.whole_target_x;
  in.whole_norm_y = cfg.whole_target_y;
  in.field_yaw_error_rad = 0.0;
  ++in.field_seq;
  const auto first = fsm.step(in);
  assert(fsm.state() == MissionState::PostDropRealignOdom);
  assert(first.detail == "realign_half");
  assert(near(first.twist.vx, 0.0) && near(first.twist.vy, 0.0));

  // 同一帧不重复计票。
  fsm.step(in);
  assert(fsm.state() == MissionState::PostDropRealignOdom);

  // 只给一整框帧；切换来源后不能借用半区票数。
  in.left_valid = false;
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::PostDropRealignOdom);

  // 回到同侧半区，仍需连续两帧新观测。
  in.left_valid = true;
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::PostDropRealignOdom);
  ++in.field_seq;
  const auto done = fsm.step(in);
  assert(fsm.state() == MissionState::ReturnToCenter);
  assert(done.detail == "odom_realigned");
  assert(near(fsm.arenaPose().x_m, expected_x));
  assert(near(fsm.arenaPose().y_m, expected_y));
  assert(near(fsm.homePose().x_m, expected_x));
  assert(near(fsm.homePose().y_m, expected_y));
}

void testPostDropHalfRealignYaw()
{
  {
    const MissionConfig cfg = originPileConfig();
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    Sim sim;
    bootToSearch(fsm, in);
    deliverFirstToPostDrop(fsm, in, sim, cfg);
    sim.raw_yaw = wrap(sim.raw_yaw + deg(10.0));
    writeRaw(in, sim);
    in.active_vision_task = "field";
    in.left_valid = true;
    in.right_valid = false;
    in.left_norm_x = cfg.left_half_target_x;
    in.left_norm_y = cfg.left_half_target_y;
    in.whole_valid = false;
    in.field_yaw_error_rad = 0.0;
    ++in.field_seq;
    const auto out = fsm.step(in);
    assert(fsm.state() == MissionState::PostDropRealignOdom);
    assert(out.twist.wz < 0.0);
    assert(near(out.twist.vx, 0.0) && near(out.twist.vy, 0.0));
  }
  {
    MissionConfig cfg = originPileConfig();
    cfg.realign_update_yaw = true;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    Sim sim;
    bootToSearch(fsm, in);
    deliverFirstToPostDrop(fsm, in, sim, cfg);
    in.active_vision_task = "field";
    in.left_valid = true;
    in.right_valid = false;
    in.left_norm_x = cfg.left_half_target_x;
    in.left_norm_y = cfg.left_half_target_y;
    in.whole_valid = false;
    in.field_yaw_error_rad = 0.20;
    ++in.field_seq;
    const auto left = fsm.step(in);
    assert(fsm.state() == MissionState::PostDropRealignOdom);
    assert(left.twist.wz > 0.0);
    in.field_yaw_error_rad = -0.20;
    ++in.field_seq;
    const auto right = fsm.step(in);
    assert(fsm.state() == MissionState::PostDropRealignOdom);
    assert(right.twist.wz < 0.0);
  }
  {
    MissionConfig cfg = originPileConfig();
    cfg.realign_update_yaw = true;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    Sim sim;
    bootToSearch(fsm, in);
    deliverFirstToPostDrop(fsm, in, sim, cfg);
    sim.raw_yaw = wrap(sim.raw_yaw + deg(10.0));
    writeRaw(in, sim);
    in.active_vision_task = "field";
    in.left_valid = true;
    in.right_valid = false;
    in.left_norm_x = cfg.left_half_target_x;
    in.left_norm_y = cfg.left_half_target_y;
    in.whole_valid = false;
    in.field_yaw_error_rad = 0.0;
    ++in.field_seq;
    fsm.step(in);
    assert(fsm.state() == MissionState::PostDropRealignOdom);
    ++in.field_seq;
    const auto done = fsm.step(in);
    assert(fsm.state() == MissionState::ReturnToCenter);
    assert(done.detail == "odom_realigned");
    assert(near(wrap(fsm.arenaPose().yaw_rad - cfg.safe_zone_pose.yaw_rad), 0.0, 1e-9));
    const double psi = cfg.safe_zone_pose.yaw_rad;
    const double lateral = cfg.left_half_lateral_offset_m;
    assert(near(fsm.arenaPose().x_m, cfg.safe_zone_pose.x_m - lateral * std::sin(psi)));
    assert(near(fsm.arenaPose().y_m, cfg.safe_zone_pose.y_m + lateral * std::cos(psi)));
  }
  {
    const MissionConfig cfg = originPileConfig();
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    Sim sim;
    bootToSearch(fsm, in);
    deliverFirstToPostDrop(fsm, in, sim, cfg);
    // IMU 航向偏 2°，仍在容差内；按实际航向旋转反投影偏移。
    sim.raw_yaw = wrap(sim.raw_yaw + deg(2.0));
    writeRaw(in, sim);
    const double psi = cfg.safe_zone_pose.yaw_rad;
    const double lateral = cfg.left_half_lateral_offset_m;
    const double half_x = cfg.safe_zone_pose.x_m - lateral * std::sin(psi);
    const double half_y = cfg.safe_zone_pose.y_m + lateral * std::cos(psi);
    const double arena_yaw = wrap(sim.raw_yaw + sim.dpsi);
    const double yaw_err = wrap(psi - arena_yaw);
    assert(std::fabs(yaw_err) <= cfg.nav_yaw_tol_rad);
    const double obs_x = cfg.left_half_target_x + 0.06;
    const double obs_y = cfg.left_half_target_y - 0.03;
    double forward = 0.0;
    double left = 0.0;
    assert(cfg.camera.dockOffset(
      obs_x, obs_y, cfg.left_half_target_x, cfg.left_half_target_y, yaw_err, forward, left));
    const double heading = wrap(psi - yaw_err);
    const double expected_x = half_x - (std::cos(heading) * forward - std::sin(heading) * left);
    const double expected_y = half_y - (std::sin(heading) * forward + std::cos(heading) * left);
    in.active_vision_task = "field";
    in.left_valid = true;
    in.right_valid = false;
    in.left_norm_x = obs_x;
    in.left_norm_y = obs_y;
    in.whole_valid = false;
    in.field_yaw_error_rad = 0.0;
    ++in.field_seq;
    fsm.step(in);
    assert(fsm.state() == MissionState::PostDropRealignOdom);
    ++in.field_seq;
    const auto done = fsm.step(in);
    assert(fsm.state() == MissionState::ReturnToCenter);
    assert(done.detail == "odom_realigned");
    assert(near(fsm.arenaPose().x_m, expected_x));
    assert(near(fsm.arenaPose().y_m, expected_y));
    assert(near(wrap(fsm.arenaPose().yaw_rad - arena_yaw), 0.0, 1e-9));
  }
  {
    MissionConfig cfg = originPileConfig();
    cfg.realign_update_yaw = true;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    Sim sim;
    bootToSearch(fsm, in);
    deliverFirstToPostDrop(fsm, in, sim, cfg);
    const double psi = cfg.safe_zone_pose.yaw_rad;
    const double lateral = cfg.left_half_lateral_offset_m;
    const double half_x = cfg.safe_zone_pose.x_m - lateral * std::sin(psi);
    const double half_y = cfg.safe_zone_pose.y_m + lateral * std::cos(psi);
    const double yaw_err = 0.02;
    const double obs_x = cfg.left_half_target_x + 0.06;
    const double obs_y = cfg.left_half_target_y - 0.03;
    double forward = 0.0;
    double left = 0.0;
    assert(cfg.camera.dockOffset(
      obs_x, obs_y, cfg.left_half_target_x, cfg.left_half_target_y, yaw_err, forward, left));
    const double heading = wrap(psi - yaw_err);
    const double expected_x = half_x - (std::cos(heading) * forward - std::sin(heading) * left);
    const double expected_y = half_y - (std::sin(heading) * forward + std::cos(heading) * left);
    in.active_vision_task = "field";
    in.left_valid = true;
    in.right_valid = false;
    in.left_norm_x = obs_x;
    in.left_norm_y = obs_y;
    in.whole_valid = false;
    in.field_yaw_error_rad = yaw_err;
    ++in.field_seq;
    fsm.step(in);
    assert(fsm.state() == MissionState::PostDropRealignOdom);
    ++in.field_seq;
    const auto done = fsm.step(in);
    assert(fsm.state() == MissionState::ReturnToCenter);
    assert(done.detail == "odom_realigned");
    assert(near(fsm.arenaPose().x_m, expected_x));
    assert(near(fsm.arenaPose().y_m, expected_y));
    assert(near(wrap(fsm.arenaPose().yaw_rad - heading), 0.0, 1e-9));
  }
}

void testPostDropWithoutReapproach()
{
  MissionConfig cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  deliverFirstToPostDrop(fsm, in, sim, cfg);
  setWholeField(in, cfg, 0.0);
  in.whole_norm_x += 0.08;
  const auto first = fsm.step(in);
  assert(first.publish_twist && near(first.twist.vx, 0.0) && near(first.twist.vy, 0.0));
  assert(fsm.state() == MissionState::PostDropRealignOdom);
  ++in.field_seq;
  assert(fsm.step(in).detail == "odom_realigned");
  assert(fsm.state() == MissionState::ReturnToCenter);
  assert(std::hypot(fsm.arenaPose().x_m - cfg.safe_zone_pose.x_m,
    fsm.arenaPose().y_m - cfg.safe_zone_pose.y_m) > 0.02);
}

void testPostDropHalfHoldAndTimeout()
{
  const MissionConfig cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  deliverFirstToPostDrop(fsm, in, sim, cfg);
  const double psi = cfg.safe_zone_pose.yaw_rad;
  const double lateral = cfg.left_half_lateral_offset_m;
  const double half_x = cfg.safe_zone_pose.x_m - lateral * std::sin(psi);
  const double half_y = cfg.safe_zone_pose.y_m + lateral * std::cos(psi);
  assert(near(fsm.arenaPose().x_m, half_x));
  assert(near(fsm.arenaPose().y_m, half_y));

  in.active_vision_task = "field";
  in.left_valid = false;
  in.right_valid = false;
  in.whole_valid = false;
  ++in.field_seq;
  // 退坡时轮子空转产生里程偏差，丢框后不能按里程再开回坡前。
  sim.raw_x += 0.18;
  writeRaw(in, sim);
  const auto holding = fsm.step(in);
  assert(fsm.state() == MissionState::PostDropRealignOdom);
  assert(holding.detail == "realign_seek_frame");
  assert(near(holding.twist.vx, 0.0) && near(holding.twist.vy, 0.0));

  const auto previous = fsm.homePose();
  const auto drifted = fsm.arenaPose();
  in.now_s += cfg.safe_wait_field_timeout_s + kDt;
  const auto timeout = fsm.step(in);
  assert(fsm.state() == MissionState::ReturnToCenter);
  assert(timeout.detail == "realign_timeout");
  assert(near(fsm.homePose().x_m, previous.x_m));
  assert(near(fsm.homePose().y_m, previous.y_m));
  assert(near(fsm.arenaPose().x_m, drifted.x_m));
  assert(near(fsm.arenaPose().y_m, drifted.y_m));
}

void testBlueAvoidanceOnCalibratedApproach()
{
  MissionConfig cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  deliverBlocksAndReturn(fsm, in, sim, cfg, greenBlocks(1), 1U);

  alignCargo(fsm, in, "0");
  graspLoadedCargo(fsm, in, cfg);
  passRoi(fsm, in, greenBlocks(1));
  assert(fsm.state() == MissionState::NavToSafeZone);
  assert(fsm.homePose().valid);

  // 校准后的运送先看 seg：蓝块在去左半区停靠点的直线前方。
  place(sim, -0.30, -0.02, kPi);
  writeRaw(in, sim);
  in.active_vision_task = "seg";
  in.raw_detections_fresh = false;
  for (int i = 0; i < 2; ++i) {
    const auto waiting = fsm.step(in);
    assert(waiting.detail == "waiting_for_seg");
    assert(waiting.desired_vision_task == "seg");
    assert(near(waiting.twist.vx, 0.0) && near(waiting.twist.vy, 0.0));
    in.now_s += 1.0;
  }
  in.raw_detections_fresh = true;
  in.raw_detections = {bodyBox("1", 0.45, 0.06)};
  const auto first = fsm.step(in);
  assert(fsm.state() == MissionState::NavToSafeZone);
  assert(first.desired_vision_task == "seg");
  assert(first.detail == "avoid_blue_side");
  assert(std::fabs(first.twist.vy) > 0.01);
  integrate(sim, first.twist, kDt);
  writeRaw(in, sim);
  in.now_s += kDt;

  bool reached_field = false;
  for (int i = 0; i < 300; ++i) {
    const auto out = fsm.step(in);
    integrate(sim, out.twist, kDt);
    writeRaw(in, sim);
    in.now_s += kDt;
    if (out.detail == "safe_wait_field") {
      reached_field = true;
      const auto pose = fsm.arenaPose();
      const double dx = pose.x_m - cfg.safe_zone_pose.x_m;
      const double dy = pose.y_m - (cfg.safe_zone_pose.y_m - cfg.left_half_lateral_offset_m);
      assert(std::hypot(dx, dy) <= cfg.nav_pos_tol_m);
      assert(out.desired_vision_task == "field");
      break;
    }
  }
  assert(reached_field);
  assert(fsm.state() == MissionState::NavToSafeZone);

  // 切任务后没有收到新帧，等待时间再长也不能拿之前的半区做确认。
  in.active_vision_task = "field";
  in.now_s += 1.0;
  const auto stale = fsm.step(in);
  assert(stale.detail == "waiting_for_field_safe");
  assert(fsm.state() == MissionState::NavToSafeZone);
  assert(near(stale.twist.vx, 0.0) && near(stale.twist.vy, 0.0));

  // 绕行后必须用 field 再对准；即使这次复访画面看不到半区，也不能直接盲推。
  in.whole_valid = false;
  in.left_valid = false;
  in.right_valid = false;
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::AlignSafeHalfZone);
  assert(fsm.leftHalfVisits() == 1U);
}

void testPauseResumesReleaseAndRealign()
{
  MissionConfig cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  loadUntilVisualApproach(fsm, in, sim, cfg, greenBlocks(1));
  approachThenOpen(fsm, in, cfg);
  assert(fsm.state() == MissionState::VisualReleaseRetreat);
  assert(fsm.deliveredTotalCount() == 1U);
  assert(fsm.leftHalfVisits() == 1U);

  // 投放已完成、后退未完成时暂停，等待超过后退时长后继续仍应完成剩余后退。
  const double pause_at = in.now_s;
  assert(fsm.handleControl(MissionControlCmd::Pause, pause_at));
  assert(fsm.state() == MissionState::Idle);
  in.now_s = pause_at + cfg.retreat_duration_s + 5.0;
  const auto paused = fsm.step(in);
  assert(fsm.state() == MissionState::Idle);
  assert(!paused.publish_twist);
  assert(paused.gripper_cmd_seq == 0U);
  assert(fsm.deliveredTotalCount() == 1U);
  assert(fsm.leftHalfVisits() == 1U);
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  assert(fsm.state() == MissionState::VisualReleaseRetreat);
  const auto retreating = fsm.step(in);
  assert(fsm.state() == MissionState::VisualReleaseRetreat);
  assert(retreating.twist.vx < 0.0);
  assert(near(retreating.twist.vy, 0.0));
  assert(fsm.deliveredTotalCount() == 1U);
  assert(fsm.leftHalfVisits() == 1U);
  retreatToRealign(fsm, in, cfg.retreat_duration_s);
  assert(fsm.state() == MissionState::PostDropRealignOdom);

  // 整框复位超时前暂停，续跑后不应因暂停时间直接判超时。
  const double realign_pause_at = in.now_s;
  assert(fsm.handleControl(MissionControlCmd::Pause, realign_pause_at));
  in.now_s = realign_pause_at + cfg.zone_align_timeout_s + 5.0;
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  assert(fsm.state() == MissionState::PostDropRealignOdom);
  in.active_vision_task = "field";
  in.whole_valid = false;
  const auto waiting = fsm.step(in);
  assert(fsm.state() == MissionState::PostDropRealignOdom);
  assert(waiting.detail == "realign_seek_frame");
  realignAndLeave(fsm, in, sim, cfg);
  assert(fsm.state() == MissionState::ReturnToCenter);
  assert(fsm.deliveredTotalCount() == 1U);
}

void testContinuousTransport()
{
  MissionConfig cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  // 逐轮运行抓取、验收、半区对准、释放、复位和返程，越过旧件数和时间上限。
  for (std::uint32_t count = 1U; count <= 18U; ++count) {
    in.now_s += 10.0;
    deliverBlocksAndReturn(fsm, in, sim, cfg, greenBlocks(1), count);
    assert(fsm.deliveredSupplyCount() == count);
    assert(fsm.leftHalfVisits() == count);
  }
  assert(in.now_s > 180.0);
  // 没有物块时继续搜索，新物块出现后不需要再次启动。
  in.target_valid = false;
  assert(fsm.step(in).detail == "scanning");
  in.now_s += cfg.search_patrol_period_s + kDt;
  assert(fsm.step(in).detail == "search_patrol");
  in.raw_detections_fresh = false;
  in.now_s += 0.4;
  const auto offline = fsm.step(in);
  assert(offline.publish_twist && offline.detail == "waiting_for_seg");
  assert(near(offline.twist.vx, 0.0) && near(offline.twist.vy, 0.0) && near(offline.twist.wz, 0.0));
  in.raw_detections_fresh = true;
  assert(fsm.step(in).detail == "scanning");
  assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
  in.now_s += 300.0;
  const auto paused = fsm.step(in);
  assert(fsm.state() == MissionState::Idle);
  assert(!paused.request_gripper_open && !paused.request_gripper_close);
  assert(near(paused.twist.vx, 0.0) && near(paused.twist.vy, 0.0) && near(paused.twist.wz, 0.0));
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  deliverBlocksAndReturn(fsm, in, sim, cfg, greenBlocks(2), 20U);

  in.motor_fault = true;
  assert(fsm.step(in).desired_drive_mode == 0U);
  assert(fsm.state() == MissionState::FaultRecovery);
  in.motor_fault = false;
  in.now_s += kDt;
  fsm.step(in);
  in.now_s += cfg.fault_clear_hold_s + kDt;
  assert(fsm.step(in).detail == "recovered");
  assert(fsm.state() == MissionState::ReturnToCenter);
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  deliverBlocksAndReturn(fsm, in, sim, cfg, greenBlocks(1), 21U);

  assert(fsm.handleControl(MissionControlCmd::Reset, in.now_s));
  fsm.step(in);
  assert(fsm.state() == MissionState::Idle);
  assert(fsm.tripPhase() == TripPhase::First);
  assert(fsm.deliveredSupplyCount() == 0U && fsm.deliveredTotalCount() == 0U);
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  assert(fsm.step(in).request_gripper_close);
}

void testCalibratedServoTimeout()
{
  const auto cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  deliverBlocksAndReturn(fsm, in, sim, cfg, greenBlocks(1), 1U);
  in.active_vision_task = "seg";
  in.target_valid = true;
  in.target_class_id = cfg.cargo_ids.green;
  in.target_norm_x = cfg.cargo_target_x + 0.2;
  in.target_norm_y = cfg.cargo_target_y;
  ++in.target_seq;
  fsm.step(in);
  const double start = in.now_s;
  for (int i = 1; i <= 5; ++i) {
    in.now_s = start + i;
    in.target_valid = false;
    assert(fsm.step(in).detail == "cargo_lost_grace");
    in.now_s += 0.20;
    assert(fsm.step(in).detail == "scanning");
    in.target_valid = true;
    ++in.target_seq;
    in.now_s += kDt;
    fsm.step(in);
  }
  in.now_s = start + cfg.cargo_servo_timeout_s + kDt;
  ++in.target_seq;
  assert(fsm.step(in).detail == "cargo_servo_timeout");
  in.now_s += kDt;
  const auto move = fsm.step(in);
  assert(move.detail == "cargo_reposition");
  assert(!move.request_gripper_open && !move.request_gripper_close);
  assert(std::hypot(move.twist.vx, move.twist.vy) > 0.05);
  auto arrived = fsm;
  auto at_goal = in;
  double forward, left;
  assert(cfg.camera.imageToBody(cfg.cargo_target_x, cfg.cargo_target_y, forward, left));
  const double yaw = std::atan2(-cfg.safe_zone_pose.y_m, -cfg.safe_zone_pose.x_m) + 0.9;
  const double radius = std::max(cfg.center_search_standoff_m, 0.25) + forward;
  place(sim, -radius * std::cos(yaw), -radius * std::sin(yaw), yaw);
  writeRaw(at_goal, sim);
  assert(arrived.step(at_goal).detail == "patrol_arrived");
  assert(arrived.state() == MissionState::SearchAndServoCargo);
  in.now_s += cfg.cargo_servo_timeout_s;
  assert(fsm.step(in).detail == "roi_fail_turn");
}

void testCalibratedSearch()
{
  MissionConfig cfg = originPileConfig();
  cfg.search_patrol_period_s = 30.0;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  deliverBlocksAndReturn(fsm, in, sim, cfg, greenBlocks(1), 1U);
  testScanStaysInSector(fsm, in, sim, cfg);
  in.now_s += cfg.search_patrol_period_s;
  fsm.step(in);
  const auto patrol = fsm.step(in);
  assert(patrol.publish_twist);
  assert(std::hypot(patrol.twist.vx, patrol.twist.vy) > 0.05);
  assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
  in.odom_reset = true;
  fsm.step(in);
  in.odom_reset = false;
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s + kDt));
  in.now_s += kDt;
  assert(std::abs(fsm.step(in).twist.wz) > 0.0);
}

void testPerTripTargetLimit()
{
  const auto first_black = verifyRoi({box("2", 0.50, 0.80)}, TripPhase::First, false, 3U);
  assert(!first_black.passed);
  const auto first_single = verifyRoi(greenBlocks(2), TripPhase::First, true, 3U);
  assert(!first_single.passed);
  const auto first_two = verifyRoi(
    greenBlocks(2), TripPhase::First, false, 3U);
  assert(first_two.passed);
  const auto first_over = verifyRoi(
    greenBlocks(4), TripPhase::First, false, 3U);
  assert(!first_over.passed);
  const auto two = verifyRoi(
    greenBlocks(2), TripPhase::Subsequent, true, 3U);
  assert(two.passed);
  assert(two.reason == nullptr);
  assert(two.drop_side == DropSide::Left);
  assert(two.supply_count == 2U);

  const auto three = verifyRoi(
    greenBlocks(3), TripPhase::Subsequent, true, 3U);
  assert(three.passed);
  assert(three.reason == nullptr);
  assert(three.drop_side == DropSide::Left);
  assert(three.supply_count == 3U);

  const auto four = verifyRoi(
    greenBlocks(4), TripPhase::Subsequent, true, 3U);
  assert(!four.passed);
  assert(four.supply_count == 0U);
  assert(four.drop_side == DropSide::None);
  assert(four.reason != nullptr);
  assert(std::string(four.reason) == "per-trip target limit exceeded");

  // 容量由每次夹取的实际能力决定，调整该项不影响橙块独占规则。
  const auto two_over = verifyRoi(greenBlocks(2), TripPhase::Subsequent, true, 1U);
  assert(!two_over.passed);
  const auto orange = verifyRoi({box("3", 0.50, 0.80)}, TripPhase::Subsequent, true, 1U);
  assert(orange.passed && orange.drop_side == DropSide::Right && orange.supply_count == 0U);

  std::vector<NormDetection> blue_with_green = greenBlocks(4);
  blue_with_green.push_back(box("1", 0.50, 0.80));
  const auto blue_first = verifyRoi(
    blue_with_green, TripPhase::Subsequent, true, 3U);
  assert(!blue_first.passed);
  assert(blue_first.reason != nullptr);
  assert(std::string(blue_first.reason) == "blue in ROI");
}

void testRoiFrameOrder()
{
  RoiConfirmation window;
  window.reset(UINT32_MAX - 1U);
  assert(!window.takeFrame(UINT32_MAX - 1U, true));
  assert(window.takeFrame(UINT32_MAX, true));
  assert(window.takeFrame(0U, true));
  assert(!window.takeFrame(UINT32_MAX, true));
  assert(!window.takeFrame(1U, false));
  assert(!window.takeFrame(1U, true));
  assert(window.sampled() == 2U);
}

void testRoiFrameWindow()
{
  const auto cfg = originPileConfig();
  for (bool late : {false, true}) {
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    bootToSearch(fsm, in);
    alignCargo(fsm, in, "0");
    in.raw_detections_seq = UINT32_MAX - 2U;
    graspLoadedCargo(fsm, in, cfg);
    in.raw_detections = greenBlocks(1);
    nextDetectionFrame(in);
    fsm.step(in);
    fsm.step(in);
    assert(fsm.state() == MissionState::ConfirmCargoRoi);

    nextDetectionFrame(in);
    if (late) {
      in.now_s += cfg.roi_timeout_s + 0.01;
      const auto out = fsm.step(in);
      assert(out.detail == "roi_timeout");
      assert(fsm.state() == MissionState::RoiFailRecovery);
      continue;
    }
    in.raw_detections_fresh = false;
    fsm.step(in);
    assert(fsm.state() == MissionState::ConfirmCargoRoi);
    nextDetectionFrame(in);
    assert(in.raw_detections_seq == 0U);
    in.active_vision_task = "field";
    fsm.step(in);
    in.active_vision_task = "seg";
    fsm.step(in);
    assert(fsm.state() == MissionState::ConfirmCargoRoi);
    nextDetectionFrame(in);
    fsm.step(in);
    assert(fsm.state() == MissionState::NavToSafeZone);
  }
}

void testRoiAgreement()
{
  const auto cfg = originPileConfig();
  for (bool change_side : {true, false}) {
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    Sim sim;
    bootToSearch(fsm, in);
    deliverBlocksAndReturn(fsm, in, sim, cfg, greenBlocks(1), 1U);
    alignCargo(fsm, in, "0");
    graspLoadedCargo(fsm, in, cfg);

    // 同一侧数量不同，或左右侧不同，都不能拼成两票。第三帧与第一帧一致时放行。
    in.raw_detections = greenBlocks(1);
    nextDetectionFrame(in);
    fsm.step(in);
    if (change_side) {
      in.raw_detections = {box("3", 0.50, 0.80)};
    } else {
      in.raw_detections = greenBlocks(2);
    }
    nextDetectionFrame(in);
    fsm.step(in);
    assert(fsm.state() == MissionState::ConfirmCargoRoi);
    in.raw_detections = greenBlocks(1);
    nextDetectionFrame(in);
    fsm.step(in);
    assert(fsm.state() == MissionState::NavToSafeZone);
    assert(fsm.dropSide() == DropSide::Left);
  }
}

void testMultiBlockDeliveryCounts()
{
  const MissionConfig cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);

  // 首趟只放行 1 个绿块。2 和 3 的累计必须走后续趟的真实开爪投放。
  deliverBlocksAndReturn(fsm, in, sim, cfg, greenBlocks(1), 1U);
  assert(fsm.tripPhase() == TripPhase::Subsequent);
  assert(fsm.deliveredSupplyCount() == 1U);
  assert(fsm.deliveredTotalCount() == 1U);

  deliverBlocksAndReturn(fsm, in, sim, cfg, greenBlocks(2), 3U);
  assert(fsm.deliveredSupplyCount() == 3U);
  assert(fsm.deliveredTotalCount() == 3U);

  deliverBlocksAndReturn(fsm, in, sim, cfg, greenBlocks(3), 6U);
  assert(fsm.deliveredSupplyCount() == 6U);
  assert(fsm.deliveredTotalCount() == 6U);

  const auto total_before = fsm.deliveredTotalCount();
  const auto supply_before = fsm.deliveredSupplyCount();
  alignCargo(fsm, in, "0");
  graspLoadedCargo(fsm, in, cfg);
  passRoi(fsm, in, greenBlocks(4));
  assert(fsm.state() == MissionState::ConfirmCargoRoi);
  nextDetectionFrame(in);
  const auto rejected = fsm.step(in);
  assert(fsm.state() == MissionState::RoiFailRecovery);
  assert(rejected.detail == "per-trip target limit exceeded");
  assert(fsm.deliveredTotalCount() == total_before);
  assert(fsm.deliveredSupplyCount() == supply_before);
  assert(fsm.deliveredTotalCount() == 6U);
  assert(!fsm.holdingCargo());
}

void testOpenGripperStallDoesNotDeliver()
{
  MissionConfig cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  loadUntilVisualApproach(fsm, in, sim, cfg, greenBlocks(1));
  assert(fsm.holdingCargo());
  assert(fsm.dropSide() == DropSide::Left);
  assert(fsm.deliveredTotalCount() == 0U);
  assert(fsm.deliveredSupplyCount() == 0U);

  confirmRelease(fsm, in, cfg);
  assert(fsm.state() == MissionState::VisualReleaseRetreat);

  const auto first = fsm.step(in);
  assert(first.request_gripper_open);
  assert(first.gripper_cmd_seq != 0U);
  in.gripper_ack_seq = first.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Stalled;
  const auto retry = fsm.step(in);
  assert(fsm.state() == MissionState::VisualReleaseRetreat);
  assert(retry.request_gripper_open);
  assert(retry.gripper_cmd_seq != 0U);
  assert(retry.gripper_cmd_seq != first.gripper_cmd_seq);
  assert(fsm.deliveredTotalCount() == 0U);

  in.gripper_ack_seq = retry.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Stalled;
  const auto failed = fsm.step(in);
  assert(fsm.state() == MissionState::FaultRecovery);
  assert(failed.detail == "release_failed");
  assert(failed.gripper_cmd_seq == 0U);
  assert(!failed.request_gripper_open);
  assert(!failed.request_gripper_close);
  assert(fsm.deliveredTotalCount() == 0U);
  assert(fsm.deliveredSupplyCount() == 0U);
}

void testStartupGripperFaultRecovery()
{
  MissionConfig cfg;
  cfg.operator_clear_required = false;
  cfg.gripper_wait_timeout_s = 0.5;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  in.now_s = 0.0;
  const auto first = fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);
  assert(first.request_gripper_close);
  assert(first.gripper_cmd_seq != 0U);
  assert(first.detail == "closing_gripper");

  // 一次超时只重发当前夹爪命令，不能在这一拍直接离开发车。
  in.now_s = 0.5;
  const auto retry = fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);
  assert(retry.request_gripper_close);
  assert(retry.gripper_cmd_seq != first.gripper_cmd_seq);
  assert(retry.detail == "closing_gripper");

  in.now_s = 1.0;
  const auto failed = fsm.step(in);
  assert(fsm.state() == MissionState::FaultRecovery);
  assert(failed.detail == "startup_gripper_failed");
  assert(failed.desired_drive_mode == 0U);
  assert(!failed.request_gripper_open && !failed.request_gripper_close);

  // 自动清障只允许重新准备。旧回执不能授权开车。
  in.now_s += kDt;
  assert(fsm.step(in).desired_drive_mode == 0U);
  in.now_s += cfg.fault_clear_hold_s + kDt;
  assert(fsm.step(in).detail == "recovered");
  assert(fsm.state() == MissionState::StartupPrep);
  in.gripper_ack_seq = retry.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Reached;
  const auto fresh = fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);
  assert(fresh.request_gripper_close && fresh.gripper_cmd_seq != retry.gripper_cmd_seq);
  assert(near(fresh.twist.vx, 0.0));
  in.gripper_ack_seq = fresh.gripper_cmd_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::TransitToPile);
}

void testClampArenaGoal()
{
  MissionConfig red;
  red.safe_zone_pose = {-1.15, 0.0, kPi, true};
  red.arena_half_extent_m = 1.35;
  red.avoid_opponent_safe_zone = true;
  OmniMissionStateMachine red_fsm(red);

  double x = 1.2;
  double y = 0.2;
  red_fsm.clampArenaGoal(x, y);
  assert(near(x, 0.85));
  assert(near(y, 0.2));

  x = 1.2;
  y = 0.49;
  red_fsm.clampArenaGoal(x, y);
  assert(near(x, 0.85));
  assert(near(y, 0.49));

  x = 1.2;
  y = 0.50;
  red_fsm.clampArenaGoal(x, y);
  assert(near(x, 1.2));
  assert(near(y, 0.50));

  x = 1.2;
  y = 0.8;
  red_fsm.clampArenaGoal(x, y);
  assert(near(x, 1.2));
  assert(near(y, 0.8));

  x = 1.2;
  y = -0.8;
  red_fsm.clampArenaGoal(x, y);
  assert(near(x, 1.2));
  assert(near(y, -0.8));

  x = 1.50;
  y = 0.80;
  red_fsm.clampArenaGoal(x, y);
  assert(near(x, 1.35));
  assert(near(y, 0.80));

  x = 0.0;
  y = -1.50;
  red_fsm.clampArenaGoal(x, y);
  assert(near(x, 0.0));
  assert(near(y, -1.35));

  x = 2.0;
  y = 0.2;
  red_fsm.clampArenaGoal(x, y);
  assert(near(x, 0.85));
  assert(near(y, 0.2));

  MissionConfig blue;
  blue.safe_zone_pose = {1.15, 0.0, 0.0, true};
  blue.arena_half_extent_m = 1.35;
  blue.avoid_opponent_safe_zone = true;
  OmniMissionStateMachine blue_fsm(blue);

  x = -1.2;
  y = -0.2;
  blue_fsm.clampArenaGoal(x, y);
  assert(near(x, -0.85));
  assert(near(y, -0.2));

  x = -1.2;
  y = 0.8;
  blue_fsm.clampArenaGoal(x, y);
  assert(near(x, -1.2));
  assert(near(y, 0.8));

  x = -1.50;
  y = -0.80;
  blue_fsm.clampArenaGoal(x, y);
  assert(near(x, -1.35));
  assert(near(y, -0.80));

  MissionConfig open_zone;
  open_zone.safe_zone_pose = {-1.15, 0.0, kPi, true};
  open_zone.arena_half_extent_m = 1.35;
  open_zone.avoid_opponent_safe_zone = false;
  OmniMissionStateMachine open_fsm(open_zone);

  x = 1.2;
  y = 0.2;
  open_fsm.clampArenaGoal(x, y);
  assert(near(x, 1.2));
  assert(near(y, 0.2));

  x = 2.0;
  y = -2.0;
  open_fsm.clampArenaGoal(x, y);
  assert(near(x, 1.35));
  assert(near(y, -1.35));
}
}  // namespace

void testRegressionFixes()
{
  // 1. wrapAngle(INFINITY) / non-finite does not hang
  OdometryCalibrator cal;
  assert(cal.toArenaPose({0.0, 0.0, 0.0, true}).valid == false);
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  in.raw_robot_pose.yaw_rad = INFINITY;
  fsm.step(in);

  // 2. Idle preserves active_vision_task (no forced switch to "field")
  in = freshInput();
  in.active_vision_task = "seg";
  MissionConfig idle_cfg = cfg;
  idle_cfg.auto_start = false;
  OmniMissionStateMachine idle_fsm(idle_cfg);
  const auto idle_out = idle_fsm.step(in);
  assert(idle_out.desired_vision_task == "seg");

  // 3. Servo boundary jitter does not defeat cargo_servo_timeout_s
  OmniMissionStateMachine jitter_fsm(cfg);
  MissionInput jin = freshInput();
  bootToSearch(jitter_fsm, jin);
  jin.active_vision_task = "seg";
  jin.target_valid = true;
  jin.target_class_id = "0";
  jin.target_track_id = "7";
  for (int i = 0; i < 150; ++i) {
    jin.now_s += 0.05;
    ++jin.target_seq;
    const bool in_tol = (i % 2 == 0);
    jin.target_norm_x = cfg.cargo_target_x + (in_tol ? 0.0 : 0.15);
    jin.target_norm_y = cfg.cargo_target_y;
    jitter_fsm.step(jin);
    if (jitter_fsm.state() == MissionState::RoiFailRecovery) {
      break;
    }
  }
  assert(jitter_fsm.state() == MissionState::RoiFailRecovery);

  // 4. Blue detour near wall clamps waypoints inside arena_half_extent_m
  const auto detour = planBlueDetour(
    cfg.camera,
    {NormDetection{0.50, 0.50, 0.05, 0.05, cfg.cargo_ids.blue, 0.9}},
    cfg.cargo_ids.blue, 0.25,
    {-1.0, 1.32, 0.0, true},
    -0.80, 1.32, 0.0, 0.30, 1.20, cfg.arena_half_extent_m);
  if (detour.active) {
    assert(std::fabs(detour.side_step.y_m) <= cfg.arena_half_extent_m + 1e-6);
  }

  // 5. NaN detection coordinates must never trigger false blue/unknown ROI overlap veto
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto & roi = cfg.roi;
  const auto nan_verdict = RoiVerifier::verifyGripperRoi(
    {
      NormDetection{nan, nan, 0.5, 0.5, cfg.cargo_ids.blue, 0.99},
      NormDetection{0.50, 0.80, 0.10, 0.10, cfg.cargo_ids.green, 0.95},
    },
    roi, cfg.camera, cfg.gripper_region, 0.25, cfg.cargo_ids,
    TripPhase::First, true, 3U);
  assert(!nan_verdict.blue_present);
  assert(nan_verdict.passed);

  // 6. FieldGeometry tolerates 1e-7 rounding error on shared split-line vertices
  {
    MockObs obs;
    obs.valid = true;
    obs.committed = true;
    obs.split_line = {Pt{0.5, 0.2, 0.0}, Pt{0.5, 0.8, 0.0}};
    obs.left_region = {
      Pt{0.2, 0.2, 0.0},
      Pt{0.5 + 1e-7, 0.2, 0.0},
      Pt{0.5 - 1e-7, 0.8, 0.0},
      Pt{0.2, 0.8, 0.0}};
    assert(field_geometry::validObservation(obs));
  }

  // 7. Blue detour checks pass waypoint against arena bounds as well as side_step
  {
    const auto wall_detour = planBlueDetour(
      cfg.camera,
      {NormDetection{0.50, 0.50, 0.05, 0.05, cfg.cargo_ids.blue, 0.9}},
      cfg.cargo_ids.blue, 0.25,
      {-1.0, 1.32, 0.0, true},
      -0.80, 1.32, 0.0, 0.30, 1.20, cfg.arena_half_extent_m);
    if (wall_detour.active) {
      assert(std::fabs(wall_detour.pass.y_m) <= cfg.arena_half_extent_m + 1e-6);
    }
  }

  // 返程结束时闭爪仍在途。下一次抓取必须先处理拒绝或链路中断，不能直接推进。
  for (const bool disconnect : {false, true}) {
    auto gcfg = originPileConfig();
    gcfg.keep_closed_while_moving = true;
    gcfg.fault_clear_hold_s = 0.0;
    OmniMissionStateMachine gfsm(gcfg);
    auto gin = freshInput();
    Sim sim;
    bootToSearch(gfsm, gin);
    deliverBlocksAndReturn(gfsm, gin, sim, gcfg, greenBlocks(1), 1U);
    alignCargo(gfsm, gin, "0");
    const auto cruise = gfsm.step(gin);
    assert(cruise.request_gripper_close && cruise.gripper_cmd_seq != 0U);
    assert(cruise.detail == "closing_for_cruise");
    if (disconnect) {
      gin.link_online = false;
      gfsm.step(gin);
      assert(gfsm.state() == MissionState::FaultRecovery);
      gin.link_online = true;
      gfsm.step(gin);
      assert(gfsm.state() == MissionState::ReturnToCenter);
      gin.now_s += kDt;
      gfsm.step(gin);
      alignCargo(gfsm, gin, "0");
    }
    auto gout = gfsm.step(gin);
    for (int i = 0; i < 2 && gout.request_gripper_close; ++i) {
      gin.gripper_ack_seq = gout.gripper_cmd_seq;
      gin.gripper_state = GripperFeedback::Rejected;
      gin.now_s += 0.05;
      gout = gfsm.step(gin);
    }
    assert(gout.gripper_cmd_seq != 0U && gout.request_gripper_open);
    assert(gout.twist.vx == 0.0);
  }
}

void testOdomResetAndSmoothCargoServo()
{
  // 1. odom_reset clears calibrator and enters FaultRecovery
  {
    MissionConfig cfg;
    cfg.scatter_enabled = false;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    bootToSearch(fsm, in);
    in.odom_reset = true;
    const auto out = fsm.step(in);
    assert(fsm.state() == MissionState::FaultRecovery);
    assert(out.desired_drive_mode == 0U);
    assert(out.detail == "stm32_odom_reset");
    assert(!fsm.homePose().valid);
  }

  // 2. Smoothstep lateral taper & vector clamp in searchCargo
  {
    MissionConfig cfg;
    cfg.scatter_enabled = false;
    cfg.cargo_lateral_gate_norm = 0.10;
    cfg.servo_max_cargo_mps = 0.35;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    bootToSearch(fsm, in);
    in.active_vision_task = "seg";
    in.target_valid = true;
    in.target_track_id = "10";
    in.target_class_id = cfg.cargo_ids.green;
    in.target_norm_x = cfg.cargo_target_x + 0.08;  // inside smoothstep taper zone
    in.target_norm_y = cfg.cargo_target_y - 0.10;
    ++in.target_seq;
    const auto tapered = fsm.step(in);
    assert(tapered.twist.vx > 0.0);
    double goal_x, goal_y, seen_x, seen_y;
    assert(cfg.camera.imageToBody(cfg.cargo_target_x, cfg.cargo_target_y, goal_x, goal_y));
    assert(cfg.camera.imageToBody(in.target_norm_x, in.target_norm_y, seen_x, seen_y));
    assert(tapered.twist.vx < cfg.servo_kp_cargo * (seen_x - goal_x));
    assert(std::hypot(tapered.twist.vx, tapered.twist.vy) <= cfg.servo_max_cargo_mps + 1e-6);

    // 远近物块横向偏差均为 2 cm，等速侧移。物块太近时沿车体纵轴退回。
    for (double dx : {0.10, -0.03}) {
      assert(cfg.camera.bodyToImage(goal_x + dx, goal_y + 0.02, in.target_norm_x, in.target_norm_y));
      ++in.target_seq;
      const auto cmd = fsm.step(in);
      assert(near(cmd.twist.vy, cfg.servo_kp_cargo * 0.02));
      assert(near(cmd.twist.vx, cfg.servo_kp_cargo * dx));
    }
    // 3. Single-frame target flicker holds zero twist for < 0.15 s instead of spinning
    in.target_valid = false;
    in.now_s += 0.02;
    const auto grace = fsm.step(in);
    assert(grace.detail == "cargo_lost_grace");
    assert(near(grace.twist.vx, 0.0) && near(grace.twist.vy, 0.0) && near(grace.twist.wz, 0.0));
    in.now_s += 0.20;
    const auto scanning = fsm.step(in);
    assert(scanning.detail == "scanning");
    assert(std::fabs(scanning.twist.wz) > 0.0);
  }
}

void testObservationWindow()
{
  ObservationWindow window;
  assert(!window.fresh(0.0));
  assert(window.accept(1000000000, 1250000000, 0.01));
  assert(window.fresh(0.05));
  assert(!window.accept(1000000000, 1260000000, 0.02));
  assert(!window.fresh(0.07));
  assert(!window.accept(1010000000, 1320000000, 0.08));
  assert(!window.accept(1500000000, 1400000000, 0.10));
  window.clear(1400000000);
  assert(!window.accept(1399000000, 1410000000, 0.11));
  assert(window.accept(1401000000, 1410000000, 0.11));
  assert(!window.accept(1400000000, 1420000000, 0.12));
}

void testAlignedTargetFlicker()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  cfg.cargo_align_confirm_frames = 2U;
  OmniMissionStateMachine fsm(cfg);
  auto in = freshInput();
  bootToSearch(fsm, in);
  in.target_valid = true;
  in.target_track_id = "11";
  in.target_class_id = cfg.cargo_ids.green;
  in.target_norm_x = cfg.cargo_target_x;
  in.target_norm_y = cfg.cargo_target_y;
  ++in.target_seq;
  fsm.step(in);
  in.target_valid = false;
  in.now_s += 0.02;
  const auto lost = fsm.step(in);
  assert(lost.detail == "cargo_lost_grace" && lost.publish_twist && lost.twist.wz == 0);
  in.target_valid = true;
  ++in.target_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  ++in.target_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::GraspCargo);
}

void testInterruptedGraspReopens()
{
  for (bool reboot : {false, true}) {
    auto cfg = originPileConfig();
    cfg.grasp_advance_duration_s = 0.0;
    cfg.fault_clear_hold_s = 0.0;
    OmniMissionStateMachine fsm(cfg);
    auto in = freshInput();
    bootToSearch(fsm, in);
    alignCargo(fsm, in, "0");
    const auto open = fsm.step(in);
    assert(open.request_gripper_open);
    ackOutput(fsm, in, open);
    assert(fsm.step(in).request_gripper_close);
    in.odom_reset = reboot;
    in.link_online = reboot;
    fsm.step(in);
    assert(fsm.state() == MissionState::FaultRecovery);
    in.odom_reset = false;
    in.link_online = true;
    fsm.step(in);
    assert(fsm.state() == MissionState::SearchAndServoCargo);
    alignCargo(fsm, in, "0");
    const auto retry = fsm.step(in);
    assert(retry.request_gripper_open && retry.twist.vx == 0.0);
  }
}

void testPausedReturnReset()
{
  auto cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  auto in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  deliverFirstToPostDrop(fsm, in, sim, cfg);
  realignAndLeave(fsm, in, sim, cfg);
  assert(fsm.state() == MissionState::ReturnToCenter);
  assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
  in.odom_reset = true;
  fsm.step(in);
  assert(fsm.state() == MissionState::Idle);
  in.odom_reset = false;
  in.target_valid = false;
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  assert(fsm.step(in).detail == "waiting_for_seg");
  in.active_vision_task = "seg";
  in.raw_detections_fresh = true;
  assert(std::abs(fsm.step(in).twist.wz) > 0.0);
}

void testFeedbackDriftRecovery()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  OmniMissionStateMachine fsm(cfg);
  auto in = freshInput();
  bootToSearch(fsm, in);
  TransportFeedback feedback;
  for (unsigned i = 1; i <= 6000; ++i) {
    in.now_s += 0.01015;
    feedback.observe(i * 10, in.now_s, {}, 0, true, true);
    in.link_online = !feedback.expired(in.now_s);
    assert(in.link_online);
    fsm.step(in);
    assert(fsm.state() != MissionState::FaultRecovery);
  }
  in.now_s += 0.22;
  assert(feedback.expired(in.now_s));
  for (unsigned i = 1; i <= 200; ++i) {
    feedback.observe(60000 + i * 10, in.now_s, {}, 0, true, true);
    assert(!feedback.expired(in.now_s));
    in.now_s += 0.01;
  }
  const auto cmd = feedback.apply({0.4, 0, 0}, MissionState::ReturnToCenter, false, in.now_s, cfg);
  assert(near(cmd.vx, 0.4));
}

void testServoSwitchDeadline()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  cfg.cargo_servo_timeout_s = 6.0;
  OmniMissionStateMachine fsm(cfg);
  auto in = freshInput();
  bootToSearch(fsm, in);
  in.target_class_id = cfg.cargo_ids.green;
  in.target_norm_y = cfg.cargo_target_y;
  // 压力回放中两个候选交替抢锁，中间反复丢帧约 100 ms。
  for (int i = 0; i <= 125; ++i) {
    in.now_s += 0.05;
    ++in.target_seq;
    in.target_valid = i % 25 < 23;
    in.target_track_id = (i / 12) % 2 == 0 ? "867" : "871";
    in.target_norm_x = cfg.cargo_target_x + ((i / 12) % 2 == 0 ? -0.30 : 0.30);
    const auto out = fsm.step(in);
    if (fsm.state() == MissionState::RoiFailRecovery) {
      assert(i >= 119 && out.detail == "cargo_servo_timeout");
      assert(out.twist.vx == 0 && out.twist.vy == 0);
      in.now_s += kDt;
      const auto turn = fsm.step(in);
      assert(!turn.request_gripper_open && !turn.request_gripper_close);
      assert(turn.twist.vx == 0 && turn.twist.vy == 0);
      assert(turn.twist.wz * cfg.roi_fail_turn_away_rad > 0);
      return;
    }
  }
  assert(false && "track switches must not renew servo deadline");
}

void testTransportFeedback()
{
  MissionConfig cfg;
  TransportFeedback feedback;
  const auto nav = MissionState::NavToSafeZone;
  cfg.nav_max_speed_mps = 0.36;
  const auto push = MissionState::VisualReleaseRetreat;
  // 闭环回放：两拍延迟、50 ms 一阶响应和 10% 负载损失。比较稳态跟踪误差。
  auto replay = [&](double boost) {
      feedback.reset();
      cfg.load_boost_limit = boost;
      double delayed[2]{};
      double actual = 0.0;
      for (int i = 0; i < 100; ++i) {
        actual += (0.90 * delayed[i % 2] - actual) * (1.0 - std::exp(-0.02 / 0.05));
        const double t = i * 0.02;
        feedback.observe(1000 + i * 20, t, {actual, 0, 0}, 0, true, true);
        const auto cmd = feedback.apply({0.25, 0, 0}, nav, true, t, cfg);
        assert(cmd.vx >= 0.25 && cmd.vx <= 0.275 && cmd.vy == 0.0);
        if (i < 10) {assert(cmd.vx == 0.25);}
        delayed[i % 2] = cmd.vx;
      }
      return std::abs(0.25 - actual);
    };
  const double baseline = replay(0.0);
  const double corrected = replay(0.10);
  assert(corrected < 0.7 * baseline);
  assert(feedback.apply({0.25, 0, 0}, push, true, 2.0, cfg).vx == 0.25);
  assert(feedback.apply({}, push, true, 2.0, cfg).vx == 0.0);
  // 堵转、反向、空载和缺 IMU 均不得积累补偿。
  for (int i = 0; i < 120; ++i) {
    const double t = 2.0 + 0.02 * i;
    const double measured = i < 30 ? 0.0 : (i < 60 ? -0.22 : 0.22);
    feedback.observe(3000 + i * 20, t, {measured, 0, 0}, 0, i < 90, true);
    assert(feedback.apply({0.25, 0, 0}, nav, i < 60 || i >= 90, t, cfg).vx == 0.25);
  }
  feedback.reset();
  const auto turn = feedback.apply({0.3, 0.4, 2.0}, nav, true, 0.0, cfg);
  assert(near(std::hypot(turn.vx, turn.vy) * turn.wz, 0.65));
  assert(near(turn.vx / turn.vy, 0.75));
  // 轮速和陀螺仪不一致时降速，持续一致后平滑恢复。
  for (int i = 0; i < 20; ++i) {
    feedback.observe(100 + 10 * i, 0.01 * i, {0.3, 0, 1.0}, 0.1, true, true);
  }
  const auto slip = feedback.apply({0.4, 0, 1.0}, nav, true, 0.19, cfg);
  assert(slip.vx < 0.26 && slip.wz < 0.6);
  for (int i = 20; i < 170; ++i) {
    feedback.observe(100 + 10 * i, 0.01 * i, {0.3, 0, 1.0}, 1.0, true, true);
  }
  assert(feedback.apply({0.4, 0, 1.0}, nav, true, 1.69, cfg).vx > 0.39);
  feedback.reset();
  feedback.observe(0xfffffff6U, 0.0, {0.2, 0, 0.4}, 0.4, true, true);
  feedback.observe(10, 0.02, {0.2, 0, 0.4}, 0.4, true, true);
  const auto braking = feedback.apply({0.2, 0, 0.4}, nav, true, 0.02, cfg);
  assert(braking.vx > 0.15 && braking.vx < 0.2 && braking.wz < 0.4);
  assert(feedback.apply({-0.2, 0, -0.4}, nav, true, 0.03, cfg).vx == -0.2);
  for (const auto state : {MissionState::SearchAndServoCargo, MissionState::AlignSafeHalfZone}) {
    const auto approach = feedback.apply({0.2, 0, 0}, state, false, 0.04, cfg);
    assert(approach.vx > 0.0 && approach.vx < 0.2);
    assert(feedback.apply({-0.2, 0, 0}, state, false, 0.04, cfg).vx == -0.2);
  }
  // 设备仅前进 20 ms，主机过了 160 ms。重复快照不能刷新反馈寿命。
  feedback.observe(30, 0.18, {0.2, 0, 0}, 0, true, true);
  assert(feedback.apply({0.4, 0, 0}, nav, true, 0.18, cfg).vx < 0.22);
  feedback.observe(30, 0.26, {}, 0, true, true);
  assert(!feedback.expired(0.26));  // 积压导致降速，未达到真实断流阈值
  assert(feedback.apply({0.4, 0, 0}, nav, true, 0.26, cfg).vx == 0.0);
  feedback.observe(250, 0.27, {}, 0, true, true);
  assert(near(feedback.apply({0.4, 0, 0}, nav, true, 0.27, cfg).vx, 0.4));
}

void testMilestone2ReviewFixes()
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  // F1: Prolonged loss (>= 1.0 s while total lock >= cargo_servo_timeout_s) expires stale lock,
  // and Reset / re-entry clears servo_track_id_.
  {
    MissionConfig cfg = originPileConfig();
    cfg.cargo_servo_timeout_s = 6.0;
    cfg.search_patrol_period_s = 30.0;
    cfg.cargo_align_confirm_frames = 2U;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    bootToSearch(fsm, in);

    in.active_vision_task = "seg";
    in.raw_detections_fresh = true;
    in.target_valid = true;
    in.target_class_id = cfg.cargo_ids.green;
    in.target_track_id = "track_A";
    in.target_norm_x = cfg.cargo_target_x + 0.25;
    in.target_norm_y = cfg.cargo_target_y;
    ++in.target_seq;
    fsm.step(in);  // sets servo_lock_start_s_ = t0

    // Brief loss (< 1.0 s) still keeps lock; then prolonged loss (>= 1.0 s) past 6.0 s total
    // clears stale lock so a brand-new block arriving at t0 + 6.5 s is NOT instantly timed out.
    in.target_valid = false;
    in.now_s += 5.0;  // cargo_lost_since_s_ = t0 + 5.0
    assert(fsm.step(in).detail == "cargo_lost_grace");
    in.now_s += 1.5;  // lost for 1.5 s (>= 1.0), total elapsed 6.5 s (>= 6.0)
    assert(fsm.step(in).detail == "scanning");

    in.target_valid = true;
    in.target_track_id = "track_B";
    ++in.target_seq;
    const auto new_lock = fsm.step(in);
    assert(fsm.state() == MissionState::SearchAndServoCargo);
    assert(new_lock.detail != "cargo_servo_timeout");

    // Same track_id after Reset must not reuse prior align_streak_ or servo_track_id_.
    in.target_norm_x = cfg.cargo_target_x;
    in.target_norm_y = cfg.cargo_target_y;
    ++in.target_seq;
    fsm.step(in);
    assert(fsm.state() == MissionState::SearchAndServoCargo);
    assert(fsm.handleControl(MissionControlCmd::Reset, in.now_s));
    assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
    bootToSearch(fsm, in);
    ++in.target_seq;
    fsm.step(in);
    assert(fsm.state() == MissionState::SearchAndServoCargo);  // requires full 2 frames again
    ++in.target_seq;
    fsm.step(in);
    assert(fsm.state() == MissionState::GraspCargo);
  }

  // Also test F1 arrival-tick expiry (when lost branch wasn't ticked between >= 1.0 s gap and arrival).
  {
    MissionConfig cfg = originPileConfig();
    cfg.cargo_servo_timeout_s = 6.0;
    cfg.search_patrol_period_s = 30.0;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    bootToSearch(fsm, in);

    in.target_valid = true;
    in.target_class_id = cfg.cargo_ids.green;
    in.target_track_id = "old_blk";
    in.target_norm_x = cfg.cargo_target_x + 0.25;
    in.target_norm_y = cfg.cargo_target_y;
    ++in.target_seq;
    fsm.step(in);  // t = t0

    in.target_valid = false;
    in.now_s += 5.0;  // cargo_lost_since_s_ = t0 + 5.0
    fsm.step(in);

    // Next tick jumps directly to t0 + 6.5 with a newly appearing target.
    in.now_s += 1.5;
    in.target_valid = true;
    in.target_track_id = "fresh_blk";
    ++in.target_seq;
    const auto out = fsm.step(in);
    assert(fsm.state() == MissionState::SearchAndServoCargo);
    assert(out.detail != "cargo_servo_timeout");
  }

  // Also test F1 arrival-tick expiry when cargo_servo_timeout_s < 1.0 (e.g. 0.5 s).
  {
    MissionConfig cfg = originPileConfig();
    cfg.cargo_servo_timeout_s = 0.5;
    cfg.search_patrol_period_s = 30.0;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    bootToSearch(fsm, in);

    in.target_valid = true;
    in.target_class_id = cfg.cargo_ids.green;
    in.target_track_id = "blk_1";
    in.target_norm_x = cfg.cargo_target_x + 0.25;
    in.target_norm_y = cfg.cargo_target_y;
    ++in.target_seq;
    fsm.step(in);  // lock at t0

    in.target_valid = false;
    in.now_s += 0.1;  // lose at t0 + 0.1
    fsm.step(in);

    in.now_s += 0.6;  // jump directly to t0 + 0.7 with new target (lost_for = 0.6 >= 0.5)
    in.target_valid = true;
    in.target_track_id = "blk_2";
    ++in.target_seq;
    const auto out = fsm.step(in);
    assert(fsm.state() == MissionState::SearchAndServoCargo);
    assert(out.detail != "cargo_servo_timeout");
  }

  // F2: StartupPrep offline + fault enters FaultRecovery instead of waiting_for_telemetry.
  {
    MissionConfig cfg;
    cfg.auto_start = true;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    fsm.step(in);
    assert(fsm.state() == MissionState::StartupPrep);

    in.link_online = false;
    in.watchdog_latched = true;
    const auto wd_out = fsm.step(in);
    assert(fsm.state() == MissionState::FaultRecovery);
    assert(wd_out.desired_drive_mode == 0U);
    assert(wd_out.request_clear_watchdog);

    OmniMissionStateMachine fsm2(cfg);
    MissionInput in2 = freshInput();
    fsm2.step(in2);
    assert(fsm2.state() == MissionState::StartupPrep);
    in2.link_online = false;
    in2.motor_fault = true;
    const auto mf_out = fsm2.step(in2);
    assert(fsm2.state() == MissionState::FaultRecovery);
    assert(mf_out.desired_drive_mode == 0U);
    assert(!mf_out.request_clear_watchdog);
  }

  // F3: planBlueDetour multi-obstacle side selection & non-finite/invalid parameter guards.
  {
    const rescue::CameraProjection camera;
    const Pose2D robot{0.0, 0.0, 0.0, true};

    // Primary side (nearest_lateral > 0 -> side = -1 -> via_lat = -0.22) is blocked by a
    // second blue obstacle at (0.7, -0.22); opposite side (+0.28) is clear & inside arena.
    const auto multi = planBlueDetour(
      camera,
      {bodyBox("1", 0.50, 0.03), bodyBox("1", 0.70, -0.22)},
      "1", 0.25, robot, 1.0, 0.0, 0.0, 0.25, 1.2, 1.35);
    assert(multi.active);
    assert(multi.side_step.y_m > 0.20);
    assert(multi.pass.y_m > 0.20);

    // Non-finite inputs and non-positive clearance/lookahead must return inactive.
    const auto bad_pose = planBlueDetour(
      camera, {bodyBox("1", 0.50, 0.0)}, "1", 0.25, {nan, 0.0, 0.0, true}, 1.0, 0.0, 0.0, 0.25, 1.2);
    assert(!bad_pose.active);
    const auto bad_goal = planBlueDetour(
      camera, {bodyBox("1", 0.50, 0.0)}, "1", 0.25, robot, nan, 0.0, 0.0, 0.25, 1.2);
    assert(!bad_goal.active);
    const auto bad_conf = planBlueDetour(
      camera, {bodyBox("1", 0.50, 0.0)}, "1", nan, robot, 1.0, 0.0, 0.0, 0.25, 1.2);
    assert(!bad_conf.active);
    const auto bad_clear = planBlueDetour(
      camera, {bodyBox("1", 0.50, 0.0)}, "1", 0.25, robot, 1.0, 0.0, 0.0, 0.0, 1.2);
    assert(!bad_clear.active);
    const auto bad_look = planBlueDetour(
      camera, {bodyBox("1", 0.50, 0.0)}, "1", 0.25, robot, 1.0, 0.0, 0.0, 0.25, -0.5);
    assert(!bad_look.active);
  }

  // F4: CameraProjection invalid focal/image dimensions and NaN yaw/coords.
  {
    rescue::CameraProjection cam;
    double ox = 0.0;
    double oy = 0.0;
    assert(!cam.dockOffset(0.5, 0.5, 0.5, 0.5, nan, ox, oy));
    assert(!cam.imageToBodyAt(nan, 0.5, 0.0, ox, oy));
    assert(!cam.bodyToImageAt(0.5, nan, 0.0, ox, oy));

    rescue::CameraProjection bad_fx = cam;
    bad_fx.fx_px = 0.0;
    assert(!bad_fx.imageToBodyAt(0.5, 0.5, 0.0, ox, oy));
    assert(!bad_fx.bodyToImageAt(0.5, 0.0, 0.0, ox, oy));

    rescue::CameraProjection bad_w = cam;
    bad_w.image_width_px = 0.0;
    assert(!bad_w.imageToBodyAt(0.5, 0.5, 0.0, ox, oy));
    assert(!bad_w.bodyToImageAt(0.5, 0.0, 0.0, ox, oy));

    rescue::CameraProjection bad_h = cam;
    bad_h.image_height_px = -10.0;
    assert(!bad_h.imageToBodyAt(0.5, 0.5, 0.0, ox, oy));
    assert(!bad_h.bodyToImageAt(0.5, 0.0, 0.0, ox, oy));
  }

  // F5: TransportFeedback NaN guards and has_last_control_ dt behavior at negative timestamps.
  {
    MissionConfig cfg;
    TransportFeedback fb;
    assert(fb.expired(nan));
    assert(fb.expired(inf));

    fb.observe(100, -1.0, {0.25, 0.0, 0.0}, 0.0, true, true);
    assert(fb.expired(nan));
    const auto nan_t = fb.apply({0.25, 0.0, 0.0}, MissionState::NavToSafeZone, true, nan, cfg);
    assert(nan_t.vx == 0.0 && nan_t.vy == 0.0 && nan_t.wz == 0.0);
    const auto nan_req = fb.apply({nan, 0.0, 0.0}, MissionState::NavToSafeZone, true, -0.98, cfg);
    assert(nan_req.vx == 0.0 && nan_req.vy == 0.0 && nan_req.wz == 0.0);
    const auto nan_rel = fb.apply({0.25, nan, 0.0}, MissionState::VisualReleaseRetreat, true, -0.96, cfg);
    assert(nan_rel.vx == 0.0 && nan_rel.vy == 0.0 && nan_rel.wz == 0.0);

    // At now_s = -0.98 after reset(), old sentinel last_control_ = -1.0 gave dt = 0.02;
    // with has_last_control_, first call has dt = 0.0 so it cleanly clears load without poisoning.
    fb.reset();
    fb.observe(100, -1.0, {0.20, 0.0, 0.0}, 0.0, true, true);
    const auto first_neg = fb.apply({0.25, 0.0, 0.0}, MissionState::NavToSafeZone, true, -0.98, cfg);
    assert(std::isfinite(first_neg.vx) && first_neg.vx > 0.0 && first_neg.vx <= 0.25);
  }

  // F6: RoiVerifier negative box dimensions and invalid depth/focal-length guards.
  {
    const auto neg_blue = RoiVerifier::verifyGripperRoi(
      {box("1", 0.50, 0.80, -0.20, -0.20), box("0", 0.50, 0.80, 0.08, 0.08)},
      kTestRoi, rescue::CameraProjection{}, rescue::GripperRegion{}, 0.25, CargoIds{},
      TripPhase::First, true, 3U);
    assert(!neg_blue.blue_present);
    assert(neg_blue.passed);

    // Negative width edge supply must not trip overfill, and zero/invalid fx_px must not produce NaN.
    std::vector<NormDetection> dets = {
      bodyBox("0", 0.159, 0.0),
      box("0", 0.50, 0.80, -0.10, 0.08),
    };
    dets[1] = bodyBox("0", 0.159, -0.06);
    dets[1].w = -0.20;
    const auto neg_edge = RoiVerifier::verifyGripperRoi(
      dets, kTestRoi, rescue::CameraProjection{}, rescue::GripperRegion{}, 0.25, CargoIds{},
      TripPhase::First, true, 1U);
    assert(neg_edge.passed && neg_edge.supply_count == 1U);
  }

  // F7: cargo_lateral_gate_norm <= 0, driveTo/holonomic NaN guards, and immediate patrol command.
  {
    for (const double bad_gate : {0.0, -0.10}) {
      MissionConfig cfg = originPileConfig();
      cfg.cargo_lateral_gate_norm = bad_gate;
      OmniMissionStateMachine fsm(cfg);
      MissionInput in = freshInput();
      bootToSearch(fsm, in);
      in.target_valid = true;
      in.target_class_id = cfg.cargo_ids.green;
      in.target_track_id = "1";
      in.target_norm_x = cfg.cargo_target_x + 0.08;
      in.target_norm_y = cfg.cargo_target_y - 0.10;
      ++in.target_seq;
      const auto out = fsm.step(in);
      assert(std::isfinite(out.twist.vx) && std::isfinite(out.twist.vy) && std::isfinite(out.twist.wz));
      assert(out.twist.vx > 0.0);
      assert(std::hypot(out.twist.vx, out.twist.vy) <= cfg.servo_max_cargo_mps + 1e-6);
    }

    // Immediate patrol twist on the exact tick search_patrol_period_s elapses (no 1-tick drop).
    MissionConfig pcfg = originPileConfig();
    pcfg.search_patrol_period_s = 0.50;
    OmniMissionStateMachine pfsm(pcfg);
    MissionInput pin = freshInput();
    Sim psim;
    bootToSearch(pfsm, pin);
    deliverBlocksAndReturn(pfsm, pin, psim, pcfg, greenBlocks(1), 1U);
    pin.target_valid = false;
    pin.active_vision_task = "seg";
    pin.raw_detections_fresh = true;
    assert(pfsm.step(pin).detail == "scanning");
    pin.now_s += pcfg.search_patrol_period_s;
    const auto immediate = pfsm.step(pin);
    assert(immediate.detail == "search_patrol");
    assert(immediate.publish_twist);
    assert(std::hypot(immediate.twist.vx, immediate.twist.vy) > 0.05);

    // Non-finite goal in driveTo (via NaN safe_zone_pose) produces finite zero twist, no NaN.
    MissionConfig ncfg = originPileConfig();
    OmniMissionStateMachine nfsm(ncfg);
    MissionInput nin = freshInput();
    Sim nsim;
    bootToSearch(nfsm, nin);
    deliverBlocksAndReturn(nfsm, nin, nsim, ncfg, greenBlocks(1), 1U);
    // Test NaN raw_robot_pose during calibrated ReturnToCenter/Search patrol:
    // raw_robot_pose with NaN x_m must not yield NaN twist in driveTo/holonomic.
    nin.target_valid = false;
    nin.raw_robot_pose.x_m = nan;
    const auto nan_patrol = nfsm.step(nin);
    assert(std::isfinite(nan_patrol.twist.vx) && std::isfinite(nan_patrol.twist.vy) &&
      std::isfinite(nan_patrol.twist.wz));
  }

  // F8: VisualReleaseRetreat applyZoneApproach accuracy & deadband_yaw gating.
  {
    MissionConfig cfg = originPileConfig();
    cfg.release_advance_m = 0.25;
    cfg.release_speed_mps = 0.20;
    cfg.servo_kp_zone = 2.20;
    cfg.zone_parallel_tol_rad = deg(2.0);
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    Sim sim;
    bootToSearch(fsm, in);
    loadUntilVisualApproach(fsm, in, sim, cfg, greenBlocks(1));
    assert(fsm.state() == MissionState::VisualReleaseRetreat);

    // Exact approach accuracy when parallel (yaw_err == 0): 0.05 m left, 0.06 m behind release point.
    {
      double rx = 0.0;
      double ry = 0.0;
      assert(cfg.camera.imageToBodyAt(
        cfg.left_half_target_x, cfg.left_half_target_y, 0.0, rx, ry));
      const double ref_x = rx - cfg.release_advance_m;
      const double ref_y = ry;
      in.active_vision_task = "field";
      in.left_valid = true;
      in.right_valid = false;
      assert(cfg.camera.bodyToImageAt(
        ref_x + 0.06, ref_y + 0.05, 0.0, in.left_norm_x, in.left_norm_y));
      in.field_yaw_error_rad = 0.0;
      in.yaw_rate_rad_s = 0.0;
      ++in.field_seq;
      const auto exact = fsm.step(in);
      assert(exact.detail == "release_approach");
      assert(near(exact.twist.vx, 2.20 * 0.06, 1e-5));
      assert(near(exact.twist.vy, 2.20 * 0.05, 1e-5));
      assert(near(exact.twist.wz, 0.0));
    }

    // Behind release target by 0.15 m, yaw_err within deadband (1.0 deg <= 2.0 deg),
    // yaw_rate small -> deadband_yaw suppresses wz to 0 while vx > 0 clamped to release_speed_mps.
    showReleaseHalf(fsm, in, cfg, cfg.release_advance_m - 0.15);
    in.field_yaw_error_rad = deg(1.0);
    in.yaw_rate_rad_s = 0.0;
    const auto deadbanded = fsm.step(in);
    assert(deadbanded.detail == "release_approach");
    assert(near(deadbanded.twist.wz, 0.0));
    assert(near(deadbanded.twist.vx, cfg.release_speed_mps));

    // Yaw error outside deadband (5.0 deg > 2.0 deg) -> wz > 0, vx == 0 (not parallel).
    in.field_yaw_error_rad = deg(5.0);
    ++in.field_seq;
    const auto turning = fsm.step(in);
    assert(turning.detail == "release_approach");
    assert(turning.twist.wz > 0.0);
    assert(near(turning.twist.vx, 0.0));

    // Non-finite field_yaw_error_rad in VisualReleaseRetreat does not propagate NaN to twist.
    in.field_yaw_error_rad = nan;
    ++in.field_seq;
    const auto nan_yaw = fsm.step(in);
    assert(std::isfinite(nan_yaw.twist.vx) && std::isfinite(nan_yaw.twist.vy) &&
      std::isfinite(nan_yaw.twist.wz));
    assert(near(nan_yaw.twist.vx, 0.0) && near(nan_yaw.twist.vy, 0.0) && near(nan_yaw.twist.wz, 0.0));
  }
}

void testDepartureAndTransportLogicFixes()
{
  // 1. Jaw-edge pinched cargo rule enforcement (Trip 1 single-green & Trip 2+ orange-alone).
  {
    const rescue::CameraProjection camera;
    const double block_w =
      0.05 * camera.fx_px / (camera.opticalDepth(0.159, camera.plane_z_m) * camera.image_width_px);
    const auto edgeBox = [&](const char * cls, double body_x, double body_y) {
        NormDetection det = bodyBox(cls, body_x, body_y);
        det.w = block_w;
        return det;
      };

    // Trip 1 (single_green = true): 1 green inside + 1 extra green/black/orange pinched on jaw edge -> rejected.
    for (const char * extra : {"0", "2", "3"}) {
      const auto verdict = verifyRoi(
        {edgeBox("0", 0.159, 0.0), edgeBox(extra, 0.159, 0.06)},
        TripPhase::First, true, 3U);
      assert(!verdict.passed);
    }

    // Trip 2+: 1 orange inside + 1 green pinched on jaw edge -> orange-alone violation.
    const auto orange_plus_edge = verifyRoi(
      {edgeBox("3", 0.159, 0.0), edgeBox("0", 0.159, -0.06)},
      TripPhase::Subsequent, true, 3U);
    assert(!orange_plus_edge.passed);
    assert(std::string(orange_plus_edge.reason) == "orange must be exactly one and alone");

    // Trip 2+: 1 green inside + 1 orange pinched on jaw edge -> orange-alone violation.
    const auto green_plus_edge_orange = verifyRoi(
      {edgeBox("0", 0.159, 0.0), edgeBox("3", 0.159, 0.06)},
      TripPhase::Subsequent, true, 3U);
    assert(!green_plus_edge_orange.passed);
    assert(std::string(green_plus_edge_orange.reason) == "orange must be exactly one and alone");

    // Trip 2+: 2 green inside + 1 black pinched on jaw edge with capacity 3 -> still passes with supply_count == 2.
    const auto two_plus_edge_black = verifyRoi(
      {edgeBox("0", 0.159, -0.02), edgeBox("0", 0.159, 0.02), edgeBox("2", 0.159, 0.06)},
      TripPhase::Subsequent, true, 3U);
    assert(two_plus_edge_black.passed && two_plus_edge_black.supply_count == 2U);
  }

  // 2. Offline odom_reset re-latches departure_raw_yaw_ on next online tick, clears paused_,
  //    and marks in-flight gripper transaction as requiring open.
  {
    MissionConfig cfg = originPileConfig();
    cfg.scatter_enabled = false;
    cfg.initial_duration_s = 3.0;
    cfg.fault_clear_hold_s = 0.0;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    in.raw_robot_pose = {0.0, 0.0, 1.1, true};
    fsm.step(in);
    assert(fsm.state() == MissionState::StartupPrep);
    // Enter TransitToPile with initial departure_raw_yaw_ = 1.1.
    const auto close_cmd = fsm.step(in);
    ackOutput(fsm, in, close_cmd);
    assert(fsm.state() == MissionState::TransitToPile);

    // Offline STM32 reset arrives with link_online = false, raw.valid = false.
    in.odom_reset = true;
    in.link_online = false;
    in.raw_robot_pose = {0.0, 0.0, 0.0, false};
    const auto reset_out = fsm.step(in);
    assert(fsm.state() == MissionState::FaultRecovery);
    assert(reset_out.detail == "stm32_odom_reset");

    // Telemetry returns online with rebooted raw yaw = 0.0.
    in.odom_reset = false;
    in.link_online = true;
    in.raw_robot_pose = {0.0, 0.0, 0.0, true};
    in.imu_ready = true;
    in.now_s += kDt;
    fsm.step(in);
    assert(fsm.state() == MissionState::StartupPrep);
    const auto re_close = fsm.step(in);
    ackOutput(fsm, in, re_close);
    assert(fsm.state() == MissionState::TransitToPile);
    const auto transit = fsm.step(in);
    // Re-latched departure_raw_yaw_ == 0.0 -> yaw_change == 0.0 -> wz == 0.0 (not steering back to 1.1).
    assert(near(transit.twist.wz, 0.0));
  }
  {
    MissionConfig cfg = originPileConfig();
    cfg.scatter_enabled = false;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    bootToSearch(fsm, in);
    // Pause in GraspCargo with an in-flight gripper open command, then odom_reset while Idle.
    alignCargo(fsm, in, "0");
    const auto open_cmd = fsm.step(in);
    assert(fsm.state() == MissionState::GraspCargo && open_cmd.request_gripper_open);
    assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
    assert(fsm.state() == MissionState::Idle);
    in.odom_reset = true;
    in.link_online = false;
    in.raw_robot_pose = {0.0, 0.0, 0.0, false};
    fsm.step(in);
    in.odom_reset = false;
    in.link_online = true;
    in.raw_robot_pose = {0.0, 0.0, 0.0, true};
    assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
    // Paused GraspCargo substate was discarded; resumed cleanly in SearchAndServoCargo.
    assert(fsm.state() == MissionState::SearchAndServoCargo);
    alignCargo(fsm, in, "0");
    // In-flight gripper wait during odom_reset forced gripper_requires_open_ = true.
    const auto retry_open = fsm.step(in);
    assert(retry_open.request_gripper_open && retry_open.twist.vx == 0.0);
  }

  // 3. Pause + manual yaw rotation during ScatterPile and RoiFailRecovery::TurnAway
  //    re-syncs last_turn_yaw_ on resume instead of counting manual rotation.
  {
    MissionConfig cfg = originPileConfig();
    cfg.scatter_enabled = true;
    cfg.scatter_spin_angle_rad = 2.0 * kPi;
    cfg.scatter_spin_wz_rad_s = 2.0;
    cfg.scatter_timeout_s = 10.0;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    in.imu_ready = true;
    in.raw_robot_pose = {0.0, 0.0, 0.0, true};
    closeAndReach(fsm, in, MissionState::TransitToPile);
    fsm.step(in);
    in.now_s += cfg.initial_duration_s + kDt;
    fsm.step(in);
    assert(fsm.state() == MissionState::ScatterPile);
    const auto spinning = fsm.step(in);
    assert(spinning.twist.wz > 0.0);
    // Pause and manually rotate by +1.5 rad (nearly 90 deg) twice -> would finish spin if not re-synced.
    assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
    in.raw_robot_pose.yaw_rad = 3.0;
    in.now_s += 0.1;
    assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
    const auto resumed = fsm.step(in);
    assert(fsm.state() == MissionState::ScatterPile);
    assert(resumed.twist.wz > 0.0);
  }
  {
    MissionConfig cfg = originPileConfig();
    cfg.scatter_enabled = false;
    cfg.cargo_servo_timeout_s = 0.2;
    cfg.roi_fail_turn_away_rad = deg(90.0);
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    in.imu_ready = true;
    in.raw_robot_pose = {0.0, 0.0, 0.0, true};
    bootToSearch(fsm, in);
    // Force RoiFailRecovery::TurnAway via servo timeout without anchor.
    in.target_valid = true;
    in.target_class_id = cfg.cargo_ids.green;
    in.target_track_id = "t1";
    in.target_norm_x = cfg.cargo_target_x + 0.30;
    in.target_norm_y = cfg.cargo_target_y;
    ++in.target_seq;
    fsm.step(in);
    in.now_s += 0.25;
    ++in.target_seq;
    fsm.step(in);
    assert(fsm.state() == MissionState::RoiFailRecovery);
    const auto turning = fsm.step(in);
    assert(turning.detail == "roi_fail_turn" && turning.twist.wz > 0.0);
    // Pause and manually turn to +90 deg; resuming must re-sync yaw and keep turning instead of completing.
    assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
    in.raw_robot_pose.yaw_rad = deg(90.0);
    in.now_s += 0.05;
    assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
    const auto resumed = fsm.step(in);
    assert(fsm.state() == MissionState::RoiFailRecovery);
    assert(resumed.detail == "roi_fail_turn" && resumed.twist.wz > 0.0);
  }

  // 4. Unanchored PostDropRealignOdom with realign_update_yaw = false uses field_yaw_error_rad
  //    and anchorFullPose instead of locking dpsi_ = 0.0.
  {
    MissionConfig cfg = originPileConfig();
    cfg.realign_update_yaw = false;
    OmniMissionStateMachine fsm(cfg);
    MissionInput in = freshInput();
    Sim sim;
    bootToSearch(fsm, in);
    loadUntilVisualApproach(fsm, in, sim, cfg, greenBlocks(1));
    approachThenOpen(fsm, in, cfg);
    // Retreat until PostDropRealignOdom.
    in.now_s += cfg.retreat_duration_s + kDt;
    fsm.step(in);
    assert(fsm.state() == MissionState::PostDropRealignOdom);
    // Verify anchored realign with realign_update_yaw = false preserves dpsi unchanged.
    in.active_vision_task = "field";
    in.left_valid = true;
    in.left_norm_x = cfg.left_half_target_x;
    in.left_norm_y = cfg.left_half_target_y;
    in.field_yaw_error_rad = deg(0.0);
    const double yaw_before = fsm.arenaPose().yaw_rad;
    ++in.field_seq;
    fsm.step(in);
    ++in.field_seq;
    fsm.step(in);
    assert(fsm.state() == MissionState::ReturnToCenter);
    assert(near(fsm.arenaPose().yaw_rad, yaw_before, 1e-6));
  }

  // 5. planBlueDetour detects a secondary blue obstacle on the lateral side_step waypoint (along = -0.05).
  {
    const rescue::CameraProjection camera;
    const Pose2D robot{0.0, 0.0, 0.0, true};
    // Robot at (0,0) facing +X (yaw = 0) toward goal (1.0, 1.0):
    //   ux = uy = 1/sqrt(2), vx = -1/sqrt(2), vy = 1/sqrt(2)
    //   body (0.30, 0.32) -> along = 0.438, lateral = +0.014 -> side = -1 -> via_lat = -0.236
    //   body (0.14, -0.20) -> along = -0.042 (in (-0.25, 0]), lateral = -0.240 (blocks primary side_step).
    const auto detour = planBlueDetour(
      camera,
      {bodyBox("1", 0.30, 0.32), bodyBox("1", 0.14, -0.20)},
      "1", 0.25, robot, 1.0, 1.0, 0.0, 0.25, 1.2, 1.35);
    assert(detour.active);
    // Primary side (-0.236) conflicts with the obstacle at along = -0.042; must pick opposite side (+0.264).
    const double vx = -1.0 / std::sqrt(2.0);
    const double vy = 1.0 / std::sqrt(2.0);
    const double chosen_lat = detour.side_step.x_m * vx + detour.side_step.y_m * vy;
    assert(chosen_lat > 0.20);
  }
}

int main()
{
  testInterruptedGraspReopens();
  testPausedReturnReset();
  testFeedbackDriftRecovery();
  testServoSwitchDeadline();
  testTransportFeedback();
  testObservationWindow();
  testAlignedTargetFlicker();
  testFieldGeometry();
  testFieldYawProjection();
  testCalibratorMath();
  testRoiRules();
  testCameraProjectionAndRoiBoundaries();
  testBlueDetourPlan();
  testSafeArrivalPolicy();
  testStartupRequiresTelemetry();
  testTakeoverDuringFault();
  testIdlePauseCancelsAutoStart();
  testDepartureSpin({-1.20, 0.85, deg(-35.0), true});
  testDepartureSpin({1.20, 0.85, deg(-145.0), true});
  testGyroDeparture();
  testConfirmSameTrack();
  testDockOffset();
  testDirectHalfApproach();
  testSafeZoneBearing();
  testFullDeliveryFlow();
  testReleaseNeedsVisualProgress();
  testRoiFailRecovery();
  testPauseDuringDeparture();
  testFaultDoesNotStartMission();
  testPauseAndResetStayIdle();
  testPostDropRealignYaw();
  testPostDropHalfRealign();
  testPostDropHalfRealignYaw();
  testPostDropHalfHoldAndTimeout();
  testPostDropWithoutReapproach();
  testBlueAvoidanceOnCalibratedApproach();
  testPauseKeepsGripperAck();
  testCalibratedServoTimeout();
  testCalibratedSearch();
  testPauseResumesReleaseAndRealign();
  testContinuousTransport();
  testStartupLatchNeedsClear();
  testMotionGuards();
  testPerTripTargetLimit();
  testRoiFrameOrder();
  testRoiFrameWindow();
  testRoiAgreement();
  testMultiBlockDeliveryCounts();
  testOpenGripperStallDoesNotDeliver();
  testStartupGripperFaultRecovery();
  testClampArenaGoal();
  testRegressionFixes();
  testOdomResetAndSmoothCargoServo();
  testMilestone2ReviewFixes();
  testDepartureAndTransportLogicFixes();
  std::printf("test_control_mission PASSED\n");
  return 0;
}
