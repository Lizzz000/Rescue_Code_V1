#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "omni_mission/field/field_geometry.hpp"
#include "omni_mission/field/odometry_calibrator.hpp"
#include "omni_mission/fsm/omni_mission_fsm.hpp"
#include "omni_mission/rules/roi_verifier.hpp"

using namespace omni_mission;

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
  in.robot_pose = in.raw_robot_pose;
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
    case MissionState::AlignSafeHalfZone:
    case MissionState::BlindPushReleaseRetreat:
    case MissionState::PostDropRealignOdom:
    case MissionState::MissionComplete:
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

  // 归一化坐标按宽高分别缩放，偏航角必须先还原成像素，否则 16:9 画幅会放大 1.78 倍。
  const double width = 1920.0;
  const double height = 1080.0;
  Pt top_left{0.30, 0.40, 0.0};
  Pt top_right{0.30 + 400.0 / width, 0.40 - 120.0 / height, 0.0};
  assert(near(field_geometry::farEdgeYawErrorRad(top_left, top_right, width, height),
    std::atan2(120.0, 400.0), 1e-12));
  const double wrong_aspect = std::atan2(120.0 / height, 400.0 / width);
  assert(std::fabs(field_geometry::farEdgeYawErrorRad(top_left, top_right, width, height) -
    wrong_aspect) > 0.1);
  top_right.y = 0.40 + 120.0 / height;
  assert(near(field_geometry::farEdgeYawErrorRad(top_left, top_right, width, height),
    -std::atan2(120.0, 400.0), 1e-12));
}

void testCalibratorMath()
{
  OdometryCalibrator cal;
  const Pose2D raw{0.0, 0.0, 0.0, true};
  const Pose2D known{-1.20, 0.85, deg(-35.0), true};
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
}

void testRoiRules()
{
  const NormalizedRoi roi{0.35, 0.66, 0.30, 0.32};
  CargoIds ids;
  const auto green = RoiVerifier::verifyGripperRoi(
    {box("0", 0.50, 0.82)}, roi, 0.25, ids, TripPhase::First, true, 0U, 2U, 3U, 0U, 16U);
  assert(green.passed);
  assert(green.drop_side == DropSide::Left);
  assert(green.supply_count == 1U);

  const auto edge_blue = RoiVerifier::verifyGripperRoi(
    {box("1", 0.30, 0.80, 0.20, 0.20)}, roi, 0.25, ids, TripPhase::First, true, 0U, 2U, 3U, 0U, 16U);
  assert(!edge_blue.passed);
  assert(std::string(edge_blue.reason) == "blue in ROI");

  const auto edge_green = RoiVerifier::verifyGripperRoi(
    {box("0", 0.30, 0.80, 0.20, 0.20)}, roi, 0.25, ids, TripPhase::First, true, 0U, 2U, 3U, 0U, 16U);
  assert(!edge_green.passed);
  assert(std::string(edge_green.reason) == "empty ROI");

  const auto mixed = RoiVerifier::verifyGripperRoi(
    {box("0", 0.50, 0.80), box("3", 0.55, 0.84)}, roi, 0.25, ids,
    TripPhase::Subsequent, true, 0U, 2U, 3U, 0U, 16U);
  assert(!mixed.passed);
  assert(std::string(mixed.reason) == "orange must be exactly one and alone");
}

MissionInput freshInput()
{
  MissionInput in;
  in.link_online = true;
  in.raw_robot_pose = {0.0, 0.0, 0.0, true};
  in.robot_pose = in.raw_robot_pose;
  in.active_vision_task = "seg";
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
  // 故意冻结原始里程计，确认开局直行、转圈只按时间推进。
  in.raw_robot_pose = {2.0, -1.2, 0.81, true};
  in.robot_pose = in.raw_robot_pose;
  closeAndReach(fsm, in, MissionState::TransitToPile);
  assert(!fsm.homePose().valid);

  // 夹爪应答到第一条速度指令之间的延迟不能扣掉直行时间。
  const double first_command_s = 1.0;
  for (double elapsed : {0.0, cfg.initial_duration_s - 0.01}) {
    in.now_s = first_command_s + elapsed;
    const auto out = fsm.step(in);
    assert(fsm.state() == MissionState::TransitToPile);
    assert(out.publish_nav_twist || out.publish_servo_twist);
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
      assert(near(out.twist.wz, cfg.scatter_spin_wz_rad_s, 1e-9));
      assert(near(out.twist.vx, 0.0, 1e-9));
    }
    rotation += out.twist.wz * dt;
    in.now_s += dt;
  }
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  assert(!fsm.homePose().valid);
  assert(near(rotation, cfg.scatter_spin_angle_rad, cfg.scatter_spin_wz_rad_s * dt));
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

void passRoi(
  OmniMissionStateMachine & fsm, MissionInput & in, const std::vector<NormDetection> & dets)
{
  assert(fsm.state() == MissionState::ConfirmCargoRoi);
  in.raw_detections = dets;
  fsm.step(in);
  assert(fsm.state() == MissionState::ConfirmCargoRoi);
  ++in.raw_detections_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::ConfirmCargoRoi);
  ++in.raw_detections_seq;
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

void pushThenOpen(
  OmniMissionStateMachine & fsm, MissionInput & in, double duration, double speed)
{
  const double t0 = in.now_s;
  int pushed = 0;
  MissionOutput out;
  while (true) {
    out = fsm.step(in);
    if (out.request_gripper_open) {
      break;
    }
    if (out.twist.vx > 0.2) {
      assert(near(out.twist.vx, speed, 1e-9));
      ++pushed;
    }
    in.now_s += kDt;
    assert(in.now_s - t0 < duration + 1.0);
  }
  assert(pushed >= 1);
  assert(in.now_s - t0 >= duration - 1e-9);
  fsm.step(in);
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);
  in.gripper_ack_seq = out.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Reached;
  fsm.step(in);
}

void retreatToRealign(OmniMissionStateMachine & fsm, MissionInput & in, double duration)
{
  const double t0 = in.now_s;
  bool saw_back = false;
  while (fsm.state() == MissionState::BlindPushReleaseRetreat) {
    const auto out = fsm.step(in);
    if (out.twist.vx < -0.1) {
      saw_back = true;
    }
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
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);
  in.left_valid = false;
  in.right_valid = false;
}

void realignAndLeave(
  OmniMissionStateMachine & fsm, MissionInput & in, Sim & sim, const MissionConfig & cfg)
{
  const auto before = fsm.arenaPose();
  sim.raw_x += 0.12;
  writeRaw(in, sim);
  in.active_vision_task = "field";
  in.whole_valid = true;
  in.whole_norm_x = 0.20;
  in.whole_norm_y = 0.20;
  ++in.field_seq;
  fsm.step(in);
  const auto drifted = fsm.arenaPose();
  assert(std::hypot(drifted.x_m - before.x_m, drifted.y_m - before.y_m) > 0.05);

  in.whole_norm_x = cfg.whole_target_x;
  in.whole_norm_y = cfg.whole_target_y;
  ++in.field_seq;
  fsm.step(in);
  fsm.step(in);
  assert(fsm.state() == MissionState::PostDropRealignOdom);
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::ReturnToCenter || fsm.state() == MissionState::MissionComplete);
  in.whole_valid = false;
  syncTranslation(sim, cfg.safe_zone_pose.x_m, cfg.safe_zone_pose.y_m);
  const auto fixed = fsm.arenaPose();
  assert(near(fixed.x_m, cfg.safe_zone_pose.x_m));
  assert(near(fixed.y_m, cfg.safe_zone_pose.y_m));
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
  cfg.blind_push_duration_s = 0.30;
  cfg.blind_push_speed_mps = 0.25;
  cfg.retreat_duration_s = 0.30;
  cfg.retreat_speed_mps = 0.25;
  cfg.max_total_deliveries = 8U;
  cfg.max_supply_count = 2U;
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

  pushThenOpen(fsm, in, cfg.blind_push_duration_s, cfg.blind_push_speed_mps);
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
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);
  in.left_valid = false;
  pushThenOpen(fsm, in, cfg.blind_push_duration_s, cfg.blind_push_speed_mps);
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
  confirmHalf(fsm, in, cfg);
  pushThenOpen(fsm, in, cfg.blind_push_duration_s, cfg.blind_push_speed_mps);
  assert(fsm.rightHalfVisits() == 1U);
  assert(fsm.deliveredSupplyCount() == 2U);
  retreatToRealign(fsm, in, cfg.retreat_duration_s);
  realignAndLeave(fsm, in, sim, cfg);
  place(sim, back_x, back_y, wrap(cfg.safe_zone_pose.yaw_rad + kPi));
  writeRaw(in, sim);
  presetTask(fsm, in);
  fsm.step(in);

  // 第 2 次进右半区直接盲推。
  alignCargo(fsm, in, "3");
  graspLoadedCargo(fsm, in, cfg);
  passRoi(fsm, in, {box("3", 0.51, 0.83)});
  place(sim, right_x, right_y, psi);
  writeRaw(in, sim);
  presetTask(fsm, in);
  fsm.step(in);
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);
  assert(fsm.rightHalfVisits() == 1U);
  pushThenOpen(fsm, in, cfg.blind_push_duration_s, cfg.blind_push_speed_mps);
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
    // 原始朝向不变，转向依然应按设定时间结束。
    in.now_s += std::fabs(cfg.roi_fail_turn_away_rad / turn.twist.wz) + kDt;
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
        ++in.raw_detections_seq;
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
  cfg.roi_enabled = false;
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
  holding.step(cargo);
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

void testPauseKeepsMatchClock()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  cfg.match_duration_s = 10.0;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  in.now_s = 0.0;
  fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);
  assert(fsm.handleControl(MissionControlCmd::Pause, in.now_s));
  assert(fsm.state() == MissionState::Idle);

  in.now_s = 9.9;
  fsm.step(in);
  assert(fsm.state() == MissionState::Idle);
  in.now_s = 10.0;
  const auto done = fsm.step(in);
  assert(fsm.state() == MissionState::MissionComplete);
  assert(done.detail == "match_time_up");
  assert(!fsm.handleControl(MissionControlCmd::Start, in.now_s));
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
  cfg.roi_enabled = false;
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
  half.step(half_in);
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
  const auto waiting = half.step(half_in);
  assert(half.state() == MissionState::NavToSafeZone);
  assert(waiting.twist.vx == 0.0);
  assert(waiting.twist.vy == 0.0);
  assert(!waiting.request_gripper_open);

  MissionConfig release_cfg = cfg;
  release_cfg.blind_push_duration_s = 0.0;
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
  release.step(release_in);
  assert(release.state() == MissionState::NavToSafeZone);
  place(release_sim, half_x, half_y, psi);
  writeRaw(release_in, release_sim);
  confirmHalf(release, release_in, release_cfg);
  release.step(release_in);
  const auto opening = release.step(release_in);
  assert(opening.request_gripper_open);
  release.step(release_in);
  release_in.gripper_ack_seq = opening.gripper_cmd_seq;
  release_in.gripper_state = GripperFeedback::Reached;
  release.step(release_in);
  const auto backing = release.step(release_in);
  assert(release.state() == MissionState::BlindPushReleaseRetreat);
  assert(backing.twist.vx < 0.0);
  assert(backing.twist.vy != 0.0);

  MissionConfig roi_cfg = cfg;
  roi_cfg.roi_enabled = true;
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
  ++roi_in.raw_detections_seq;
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
  assert(!patrol_out.publish_nav_twist);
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
  assert(!fsm.handleControl(MissionControlCmd::Pause, in.now_s));
  assert(!fsm.handleControl(MissionControlCmd::Start, in.now_s));
  assert(fsm.state() == MissionState::FaultRecovery);
  assert(fsm.handleControl(MissionControlCmd::ClearFault, in.now_s));
  fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);
}

std::vector<NormDetection> greenBlocks(int count)
{
  assert(count >= 1 && count <= 4);
  const double cx[4] = {0.40, 0.48, 0.55, 0.60};
  const double cy[4] = {0.72, 0.78, 0.86, 0.92};
  std::vector<NormDetection> dets;
  for (int i = 0; i < count; ++i) {
    dets.push_back(box("0", cx[i], cy[i]));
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
  cfg.blind_push_duration_s = 0.30;
  cfg.blind_push_speed_mps = 0.25;
  cfg.retreat_duration_s = 0.30;
  cfg.retreat_speed_mps = 0.25;
  cfg.first_trip_single_green = true;
  cfg.max_supply_count = 16U;
  cfg.max_total_deliveries = 16U;
  cfg.max_targets_per_trip = 3U;
  cfg.roi_confirm_frames = 3U;
  cfg.roi_min_pass_frames = 2U;
  return cfg;
}

void loadUntilBlindPush(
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
  if (fsm.leftHalfVisits() == 0U) {
    confirmHalf(fsm, in, cfg);
  } else {
    fsm.step(in);
  }
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);
}

void deliverBlocksAndReturn(
  OmniMissionStateMachine & fsm,
  MissionInput & in,
  Sim & sim,
  const MissionConfig & cfg,
  const std::vector<NormDetection> & dets,
  std::uint32_t expect_total)
{
  loadUntilBlindPush(fsm, in, sim, cfg, dets);
  pushThenOpen(fsm, in, cfg.blind_push_duration_s, cfg.blind_push_speed_mps);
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

void testPauseResumesReleaseAndRealign()
{
  MissionConfig cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  loadUntilBlindPush(fsm, in, sim, cfg, greenBlocks(1));
  pushThenOpen(fsm, in, cfg.blind_push_duration_s, cfg.blind_push_speed_mps);
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);
  assert(fsm.deliveredTotalCount() == 1U);
  assert(fsm.leftHalfVisits() == 1U);

  // 投放已完成、后退未完成时暂停，等待超过后退时长后继续仍应完成剩余后退。
  const double pause_at = in.now_s;
  assert(fsm.handleControl(MissionControlCmd::Pause, pause_at));
  assert(fsm.state() == MissionState::Idle);
  in.now_s = pause_at + cfg.retreat_duration_s + 5.0;
  const auto paused = fsm.step(in);
  assert(fsm.state() == MissionState::Idle);
  assert(!paused.publish_servo_twist && !paused.publish_nav_twist);
  assert(paused.gripper_cmd_seq == 0U);
  assert(fsm.deliveredTotalCount() == 1U);
  assert(fsm.leftHalfVisits() == 1U);
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);
  const auto retreating = fsm.step(in);
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);
  assert(retreating.twist.vx < 0.0);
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

void testTotalDeliveryGate()
{
  MissionConfig cfg = originPileConfig();
  cfg.max_total_deliveries = 2U;
  cfg.max_supply_count = 12U;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  deliverBlocksAndReturn(fsm, in, sim, cfg, greenBlocks(1), 1U);

  // 已投放 1 件，本爪 2 件会超过总上限，必须在 ROI 验收时拒绝。
  alignCargo(fsm, in, "0");
  graspLoadedCargo(fsm, in, cfg);
  in.raw_detections = greenBlocks(2);
  MissionOutput out;
  for (int i = 0; i < 3; ++i) {
    ++in.raw_detections_seq;
    out = fsm.step(in);
  }
  assert(fsm.state() == MissionState::RoiFailRecovery);
  assert(out.detail == "total delivery quota exceeded");
  assert(fsm.deliveredTotalCount() == 1U);
  assert(fsm.deliveredSupplyCount() == 1U);
  assert(!fsm.holdingCargo());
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
  assert(patrol.publish_nav_twist);
  assert(std::hypot(patrol.twist.vx, patrol.twist.vy) > 0.05);
}

void testPerTripTargetLimit()
{
  const NormalizedRoi roi{0.35, 0.66, 0.30, 0.32};
  CargoIds ids;
  const auto first_two = RoiVerifier::verifyGripperRoi(
    greenBlocks(2), roi, 0.25, ids, TripPhase::First, false, 0U, 12U, 3U, 0U, 16U);
  assert(first_two.passed);
  const auto first_over = RoiVerifier::verifyGripperRoi(
    greenBlocks(4), roi, 0.25, ids, TripPhase::First, false, 0U, 12U, 3U, 0U, 16U);
  assert(!first_over.passed);
  const auto first_quota = RoiVerifier::verifyGripperRoi(
    greenBlocks(2), roi, 0.25, ids, TripPhase::First, false, 0U, 1U, 3U, 0U, 16U);
  assert(!first_quota.passed);
  const auto two = RoiVerifier::verifyGripperRoi(
    greenBlocks(2), roi, 0.25, ids, TripPhase::Subsequent, true, 0U, 8U, 3U, 0U, 16U);
  assert(two.passed);
  assert(two.reason == nullptr);
  assert(two.drop_side == DropSide::Left);
  assert(two.supply_count == 2U);

  const auto three = RoiVerifier::verifyGripperRoi(
    greenBlocks(3), roi, 0.25, ids, TripPhase::Subsequent, true, 0U, 8U, 3U, 0U, 16U);
  assert(three.passed);
  assert(three.reason == nullptr);
  assert(three.drop_side == DropSide::Left);
  assert(three.supply_count == 3U);

  const auto four = RoiVerifier::verifyGripperRoi(
    greenBlocks(4), roi, 0.25, ids, TripPhase::Subsequent, true, 0U, 8U, 3U, 0U, 16U);
  assert(!four.passed);
  assert(four.supply_count == 0U);
  assert(four.drop_side == DropSide::None);
  assert(four.reason != nullptr);
  assert(std::string(four.reason) == "per-trip target limit exceeded");

  const auto four_default = RoiVerifier::verifyGripperRoi(
    greenBlocks(4), roi, 0.25, ids, TripPhase::Subsequent, true, 0U, 8U, 3U, 0U, 16U);
  assert(!four_default.passed);
  assert(four_default.reason != nullptr);
  assert(std::string(four_default.reason) == "per-trip target limit exceeded");

  // 单趟上限先于全场补给配额。4 个绿块即使配额也放不下，原因仍是单趟上限。
  const auto four_before_quota = RoiVerifier::verifyGripperRoi(
    greenBlocks(4), roi, 0.25, ids, TripPhase::Subsequent, true, 0U, 2U, 3U, 0U, 16U);
  assert(!four_before_quota.passed);
  assert(four_before_quota.reason != nullptr);
  assert(std::string(four_before_quota.reason) == "per-trip target limit exceeded");

  // 3 个仍在单趟上限内，配额不够时保持原来的配额拒绝。
  const auto three_quota = RoiVerifier::verifyGripperRoi(
    greenBlocks(3), roi, 0.25, ids, TripPhase::Subsequent, true, 0U, 2U, 3U, 0U, 16U);
  assert(!three_quota.passed);
  assert(three_quota.reason != nullptr);
  assert(std::string(three_quota.reason) == "supply quota exceeded");

  std::vector<NormDetection> blue_with_green = greenBlocks(4);
  blue_with_green.push_back(box("1", 0.50, 0.80));
  const auto blue_first = RoiVerifier::verifyGripperRoi(
    blue_with_green, roi, 0.25, ids, TripPhase::Subsequent, true, 0U, 8U, 3U, 0U, 16U);
  assert(!blue_first.passed);
  assert(blue_first.reason != nullptr);
  assert(std::string(blue_first.reason) == "blue in ROI");
}

void testTotalDeliveryLimit()
{
  const NormalizedRoi roi{0.35, 0.66, 0.30, 0.32};
  CargoIds ids;
  const auto supply_fits = RoiVerifier::verifyGripperRoi(
    greenBlocks(2), roi, 0.25, ids, TripPhase::Subsequent, true, 0U, 12U, 3U, 14U, 16U);
  assert(supply_fits.passed);
  assert(supply_fits.supply_count == 2U);
  const auto supply_over = RoiVerifier::verifyGripperRoi(
    greenBlocks(2), roi, 0.25, ids, TripPhase::Subsequent, true, 0U, 12U, 3U, 15U, 16U);
  assert(!supply_over.passed);
  assert(supply_over.reason != nullptr);
  assert(std::string(supply_over.reason) == "total delivery quota exceeded");

  const auto orange_fits = RoiVerifier::verifyGripperRoi(
    {box("3", 0.50, 0.80)}, roi, 0.25, ids, TripPhase::Subsequent, true, 0U, 12U, 3U, 15U, 16U);
  assert(orange_fits.passed);
  assert(orange_fits.drop_side == DropSide::Right);
  assert(orange_fits.supply_count == 0U);
  const auto orange_over = RoiVerifier::verifyGripperRoi(
    {box("3", 0.50, 0.80)}, roi, 0.25, ids, TripPhase::Subsequent, true, 0U, 12U, 3U, 16U, 16U);
  assert(!orange_over.passed);
  assert(orange_over.reason != nullptr);
  assert(std::string(orange_over.reason) == "total delivery quota exceeded");

  const auto first_trip = RoiVerifier::verifyGripperRoi(
    {box("0", 0.50, 0.82)}, roi, 0.25, ids, TripPhase::First, true, 0U, 12U, 3U, 15U, 16U);
  assert(first_trip.passed);
  const auto zero_cap = RoiVerifier::verifyGripperRoi(
    {box("0", 0.50, 0.82)}, roi, 0.25, ids, TripPhase::Subsequent, true, 0U, 12U, 3U, 0U, 0U);
  assert(!zero_cap.passed);
  assert(zero_cap.reason != nullptr);
  assert(std::string(zero_cap.reason) == "total delivery quota exceeded");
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
    ++in.raw_detections_seq;
    fsm.step(in);
    if (change_side) {
      in.raw_detections = {box("3", 0.50, 0.80)};
    } else {
      in.raw_detections = greenBlocks(2);
    }
    ++in.raw_detections_seq;
    fsm.step(in);
    assert(fsm.state() == MissionState::ConfirmCargoRoi);
    in.raw_detections = greenBlocks(1);
    ++in.raw_detections_seq;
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
  ++in.raw_detections_seq;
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
  cfg.blind_push_duration_s = 0.0;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  loadUntilBlindPush(fsm, in, sim, cfg, greenBlocks(1));
  assert(fsm.holdingCargo());
  assert(fsm.dropSide() == DropSide::Left);
  assert(fsm.deliveredTotalCount() == 0U);
  assert(fsm.deliveredSupplyCount() == 0U);

  const auto armed = fsm.step(in);
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);
  assert(!armed.request_gripper_open);

  const auto first = fsm.step(in);
  assert(first.request_gripper_open);
  assert(first.gripper_cmd_seq != 0U);
  in.gripper_ack_seq = first.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Stalled;
  const auto retry = fsm.step(in);
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);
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

void testStartupGripperDegraded()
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
  const auto degraded = fsm.step(in);
  assert(in.now_s < 15.0);
  assert(fsm.state() == MissionState::TransitToPile);
  assert(degraded.detail == "startup_gripper_degraded");
  assert(degraded.gripper_cmd_seq == 0U);
  assert(!degraded.request_gripper_open);
  assert(!degraded.request_gripper_close);
  assert(fsm.state() != MissionState::FaultRecovery);

  in.now_s = 1.05;
  fsm.step(in);
  assert(fsm.state() == MissionState::TransitToPile);
  assert(fsm.state() != MissionState::FaultRecovery);
  assert(fsm.state() != MissionState::StartupPrep);
}

void testDegradedStartupOpensBeforeGrasp()
{
  MissionConfig cfg = originPileConfig();
  cfg.operator_clear_required = false;
  cfg.gripper_wait_timeout_s = 0.5;
  cfg.initial_duration_s = 0.0;
  cfg.grasp_advance_duration_s = 0.0;
  cfg.scatter_enabled = false;
  cfg.roi_enabled = false;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  in.now_s = 0.0;
  const auto first = fsm.step(in);
  assert(first.request_gripper_close);
  in.now_s = 0.5;
  in.gripper_ack_seq = first.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Timeout;
  const auto retry = fsm.step(in);
  assert(retry.request_gripper_close);
  in.now_s = 1.0;
  in.gripper_ack_seq = retry.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Timeout;
  const auto degraded = fsm.step(in);
  assert(fsm.state() == MissionState::TransitToPile);
  assert(degraded.detail == "startup_gripper_degraded");

  in.now_s = 1.05;
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  alignCargo(fsm, in, "0");
  assert(fsm.state() == MissionState::GraspCargo);
  const auto opening = fsm.step(in);
  assert(opening.request_gripper_open);
  assert(!opening.request_gripper_close);
  assert(fsm.state() == MissionState::GraspCargo);
  const auto stale = fsm.step(in);
  assert(stale.gripper_cmd_seq == opening.gripper_cmd_seq);
  assert(fsm.state() == MissionState::GraspCargo);

  in.gripper_ack_seq = opening.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Reached;
  const auto after_open = fsm.step(in);
  assert(fsm.state() == MissionState::GraspCargo);
  assert(after_open.detail == "grasp_advance");
  assert(!after_open.request_gripper_close);
}

void testMatchDurationCompletesMission()
{
  MissionConfig cfg;
  cfg.match_duration_s = 180.0;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  in.now_s = 0.0;
  fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);

  in.now_s = 179.0;
  const auto before = fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);
  assert(fsm.state() != MissionState::MissionComplete);
  assert(before.detail != "match_time_up");

  in.now_s = 180.0;
  const auto done = fsm.step(in);
  assert(fsm.state() == MissionState::MissionComplete);
  assert(done.detail == "match_time_up");
  assert(done.publish_nav_twist);
  assert(done.publish_servo_twist);
  assert(done.twist.vx == 0.0);
  assert(done.twist.vy == 0.0);
  assert(done.twist.wz == 0.0);
  assert(!done.request_gripper_open);
  assert(!done.request_gripper_close);
  assert(done.gripper_cmd_seq == 0U);

  in.motor_fault = true;
  for (int i = 0; i < 4; ++i) {
    in.now_s += kDt;
    const auto finished = fsm.step(in);
    assert(fsm.state() == MissionState::MissionComplete);
    assert(finished.desired_drive_mode == 0U);
    assert(finished.gripper_cmd_seq == 0U);
  }
  in.motor_fault = false;
  in.now_s += 1.0;
  fsm.step(in);
  assert(fsm.state() == MissionState::MissionComplete);

  MissionConfig disabled;
  disabled.match_duration_s = 0.0;
  OmniMissionStateMachine legacy(disabled);
  MissionInput quiet = freshInput();
  quiet.now_s = 0.0;
  legacy.step(quiet);
  quiet.now_s = 10000.0;
  const auto still = legacy.step(quiet);
  assert(legacy.state() == MissionState::StartupPrep);
  assert(legacy.state() != MissionState::MissionComplete);
  assert(still.detail != "match_time_up");

  MissionConfig restarted_cfg;
  restarted_cfg.match_duration_s = 180.0;
  OmniMissionStateMachine restarted(restarted_cfg);
  MissionInput again = freshInput();
  again.now_s = 0.0;
  restarted.step(again);
  again.now_s = 100.0;
  restarted.step(again);
  assert(restarted.state() != MissionState::MissionComplete);
  assert(restarted.handleControl(MissionControlCmd::Reset, again.now_s));
  assert(restarted.state() == MissionState::Idle);
  again.now_s = 1000.0;
  assert(restarted.handleControl(MissionControlCmd::Start, again.now_s));
  const auto resumed = restarted.step(again);
  assert(restarted.state() == MissionState::StartupPrep);
  assert(resumed.detail != "match_time_up");
  again.now_s = 1179.0;
  const auto not_yet = restarted.step(again);
  assert(restarted.state() == MissionState::StartupPrep);
  assert(not_yet.detail != "match_time_up");
  again.now_s = 1180.0;
  const auto ended = restarted.step(again);
  assert(restarted.state() == MissionState::MissionComplete);
  assert(ended.detail == "match_time_up");
  assert(ended.publish_nav_twist);
  assert(ended.publish_servo_twist);
  assert(ended.twist.vx == 0.0);
  assert(ended.twist.vy == 0.0);
  assert(ended.twist.wz == 0.0);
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

int main()
{
  testFieldGeometry();
  testCalibratorMath();
  testRoiRules();
  testStartupRequiresTelemetry();
  testIdlePauseCancelsAutoStart();
  testDepartureSpin({-1.20, 0.85, deg(-35.0), true});
  testDepartureSpin({1.20, 0.85, deg(-145.0), true});
  testGyroDeparture();
  testSafeZoneBearing();
  testFullDeliveryFlow();
  testRoiFailRecovery();
  testPauseDuringDeparture();
  testFaultDoesNotStartMission();
  testPauseAndResetStayIdle();
  testPauseKeepsGripperAck();
  testPauseKeepsMatchClock();
  testCalibratedSearch();
  testPauseResumesReleaseAndRealign();
  testTotalDeliveryGate();
  testStartupLatchNeedsClear();
  testMotionGuards();
  testPerTripTargetLimit();
  testTotalDeliveryLimit();
  testRoiAgreement();
  testMultiBlockDeliveryCounts();
  testOpenGripperStallDoesNotDeliver();
  testStartupGripperDegraded();
  testDegradedStartupOpensBeforeGrasp();
  testMatchDurationCompletesMission();
  testClampArenaGoal();
  std::printf("test_omni_mission PASSED\n");
  return 0;
}
