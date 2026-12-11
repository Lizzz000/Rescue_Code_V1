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
    {box("0", 0.50, 0.82)}, roi, 0.25, ids, TripPhase::First, true, 0U, 2U);
  assert(green.passed);
  assert(green.drop_side == DropSide::Left);
  assert(green.supply_count == 1U);

  const auto edge_blue = RoiVerifier::verifyGripperRoi(
    {box("1", 0.30, 0.80, 0.20, 0.20)}, roi, 0.25, ids, TripPhase::First, true, 0U, 2U);
  assert(!edge_blue.passed);
  assert(std::string(edge_blue.reason) == "blue in ROI");

  const auto edge_green = RoiVerifier::verifyGripperRoi(
    {box("0", 0.30, 0.80, 0.20, 0.20)}, roi, 0.25, ids, TripPhase::First, true, 0U, 2U);
  assert(!edge_green.passed);
  assert(std::string(edge_green.reason) == "empty ROI");

  const auto mixed = RoiVerifier::verifyGripperRoi(
    {box("0", 0.50, 0.80), box("3", 0.55, 0.84)}, roi, 0.25, ids,
    TripPhase::Subsequent, true, 0U, 2U);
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

void testDepartureSpin(const Pose2D & start)
{
  MissionConfig cfg;
  cfg.start_pose = start;
  cfg.start_pose.valid = true;
  cfg.scatter_enabled = true;
  cfg.scatter_spin_angle_rad = 2.0 * kPi;
  cfg.scatter_spin_wz_rad_s = 2.20;
  cfg.scatter_spin_vx_mps = 0.0;
  cfg.scatter_timeout_s = 8.0;
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  anchorSim(sim, cfg.start_pose);

  fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);
  const auto anchored = fsm.arenaPose();
  assert(near(anchored.x_m, start.x_m, 1e-6));
  assert(near(anchored.y_m, start.y_m, 1e-6));
  assert(near(anchored.yaw_rad, start.yaw_rad, 1e-6));

  in.gripper_ack_seq = 0U;
  closeAndReach(fsm, in, MissionState::TransitToPile);

  const double dt = 0.02;
  bool reached_scatter = false;
  for (int i = 0; i < 800 && fsm.state() == MissionState::TransitToPile; ++i) {
    presetTask(fsm, in);
    writeRaw(in, sim);
    const auto out = fsm.step(in);
    Twist2D twist;
    if (out.publish_nav_twist || out.publish_servo_twist) {
      twist = out.twist;
    }
    integrate(sim, twist, dt);
    in.now_s += dt;
    if (fsm.state() == MissionState::ScatterPile) {
      reached_scatter = true;
    }
  }
  assert(reached_scatter);
  assert(fsm.state() == MissionState::ScatterPile);
  const auto at_pile = fsm.arenaPose();
  assert(std::hypot(at_pile.x_m, at_pile.y_m) < 0.08);

  const double yaw0 = sim.unwrapped;
  int scatter_steps = 0;
  while (fsm.state() == MissionState::ScatterPile && scatter_steps < 500) {
    presetTask(fsm, in);
    writeRaw(in, sim);
    const auto out = fsm.step(in);
    ++scatter_steps;
    if (fsm.state() == MissionState::ScatterPile) {
      assert(near(out.twist.wz, cfg.scatter_spin_wz_rad_s, 1e-9));
      assert(near(out.twist.vx, 0.0, 1e-9));
    }
    integrate(sim, out.twist, dt);
    in.now_s += dt;
  }
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  assert(scatter_steps >= 20);
  assert(sim.unwrapped - yaw0 >= 2.0 * kPi - 1e-3);
}

void alignCargo(OmniMissionStateMachine & fsm, MissionInput & in, const char * class_id)
{
  in.target_valid = true;
  in.target_class_id = class_id;
  in.target_norm_x = 0.50;
  in.target_norm_y = 0.80;
  in.active_vision_task = "seg";
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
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
  fsm.step(in);
  const auto drifted = fsm.arenaPose();
  assert(std::hypot(drifted.x_m - before.x_m, drifted.y_m - before.y_m) > 0.05);

  in.whole_norm_x = cfg.whole_target_x;
  in.whole_norm_y = cfg.whole_target_y;
  fsm.step(in);
  assert(fsm.state() == MissionState::PostDropRealignOdom);
  fsm.step(in);
  assert(fsm.state() == MissionState::ReturnToCenter || fsm.state() == MissionState::MissionComplete);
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
  anchorSim(sim, cfg.start_pose);
  closeAndReach(fsm, in, MissionState::TransitToPile);

  const double pile_yaw = std::atan2(cfg.pile_y_m - cfg.start_pose.y_m, cfg.pile_x_m - cfg.start_pose.x_m);
  place(sim, cfg.pile_x_m, cfg.pile_y_m, pile_yaw);
  writeRaw(in, sim);
  presetTask(fsm, in);
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);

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
  place(sim, half_x, half_y, half_yaw);
  writeRaw(in, sim);
  presetTask(fsm, in);
  fsm.step(in);
  assert(fsm.state() == MissionState::AlignSafeHalfZone);
  in.active_vision_task = "field";
  in.left_valid = true;
  in.left_norm_x = cfg.left_half_target_x;
  in.left_norm_y = cfg.left_half_target_y;
  fsm.step(in);
  assert(fsm.state() == MissionState::AlignSafeHalfZone);
  fsm.step(in);
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);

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
  place(sim, back_x, back_y, wrap(cfg.safe_zone_pose.yaw_rad + kPi));
  writeRaw(in, sim);
  presetTask(fsm, in);
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  assert(near(back_x, -0.20, 1e-9));
  assert(near(back_y, 0.0, 1e-9));

  // 第 2 次进左半区：跳过前置对准。
  alignCargo(fsm, in, "2");
  graspLoadedCargo(fsm, in, cfg);
  passRoi(fsm, in, {box("2", 0.48, 0.80)});
  assert(fsm.dropSide() == DropSide::Left);
  place(sim, half_x, half_y, half_yaw);
  writeRaw(in, sim);
  presetTask(fsm, in);
  fsm.step(in);
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);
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
  presetTask(fsm, in);
  fsm.step(in);
  assert(fsm.state() == MissionState::AlignSafeHalfZone);
  in.active_vision_task = "field";
  in.right_valid = true;
  in.right_norm_x = cfg.right_half_target_x;
  in.right_norm_y = cfg.right_half_target_y;
  fsm.step(in);
  fsm.step(in);
  assert(fsm.state() == MissionState::BlindPushReleaseRetreat);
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
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  assert(!fsm.holdingCargo());
  assert(fsm.deliveredSupplyCount() == supply_before);
  assert(fsm.deliveredTotalCount() == total_before);
}

void bootToSearch(OmniMissionStateMachine & fsm, MissionInput & in)
{
  closeAndReach(fsm, in, MissionState::TransitToPile);
  presetTask(fsm, in);
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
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
  run_case({box("0", 0.48, 0.80), box("3", 0.55, 0.84)}, false);
}

void testPauseAndResetStayIdle()
{
  OmniMissionStateMachine paused;
  MissionInput in = freshInput();
  paused.step(in);
  assert(paused.state() == MissionState::StartupPrep);
  assert(paused.handleControl(MissionControlCmd::Pause));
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
  assert(reset.handleControl(MissionControlCmd::Reset));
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
  cargo.now_s = 2.0;
  const auto faulted = holding.step(cargo);
  assert(holding.state() == MissionState::FaultRecovery);
  assert(faulted.request_clear_watchdog);
  cargo.watchdog_latched = false;
  cargo.now_s = 2.1;
  holding.step(cargo);
  cargo.now_s = 2.7;
  holding.step(cargo);
  assert(holding.state() == MissionState::NavToSafeZone);

  assert(holding.handleControl(MissionControlCmd::Pause));
  assert(holding.state() == MissionState::Idle);
  assert(holding.holdingCargo());
  for (int i = 0; i < 4; ++i) {
    const auto out = holding.step(cargo);
    assert(holding.state() == MissionState::Idle);
    assert(!out.request_gripper_open);
    assert(!out.request_gripper_close);
  }
  assert(holding.handleControl(MissionControlCmd::Start));
  assert(holding.state() == MissionState::NavToSafeZone);
}

void testScanStaysInSector()
{
  MissionConfig cfg;
  cfg.scatter_enabled = false;
  cfg.start_pose = {0.0, 0.0, 0.0, true};
  cfg.pile_x_m = 0.0;
  cfg.pile_y_m = 0.0;
  cfg.scan_wz_rad_s = 0.45;
  cfg.scan_half_sector_rad = deg(75.0);
  OmniMissionStateMachine fsm(cfg);
  MissionInput in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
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
  half.step(half_in);
  assert(half.state() == MissionState::AlignSafeHalfZone);
  half_in.left_valid = false;
  half_in.whole_valid = true;
  half_in.whole_norm_x = 0.20;
  half_in.whole_norm_y = 0.80;
  half_in.active_vision_task = "field";
  const auto waiting = half.step(half_in);
  assert(half.state() == MissionState::AlignSafeHalfZone);
  assert(waiting.twist.vx == 0.0);
  assert(waiting.twist.vy == 0.0);

  MissionConfig release_cfg = cfg;
  release_cfg.zone_align_timeout_s = 0.0;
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
  release_in.active_vision_task = "field";
  release.step(release_in);
  assert(release.state() == MissionState::AlignSafeHalfZone);
  release.step(release_in);
  assert(release.state() == MissionState::BlindPushReleaseRetreat);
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
  assert(patrol_out.publish_nav_twist);
  assert(std::hypot(patrol_out.twist.vx, patrol_out.twist.vy) > 0.05);
}

void testStartupLatchNeedsClear()
{
  OmniMissionStateMachine fsm;
  MissionInput in = freshInput();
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
  assert(fsm.handleControl(MissionControlCmd::ClearFault));
  fsm.step(in);
  assert(fsm.state() == MissionState::ReturnToCenter);
}
}  // namespace

int main()
{
  testFieldGeometry();
  testCalibratorMath();
  testRoiRules();
  testDepartureSpin({-1.20, 0.85, deg(-35.0), true});
  testDepartureSpin({1.20, 0.85, deg(-145.0), true});
  testFullDeliveryFlow();
  testRoiFailRecovery();
  testPauseAndResetStayIdle();
  testScanStaysInSector();
  testStartupLatchNeedsClear();
  testMotionGuards();
  std::printf("test_omni_mission PASSED\n");
  return 0;
}
