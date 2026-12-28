// 任务机 运送、投放与返程 回归。
// 共用模拟输入与时钟在 mission_test_harness.hpp 中定义。
#include "mission_test_harness.hpp"

namespace mission_test
{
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
  // 沿 +Y 行进，横移中途有障碍，另一侧没有。两侧都越界时禁止生成可执行路径。
  const std::vector<NormDetection> middle{bodyBox("1", -0.03, 0.5), bodyBox("1", 0.11, -0.05)};
  for (double extent : {1.2, 0.15}) {
    const auto around = planBlueDetour(camera, middle, "1", 0.25, robot,
      0.0, 1.0, 0.0, 0.25, 1.2, extent);
    if (extent < 1.0) {
      assert(!around.active && around.blocked);
    } else {
      assert(around.active && !around.blocked && near(around.side_step.x_m, -0.28));
    }
  }
}

void testSafeArrivalPolicy()
{
  assert(parallelToZone(deg(1.9), 0.09, deg(2)));
  assert(!parallelToZone(deg(-2.1), 0.0, deg(2)));
  assert(!parallelToZone(0.0, -0.11, deg(2)));
  assert(!parallelToZone(std::numeric_limits<double>::quiet_NaN(), 0.0, deg(2)));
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
    cfg.zone_align_timeout_s = 360 * kDt + 1.0;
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
  assert(near(back_x, -0.28, 1e-9));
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
  in.left_valid = true;
  for (double dt : {0.20, 0.16}) {
    in.now_s += dt;
    ++in.field_seq;
    assert(fsm.step(in).twist.vx < 0.0);
    assert(fsm.state() == MissionState::NavToSafeZone);
  }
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
  // 两侧通道均被挡住时，即使某一侧冲突更少也不能执行。下一帧恢复后重新规划。
  place(sim, -0.30, -0.155, kPi);
  writeRaw(in, sim);
  in.raw_detections = {
    bodyBox("1", 0.30, 0.0), bodyBox("1", 0.36, 0.24), bodyBox("1", 0.36, -0.24)};
  const auto blocked = fsm.step(in);
  assert(blocked.publish_twist && blocked.detail == "blue_path_blocked");
  assert(!blocked.twist.vx && !blocked.twist.vy && !blocked.twist.wz);
  assert(fsm.state() == MissionState::NavToSafeZone);
  place(sim, -0.30, -0.02, kPi);
  writeRaw(in, sim);
  nextDetectionFrame(in);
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
  in.field_frame_fresh = false;
  in.now_s += 1.0;
  const auto stale = fsm.step(in);
  assert(stale.detail == "field_wait_timeout");
  assert(fsm.state() == MissionState::NavToSafeZone);
  assert(near(stale.twist.vx, 0.0) && near(stale.twist.vy, 0.0));

  in.now_s += 0.18;
  const auto disconnected = fsm.step(in);
  assert(disconnected.detail == "waiting_for_field" && disconnected.publish_twist);
  assert(!disconnected.twist.vx && !disconnected.twist.vy && !disconnected.twist.wz);
  in.now_s += 0.18;
  ++in.field_seq;
  in.field_frame_fresh = true;
  in.left_valid = in.right_valid = in.whole_valid = false;
  assert(fsm.step(in).twist.vx < 0.0);
  in.now_s += 0.36;
  in.active_vision_task = "seg";
  assert(fsm.step(in).detail == "safe_wait_field");
  in.active_vision_task = "field";
  // 绕行后必须用 field 再对准；即使这次复访画面看不到半区，也不能直接盲推。
  in.whole_valid = false;
  in.left_valid = false;
  in.right_valid = false;
  ++in.field_seq;
  fsm.step(in);
  assert(fsm.state() == MissionState::AlignSafeHalfZone);
  assert(fsm.leftHalfVisits() == 1U);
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
  assert(paused.desired_drive_mode == 0U && fsm.step(in).desired_drive_mode == 0U);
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

void testSafeZoneFullScan()
{
  for (bool reset : {false, true}) {
    auto cfg = originPileConfig();
    cfg.fault_clear_hold_s = 0.0;
    OmniMissionStateMachine fsm(cfg);
    auto in = freshInput();
    bootToSearch(fsm, in);
    alignCargo(fsm, in, "0");
    graspLoadedCargo(fsm, in, cfg);
    passRoi(fsm, in, greenBlocks(1));
    in.active_vision_task = "field";
    in.raw_robot_pose.yaw_rad = kPi;
    if (reset) {
      in.odom_reset = true;
      fsm.step(in);
      in.odom_reset = false;
      fsm.step(in);
    } else {
      assert(fsm.step(in).detail == "seek_safe_zone");
      in.now_s += cfg.zone_align_timeout_s + kDt;
    }
    const auto scan = fsm.step(in);
    assert(scan.detail == "seek_safe_zone_full" && scan.twist.wz != 0.0);
    in.field_frame_fresh = false;
    in.now_s += 0.5;
    const auto stale = fsm.step(in);
    assert(stale.detail == "waiting_for_field" && stale.publish_twist);
    assert(!stale.twist.vx && !stale.twist.vy && !stale.twist.wz);
    in.field_frame_fresh = true;
    ++in.field_seq;
    in.raw_robot_pose.yaw_rad = 0.0;
    assert(fsm.step(in).twist.wz == scan.twist.wz);
    confirmHalf(fsm, in, cfg);
  }
}

void testReleaseInterruptedBeforeOpening()
{
  const auto cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  auto in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  loadUntilVisualApproach(fsm, in, sim, cfg, greenBlocks(1));
  confirmRelease(fsm, in, cfg);
  in.field_frame_fresh = false;
  const auto stale = fsm.step(in);
  assert(!stale.request_gripper_open && !stale.twist.vx && fsm.holdingCargo());
  in.field_frame_fresh = true;
  ++in.field_seq;
  assert(!fsm.step(in).request_gripper_open);
  ++in.field_seq;
  assert(!fsm.step(in).request_gripper_open);
  assert(fsm.step(in).request_gripper_open);
}

void testPostDropClearance()
{
  for (const double direction : {-1.0, 1.0}) {
    for (const double side : {-0.155, 0.155}) {
      for (const bool fault : {false, true}) {
        auto cfg = originPileConfig();
        const double yaw = direction < 0 ? kPi : 0.0;
        cfg.safe_zone_pose = {direction * 0.8, 0.0, yaw, true};
        cfg.left_half_lateral_offset_m = side;
        cfg.release_advance_m = 0.25;
        cfg.retreat_duration_s = 1.10;
        cfg.fault_clear_hold_s = 0.0;
        OmniMissionStateMachine fsm(cfg);
        auto in = freshInput();
        Sim sim;
        bootToSearch(fsm, in);
        loadUntilVisualApproach(fsm, in, sim, cfg, greenBlocks(1));
        approachThenOpen(fsm, in, cfg);
        const auto move = [&](double x) {
          place(sim, direction * x, side, yaw);
          writeRaw(in, sim);
          return fsm.step(in);
        };
        if (fault) {
          in.motor_fault = true;
          move(1.05);
          in.motor_fault = false;
          fsm.step(in);
          assert(fsm.state() == MissionState::ReturnToCenter);
          assert(!fsm.step(in).request_gripper_close);
        } else {
          retreatToRealign(fsm, in, cfg.retreat_duration_s);
          realignAndLeave(fsm, in, sim, cfg);
        }
        assert(!move(0.80).request_gripper_close);
        assert(!move(0.56).request_gripper_close);
        assert(move(0.55).request_gripper_close);
      }
    }
  }
}

void runDeliveryTests()
{
  testReleaseInterruptedBeforeOpening();
  testSafeZoneFullScan();
  testPostDropClearance();
  testFeedbackDriftRecovery();
  testFieldGeometry();
  testFieldYawProjection();
  testCalibratorMath();
  testBlueDetourPlan();
  testSafeArrivalPolicy();
  testDockOffset();
  testDirectHalfApproach();
  testSafeZoneBearing();
  testFullDeliveryFlow();
  testReleaseNeedsVisualProgress();
  testPostDropRealignYaw();
  testPostDropHalfRealign();
  testPostDropHalfRealignYaw();
  testPostDropHalfHoldAndTimeout();
  testPostDropWithoutReapproach();
  testBlueAvoidanceOnCalibratedApproach();
  testContinuousTransport();
  testMultiBlockDeliveryCounts();
  testOpenGripperStallDoesNotDeliver();
  testClampArenaGoal();
  testDepartureAndTransportLogicFixes();
}
}  // namespace mission_test
