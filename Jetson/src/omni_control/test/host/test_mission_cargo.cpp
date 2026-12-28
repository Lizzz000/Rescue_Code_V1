// 任务机 出发、搜索与抓取 回归。
// 共用模拟输入与时钟在 mission_test_harness.hpp 中定义。
#include "mission_test_harness.hpp"

namespace mission_test
{
void testRoiRules()
{
  const auto green = verifyRoi(
    {box("0", 0.50, 0.82)}, TripPhase::First, true, 3U);
  assert(green.passed);
  assert(green.drop_side == DropSide::Left);
  assert(green.supply_count == 1U);
  for (auto invalid : {box("0", 0.50, 0.82, 0.0), box("0", 0.50, 0.82, 0.08, 0.0)}) {
    assert(!verifyRoi({invalid}, TripPhase::First, true, 3U).passed);
  }
  auto invalid = box("0", 0.50, 0.82);
  invalid.score = 1.1;
  assert(!verifyRoi({invalid}, TripPhase::First, true, 3U).passed);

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

void testLooseBlocksAtJawFront()
{
  const rescue::CameraProjection camera;
  const auto block = [&](const char * id, double forward, double left) {
    auto det = bodyBox(id, forward, left);
    det.w = camera.fx_px * 0.05 /
      (camera.opticalDepth(forward, camera.plane_z_m) * camera.image_width_px);
    return det;
  };
  // 压力回放中，前方散块中心停在夹口前界附近。即使短暂进入也不能多计一件。
  for (double x : {0.2008, 0.199, 0.1908}) {
    const auto black = verifyRoi({
      block("2", 0.159, 0.0), block("2", x, 0.0186), block("2", 0.1814, -0.0493)
    }, TripPhase::Subsequent, true, 3U);
    assert(black.passed && black.supply_count == 1U);
    const auto greens = verifyRoi({
      block("0", 0.159, -0.020), block("0", 0.159, 0.020), block("0", x, 0.0356)
    }, TripPhase::Subsequent, true, 3U);
    assert(greens.passed && greens.supply_count == 2U);
  }
  const auto mixed = verifyRoi({
    block("0", 0.159, 0.0), block("3", 0.1908, 0.0356)
  }, TripPhase::Subsequent, true, 3U);
  assert(!mixed.passed);
  const auto three = verifyRoi({
    block("0", 0.159, -0.04), block("2", 0.159, 0.0), block("0", 0.159, 0.04)
  }, TripPhase::Subsequent, true, 3U);
  assert(three.passed && three.supply_count == 3U);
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

void testRawDetectionValidity()
{
  struct Result { RecognitionHypothesis hypothesis; };
  struct Box {
    struct Center {
      struct Point { double x{960.0}, y{540.0}; } position;
      double theta{0.0};
    } center;
    double size_x{192.0}, size_y{108.0};
  };
  struct Detection { Box bbox; std::vector<Result> results{{{"001", 0.5}}}; };
  std::vector<Detection> frame;
  std::vector<NormDetection> normalized;
  const auto decode = [&]() {return normalizeDetections(frame, 1920, 1080, normalized);};
  assert(decode() && normalized.empty());
  frame.resize(1);
  assert(decode() && normalized.size() == 1U && normalized[0].class_id == "1");
  assert(near(normalized[0].cx, 0.5) && near(normalized[0].w, 0.1));
  assert(!normalizeDetections(frame, 0, 1080, normalized) && normalized.empty());
  frame.resize(2);
  const auto invalid = [&](auto mutate) {
      frame.back() = Detection{};
      mutate(frame.back());
      assert(!decode() && normalized.empty());
    };
  invalid([](auto & d) {d.results.clear();});
  invalid([](auto & d) {d.bbox.size_x = 0.0;});
  invalid([](auto & d) {d.bbox.center.position.x = NAN;});
  invalid([](auto & d) {d.results[0].hypothesis.class_id = "blue";});
  invalid([](auto & d) {d.results[0].hypothesis.score = INFINITY;});
  frame.clear();
  assert(decode() && normalized.empty());
}

void testVisionSessionBreak()
{
  const auto cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  auto in = freshInput();
  bootToSearch(fsm, in);
  in.target_class_id = "0";
  in.target_valid = true;
  in.target_norm_x = cfg.cargo_target_x;
  in.target_norm_y = cfg.cargo_target_y;
  ++in.target_seq;
  assert(fsm.step(in).detail == "confirm_cargo_align");
  in.raw_detections_fresh = false;
  ++in.target_seq;
  const auto stale = fsm.step(in);
  assert(stale.detail == "waiting_for_seg" && stale.publish_twist);
  assert(!stale.twist.vx && !stale.twist.vy && !stale.twist.wz);
  in.raw_detections_fresh = true;
  ++in.target_seq;
  assert(fsm.step(in).detail == "confirm_cargo_align");
  fsm.resetVisionConfirmation(in.raw_detections_seq);
  ++in.target_seq;
  assert(fsm.step(in).detail == "confirm_cargo_align");
  ++in.target_seq;
  assert(fsm.step(in).detail == "cargo_aligned");
  in.raw_detections_fresh = false;
  const auto lost = fsm.step(in);
  assert(lost.publish_twist && !lost.twist.vx && !lost.gripper_cmd_seq);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  in.raw_detections_fresh = true;
  alignCargo(fsm, in, "0");
  graspLoadedCargo(fsm, in, cfg);
  in.raw_detections = greenBlocks(1);
  nextDetectionFrame(in);
  fsm.step(in);
  fsm.resetVisionConfirmation(in.raw_detections_seq);
  nextDetectionFrame(in);
  fsm.step(in);
  assert(fsm.state() == MissionState::ConfirmCargoRoi);
  nextDetectionFrame(in);
  fsm.step(in);
  assert(fsm.state() == MissionState::NavToSafeZone);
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

void testUnverifiedCargoRecovery()
{
  for (bool opening : {false, true}) {
    auto cfg = originPileConfig();
    cfg.fault_clear_hold_s = 0.0;
    OmniMissionStateMachine fsm(cfg);
    auto in = freshInput();
    bootToSearch(fsm, in);
    alignCargo(fsm, in, "0");
    graspLoadedCargo(fsm, in, cfg);
    if (opening) {
      in.now_s += cfg.roi_timeout_s + kDt;
      fsm.step(in);
      assert(fsm.step(in).request_gripper_open);
    }
    in.motor_fault = true;
    fsm.step(in);
    assert(fsm.state() == MissionState::FaultRecovery);
    in.motor_fault = false;
    fsm.step(in);
    assert(fsm.state() == MissionState::RoiFailRecovery);
    const auto open = fsm.step(in);
    assert(open.request_gripper_open);
    ackOutput(fsm, in, open);
    assert(fsm.step(in).twist.vx < 0.0);
  }
}

void testPatrolTimeout()
{
  auto cfg = originPileConfig();
  OmniMissionStateMachine fsm(cfg);
  auto in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  deliverBlocksAndReturn(fsm, in, sim, cfg, greenBlocks(1), 1U);
  in.target_valid = false;
  fsm.step(in);
  in.now_s += cfg.search_patrol_period_s + kDt;
  const auto first = fsm.step(in);
  assert(first.detail == "search_patrol");
  in.now_s += cfg.cargo_servo_timeout_s + kDt;
  const auto timeout = fsm.step(in);
  assert(timeout.detail == "patrol_timeout" && timeout.twist.wz != 0.0);
  in.now_s += cfg.search_patrol_period_s + kDt;
  const auto next = fsm.step(in);
  assert(next.detail == "search_patrol" && next.twist.vy != first.twist.vy);
}

void runCargoTests()
{
  testUnverifiedCargoRecovery();
  testPatrolTimeout();
  testServoSwitchDeadline();
  testObservationWindow();
  testRawDetectionValidity();
  testVisionSessionBreak();
  testLooseBlocksAtJawFront();
  testAlignedTargetFlicker();
  testRoiRules();
  testCameraProjectionAndRoiBoundaries();
  testDepartureSpin({-1.20, 0.85, deg(-35.0), true});
  testDepartureSpin({1.20, 0.85, deg(-145.0), true});
  testGyroDeparture();
  testConfirmSameTrack();
  testRoiFailRecovery();
  testCalibratedServoTimeout();
  testCalibratedSearch();
  testPerTripTargetLimit();
  testRoiFrameOrder();
  testRoiFrameWindow();
  testRoiAgreement();
}
}  // namespace mission_test
