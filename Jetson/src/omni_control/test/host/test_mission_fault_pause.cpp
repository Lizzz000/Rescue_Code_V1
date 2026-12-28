// 任务机 暂停、故障与恢复 回归。
// 共用模拟输入与时钟在 mission_test_harness.hpp 中定义。
#include "mission_test_harness.hpp"

namespace mission_test
{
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
    assert(offline.gripper_cmd_seq == 0U && offline.desired_vision_task == "seg");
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

void testRejectedGripperFaultHold()
{
  MissionConfig cfg;
  cfg.operator_clear_required = true;
  OmniMissionStateMachine fsm(cfg);
  auto in = freshInput();
  const auto first = fsm.step(in);
  in.gripper_ack_seq = first.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Rejected;
  const auto retry = fsm.step(in);
  in.gripper_ack_seq = retry.gripper_cmd_seq;
  assert(fsm.step(in).detail == "startup_gripper_failed");
  in.now_s += kDt;
  assert(fsm.step(in).detail == "startup_gripper_failed");
  in.now_s += cfg.fault_clear_hold_s + kDt;
  assert(fsm.step(in).desired_drive_mode == 0U);
  assert(fsm.state() == MissionState::FaultRecovery);

  // 健康窗口被故障打断后，即使已经请求清除也必须重新计时。
  in.motor_fault = true;
  assert(fsm.step(in).detail == "motor_fault");
  assert(fsm.handleControl(MissionControlCmd::ClearFault, in.now_s));
  in.motor_fault = false;
  in.now_s += kDt;
  assert(fsm.step(in).desired_drive_mode == 0U);
  assert(fsm.state() == MissionState::FaultRecovery);
  in.now_s += cfg.fault_clear_hold_s + kDt;
  assert(fsm.step(in).detail == "recovered");
  assert(fsm.state() == MissionState::StartupPrep);
}

void testStartupDisableAndRejectedLatch()
{
  MissionConfig cfg;
  cfg.auto_start = false;
  cfg.operator_clear_required = false;
  OmniMissionStateMachine fsm(cfg);
  auto in = freshInput();
  in.chassis_disabled = false;
  assert(fsm.step(in).desired_drive_mode == 0U);
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  for (int i = 0; i < 4; ++i) {
    in.now_s += 1.0;
    const auto waiting = fsm.step(in);
    assert(waiting.detail == "waiting_for_disable" && waiting.desired_drive_mode == 0U);
    assert(!waiting.publish_twist && waiting.gripper_cmd_seq == 0U);
  }
  in.chassis_disabled = true;
  const auto first = fsm.step(in);
  assert(first.request_gripper_close && first.desired_drive_mode == 0U);
  in.gripper_ack_seq = first.gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Rejected;
  const auto retry = fsm.step(in);
  assert(retry.gripper_cmd_seq != first.gripper_cmd_seq && retry.desired_drive_mode == 0U);
  assert(fsm.step(in).gripper_cmd_seq == retry.gripper_cmd_seq);
  in.gripper_ack_seq = retry.gripper_cmd_seq;
  assert(fsm.step(in).detail == "startup_gripper_failed");
  for (int i = 0; i < 6; ++i) {
    in.now_s += cfg.fault_clear_hold_s + 1.0;
    const auto blocked = fsm.step(in);
    assert(fsm.state() == MissionState::FaultRecovery);
    assert(blocked.desired_drive_mode == 0U && blocked.gripper_cmd_seq == 0U);
    assert(!fsm.handleControl(MissionControlCmd::Start, in.now_s));
  }
  assert(fsm.handleControl(MissionControlCmd::ClearFault, in.now_s));
  const auto cleared = fsm.step(in);
  assert(cleared.desired_drive_mode == 0U && fsm.state() == MissionState::StartupPrep);
  in.gripper_state = GripperFeedback::Reached;
  const auto new_attempt = fsm.step(in);
  assert(new_attempt.request_gripper_close && new_attempt.desired_drive_mode == 0U);
  assert(new_attempt.gripper_cmd_seq != retry.gripper_cmd_seq);
  in.gripper_ack_seq = new_attempt.gripper_cmd_seq;
  assert(fsm.step(in).desired_drive_mode == 2U);
  assert(fsm.step(in).twist.vx > 0.0);
  assert(fsm.handleControl(MissionControlCmd::Reset, in.now_s));
  const auto stopped = fsm.step(in);
  assert(stopped.desired_drive_mode == 0U && !stopped.publish_twist && !stopped.gripper_cmd_seq);

  // 首次拒绝后只有超时，不等同于两次明确拒绝。仍按选定的自动清障策略执行。
  assert(fsm.handleControl(MissionControlCmd::Start, in.now_s));
  in.gripper_ack_seq = fsm.step(in).gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Rejected;
  in.gripper_ack_seq = fsm.step(in).gripper_cmd_seq;
  in.gripper_state = GripperFeedback::Timeout;
  assert(fsm.step(in).detail == "startup_gripper_failed");
  assert(fsm.step(in).desired_drive_mode == 0U);
  in.now_s += cfg.fault_clear_hold_s + 1.0;
  const auto recovered = fsm.step(in);
  assert(recovered.detail == "recovered" && recovered.desired_drive_mode == 0U);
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

void testRegressionFixes()
{
  // 1. wrapAngle(INFINITY) / non-finite does not hang
  OdometryCalibrator cal;
  assert(cal.toArenaPose({0.0, 0.0, 0.0, true}).valid == false);
  const Pose2D valid{0.0, 0.0, 0.0, true};
  cal.anchorFullPose({NAN, 0, 0, true}, valid);
  cal.anchorFullPose(valid, {0, 0, INFINITY, true});
  cal.recalibratePosition(valid, 1, NAN);
  assert(!cal.anchored());
  cal.anchorFullPose(valid, valid);
  cal.recalibratePosition({0, NAN, 0, true}, 1, 2);
  assert(near(cal.toArenaPose(valid).x_m, 0));
  assert(!cal.toArenaPose({0, 0, NAN, true}).valid);
  assert(!cal.toArenaPose({0, INFINITY, 0, true}).valid);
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

  // 6. field_geometry tolerates 1e-7 rounding error on shared split-line vertices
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
    assert(fsm.state() == MissionState::RoiFailRecovery);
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

void testPostDropFaultAndCruiseTimeout()
{
  auto cfg = originPileConfig();
  cfg.fault_clear_hold_s = 0.0;
  OmniMissionStateMachine fsm(cfg);
  auto in = freshInput();
  Sim sim;
  bootToSearch(fsm, in);
  loadUntilVisualApproach(fsm, in, sim, cfg, greenBlocks(1));
  approachThenOpen(fsm, in, cfg);
  in.motor_fault = true;
  fsm.step(in);
  in.motor_fault = false;
  fsm.step(in);
  assert(fsm.state() == MissionState::ReturnToCenter);
  assert(!fsm.step(in).request_gripper_close);
  place(sim, -cfg.center_search_standoff_m, 0.0, 0.0);
  writeRaw(in, sim);
  assert(fsm.step(in).request_gripper_close);
  assert(fsm.state() == MissionState::SearchAndServoCargo);
  alignCargo(fsm, in, "0");
  in.now_s += cfg.gripper_wait_timeout_s + kDt;
  const auto open = fsm.step(in);
  assert(open.request_gripper_open && !open.request_gripper_close);
}

void testFaultVisionTask()
{
  OmniMissionStateMachine fsm;
  auto in = freshInput();
  fsm.step(in);
  in.motor_fault = true;
  const auto entry = fsm.step(in);
  in.motor_fault = false;
  const auto recovery = fsm.step(in);
  assert(entry.desired_vision_task == "seg" && recovery.desired_vision_task == entry.desired_vision_task);
  in.operator_override = true;
  in.active_vision_task.clear();
  assert(fsm.step(in).desired_vision_task == "seg");
}

void testMissionBridges()
{
  GripperBridge bridge;
  MissionInput in;
  bridge.dispatch(1, in);
  bridge.observe(10, static_cast<std::uint8_t>(GripperFeedback::Reached), in);
  assert(in.gripper_ack_seq == 0);
  bridge.acceptResponse(1, 10, in);
  assert(in.gripper_ack_seq == 1 && in.gripper_state == GripperFeedback::Reached);
  bridge.dispatch(2, in);
  bridge.acceptResponse(1, 10, in);
  bridge.acceptResponse(2, 11, in);
  assert(in.gripper_ack_seq == 0);
  bridge.observe(11, static_cast<std::uint8_t>(GripperFeedback::Rejected), in);
  assert(in.gripper_ack_seq == 2 && in.gripper_state == GripperFeedback::Rejected);

  bridge.dispatch(3, in);
  bridge.acceptResponse(3, 0, in);
  assert(in.gripper_ack_seq == 3 && in.gripper_state == GripperFeedback::Rejected);
  bridge.dispatch(4, in);
  bridge.acceptResponse(4, 12, in);
  bridge.observe(12, 255, in);
  assert(in.gripper_ack_seq == 4 && in.gripper_state == GripperFeedback::Idle);
  bridge.observe(0, 0, in);
  assert(in.gripper_ack_seq == 4 && in.gripper_state == GripperFeedback::Rejected);
  bridge.dispatch(5, in);
  bridge.acceptResponse(5, 13, in);
  bridge.observe(0, 0, in);
  assert(in.gripper_ack_seq == 0);
  bridge.observe(14, static_cast<std::uint8_t>(GripperFeedback::Moving), in);
  assert(in.gripper_ack_seq == 5 && in.gripper_state == GripperFeedback::Rejected);

  // 底盘节点重新配置后可能从 1 重新编号，分发之前缓存的同号终态不能确认本次动作。
  bridge.observe(1, static_cast<std::uint8_t>(GripperFeedback::Reached), in);
  bridge.dispatch(6, in);
  bridge.acceptResponse(6, 1, in);
  assert(in.gripper_ack_seq == 0 && in.gripper_state == GripperFeedback::Moving);
  bridge.observe(1, static_cast<std::uint8_t>(GripperFeedback::Rejected), in);
  assert(in.gripper_ack_seq == 6 && in.gripper_state == GripperFeedback::Rejected);

  OdomResetMonitor odom;
  odom.observe(0xfffffff6U, true, 0, 0, 1.0);
  odom.observe(0, true, 0, 0, 1.01);
  assert(!odom.consume());
  odom.observe(200, true, -0.8, 0, 1.2);
  assert(odom.consume());
  odom.observe(0, false, NAN, 0, 1.21);
  assert(!odom.consume());
  odom.observe(0, false, 0, 0, 1.21);
  assert(odom.consume() && !odom.consume());
  odom.observe(10, true, 0, 0, 1.26);
  assert(!odom.consume());
  odom.observe(20, true, .6, 0, 1.27);
  assert(odom.consume());
}

void runFaultPauseTests()
{
  testFaultVisionTask();
  testMissionBridges();
  testPostDropFaultAndCruiseTimeout();
  testInterruptedGraspReopens();
  testPausedReturnReset();
  testTransportFeedback();
  testStartupRequiresTelemetry();
  testTakeoverDuringFault();
  testIdlePauseCancelsAutoStart();
  testPauseDuringDeparture();
  testFaultDoesNotStartMission();
  testPauseAndResetStayIdle();
  testPauseKeepsGripperAck();
  testPauseResumesReleaseAndRealign();
  testStartupLatchNeedsClear();
  testStartupDisableAndRejectedLatch();
  testRejectedGripperFaultHold();
  testMotionGuards();
  testStartupGripperFaultRecovery();
  testRegressionFixes();
  testOdomResetAndSmoothCargoServo();
  testMilestone2ReviewFixes();
}
}  // namespace mission_test
