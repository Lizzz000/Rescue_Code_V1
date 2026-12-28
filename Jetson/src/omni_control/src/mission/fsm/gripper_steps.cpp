#include "omni_control/mission/fsm/mission_fsm.hpp"


namespace omni_control_mission
{

void OmniMissionStateMachine::beginGripper(bool open, double now_s)
{
  if (gripper_.attempts == 0U) {gripper_.rejected_attempts = 0U;}
  ++gripper_.cmd_seq;
  if (gripper_.cmd_seq == 0U) {++gripper_.cmd_seq;}
  ++gripper_.attempts;
  gripper_.waiting = true;
  gripper_.wants_open = open;
  gripper_.wait_start_s = now_s;
}

void OmniMissionStateMachine::publishGripper(MissionOutput & out) const
{
  if (!gripper_.waiting) {
    return;
  }
  out.gripper_cmd_seq = gripper_.cmd_seq;
  out.request_gripper_open = gripper_.wants_open;
  out.request_gripper_close = !gripper_.wants_open;
}

void OmniMissionStateMachine::clearGripper(MissionOutput & out) const
{
  out.gripper_cmd_seq = 0U;
  out.request_gripper_open = false;
  out.request_gripper_close = false;
}

OmniMissionStateMachine::GripperWait OmniMissionStateMachine::runGripper(
  MissionOutput & out, const MissionInput & in, bool open)
{
  if (!gripper_.waiting) {
    beginGripper(open, in.now_s);
  }
  publishGripper(out);
  bool success = false;
  bool failed = false;
  if (in.gripper_ack_seq == gripper_.cmd_seq) {
    const bool reached = in.gripper_state == GripperFeedback::Reached;
    const bool stalled = in.gripper_state == GripperFeedback::Stalled;
    // 闭合时堵转表示夹到物块。张开时堵转表示爪子没打开，不能当成投放成功。
    if (reached || (stalled && !open)) {
      success = true;
    } else if (stalled ||
      in.gripper_state == GripperFeedback::Timeout ||
      in.gripper_state == GripperFeedback::Rejected)
    {
      failed = true;
      if (in.gripper_state == GripperFeedback::Rejected) {++gripper_.rejected_attempts;}
    }
  }
  const bool timed_out = cfg_.gripper_wait_timeout_s > 0.0 &&
    gripper_.wait_start_s >= 0.0 &&
    (in.now_s - gripper_.wait_start_s) >= cfg_.gripper_wait_timeout_s;
  if (!success && timed_out) {
    failed = true;
  }
  if (success) {
    gripper_.waiting = false;
    clearGripper(out);
    return GripperWait::Success;
  }
  if (!failed) {
    return GripperWait::Pending;
  }
  if (gripper_.attempts >= 2U) {
    gripper_.waiting = false;
    clearGripper(out);
    return GripperWait::Failed;
  }
  beginGripper(open, in.now_s);
  publishGripper(out);
  return GripperWait::Pending;
}

}  // namespace omni_control_mission
