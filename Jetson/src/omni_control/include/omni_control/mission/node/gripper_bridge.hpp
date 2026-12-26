#pragma once
// 任务层按命令序号和底盘请求号关联异步服务与遥测。
// 遥测先到时保留最新状态，服务回执确认请求号后再提交。
#include "omni_control/mission/fsm/mission_fsm.hpp"

namespace omni_control_mission
{
struct GripperBridge
{
  std::uint32_t dispatched_seq{0};
  std::uint32_t inflight_seq{0};
  std::uint32_t active_req_id{0};
  std::uint32_t last_tlm_req_id{0};
  std::uint8_t last_tlm_ack_status{0};
  bool saw_active_req{false};

  void dispatch(std::uint32_t seq, MissionInput & input)
  {
    dispatched_seq = seq;
    active_req_id = 0;
    saw_active_req = false;
    input.gripper_ack_seq = 0;
    input.gripper_state = GripperFeedback::Moving;
  }

  void acceptResponse(std::uint32_t seq, std::uint32_t req_id, MissionInput & input)
  {
    if (seq != dispatched_seq) {return;}
    if (req_id == 0) {
      input.gripper_ack_seq = seq;
      input.gripper_state = GripperFeedback::Rejected;
      return;
    }
    active_req_id = req_id;
    inflight_seq = seq;
    apply(input);
  }

  void observe(std::uint32_t req_id, std::uint8_t status, MissionInput & input)
  {
    last_tlm_req_id = req_id;
    last_tlm_ack_status = status;
    apply(input);
  }

private:
  void apply(MissionInput & input)
  {
    if (active_req_id == 0) {return;}
    if (last_tlm_req_id == active_req_id) {
      saw_active_req = true;
      input.gripper_ack_seq = inflight_seq;
      input.gripper_state = last_tlm_ack_status <= static_cast<std::uint8_t>(GripperFeedback::Rejected) ?
        static_cast<GripperFeedback>(last_tlm_ack_status) : GripperFeedback::Idle;
      return;
    }
    // 请求号循环递增，跳过 0。服务返回前仍可能收到上一条命令的遥测。
    const auto delta = static_cast<std::int32_t>(last_tlm_req_id - active_req_id);
    if (last_tlm_req_id == 0 ? saw_active_req : delta > 0) {
      input.gripper_ack_seq = inflight_seq;
      input.gripper_state = GripperFeedback::Rejected;
    }
  }
};
}  // namespace omni_control_mission
