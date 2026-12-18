#pragma once

#include <cstdint>
#include <map>
#include <utility>

#include "omni_control/mission/rules/roi_verifier.hpp"

namespace omni_control_mission
{

// 一次闭爪对应一个投票窗口。帧序号由节点本地递增，暂停期间保留已取得的票。
class RoiConfirmation
{
public:
  void reset(std::uint32_t current_seq)
  {
    last_seq_ = current_seq;
    sampled_ = 0U;
    votes_.clear();
  }

  bool takeFrame(std::uint32_t seq, bool usable)
  {
    // 无符号差值允许计数器回绕，并拒绝重复或倒退的帧。
    const std::uint32_t delta = seq - last_seq_;
    if (delta == 0U || delta > UINT32_MAX / 2U) {
      return false;
    }
    // 切回分割任务时，不能把先前无效的帧重新计票。
    last_seq_ = seq;
    if (!usable) {
      return false;
    }
    ++sampled_;
    return true;
  }

  bool recordVote(const RoiVerdict & verdict, std::uint32_t required)
  {
    if (!verdict.passed || required == 0U) {
      return false;
    }
    auto & count = votes_[{verdict.drop_side, verdict.supply_count}];
    ++count;
    return count >= required;
  }

  std::uint32_t sampled() const noexcept {return sampled_;}

private:
  std::uint32_t last_seq_{0U};
  std::uint32_t sampled_{0U};
  std::map<std::pair<DropSide, std::uint32_t>, std::uint32_t> votes_;
};

}  // namespace omni_control_mission
