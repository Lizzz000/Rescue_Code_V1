#pragma once

#include <cstdint>

namespace omni_control_mission
{

struct SafeArrivalDecision
{
  bool align{false};
  const char * detail{nullptr};
};

// 到达半区停靠点后的运送决策：首次、绕行后或画面有偏差时先视觉对准，否则直接盲推。
inline SafeArrivalDecision decideSafeArrival(
  bool forced_align, std::uint32_t visits, bool visible, bool offset)
{
  if (forced_align || visits == 0U || (visible && offset)) {
    return {true, visits == 0U ? "align_half" : "repeat_half_align"};
  }
  return {false, "repeat_half_push"};
}

}  // namespace omni_control_mission
