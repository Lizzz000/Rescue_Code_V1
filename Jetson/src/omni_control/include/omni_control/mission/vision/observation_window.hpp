#pragma once

#include <cstdint>
#include "omni_interfaces/common/core/frame_gate.hpp"

namespace omni_control_mission
{
// 同一源帧只推进一次确认计数。传输与处理已经消耗的时间不能再算进可用期。
class ObservationWindow
{
public:
  bool accept(std::int64_t stamp_ns, std::int64_t now_ns, double arrival_s)
  {
    if (!gate_.accepts(stamp_ns, now_ns)) {return false;}
    gate_.record(stamp_ns, "", FrameGate::Clock::now());
    expires_s_ = arrival_s + kLifetimeS - static_cast<double>(now_ns - stamp_ns) * 1e-9;
    return true;
  }

  void clear(std::int64_t cutoff_ns)
  {
    gate_.clear(cutoff_ns);
    expires_s_ = -1.0;
  }

  bool fresh(double now_s) const {return now_s <= expires_s_;}

private:
  static constexpr double kLifetimeS = 0.30;
  FrameGate gate_{kLifetimeS};
  double expires_s_{-1.0};
};
}  // namespace omni_control_mission
