#pragma once

#include <cstdint>
#include <utility>
#include <vector>
#include "omni_control/mission/rules/roi_verifier.hpp"
#include "omni_interfaces/common/core/frame_gate.hpp"

namespace omni_control_mission
{
// 空检测表示看过且未发现物块。含畸形条目的帧可能漏掉障碍，整帧都不能作此判断。
template<class Detections>
bool normalizeDetections(
  const Detections & detections, int width, int height, std::vector<NormDetection> & output)
{
  output.clear();
  if (width <= 0 || height <= 0) {return false;}
  output.reserve(detections.size());
  for (const auto & detection : detections) {
    const auto & box = detection.bbox;
    const auto & center = box.center.position;
    if (detection.results.empty() || !RecognitionValueValidation::axisAlignedBox(
        {center.x, center.y, box.size_x, box.size_y, box.center.theta}))
    {
      output.clear();
      return false;
    }
    const auto & hypothesis = detection.results.front().hypothesis;
    auto id = RecognitionValueValidation::classId(RecognitionHypothesis{
        hypothesis.class_id, hypothesis.score});
    if (id.empty()) {
      output.clear();
      return false;
    }
    output.push_back({center.x / width, center.y / height, box.size_x / width,
      box.size_y / height, std::move(id), hypothesis.score});
  }
  return true;
}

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
