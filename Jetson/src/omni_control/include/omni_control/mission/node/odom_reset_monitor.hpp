#pragma once
// 任务层识别 STM32 重启与短时位姿跳变。
// 每个任务周期只消费一次复位信号，正常毫秒计数回绕保持连续。
#include <cmath>
#include <cstdint>
#include <utility>

namespace omni_control_mission
{
struct OdomResetMonitor
{
  bool pending{false};

  void observe(std::uint32_t stamp_ms, bool valid, double x_m, double y_m, double now_s)
  {
    if (!std::isfinite(x_m) || !std::isfinite(y_m) || !std::isfinite(now_s)) {return;}
    const auto delta = static_cast<std::int32_t>(stamp_ms - last_stamp_ms_);
    if (has_stamp_ && (delta < -50 || (delta < 0 && stamp_ms == 0))) {
      pending = true;
      has_stamp_ = false;
      last_pose_s_ = -1.0;
    }
    if (!valid) {return;}
    if (last_pose_s_ >= 0.0 && now_s - last_pose_s_ < 0.25 &&
      std::hypot(x_m - last_x_m_, y_m - last_y_m_) > 0.50)
    {
      pending = true;
    }
    last_stamp_ms_ = stamp_ms;
    has_stamp_ = true;
    last_x_m_ = x_m;
    last_y_m_ = y_m;
    last_pose_s_ = now_s;
  }

  bool consume() {return std::exchange(pending, false);}

private:
  bool has_stamp_{false};
  std::uint32_t last_stamp_ms_{0};
  double last_x_m_{0.0};
  double last_y_m_{0.0};
  double last_pose_s_{-1.0};
};
}  // namespace omni_control_mission
