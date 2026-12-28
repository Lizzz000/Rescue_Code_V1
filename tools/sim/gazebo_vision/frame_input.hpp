#pragma once

#include <omni_interfaces/common/core/frame_gate.hpp>
#include <opencv2/imgproc.hpp>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace gazebo_vision
{
// Gazebo 在独立线程交付图像。切换会话和写入图像使用同一把锁，旧帧不能跨过复位。
class FrameInput
{
public:
  struct Frame
  {
    cv::Mat image;
    std::string task;
    std::int64_t stamp_ns;
  };

  bool activate(recognition::TaskSession next)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!recognition::isNewSession(session_, next)) {return false;}
    session_ = std::move(next);
    latest_.reset();
    return true;
  }

  void receiveRgb(
    std::uint32_t width, std::uint32_t height, std::uint32_t step,
    std::string_view bytes, std::int64_t stamp_ns)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!session_ || session_->task.empty() || stamp_ns < session_->stamp_ns) {return;}
    // OpenCV 的行列是 int。按 64 位计算，末行不要求额外的对齐填充。
    constexpr auto max_dim = std::numeric_limits<int>::max();
    const auto row = std::uint64_t{width} * 3;
    if (!width || !height || width > max_dim || height > max_dim ||
      step < row || bytes.size() < std::uint64_t{height - 1} * step + row) {return;}
    const cv::Mat rgb(static_cast<int>(height), static_cast<int>(width), CV_8UC3,
      const_cast<char *>(bytes.data()), step);
    if (!latest_) {latest_.emplace();}
    cv::cvtColor(rgb, latest_->image, cv::COLOR_RGB2BGR);
    latest_->task = session_->task;
    latest_->stamp_ns = stamp_ns;
  }

  std::optional<Frame> take()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::exchange(latest_, std::nullopt);
  }

private:
  std::mutex mutex_;
  std::optional<recognition::TaskSession> session_;
  std::optional<Frame> latest_;
};
}  // namespace gazebo_vision
