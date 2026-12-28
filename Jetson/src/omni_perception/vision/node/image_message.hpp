#pragma once
// 将检测图像或类别掩膜的可见像素打包为 ROS Image。

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>

namespace vision_ros
{
namespace detail
{
// 消息只打包 ROI 的可见像素；直接构造字节，避免先清零再覆盖整帧。
inline void packPixels(const cv::Mat & image, sensor_msgs::msg::Image & message)
{
  const std::size_t row_bytes = static_cast<std::size_t>(image.cols) * image.elemSize();
  if (row_bytes > std::numeric_limits<std::uint32_t>::max()) {
    throw std::invalid_argument("packed image row does not fit ROS step");
  }
  message.height = static_cast<std::uint32_t>(image.rows);
  message.width = static_cast<std::uint32_t>(image.cols);
  message.step = static_cast<std::uint32_t>(row_bytes);
  const std::size_t image_bytes = row_bytes * static_cast<std::size_t>(image.rows);
  if (image.isContinuous()) {
    message.data.assign(image.data, image.data + image_bytes);
    return;
  }
  message.data.clear();
  message.data.reserve(image_bytes);
  for (int row = 0; row < image.rows; ++row) {
    const auto * pixels = image.ptr(row);
    message.data.insert(message.data.end(), pixels, pixels + row_bytes);
  }
}
}  // namespace detail

inline std::unique_ptr<sensor_msgs::msg::Image> makeBgrImageMessage(
  const cv::Mat & image, const std_msgs::msg::Header & header)
{
  if (image.empty() || image.type() != CV_8UC3) {
    throw std::invalid_argument("expected a non-empty CV_8UC3 image");
  }
  auto message = std::make_unique<sensor_msgs::msg::Image>();
  message->header = header;
  message->encoding = sensor_msgs::image_encodings::BGR8;
  message->is_bigendian = 0;
  detail::packPixels(image, *message);
  return message;
}

// 与标定脚本原有的 INTER_AREA 缩放、BGR 转灰度顺序一致，避免跨进程传整幅彩色原图。
inline std::unique_ptr<sensor_msgs::msg::Image> makeCalibrationImage(
  const cv::Mat & bgr, const std_msgs::msg::Header & header)
{
  if (bgr.type() != CV_8UC3 || bgr.cols < 2 || bgr.rows < 2) {
    throw std::invalid_argument("calibration needs a BGR image of at least 2x2");
  }
  cv::Mat small, gray;
  cv::resize(bgr, small, cv::Size(bgr.cols / 2, bgr.rows / 2), 0, 0, cv::INTER_AREA);
  cv::cvtColor(small, gray, cv::COLOR_BGR2GRAY);
  auto message = std::make_unique<sensor_msgs::msg::Image>();
  message->header = header;
  message->encoding = sensor_msgs::image_encodings::MONO8;
  message->is_bigendian = 0;
  detail::packPixels(gray, *message);
  return message;
}
}  // namespace vision_ros
