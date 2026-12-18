#pragma once

#include "yolo/types.hpp"

#include <omni_interfaces/msg/field_observation.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace vision_ros {
namespace preview_detail {

inline cv::Mat previewImage(const cv::Mat & bgr)
{
  constexpr int max_width = 960;
  if (bgr.cols <= max_width) {return bgr.clone();}
  const int height = std::max(1, cvRound(bgr.rows * (double(max_width) / bgr.cols)));
  cv::Mat resized;
  cv::resize(bgr, resized, {max_width, height}, 0.0, 0.0, cv::INTER_AREA);
  return resized;
}

inline std::vector<std::uint8_t> encodeJpeg(const cv::Mat & image)
{
  const std::vector<int> options{cv::IMWRITE_JPEG_QUALITY, 75};
  std::vector<std::uint8_t> jpeg;
  cv::imencode(".jpg", image, jpeg, options);
  return jpeg;
}

inline void drawLabel(
  cv::Mat & image, const std::string & text, cv::Point origin, const cv::Scalar & color)
{
  constexpr int font = cv::FONT_HERSHEY_SIMPLEX;
  constexpr double font_scale = 0.45;
  constexpr int padding = 3;
  int baseline = 0;
  const auto size = cv::getTextSize(text, font, font_scale, 1, &baseline);
  const int width = size.width + 2 * padding;
  const int height = size.height + baseline + 2 * padding;
  origin.x = std::clamp(origin.x, 0, std::max(0, image.cols - width));
  origin.y = std::clamp(origin.y - height, 0, std::max(0, image.rows - height));
  cv::rectangle(image, cv::Rect(origin, cv::Size(width, height)), cv::Scalar(20, 24, 20), cv::FILLED);
  cv::putText(image, text, origin + cv::Point(padding, padding + size.height),
    font, font_scale, color, 1, cv::LINE_AA);
}

inline cv::Point previewPoint(double x, double y, const cv::Mat & image)
{
  return {cvRound(x * image.cols), cvRound(y * image.rows)};
}

template<class Corners>
inline void drawRegion(
  cv::Mat & image, const Corners & corners, const cv::Scalar & color, int thickness)
{
  if (corners.size() != 4) {return;}
  std::array<cv::Point, 4> outline;
  std::transform(corners.begin(), corners.end(), outline.begin(), [&](const auto & point) {
    return previewPoint(point.x, point.y, image);
  });
  cv::polylines(image, outline, true, color, thickness, cv::LINE_AA);
}

inline void drawCenter(
  cv::Mat & image, const omni_interfaces::msg::FieldCenter & center,
  const char * name, const cv::Scalar & color)
{
  if (!center.valid) {return;}
  auto point = previewPoint(center.x, center.y, image);
  point.x = std::min(point.x, image.cols - 1);
  point.y = std::min(point.y, image.rows - 1);
  cv::circle(image, point, 5, cv::Scalar(20, 24, 20), cv::FILLED, cv::LINE_AA);
  cv::circle(image, point, 3, color, cv::FILLED, cv::LINE_AA);
  drawLabel(image, name, point + cv::Point(7, 0), color);
}

}  // namespace preview_detail

// 两个入口均把当前帧和对应识别结果画在同一张 JPEG 上。
inline std::vector<std::uint8_t> encodePreview(
  const cv::Mat & bgr, const std::vector<SegDetection> & detections)
{
  auto image = preview_detail::previewImage(bgr);
  const double sx = double(image.cols) / bgr.cols;
  const double sy = double(image.rows) / bgr.rows;
  const cv::Rect bounds({0, 0}, image.size());
  const cv::Scalar color(100, 225, 85);
  for (const auto & detection : detections) {
    const auto & box = detection.bbox;
    const cv::Point top_left(cvRound(box.x * sx), cvRound(box.y * sy));
    const cv::Point bottom_right(cvRound((box.x + box.width) * sx),
      cvRound((box.y + box.height) * sy));
    const auto clipped = cv::Rect(top_left, bottom_right) & bounds;
    if (clipped.empty()) {continue;}
    cv::rectangle(image, clipped, color, 2, cv::LINE_AA);
    char confidence[8];
    std::snprintf(confidence, sizeof(confidence), "%.0f%%", detection.confidence * 100.0);
    const auto name = detection.class_name.empty() ? std::to_string(detection.class_id) :
      detection.class_name;
    preview_detail::drawLabel(image, name + " " + confidence, clipped.tl(), color);
  }
  return preview_detail::encodeJpeg(image);
}

inline std::vector<std::uint8_t> encodePreview(
  const cv::Mat & bgr, const omni_interfaces::msg::FieldObservation & observation)
{
  auto image = preview_detail::previewImage(bgr);
  if (observation.valid && observation.committed) {
    const cv::Scalar whole(55, 225, 255), left(215, 235, 70), right(240, 130, 245);
    preview_detail::drawRegion(image, observation.corners, whole, 4);
    preview_detail::drawRegion(image, observation.left_region, left, 2);
    preview_detail::drawRegion(image, observation.right_region, right, 2);
    const auto & split = observation.split_line;
    if (split.size() == 2) {
      cv::line(image, preview_detail::previewPoint(split[0].x, split[0].y, image),
        preview_detail::previewPoint(split[1].x, split[1].y, image), cv::Scalar(255, 255, 255),
        2, cv::LINE_AA);
    }
    preview_detail::drawCenter(image, observation.whole_center, "ALL", whole);
    preview_detail::drawCenter(image, observation.left_center, "LEFT", left);
    preview_detail::drawCenter(image, observation.right_center, "RIGHT", right);
  }
  return preview_detail::encodeJpeg(image);
}

}  // namespace vision_ros
