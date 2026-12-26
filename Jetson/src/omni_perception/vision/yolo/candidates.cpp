// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: AGPL-3.0
#include "yolo/candidates.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <unordered_map>

namespace vision::detail
{
namespace
{
inline bool decodeBoxCorners(
  double x0, double y0, double x1, double y1,
  const cv::Size & image, double gain, double pad_x, double pad_y, BBox2i & box)
{
  if (!std::isfinite(x0) || !std::isfinite(y0) || !std::isfinite(x1) || !std::isfinite(y1) ||
    x1 <= x0 || y1 <= y0)
  {return false;}
  x0 = (x0 - pad_x) / gain;
  y0 = (y0 - pad_y) / gain;
  x1 = (x1 - pad_x) / gain;
  y1 = (y1 - pad_y) / gain;
  if (x1 <= 0 || y1 <= 0 || x0 >= image.width || y0 >= image.height)
  {return false;}
  const int left = std::min(image.width - 1,
    static_cast<int>(std::lround(std::clamp(x0, 0.0, static_cast<double>(image.width)))));
  const int top = std::min(image.height - 1,
    static_cast<int>(std::lround(std::clamp(y0, 0.0, static_cast<double>(image.height)))));
  const int right = static_cast<int>(std::lround(std::clamp(x1, 0.0,
      static_cast<double>(image.width))));
  const int bottom = static_cast<int>(std::lround(std::clamp(y1, 0.0,
      static_cast<double>(image.height))));
  if (right <= left || bottom <= top) {return false;}
  box = BBox2i{left, top, right - left, bottom - top};
  return true;
}

// 解码 end-to-end 行的前六项。类号和置信度合法后才写入交付结果。
inline bool decodeEndToEndBox(
  const float * row, const cv::Size & image,
  double gain, double pad_x, double pad_y,
  BBox2i & box, int & class_id, float & confidence)
{
  const double cls = row[5];
  if (!std::isfinite(row[4]) || !std::isfinite(cls) || row[4] < 0 || row[4] > 1 ||
    cls < 0 || cls > std::numeric_limits<int>::max() || std::trunc(cls) != cls ||
    !decodeBoxCorners(row[0], row[1], row[2], row[3], image, gain, pad_x, pad_y, box))
  {return false;}
  class_id = static_cast<int>(cls);
  confidence = row[4];
  return true;
}

bool suppressedBy(const Candidate & candidate, const Candidate & previous, float threshold)
{
  const auto & box = candidate.letterbox_box;
  const auto & other = previous.letterbox_box;
  const double width = std::min(box.x + box.width, other.x + other.width) -
    std::max(box.x, other.x);
  const double height = std::min(box.y + box.height, other.y + other.height) -
    std::max(box.y, other.y);
  if (width <= 0 || height <= 0) {return false;}
  const double intersection = width * height;
  const double area = box.area() + other.area() - intersection;
  return area > 0 && intersection / area > threshold;
}
}  // namespace

const std::vector<Candidate> & CandidateDecoder::select(
  const SegOutputView & output, const SegOptions & options)
{
  const auto * out0 = output.detections;
  const auto & image_size = output.image_size;
  const auto rows = output.rows;
  const float gain = output.gain, pad_x = output.pad_x, pad_y = output.pad_y;
  candidates_.clear();
  kept_.clear();
  if (options.max_detections <= 0) {return kept_;}
  candidates_.reserve(std::min<std::size_t>(rows, 64));
  if (output.end_to_end) {
    const std::size_t stride = output.features;
    for (std::size_t i = 0; i < rows; ++i) {
      const float * row = out0 + i * stride;
      if (row[4] < options.conf_threshold) {continue;}
      Candidate candidate;
      if (!decodeEndToEndBox(row, image_size, gain, pad_x, pad_y,
          candidate.box, candidate.cls, candidate.conf)) {continue;}
      candidate.letterbox_box = cv::Rect2d(row[0], row[1],
        static_cast<double>(row[2]) - row[0], static_cast<double>(row[3]) - row[1]);
      candidate.coeff = row + 6;
      candidates_.push_back(candidate);
    }
  } else {
    const int classes = static_cast<int>(output.features) - 4 - output.prototype_count;
    for (std::size_t i = 0; i < rows; ++i) {
      Candidate candidate;
      bool valid_scores = classes > 0;
      for (int cls = 0; cls < classes; ++cls) {
        const float score = out0[(static_cast<std::size_t>(4) + cls) * rows + i];
        if (!std::isfinite(score) || score < 0 || score > 1) {valid_scores = false; break;}
        if (cls == 0 || score > candidate.conf) {candidate.conf = score; candidate.cls = cls;}
      }
      if (!valid_scores || candidate.conf < options.conf_threshold) {continue;}
      const double center_x = out0[i], center_y = out0[rows + i];
      const double width = out0[2 * rows + i], height = out0[3 * rows + i];
      const double left = center_x - width * 0.5, top = center_y - height * 0.5;
      if (!decodeBoxCorners(left, top, left + width, top + height, image_size,
          gain, pad_x, pad_y, candidate.box)) {continue;}
      candidate.letterbox_box = cv::Rect2d(left, top, width, height);
      candidate.coeff = out0 + (static_cast<std::size_t>(4) + classes) * rows + i;
      candidates_.push_back(candidate);
    }
  }

  const auto maximum = static_cast<std::size_t>(options.max_detections);
  // 只与同类已保留框比较。用稀疏键支持模型返回的非连续类号。
  std::unordered_map<int, std::vector<const Candidate *>> by_class;
  kept_.reserve(std::min(maximum, candidates_.size()));
  const auto consider = [&](const Candidate & candidate) {
      auto & previous = by_class[candidate.cls];
      for (const auto * other : previous) {
        if (suppressedBy(candidate, *other, options.iou_threshold)) {return;}
      }
      previous.push_back(&candidate);
      kept_.push_back(candidate);
    };
  if (candidates_.size() <= maximum) {
    std::stable_sort(candidates_.begin(), candidates_.end(),
      [](const Candidate & a, const Candidate & b) {return a.conf > b.conf;});
    for (const auto & candidate : candidates_) {consider(candidate);}
    return kept_;
  }

  // 只移动索引，同分按解码先后取出。被抑制的框不消耗输出预算。
  order_.resize(candidates_.size());
  std::iota(order_.begin(), order_.end(), std::size_t{0});
  const auto lower_priority = [this](std::size_t a, std::size_t b) {
      const float left = candidates_[a].conf, right = candidates_[b].conf;
      return left == right ? a > b : left < right;
    };
  std::make_heap(order_.begin(), order_.end(), lower_priority);
  while (!order_.empty() && kept_.size() < maximum) {
    std::pop_heap(order_.begin(), order_.end(), lower_priority);
    const auto & candidate = candidates_[order_.back()];
    order_.pop_back();
    consider(candidate);
  }
  return kept_;
}
}  // namespace vision::detail
