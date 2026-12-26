#pragma once
// 搜索和跟踪使用同一帧的候选、颜色证据和坐标系。
// 有效期仅限 update 调用，缓存由首次使用者按需生成。
#include "field/opencv/algorithm.hpp"
#include <opencv2/imgproc.hpp>

namespace vision_field::detail {
inline constexpr int kBorderPx = 1;
}

struct FieldLocator::SearchResult
{
  std::vector<cv::Point2f> quad;
  std::string reason, quality = "none";
  std::string rejection;  // 所选几何的评分拒绝原因，局部搜索、整帧测量和提交共用。
  CandidateScore score;
  EdgeState edges[4] = {EdgeState::LOST, EdgeState::LOST, EdgeState::LOST, EdgeState::LOST};
  int measured = 0;
  // 与 quad 同一搜索图拟合的内沿（地面）四边形，处理图坐标；内部颜色也在它上面计。
  std::vector<cv::Point2f> inner;
  int inner_measured = 0;
};

struct FieldLocator::FrameEvidence
{
  const cv::Mat & small;
  const std::vector<cv::Point2f> & predicted;
  const SegmentEvidence & segment;
  bool tracking;
  int64 started;
  double ms_resize;
  double ms_detect{0.0};
  double ms_color{0.0};
  cv::Mat full_lab{}, full_purple{}, full_interior{};
  cv::Mat full_walls{}, full_floor{}, full_probe{};
  int full_purple_count{0};

  void classify(const cv::Mat & bgr, const FieldConfig & config,
    cv::Mat & lab, cv::Mat & purple, cv::Mat & interior)
  {
    cv::cvtColor(bgr, lab, cv::COLOR_BGR2Lab);
    const auto start = cv::getTickCount();
    segment(lab, config, purple, interior);
    ms_color += (cv::getTickCount() - start) * 1000.0 / cv::getTickFrequency();
  }

  // ROI 独立分割以保留局部边界。全图定位和半区检测共用本帧的颜色与阴影证据。
  const cv::Mat & fullPurple(const FieldConfig & config)
  {
    if (full_purple.empty()) {
      classify(small, config, full_lab, full_purple, full_interior);
      full_purple_count = cv::countNonZero(full_purple);
    }
    return full_purple;
  }

  const cv::Mat & fullPurpleProbe(const FieldConfig & config)
  {
    if (full_probe.empty()) {
      const auto kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, {3, 3});
      cv::dilate(fullPurple(config), full_probe, kernel, cv::Point(-1, -1), 2);
    }
    return full_probe;
  }

  const cv::Mat & fullWalls(const FieldConfig & config)
  {
    if (full_walls.empty()) {
      full_walls = vision_field::detail::shadowGeometryMask(full_lab, full_purple, vision_field::detail::HueSector::purple(config));
    }
    return full_walls;
  }

  const cv::Mat & fullFloor(const FieldConfig & config)
  {
    if (full_floor.empty()) {
      full_floor = vision_field::detail::shadowGeometryMask(full_lab, full_interior, vision_field::detail::HueSector::interior(config));
    }
    return full_floor;
  }
};
