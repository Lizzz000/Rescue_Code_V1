// 帧准备、鸟瞰变换和整区/半区决策。搜索和跟踪分别在 field_search.cpp 与 field_tracking.cpp。
// 颜色分割在 color.cpp，调试图在 debug.cpp，几何和评分在 opencv/。
// 不发布 ROS。消息转换在 node/field_ros_convert.hpp。
#include "field/field_evidence.hpp"

// ---- 场地实现 ----
// 职责：安全区拟合、投影和跟踪。调试图在 debug.cpp。
// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: Apache-2.0
// 整框跟踪只决定搜索窗和跳变确认；每帧再分别验收整区与半区几何。


#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>
#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#endif

using namespace vision_field::detail;

namespace {
// 距处理图边界不超过该像素数的轮廓点视为画面裁断点（与候选贴边计数同一口径）。

// 用同一场地标定的无彩地面作参考。少量深色物块和高亮反光不会决定上四分位数。
double floorExposureGain(const cv::Mat & bgr, int reference)
{
  constexpr int rows = 24, cols = 32;
  std::array<int, 256> histogram{};
  int neutral = 0;
  for (int row = 0; row < rows; ++row) {
    const auto * pixels = bgr.ptr<cv::Vec3b>((2 * row + 1) * bgr.rows / (2 * rows));
    for (int col = 0; col < cols; ++col) {
      const auto & p = pixels[(2 * col + 1) * bgr.cols / (2 * cols)];
      const int high = std::max({p[0], p[1], p[2]}), low = std::min({p[0], p[1], p[2]});
      if (high - low > high / 6) {continue;}
      ++histogram[(p[0] + 2 * p[1] + p[2]) / 4];
      ++neutral;
    }
  }
  if (neutral < rows * cols / 2) {return 1.0;}
  int accumulated = 0;
  for (int level = 0; level < 256; ++level) {
    accumulated += histogram[level];
    if (4 * accumulated < 3 * neutral) {continue;}
    // 超出已标定的低光范围时交给原始证据；小于 5% 的亮度波动保持原图。
    if (level == 0 || reference > 1.6 * level || reference < 1.05 * level) {return 1.0;}
    return double(reference) / level;
  }
  return 1.0;
}

bool projectFieldPoints(const std::vector<cv::Point2f> & points, const cv::Mat & map,
  std::vector<cv::Point2f> & projected)
{
  const auto * horizon = map.ptr<double>(2);
  double previous = 0;
  for (const auto & p : points) {
    const double denominator = horizon[0] * p.x + horizon[1] * p.y + horizon[2];
    if (!std::isfinite(denominator) || std::abs(denominator) < 1e-9 ||
      (previous != 0 && std::signbit(denominator) != std::signbit(previous))) {return false;}
    previous = denominator;
  }
  cv::perspectiveTransform(points, projected, map);
  return std::all_of(projected.begin(), projected.end(), [](const auto & p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
  });
}
}  // namespace

FieldLocator::FieldLocator(const FieldConfig & config, SegmentEvidence segment)
: cfg_(config), segment_evidence_(segment ? std::move(segment) : segmentEvidenceLab) {}

bool FieldLocator::prepareFrame(
  const cv::Mat & frame, cv::Mat & small, FieldResult & res)
{
  if (frame.empty()) {res.reason = "空帧"; return false;}
  if (frame.type() != CV_8UC3) {res.reason = "Expected BGR8 frame"; return false;}

  const int pw = cfg_.proc_width;
  const int ph = cfg_.proc_height > 0 ? cfg_.proc_height :
    static_cast<int>(std::lround(frame.rows * double(pw) / frame.cols));
  if (pw < 16 || pw > 4096 || ph < 16 || ph > 4096) {
    res.reason = "Processing dimensions outside 16..4096"; return false;
  }
  // 后续角点、预测与搜索窗口统一在 small 坐标。尺寸相同时只借用 frame 的只读视图，不改输入像素。
  if (frame.cols == pw && frame.rows == ph) {small = frame;} else {
    small = resizeForField(frame, {pw, ph});
  }
  if (cfg_.neutral_reference_luma > 0) {
    const auto gain = floorExposureGain(small, cfg_.neutral_reference_luma);
    if (gain > 1.0) {
      cv::Mat corrected;
      small.convertTo(corrected, -1, gain);
      small = std::move(corrected);
    }
  }
  ++frame_idx_;
  return true;
}

bool FieldLocator::frameCutsGroundEdge(
  FrameEvidence & evidence, const std::vector<cv::Point2f> & outline) const
{
  const auto size = evidence.small.size();
  constexpr int kSamples = 16;
  for (int edge = 0; edge < 4; ++edge) {
    const bool horizontal = edge % 2 == 0;
    const bool far_border = edge == 1 || edge == 2;
    const int limit = horizontal ? size.height - 1 : size.width - 1;
    const int border = far_border ? limit : 0;
    const auto & a = outline[edge];
    const auto & b = outline[(edge + 1) % 4];
    const double normal_a = horizontal ? a.y : a.x;
    const double normal_b = horizontal ? b.y : b.x;
    // 单角出画仍可由相邻两条实测边相交。只有整条候选边贴住图像边缘才查裁断证据。
    if (std::abs(normal_a - border) > 2 * kBorderPx ||
      std::abs(normal_b - border) > 2 * kBorderPx) {continue;}
    evidence.fullPurple(cfg_);
    const int along_limit = horizontal ? size.width : size.height;
    const int inside = far_border ? limit - 2 : 2;
    const double along_a = horizontal ? a.x : a.y;
    const double along_b = horizontal ? b.x : b.y;
    int sampled = 0, floor_hits = 0;
    for (int i = 0; i < kSamples; ++i) {
      const int along = cvRound(along_a + (along_b - along_a) * (i + 0.5) / kSamples);
      if (along < 0 || along >= along_limit) {continue;}
      const cv::Point at = horizontal ? cv::Point(along, border) : cv::Point(border, along);
      const cv::Point behind = horizontal ? cv::Point(along, inside) : cv::Point(inside, along);
      ++sampled;
      if (evidence.full_interior.at<uchar>(at) && evidence.full_interior.at<uchar>(behind)) {++floor_hits;}
    }
    // 内色直接穿过画面边缘，当前检测到的是裁切边而不是围边的物理边。
    if (sampled >= kSamples / 2 && floor_hits * 2 >= sampled) {return true;}
  }
  return false;
}

void FieldLocator::buildOutput(
  const FrameEvidence & evidence, const SearchResult & candidate, FieldResult & res,
  bool accepted, const std::string & quality, const std::string & why)
{
  const auto & small = evidence.small;
  const auto t0 = evidence.started;
  const double ms_resize = evidence.ms_resize;
  const double ms_detect = evidence.ms_detect;
  res.ok = res.committed = accepted;
  res.quality = quality;
  res.reason = candidate.reason;
  if (!why.empty()) {res.reason += (res.reason.empty() ? "" : "; ") + why;}
  res.state = state_;
  if (accepted) {
    res.corners = candidate.inner;
    res.outline = candidate.quad;
    res.quad_area = polyArea(res.corners);
    res.inner_measured_edges = candidate.inner_measured;
    const cv::Size bs = bevSize(cfg_);
    std::vector<cv::Point2f> dst{cv::Point2f(0, 0), cv::Point2f(bs.width - 1.f, 0),
      cv::Point2f(bs.width - 1.f, bs.height - 1.f), cv::Point2f(0, bs.height - 1.f)};
    res.homography = cv::getPerspectiveTransform(res.corners, dst);
    if (!cv::invert(res.homography, res.homography_inv) || !cv::checkRange(res.homography_inv)) {
      clearTrackingHistory();
      res = {};
      res.state = state_;
      res.quality = "none";
      res.reason = "场地单应矩阵不可逆";
      res.ms_resize = ms_resize;
      res.ms_detect = ms_detect;
      res.ms_total = (cv::getTickCount() - t0) * 1000.0 / cv::getTickFrequency();
      return;
    }
    const double outside = groundOutsideImage(res.corners, small.size(), bs, res.homography);
    res.ground_outside_image_m2 = outside *
      (cfg_.field_w_m - 2 * cfg_.wall_thickness_m) *
      (cfg_.field_h_m - 2 * cfg_.wall_thickness_m);
    if (outside > 0) {
      char completion[96];
      std::snprintf(completion, sizeof(completion), "projected outside frame: %.1f cm2 (%.1f%%)",
        res.ground_outside_image_m2 * 10000.0, outside * 100.0);
      if (!res.reason.empty()) {res.reason += "; ";}
      res.reason += completion;
    }
    cv::warpPerspective(small, res.bev, res.homography, bs);
    res.ms_warp = (cv::getTickCount() - t0) * 1000.0 / cv::getTickFrequency() - ms_resize -
      ms_detect;
    const auto split = detectSplitBlack(res.bev, cfg_, small, &res);
    res.split_valid = split.valid;
    res.split_conf = split.confidence;
    res.split_suspect = split.suspect;
    if (split.valid) {
      // 逐帧实测，不做跨帧平滑：跨帧保持在桥接层按时间处理。
      res.split_top_x = split.top_x;
      res.split_bottom_x = split.bottom_x;
      res.split_x = res.split_measured = (split.top_x + split.bottom_x) * 0.5;
    }
    res.approx_field_h_px = quadSize(res.outline).second;
  }
  res.ms_resize = ms_resize;
  res.ms_detect = ms_detect;
  const double ms_now = (cv::getTickCount() - t0) * 1000.0 / cv::getTickFrequency();
  res.ms_total = ms_now;
  res.ms_split = std::max(0.0, ms_now - ms_resize - ms_detect - res.ms_warp);

}

void FieldLocator::recognizeRegions(FrameEvidence & evidence, FieldResult & res) const
{
  const double max_bev_x = res.bev.cols - 1.0;
  if (res.split_valid && res.split_top_x > 0 && res.split_top_x < max_bev_x &&
    res.split_bottom_x > 0 && res.split_bottom_x < max_bev_x) {
    const std::vector<cv::Point2f> ends{
      {static_cast<float>(res.split_top_x), 0},
      {static_cast<float>(res.split_bottom_x), float(res.bev.rows - 1)}};
    std::vector<cv::Point2f> divider;
    if (projectFieldPoints(ends, res.homography_inv, divider)) {
      const auto & c = res.corners;
      std::vector<cv::Point2f> left{c[0], divider[0], divider[1], c[3]};
      std::vector<cv::Point2f> right{divider[0], c[1], c[2], divider[1]};
      if (isConvexQuad(left) && isConvexQuad(right)) {
        res.left_region = std::move(left);
        res.right_region = std::move(right);
        res.split_line = std::move(divider);
        return;
      }
    }
  }

  // 黑带不足时仍用本帧的四条实测边定位整区。一条紫边可因反光变弱，前提是
  // 其余三边够强、三个可见地面内沿均有实测，弱边本身也有紫色支持。
  bool whole = !res.corners.empty() && res.measured_edges == 4 &&
    res.inner_measured_edges >= 2 && res.quality == "good";
  if (whole) {
    const double strong_support = std::max(0.55, cfg_.edge_support_strong);
    const auto begin = std::begin(res.score.edge_support);
    const auto end = std::end(res.score.edge_support);
    const auto strong_edges = std::count_if(begin, end,
        [strong_support](double support) {return support >= strong_support;});
    whole = strong_edges == 4 || (strong_edges == 3 && res.inner_measured_edges == 3 &&
      *std::min_element(begin, end) >= cfg_.edge_support_strong);
  }

  evidence.fullPurple(cfg_);
  VisibleHalves halves;
  if (evidence.full_purple_count >= 32) {
    halves = findVisibleHalves(evidence.full_lab, evidence.fullWalls(cfg_), evidence.fullFloor(cfg_), cfg_);
  }
  std::vector<cv::Point2f> ends_in_bev;
  if (whole && !halves.divider.empty()) {
    const bool mapped = projectFieldPoints(halves.divider, res.homography, ends_in_bev);
    const double center = 0.5 * max_bev_x;
    const double tolerance = std::max(1.0, cfg_.black_max_offset_frac * res.bev.cols);
    const bool centered = mapped && std::all_of(ends_in_bev.begin(), ends_in_bev.end(), [&](const auto & p) {
      return std::abs(p.x - center) <= tolerance;
    });
    if (!centered) {
      const bool only_left = !halves.left.empty() && halves.right.empty();
      const bool only_right = halves.left.empty() && !halves.right.empty();
      const double direction = only_left ? 1.0 : -1.0;
      const auto & half = only_left ? halves.left : halves.right;
      // 遮挡边会在近远紫墙上留下假侧线。单侧证据占据该候选的大半且共用外墙时，撤销假整框。
      const bool missing_opposite = mapped && res.inner_measured_edges < 3 && (only_left || only_right) &&
        std::all_of(ends_in_bev.begin(), ends_in_bev.end(), [&](const auto & p) {
          return direction * (p.x - center) > tolerance;
        });
      if (missing_opposite) {
        const std::vector<cv::Point2f> outer{half[only_left ? 0 : 1], half[only_left ? 3 : 2]};
        std::vector<cv::Point2f> projected;
        const double edge_x = only_left ? 0.0 : max_bev_x;
        if (projectFieldPoints(outer, res.homography, projected) &&
          std::all_of(projected.begin(), projected.end(), [&](const auto & p) {
            return std::abs(p.x - edge_x) <= 2 * tolerance;
          })) {whole = false;}
      }
      if (whole) {halves = {};}
    }
  }

  if (!whole) {
    res.quality = "none";
    if (!res.corners.empty()) {res.candidate_corners = std::move(res.corners);}
    res.corners.clear();
    res.outline.clear();
    res.bev.release();
    res.homography.release();
    res.homography_inv.release();
    res.quad_area = 0.0;
    res.inner_measured_edges = 0;
    res.approx_field_h_px = 0.0;
    res.ground_outside_image_m2 = 0.0;
  }
  res.split_valid = false;
  res.split_top_x = res.split_bottom_x = res.split_x = res.split_measured = res.split_conf = 0.0;

  if (halves.divider.size() == 2) {
    res.left_region = std::move(halves.left);
    res.right_region = std::move(halves.right);
    res.split_line = std::move(halves.divider);
    res.split_conf = halves.confidence;
    res.split_valid = true;
    if (whole) {
      const auto & top = ends_in_bev[0];
      const auto & bottom = ends_in_bev[1];
      const double dy = bottom.y - top.y;
      const double slope = dy > 1.0 ? (bottom.x - top.x) / dy : 0.0;
      const double x0 = top.x - slope * top.y;
      const double x1 = x0 + slope * (res.bev.rows - 1);
      const double offset = std::abs(0.5 * (x0 + x1 - max_bev_x));
      if (dy <= 1.0 || !(x0 >= 0 && x0 <= max_bev_x && x1 >= 0 && x1 <= max_bev_x) ||
        offset > cfg_.black_max_offset_frac * res.bev.cols)
      {
        res.split_suspect = true;
        res.reason += (res.reason.empty() ? "" : "; ") + std::string("黑带证据不足, 只输出整区");
        res.split_valid = false;
        res.split_conf = 0.0;
        res.split_line.clear();
        res.left_region.clear();
        res.right_region.clear();
        return;
      }
      res.split_suspect = false;
      res.split_top_x = x0;
      res.split_bottom_x = x1;
      res.split_x = res.split_measured = (res.split_top_x + res.split_bottom_x) * 0.5;
    } else {
      res.state = "LOCATE";
      res.candidate_corners.clear();
      res.split_suspect = false;
      res.quality = "visible_half";
      res.reason = "本帧测得半区围边及黑带中线";
      res.hold_reason.clear();
      res.measured_edges = halves.near_clipped ? 3 : 4;
      std::fill(std::begin(res.edge_state), std::end(res.edge_state), EdgeState::MEASURED);
      if (halves.near_clipped) {
        res.edge_state[2] = EdgeState::LOST;
        res.reason = "近墙出画，按本帧远边、侧墙和黑带定位半区";
      }
    }
  } else if (whole) {
    res.reason += (res.reason.empty() ? "" : "; ") + std::string("黑带证据不足, 只输出整区");
  } else if (res.reason.empty()) {
    res.reason = "整区和半区均缺少闭合证据";
  }
  res.ok = res.committed = whole || res.split_valid;
  if (!whole) {res.switched = false;}
}

FieldResult FieldLocator::update(const cv::Mat & frame)
{
  const int64 t0 = cv::getTickCount();
  FieldResult res;
  res.state = state_;
  cv::Mat small;
  if (!prepareFrame(frame, small, res)) {return res;}
  const double ms_resize = (cv::getTickCount() - t0) * 1000.0 / cv::getTickFrequency();
  // 运动预测仅使用已接受的几何；失败帧不能写入成功历史。
  const auto predicted = predictQuad();
  const bool tracking = !predicted.empty();
  FrameEvidence evidence{small, predicted, segment_evidence_, tracking, t0, ms_resize};
  // refit_every 按通过帧准备的累计帧数计，包括之后未通过候选门槛的帧，不按成功提交次数计。
  auto candidate = findCandidate(evidence, frame_idx_ % std::max(1, cfg_.refit_every) == 0);
  evidence.ms_detect = (cv::getTickCount() - t0) * 1000.0 / cv::getTickFrequency() - ms_resize;
  commitCandidate(evidence, candidate, res);
  if (!res.bev.empty()) {res.red_ratio = interiorRatioInBev(res.bev, cfg_);}
  const double total_ms = (cv::getTickCount() - t0) * 1000.0 / cv::getTickFrequency();
  res.ms_split += total_ms - res.ms_total;
  res.ms_color = evidence.ms_color;
  res.ms_total = total_ms;
  return res;
}
