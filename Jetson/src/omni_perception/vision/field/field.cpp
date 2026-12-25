// 阅读：场地搜索、跟踪和每帧 update。
// 颜色分割在 color.cpp，调试图在 debug.cpp，几何和评分在 opencv/。
// 不发布 ROS。消息转换在 node/ros_convert.hpp。
#include "field/field.hpp"
#include "field/opencv/algorithm.hpp"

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

using namespace field_detail;

namespace {
// 距处理图边界不超过该像素数的轮廓点视为画面裁断点（与候选贴边计数同一口径）。
constexpr int kBorderPx = 1;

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

void FieldLocator::reset()
{
  clearTrackingHistory();
  frame_idx_ = 0;
  pending_.clear();
  pending_hits_ = 0;
}

void FieldLocator::clearTrackingHistory()
{
  state_ = "SEARCH";
  hits_ = lost_ = hold_frames_ = 0;
  corners_.clear();
  previous_corners_.clear();
}

// quad 已平移回处理图坐标；评分与实测边数仍来自该搜索区域，不能把偏移再加一次。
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
  cv::Mat full_walls{}, full_floor{};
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

  const cv::Mat & fullWalls(const FieldConfig & config)
  {
    if (full_walls.empty()) {
      full_walls = shadowGeometryMask(full_lab, full_purple, HueSector::purple(config));
    }
    return full_walls;
  }

  const cv::Mat & fullFloor(const FieldConfig & config)
  {
    if (full_floor.empty()) {
      full_floor = shadowGeometryMask(full_lab, full_interior, HueSector::interior(config));
    }
    return full_floor;
  }
};

FieldLocator::FieldLocator(const FieldConfig & config, SegmentEvidence segment)
: cfg_(config), segment_evidence_(segment ? std::move(segment) : segmentEvidenceLab) {}

FieldLocator::SearchResult FieldLocator::searchRegion(
  FrameEvidence & evidence, const cv::Mat & img, cv::Point2f offset) const
{
  const auto & small = evidence.small;
  const auto & predicted = evidence.predicted;
  const bool tracking = evidence.tracking;
  SearchResult search_result;
  cv::Mat lab, purple_raw, interior_mask;
  const bool full_frame = img.data == small.data && img.size() == small.size();
  if (full_frame) {
    purple_raw = evidence.fullPurple(cfg_);
    interior_mask = evidence.full_interior;
    lab = evidence.full_lab;
  } else {
    evidence.classify(img, cfg_, lab, purple_raw, interior_mask);
  }
  const int purple_count = full_frame ? evidence.full_purple_count : cv::countNonZero(purple_raw);
  if (purple_count == 0) {
    search_result.reason = "没有通过过滤的紫色候选";
    return search_result;
  }
  const cv::Mat geometry_purple = full_frame ? evidence.fullWalls(cfg_) :
    shadowGeometryMask(lab, purple_raw, HueSector::purple(cfg_));
  cv::Mat geometry_interior;
  cv::Mat mask = morph(geometry_purple, cfg_);
  // 先筛选连通域，再按面积尝试拟合。保留完整轮廓，为鲁棒边拟合提供内点。
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
  const double img_area = double(img.cols) * img.rows;
  // 反光胶带可能断成多个连通域；并集凸包只增加一个候选，仍须通过同样的颜色/边证据门槛。
  struct Component { size_t index; double area; cv::Rect bounds; };
  std::vector<Component> components;
  components.reserve(contours.size() + 1);
  for (size_t i = 0; i < contours.size(); ++i) {
    components.push_back({i, cv::contourArea(contours[i]), cv::boundingRect(contours[i])});
  }
  const auto largerFirst = [](const Component & a, const Component & b) {
      if (a.area != b.area) {return a.area > b.area;}
      return a.index < b.index;
    };
  std::sort(components.begin(), components.end(), largerFirst);
  std::vector<cv::Point> joined;
  int joined_count = 0;
  const double min_area = cfg_.min_area_frac * img_area;
  const double min_fragment_length = std::sqrt(min_area);
  for (const auto & component : components) {
    if (joined_count == 4) {break;}
    if (std::max(component.bounds.width, component.bounds.height) < min_fragment_length) {continue;}
    const auto & contour = contours[component.index];
    joined.insert(joined.end(), contour.begin(), contour.end());
    ++joined_count;
  }
  if (joined_count > 1) {
    std::vector<cv::Point> hull;
    cv::convexHull(joined, hull);
    const Component merged{contours.size(), cv::contourArea(hull), cv::boundingRect(hull)};
    contours.push_back(std::move(hull));
    const auto position = std::lower_bound(components.begin(), components.end(), merged, largerFirst);
    components.insert(position, merged);
  }
  // 贴处理图边界的轮廓点是画面裁断点，只用于分边先验与整侧出画判断。
  const auto clippedPoint = [&](const cv::Point & p) {
      const int x = p.x + int(offset.x), y = p.y + int(offset.y);
      return x <= kBorderPx || y <= kBorderPx || x >= small.cols - 1 - kBorderPx ||
             y >= small.rows - 1 - kBorderPx;
    };
  std::vector<cv::Point2f> local_prediction = predicted;
  for (auto & point : local_prediction) {point -= offset;}
  std::string reasons;
  double best_total = -1.0;
  bool best_accepted = false;
  cv::Mat purple_probe;
  int tried = 0;
  const int max_candidates = std::max(1, cfg_.max_candidates_try);
  for (const auto & component : components) {
    if (tried == max_candidates) {break;}
    const auto & c = contours[component.index];
    const auto & bb = component.bounds;
    if (bb.area() < min_area) {continue;}
    // 人工 ROI 裁剪边不提供场地实测边。候选被 ROI 裁断时由全图搜索处理。
    const bool left = bb.x <= kBorderPx;
    const bool top = bb.y <= kBorderPx;
    const bool right = bb.x + bb.width >= img.cols - kBorderPx;
    const bool bottom = bb.y + bb.height >= img.rows - kBorderPx;
    if ((left && offset.x > 0) || (top && offset.y > 0) ||
      (right && offset.x + img.cols < small.cols) ||
      (bottom && offset.y + img.rows < small.rows)) {continue;}
    if (left + top + right + bottom > cfg_.max_border_touch) {continue;}

    // C 形胶带的外轮廓可能很薄，用凸包估算覆盖范围，并复用它计算最小外接矩形。
    std::vector<cv::Point> hull;
    cv::convexHull(c, hull);
    const double hull_area = cv::contourArea(hull);
    if (hull_area < min_area) {continue;}
    const auto rect = cv::minAreaRect(hull);
    const double rw = rect.size.width, rh = rect.size.height;
    if (rw < 2 || rh < 2) {continue;}
    const double ratio = std::max(rw, rh) / std::min(rw, rh);
    if (ratio < cfg_.min_rect_ratio_lo || ratio > cfg_.min_rect_ratio_hi) {continue;}
    if (hull_area / (rw * rh) < cfg_.min_fill_ratio) {continue;}

    // 排进拟合预算后才准备原始紫色轮廓。形态学连通出来的边不能作为测量值。
    cv::Mat raw_mask = cv::Mat::zeros(bb.size(), CV_8U);
    cv::fillPoly(raw_mask, std::vector<std::vector<cv::Point>>{c}, cv::Scalar(255),
      cv::LINE_8, 0, -bb.tl());
    cv::bitwise_and(raw_mask, geometry_purple(bb), raw_mask);
    QuadEvidence quad_evidence;
    cv::findContours(raw_mask, quad_evidence.contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
    for (auto & raw : quad_evidence.contours) {
      for (auto & point : raw) {
        point += bb.tl();
        (clippedPoint(point) ? quad_evidence.clipped : quad_evidence.pts).push_back(point);
      }
    }
    if (quad_evidence.pts.size() < 4) {continue;}
    ++tried;
    // 缺边由该候选自身的凸包建立先验，历史只参与窗口和跳变判断。
    const auto fit_result = fitQuad(quad_evidence, cfg_);
    if (fit_result.quad.empty()) {
      if (!reasons.empty()) {reasons += "; ";}
      reasons += fit_result.reason;
      continue;
    }
    std::vector<cv::Point2f> q = fit_result.quad;
    for (auto & p : q) {
      p += offset;
    }
    std::string why;
    if (!checkQuad(q, img.size(), cfg_, why)) {
      if (!reasons.empty()) {reasons += "; ";}
      reasons += "候选被合理性检查拒绝: " + why;
      continue;
    }
        // 加候选来源或评分项：新候选要接进 cands 并走同一套排序与准入，新评分项要补 CandidateScore 字段、w_* 权重与门限。
        // ---- 多特征评分 (在这一层, 而不是"谁面积大选谁") ----
    // 首个真正进入评分的候选才需要探测图；无候选或拟合全部失败时省去整图膨胀。
    // 轻度膨胀补偿胶带厚度与拟合外缘的偏差，同一搜索区域内的后续候选共用此图。
    if (purple_probe.empty()) {
      const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, {3, 3});
      cv::dilate(purple_raw, purple_probe, kernel, cv::Point(-1, -1), 2);
    }
    CandidateScore score;
    scoreEdges(purple_probe, fit_result.quad, cfg_, score);
    // 内部颜色只在内沿地面四边形里计：外沿四边形还含围边立面，远/低视角时围边占去大半。
    // 只有进入内沿拟合的候选才需要阴影内色支持；无候选时省去整图扫描，后续候选共用。
    if (geometry_interior.empty()) {
      geometry_interior = full_frame ? evidence.fullFloor(cfg_) :
        shadowGeometryMask(lab, interior_mask, HueSector::interior(cfg_));
    }
    InnerQuad inner = fitInnerQuad(
      geometry_interior, fit_result.quad, cfg_, lab, geometry_purple);
    // 缺紫色的一侧可能误跟到了相邻墙面。只在远端和另一条内侧线都测到时，用地面色差重新拟合。
    if (inner.measured_edges == 2 && inner.measured[0] &&
      fit_result.edge_state[2] == EdgeState::MEASURED) {
      const int side = inner.measured[1] ? 3 : 1;
      const int opposite = side == 1 ? 3 : 1;
      if (score.edge_support[side] < 0.85 && score.edge_support[0] > 0.60 &&
        score.edge_support[2] > 0.60 && score.edge_support[opposite] > 0.60) {
        auto recovered = fitInnerQuad(geometry_interior, fit_result.quad, cfg_, lab, geometry_purple, side);
        if (recovered.measured_edges == 3) {inner = std::move(recovered);}
      }
    }
    if (inner.measured_edges == 0) {
      if (!reasons.empty()) {reasons += "; ";}
      reasons += "没有可测的内沿";
      continue;
    }
    score.red_inside = redInsideGrid(interior_mask, geometry_purple, inner.quad, cfg_, score.cells_red, lab);
    score.red_outside = redOutsideRing(interior_mask, fit_result.quad, cfg_);
    score.crosses_interior = crossesInterior(interior_mask, purple_probe, fit_result.quad, cfg_);
    score.geometry = geometryScore(fit_result.quad, img.size(), cfg_);
    if (tracking) {
      const double jump = quadJumpRatio(fit_result.quad, local_prediction);
      score.temporal = 1.0 - std::min(1.0, jump / std::max(1e-6, cfg_.max_jump_frac));
    } else {
      score.temporal = 0.5;         // 没有历史: 给中性分, 不奖励也不惩罚
    }
    finalizeScore(score, cfg_);
    // 通过硬门槛的候选始终优先；同为通过或同为拒绝时才比较总分，拒绝者可留下供诊断。
    auto rejection = rejectCandidate(score, fit_result.measured_edges, cfg_, tracking);
    const bool accepted = rejection.empty();
    if ((accepted && !best_accepted) || (accepted == best_accepted && score.total > best_total)) {
      best_accepted = accepted;
      best_total = score.total;
      search_result.rejection = std::move(rejection);
      search_result.quad = std::move(q);
      search_result.inner = std::move(inner.quad);
      for (auto & p : search_result.inner) {p += offset;}
      search_result.inner_measured = inner.measured_edges;
      search_result.score = score;
      search_result.measured = fit_result.measured_edges;
      for (int k = 0; k < 4; ++k) {
        search_result.edges[k] = fit_result.edge_state[k];
      }
      search_result.quality = fit_result.measured_edges == 4 ? "good" : "degraded";
    }
  }
  if (tried == 0) {
    search_result.reason = "没有通过过滤的紫色候选";
    // 无候选时区分没有场地和紫框太近、同时贴多条画面边缘。
    if (cv::countNonZero(mask) > 0.02 * img_area) {
      const cv::Rect bounds = cv::boundingRect(mask);
      const int touch = (bounds.x <= kBorderPx) + (bounds.y <= kBorderPx) +
        (bounds.x + bounds.width >= img.cols - kBorderPx) +
        (bounds.y + bounds.height >= img.rows - kBorderPx);
      if (touch >= 3) {
        search_result.reason = "紫框贴满画面边缘, 场地可能溢出画面 (此状态不做定位)";
        search_result.quality = "overflow";
      }
    }
    return search_result;
  }
  if (search_result.quad.empty()) {search_result.reason = reasons.empty() ? "拟合失败" : reasons;}
  return search_result;

}

FieldLocator::SearchResult FieldLocator::findCandidate(
  FrameEvidence & evidence, bool force_full) const
{
  const auto & small = evidence.small;
  const auto & predicted = evidence.predicted;

  auto window = [&](const std::vector<cv::Point2f> & ref, double scale) {
      float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
      for (const auto & p : ref) {
        x0 = std::min(x0, p.x); y0 = std::min(y0, p.y);
        x1 = std::max(x1, p.x); y1 = std::max(y1, p.y);
      }
      const float ex = (scale - 1.f) * 0.5f * (x1 - x0), ey = (scale - 1.f) * 0.5f * (y1 - y0);
      // 预测可能整体移出画面；两端都裁到图内，避免倒置端点被 Rect 重排成越界正面积。
      // 无交集时用整帧测量，有交集时按原比例外扩。
      return cv::Rect(cv::Point(std::clamp(int(x0 - ex), 0, small.cols),
                               std::clamp(int(y0 - ey), 0, small.rows)),
                      cv::Point(std::clamp(int(x1 + ex), 0, small.cols),
                                std::clamp(int(y1 + ey), 0, small.rows)));
    };

  // 跟踪窗口内没有合格测量时，扩大到整帧重测，避免把裁剪边缘当成场地边界。
  if (evidence.tracking && !force_full) {
    const cv::Rect win = window(predicted, cfg_.track_window_scale);
    if (win.width > 8 && win.height > 8 && win != cv::Rect(0, 0, small.cols, small.rows)) {
      auto roi = searchRegion(evidence, small(win), cv::Point2f(float(win.x), float(win.y)));
      if (!roi.quad.empty() && roi.rejection.empty()) {return roi;}
    }
  }
  return searchRegion(evidence, small, cv::Point2f(0, 0));
}

// 帧准备、状态更新与诊断输出分别处理；update() 保留整帧调用顺序。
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
  if (evidence.full_purple_count > 0) {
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
    if (!res.corners.empty()) {res.candidate_corners = std::move(res.corners);}
    res.corners.clear();
    res.outline.clear();
    res.bev.release();
    res.homography.release();
    res.homography_inv.release();
    res.quad_area = 0.0;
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
    res.split_suspect = false;
    if (whole) {
      res.split_top_x = ends_in_bev[0].x;
      res.split_bottom_x = ends_in_bev[1].x;
      res.split_x = res.split_measured = (res.split_top_x + res.split_bottom_x) * 0.5;
    } else {
      res.state = "LOCATE";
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

void FieldLocator::updateTracking(
  FrameEvidence & evidence, const SearchResult & candidate, FieldResult & res)
{
  const auto & quad = candidate.quad;
  const auto & score = candidate.score;
  res.score = score;
  res.measured_edges = candidate.measured;
  std::copy(std::begin(candidate.edges), std::end(candidate.edges), res.edge_state);
  if (quad.empty()) {
    // 丢帧中断跳变确认；到达丢失期限后才清除用于下次搜索的历史。
    pending_.clear();
    pending_hits_ = 0;
    if (++lost_ >= cfg_.lost_frames_to_search) {clearTrackingHistory();}
    buildOutput(evidence, candidate, res, false, candidate.quality,
      candidate.reason.empty() ? "未检测到紫框" : "");
    return;
  }

  if (evidence.tracking) {res.jump_ratio = quadJumpRatio(quad, evidence.predicted);}
  const std::string fail = frameCutsGroundEdge(evidence, quad) ?
    "地面被画面边缘裁断，缺少完整分区的几何证据" : candidate.rejection;
  if (fail.empty() && evidence.tracking && res.jump_ratio > cfg_.max_jump_frac) {
    // 大跳变需要连续确认。原位置已缺少紫框且新候选证据充足时可以提前切换。
    CandidateScore current;
    scoreEdges(evidence.fullPurple(cfg_), corners_, cfg_, current);
    const bool new_is_clean = score.purple >= cfg_.fast_switch_purple &&
      score.red_inside >= cfg_.fast_switch_red_inside &&
      score.red_outside <= cfg_.fast_switch_red_outside;
    const bool matches_pending = !pending_.empty() &&
      quadJumpRatio(quad, pending_) < cfg_.jump_accept_frac;
    pending_ = quad;
    pending_hits_ = matches_pending ? pending_hits_ + 1 : 1;
    const int required_confirm = std::max(2, cfg_.switch_confirm_frames);
    if (current.purple < cfg_.purple_lost_threshold && new_is_clean) {
      pending_hits_ = std::max(pending_hits_, required_confirm);
    }
    if (pending_hits_ < required_confirm) {
      buildOutput(evidence, candidate, res, false, "hold", "候选与预测差太多, 等待连续确认");
      return;
    }

    // 新位置不沿用旧速度。
    previous_corners_.clear();
    corners_ = quad;
    lost_ = hold_frames_ = 0;
    hits_ = std::max(hits_, cfg_.locate_hits_needed);
    state_ = "TRACK";
    pending_.clear();
    pending_hits_ = 0;
    res.switched = true;
    buildOutput(evidence, candidate, res, true, candidate.quality, "大跳变已连续确认, 切换到新位置");
    return;
  }

  pending_.clear();
  pending_hits_ = 0;
  if (!fail.empty()) {
    res.candidate_corners = quad;
    res.hold_reason = fail;
    // 紫框太近会同时贴住多条画面边缘，单独保留该诊断。
    const cv::Mat & purple = evidence.fullPurple(cfg_);
    const auto size = evidence.small.size();
    if (evidence.full_purple_count > 0.02 * size.width * size.height) {
      const cv::Rect bounds = cv::boundingRect(purple);
      const int touch = (bounds.x <= kBorderPx) + (bounds.y <= kBorderPx) +
        (bounds.x + bounds.width >= size.width - kBorderPx) +
        (bounds.y + bounds.height >= size.height - kBorderPx);
      if (touch >= 3) {
        buildOutput(evidence, candidate, res, false, "overflow",
          "紫框贴满画面边缘, 场地可能溢出画面 (此状态不做定位)");
        return;
      }
    }
    // 当前紫框证据极弱时立即清除历史；其它拒绝帧使用独立的保持预算。
    if (corners_.empty()) {
      buildOutput(evidence, candidate, res, false, "none", fail);
    } else if (score.purple < cfg_.purple_lost_threshold) {
      clearTrackingHistory();
      buildOutput(evidence, candidate, res, false, "none", fail + " (当前几何已无紫框证据, 回到 SEARCH)");
    } else if (++hold_frames_ > cfg_.max_hold_frames) {
      clearTrackingHistory();
      buildOutput(evidence, candidate, res, false, "none", fail + " 且保持超时, 回到 SEARCH");
    } else {
      buildOutput(evidence, candidate, res, false, "hold", fail + " (保持已接受几何)");
    }
    return;
  }

  // 本帧内沿直接交付，跟踪仅保存下帧预测需要的外沿。
  previous_corners_ = quad;
  previous_corners_.swap(corners_);
  lost_ = hold_frames_ = 0;
  state_ = ++hits_ >= cfg_.locate_hits_needed ? "TRACK" : "LOCATE";
  buildOutput(evidence, candidate, res, true, candidate.quality);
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
  updateTracking(evidence, candidate, res);
  recognizeRegions(evidence, res);
  if (!res.bev.empty()) {res.red_ratio = redRatioInBev(res.bev, cfg_);}
  const double total_ms = (cv::getTickCount() - t0) * 1000.0 / cv::getTickFrequency();
  res.ms_split += total_ms - res.ms_total;
  res.ms_color = evidence.ms_color;
  res.ms_total = total_ms;
  return res;
}

// 上一帧运动趋势预测: last + gain*(last - prev)
std::vector<cv::Point2f> FieldLocator::predictQuad() const
{
  if (previous_corners_.empty()) {return corners_;}
  const float g = static_cast<float>(cfg_.pred_velocity_gain);
  std::vector<cv::Point2f> pred(4);
  for (int i = 0; i < 4; ++i) {
    pred[i] = corners_[i] + (corners_[i] - previous_corners_[i]) * g;
  }
  return pred;
}


// 调试图在 debug.cpp。紫框和内部颜色分割在 color.cpp。
