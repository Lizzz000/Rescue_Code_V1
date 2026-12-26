// 在跟踪窗口或全图搜索紫框，按同一帧内沿和颜色证据评分。
// 只交付候选与拒绝原因，跟踪器负责决定是否提交。
#include "field/field_evidence.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

using namespace vision_field::detail;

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
    if (full_frame) {
      purple_probe = evidence.fullPurpleProbe(cfg_);
    } else if (purple_probe.empty()) {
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
    score.interior_inside = redInsideGrid(interior_mask, geometry_purple, inner.quad, cfg_, score.cells_red, lab);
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
      const auto clip = [](double value, int limit) {
          return static_cast<int>(std::clamp(value, 0.0, static_cast<double>(limit)));
        };
      return cv::Rect(cv::Point(clip(x0 - ex, small.cols), clip(y0 - ey, small.rows)),
                      cv::Point(clip(x1 + ex, small.cols), clip(y1 + ey, small.rows)));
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
