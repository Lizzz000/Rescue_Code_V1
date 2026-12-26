// 按外轮廓分边并拟合实际围边。
// 近端裁切和透视方向检查在地面投影之前完成。
#include "field/opencv/line_fit.hpp"
#include "field/quad_order.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace vision_field::detail {

// 透视先验由凸包简化得到，不强行约束直角，以保留斜视场地的形状。
std::vector<cv::Point2f> priorQuad(const std::vector<cv::Point2f> & pts)
{
  std::vector<cv::Point> pts_i;
  pts_i.reserve(pts.size());
  for (const auto & p : pts) {
    pts_i.emplace_back(cvRound(p.x), cvRound(p.y));
  }
  std::vector<cv::Point> hull;
  cv::convexHull(pts_i, hull);
  const double peri = cv::arcLength(hull, true);
  std::vector<cv::Point> approx;
  cv::approxPolyDP(hull, approx, 0.02 * peri, true);
  std::vector<cv::Point2f> quad;
  if (approx.size() == 4) {
    for (const auto & p : approx) {
      quad.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y));
    }
  } else {
    // 逐次删除面积贡献最小的凸包顶点；最小外接矩形会破坏斜视下的短斜边。
    while (hull.size() > 4) {
      size_t remove = 0;
      double smallest = 1e30;
      for (size_t i = 0; i < hull.size(); ++i) {
        const cv::Point2d a = hull[(i + hull.size() - 1) % hull.size()];
        const cv::Point2d b = hull[i];
        const cv::Point2d c = hull[(i + 1) % hull.size()];
        const double loss = std::abs((b - a).cross(c - a));
        if (loss < smallest) {smallest = loss; remove = i;}
      }
      hull.erase(hull.begin() + remove);
    }
    if (hull.size() != 4) {
      cv::Point2f box[4];
      cv::minAreaRect(pts_i).points(box);
      quad.assign(box, box + 4);
    } else {
      for (const auto & p : hull) {quad.emplace_back(float(p.x), float(p.y));}
    }
  }
  return orderCorners(quad);
}

// 从本帧轮廓分边取最外侧点，再对鲁棒直线求交。
// 把紫色像素分配到四条边, 并只保留每条边的"最外侧"点。
//
// 为什么不用"按位置比例分组" (上 35%/下 35%/左 30%/右 30%):
//   1) 强透视下比例位置和实际边的对应会错, 角点附近的点会串边;
//   2) 紫框有厚度, 内边界点会把直线往场地里面拉 (实测污染 15-25px);
//   3) 内部/旁边的其它紫色物体会被误分组进来。
//
// 做法: 以先验四边形为准, 每条边用 (沿边参数 t, 有符号外法向距离 d) 描述,
// 丢掉 d 超出 [-0.05L, +edge_band_frac*L] 的点, 沿边分 edge_bins 个箱子,
// 每箱只留 d 最大的点 (即胶带外边缘), 再用这些点做鲁棒直线拟合。
std::vector<std::vector<cv::Point2f>> edgePoints(
  const std::vector<cv::Point2f> & pts,
  const std::vector<cv::Point2f> & prior,
  const FieldConfig & cfg, int only_edge = -1)
{
  const int edges[4][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}};
  cv::Point2f center(0, 0);
  for (const auto & p : prior) {
    center += p;
  }
  center *= 1.0f / static_cast<float>(prior.size());
  const int nbins = std::max(4, cfg.edge_bins);
  std::vector<std::vector<cv::Point2f>> out(4);
  for (int i = 0; i < 4; ++i) {
    if (only_edge >= 0 && i != only_edge) {continue;}
    const cv::Point2f a = prior[edges[i][0]], b = prior[edges[i][1]];
    const cv::Point2f ab = b - a;
    const double L = cv::norm(ab);
    if (L < 4) {continue;}
    const cv::Point2f u = ab * static_cast<float>(1.0 / L);
    cv::Point2f n(-u.y, u.x);
    const cv::Point2f mid((a.x + b.x) * 0.5f, (a.y + b.y) * 0.5f);
    if ((mid - center).dot(n) < 0) {n = -n;}            // n 指向场地外侧
    std::vector<double> best_d(nbins, -1e18);
    std::vector<cv::Point2f> best_p(nbins);
    std::vector<char> has(nbins, 0);
    for (const auto & p : pts) {
      const cv::Point2f v = p - a;
      const double t = v.dot(u) / L;
      const double d = v.dot(n);
      if (t < cfg.corner_exclude_frac || t > 1.0 - cfg.corner_exclude_frac) {continue;}
      if (d < -0.05 * L || d > cfg.edge_band_frac * L) {continue;}
      int bi = int(std::min(std::max(t, 0.0), 1.0) * (nbins - 1));
      if (!has[bi] || d > best_d[bi]) {has[bi] = 1; best_d[bi] = d; best_p[bi] = p;}
    }
    for (int k = 0; k < nbins; ++k) {
      if (has[k]) {
        out[i].push_back(best_p[k]);
      }
    }
  }
  return out;
}

// 近边大断口时，用左右两端的实际近墙底缘跨过缺口。两端都要有独立内点。
bool fitBrokenNearEdge(
  const QuadEvidence & evidence, const std::vector<cv::Point2f> & prior, const FieldConfig & cfg,
  Line & line)
{
  FieldConfig dense = cfg;
  dense.corner_exclude_frac = std::min(0.015, cfg.corner_exclude_frac);
  dense.edge_bins = std::max(96, cfg.edge_bins);
  const auto samples = edgePoints(evidence.pts, prior, dense, 2);
  const auto & points = samples[2];
  Line candidate;
  int inliers = 0;
  if (!fitLineRobust(points, cfg, candidate, inliers) || inliers < cfg.min_side_inliers) {
    return false;
  }
  const auto edge = prior[3] - prior[2];
  const double length_sq = edge.dot(edge);
  if (length_sq < 16.0) {return false;}
  int ends[2]{};
  const double band = std::max(cfg.fit_outlier_px, kMinInlierBandPx);
  for (const auto & p : points) {
    if (pointLineDistance(candidate, p) > band) {continue;}
    const double along = (p - prior[2]).dot(edge) / length_sq;
    if (along < 0.25) {++ends[0];}
    if (along > 0.75) {++ends[1];}
  }
  const int support_per_end = std::max(3, (cfg.min_side_inliers + 3) / 4);
  if (ends[0] < support_per_end || ends[1] < support_per_end) {return false;}
  line = candidate;
  return true;
}

// 近端角点：近边实测的是近墙前立面底边（z=0），两侧实测的是侧墙顶外沿（z=h），外轮廓在近角处是六边形，
// 侧线与近边的交点总落在真实近角外侧。近边实测点在画内结束时，前立面底边的端点就是近角，取交点与端点中靠内者；
// 拟合带之外只沿与近边相连的地面侧轮廓找端点，避免用墙顶或孤立紫点补角。
// 近边支持延伸到画面边界时端点不是角点，保留直线的画外交点。
void trimNearCorners(
  const Line & near_line, const QuadEvidence & evidence, const FieldConfig & cfg,
  std::vector<cv::Point2f> & quad, bool near_rebuilt)
{
  const double band = std::max(cfg.fit_outlier_px, kMinInlierBandPx);
  const cv::Point2f u(static_cast<float>(near_line.b), static_cast<float>(-near_line.a));
  const cv::Point2f origin = quad[2];
  auto along = [&](const cv::Point2f & p) {return double((p - origin).dot(u));};
  double lo = 1e18, hi = -1e18;
  for (const auto & p : evidence.pts) {
    if (pointLineDistance(near_line, p) > band) {continue;}
    lo = std::min(lo, along(p)); hi = std::max(hi, along(p));
  }
  if (lo > hi) {return;}
  const double core_lo = lo, core_hi = hi;
  auto signed_distance = [&](const cv::Point2f & p) {
      return near_line.a * p.x + near_line.b * p.y + near_line.c;
    };
  const double ground_side = signed_distance((quad[0] + quad[1]) * 0.5f) < 0 ? 1.0 : -1.0;
  const double continuation_band = 4.0 * band;
  auto on_near_contour = [&](const cv::Point & p) {
      const double ground_distance = ground_side * signed_distance(p);
      return ground_distance >= -band && ground_distance <= continuation_band;
    };
  for (const auto & path : evidence.contours) {
    if (path.empty()) {continue;}
    // 从条带外开始绕一圈，跨轮廓起点的片段也能合并。
    const auto cut = std::find_if_not(path.begin(), path.end(), on_near_contour);
    const std::size_t first = std::size_t(cut - path.begin()) % path.size();
    double segment_lo = 1e18, segment_hi = -1e18;
    bool touches_lo = false, touches_hi = false;
    auto finish_segment = [&] {
        if (touches_lo) {lo = std::min(lo, segment_lo);}
        if (touches_hi) {hi = std::max(hi, segment_hi);}
        segment_lo = 1e18; segment_hi = -1e18;
        touches_lo = false; touches_hi = false;
      };
    for (std::size_t index = 0; index < path.size(); ++index) {
      const auto & p = path[(first + index) % path.size()];
      if (!on_near_contour(p)) {
        finish_segment();
        continue;
      }
      const double s = along(p);
      segment_lo = std::min(segment_lo, s);
      segment_hi = std::max(segment_hi, s);
      if (pointLineDistance(near_line, p) <= band) {
        touches_lo |= std::abs(s - core_lo) <= band;
        touches_hi |= std::abs(s - core_hi) <= band;
      }
    }
    finish_segment();
  }
  bool clipped_lo = false, clipped_hi = false;
  for (const auto & p : evidence.clipped) {
    if (pointLineDistance(near_line, p) > continuation_band) {continue;}
    const double s = along(p);
    if (s <= core_lo + band) {clipped_lo = true;}
    if (s >= core_hi - band) {clipped_hi = true;}
  }
  auto pointAt = [&](double s) {
    const double base = -near_line.c;   // 线上离原点最近点 = base·n
    const cv::Point2f foot(static_cast<float>(near_line.a * base), static_cast<float>(near_line.b * base));
    return foot + u * static_cast<float>(s - double((foot - origin).dot(u)));
  };
  // quad 为 top∩left、top∩right、bottom∩right、bottom∩left；后两个在近边上；按沿线坐标分别夹到实测端点以内。
  const double mid = 0.5 * (along(quad[2]) + along(quad[3]));
  for (int k : {2, 3}) {
    const double s = along(quad[k]);
    const bool low_end = s < mid;
    // 断口较大时凸包侧线也可能内收，直接用两端独立支持的底边端点。
    if (low_end && !clipped_lo && (near_rebuilt || s < lo)) {quad[k] = pointAt(lo);}
    if (!low_end && !clipped_hi && (near_rebuilt || s > hi)) {quad[k] = pointAt(hi);}
  }
}

// 拟合候选：分边先验取全部证据（含贴边点）的凸包简化，用来给像素分边，并在该边没测到时补线。
// 只用本帧证据，不借历史预测。
// 贴边点不参与直线拟合；某条边只有贴边点时整侧出画，几何不完整，不产生候选。
FitOut fitQuad(const QuadEvidence & evidence, const FieldConfig & cfg)
{
  FitOut out;
  std::vector<cv::Point2f> all = evidence.pts;
  all.insert(all.end(), evidence.clipped.begin(), evidence.clipped.end());
  if (evidence.pts.size() < 4) {out.reason = "四条边都没有足够像素"; return out;}
  auto prior = priorQuad(all);
  if (prior.size() != 4) {
    out.reason = "外沿凸包不足四点";
    return out;
  }
  const int edges[4][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}};
  const char * names[4] = {"top", "right", "bottom", "left"};

  const std::vector<std::vector<cv::Point2f>> sides = edgePoints(evidence.pts, prior, cfg);
  const std::vector<std::vector<cv::Point2f>> clipped = edgePoints(evidence.clipped, prior, cfg);

  Line lines[4];
  bool near_rebuilt = false;
  for (int i = 0; i < 4; ++i) {
    Line l; int n = 0;
    const bool fitted = fitLineRobust(sides[i], cfg, l, n) && n >= cfg.min_side_inliers;
    const bool recovered_near = i == 2 && !fitted &&
      fitBrokenNearEdge(evidence, prior, cfg, l);
    if (recovered_near) {near_rebuilt = true;}
    if (!fitted && !recovered_near) {
      if (static_cast<int>(clipped[i].size()) >= cfg.min_side_points) {
        out.reason = std::string(names[i]) + " 边整侧出画, 几何不完整";
        return out;
      }
      // 当前帧只从凸包获得这条边的先验。
      lines[i] = lineThrough(prior[edges[i][0]], prior[edges[i][1]]);
      out.edge_state[i] = EdgeState::PREDICTED;
    } else {
      lines[i] = l;
      out.edge_state[i] = EdgeState::MEASURED;
      ++out.measured_edges;
    }
  }
  if (out.measured_edges == 0) {
        // 四条边都没测到: 不产生几何, 交给上层用预测保持
    for (int i = 0; i < 4; ++i) {
      out.edge_state[i] = EdgeState::LOST;
    }
    out.reason = "四条边都没有足够像素";
    return out;
  }
  bool ok = true;
  const cv::Point2f p1 = intersectLines(lines[0], lines[3], ok);     // top ∩ left
  if (!ok) {out.reason = "对边近似平行, 交点退化"; return out;}
  const cv::Point2f p2 = intersectLines(lines[0], lines[1], ok);
  if (!ok) {out.reason = "对边近似平行, 交点退化"; return out;}
  const cv::Point2f p3 = intersectLines(lines[2], lines[1], ok);
  if (!ok) {out.reason = "对边近似平行, 交点退化"; return out;}
  const cv::Point2f p4 = intersectLines(lines[2], lines[3], ok);
  if (!ok) {out.reason = "对边近似平行, 交点退化"; return out;}

  std::vector<cv::Point2f> corners{p1, p2, p3, p4};
  if (out.edge_state[2] == EdgeState::MEASURED) {
    trimNearCorners(lines[2], evidence, cfg, corners, near_rebuilt);
  }
  if (!isConvexQuad(corners)) {
    out.reason = "拟合角点交叉或退化";
    return out;
  }
  std::vector<cv::Point2f> quad = orderCorners(corners);
  reorderEdges(corners, quad, out.edge_state);
  // 画外角点可以越出凸包。实测边明显内缩时，不能把用于分边的粗框当作拟合结果。
  const double tol = cfg.prior_corner_tol_frac * std::max(dist(prior[0], prior[2]), 1.0);
  for (const auto & corner : quad) {
    if (cv::pointPolygonTest(prior, corner, false) <= 0) {continue;}
    if (std::none_of(prior.begin(), prior.end(), [&](const auto & p) {return dist(corner, p) <= tol;})) {
      out.reason = "实测角点与轮廓不一致";
      return out;
    }
  }
  out.quad = std::move(quad);
  return out;
}

bool checkQuad(
  const std::vector<cv::Point2f> & q, const cv::Size & sz, const FieldConfig & cfg,
  std::string & why)
{
  // sz 是当前搜索区域尺寸；面积占比随全图/ROI 改变，边长下限则始终是处理图像素。
  const double area = polyArea(q);
  if (area < cfg.quad_min_area_frac * sz.width * sz.height) {why = "面积过小"; return false;}
  if (!isConvexQuad(q)) {why = "非凸/自交"; return false;}
  const double top = dist(q[0], q[1]), bottom = dist(q[3], q[2]);
  const double left = dist(q[0], q[3]), right = dist(q[1], q[2]);
  if (std::min(top, bottom) < 8 || std::min(left, right) < 5) {why = "边长退化"; return false;}
  // 与内沿地面近锚使用同一约定：上边在远端，下边在近端；地面不能向近端显著收窄。
  // 紫盒叠红盒也能形成很强的颜色包围，但其立面/顶面轮廓会出现相反的透视方向。
  // 允许两倍现有拟合内点带宽的差值，避免等宽或近似正视的边被像素误差拒绝。
  const double perspective_tolerance = 2.0 * std::max(cfg.fit_outlier_px, kMinInlierBandPx);
  if (top > bottom + perspective_tolerance) {why = "近边短于远边, 地面透视方向不符"; return false;}
  const double r1 = std::max(top, bottom) / std::max(std::min(top, bottom), 1e-6);
  const double r2 = std::max(left, right) / std::max(std::min(left, right), 1e-6);
  if (r1 < cfg.quad_side_ratio_lo || r1 > cfg.quad_side_ratio_hi) {why = "上下边长度比异常"; return false;}
  if (r2 < cfg.quad_side_ratio_lo || r2 > cfg.quad_side_ratio_hi) {why = "左右边长度比异常"; return false;}
  if (cfg.use_aspect_check) {
    // 这里直接比较图像中的平均边长比与米制宽高比，不消除透视，强斜视通常不启用此项。
    const double est = 0.5 * (top + bottom) / std::max(0.5 * (left + right), 1e-6);
    const double want = cfg.field_w_m / cfg.field_h_m;
    if (std::abs(est - want) / want > cfg.quad_max_aspect_err) {why = "长宽比偏差大"; return false;}
  }
  return true;
}

// 阶段: 透视与鸟瞰 —— BEV 对应内沿四边形（内部地面）：米制内部尺寸 (field - 2·wall_thickness) 乘 px/m 定默认大小；
// 显式宽、高可分别覆盖。经 validateFieldConfig 的配置保证有效尺寸在 16..4096；这里再取 16 下限，只为兜底直接调用未校验配置的场合。
cv::Size bevSize(const FieldConfig & cfg)
{
  const double inner_w = cfg.field_w_m - 2.0 * cfg.wall_thickness_m;
  const double inner_h = cfg.field_h_m - 2.0 * cfg.wall_thickness_m;
  const int w = cfg.bev_width > 0 ? cfg.bev_width : static_cast<int>(std::lround(inner_w * cfg.bev_px_per_m));
  const int h = cfg.bev_height > 0 ? cfg.bev_height : static_cast<int>(std::lround(inner_h * cfg.bev_px_per_m));
  return {std::max(16, w), std::max(16, h)};
}

double groundOutsideImage(
  const std::vector<cv::Point2f> & ground, cv::Size image_size, cv::Size bev_size,
  const cv::Mat & image_to_bev)
{
  const float right = image_size.width - 1.f, bottom = image_size.height - 1.f;
  const auto in_frame = [&](const cv::Point2f & p) {
      return p.x >= 0 && p.x <= right && p.y >= 0 && p.y <= bottom;
    };
  if (std::all_of(ground.begin(), ground.end(), in_frame)) {return 0.0;}

  const std::vector<cv::Point2f> frame{{0, 0}, {right, 0}, {right, bottom}, {0, bottom}};
  std::vector<cv::Point2f> visible;
  if (cv::intersectConvexConvex(ground, frame, visible) <= 0 || visible.size() < 3) {return 1.0;}
  cv::perspectiveTransform(visible, visible, image_to_bev);
  const double full_area = double(bev_size.width - 1) * (bev_size.height - 1);
  const double ratio = cv::contourArea(visible) / full_area;
  return std::isfinite(ratio) ? 1.0 - std::clamp(ratio, 0.0, 1.0) : 1.0;
}

}  // namespace vision_field::detail
