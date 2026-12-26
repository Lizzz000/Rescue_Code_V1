// 根据地面颜色跃迁拟合三条内沿。
// 近端使用墙厚锚点，鸟瞰残差按边法向换算。
#include "field/opencv/line_fit.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace vision_field::detail {

namespace {
// 内沿扫描：连续多少个内部像素才算过渡（滤掉单像素混色）。
constexpr int kInteriorRunPx = 2;
// 候选范围内沿一条边向内扫描：每个独立行/列取第一个连续内部像素。
// along=true 时按列扫描（上/下边），from_end=true 从底/右端开始。
std::vector<cv::Point2f> innerTransitions(
  const cv::Mat & mask, const cv::Rect & support,
  bool along, bool from_end, const std::vector<cv::Point2f> & quad, const cv::Rect & bounds)
{
  // 候选包含围边立面和近墙遮挡；采样槽分配到实际出现内部颜色过渡的行/列。
  // 否则低机位只露出一条地面时，大部分槽落在墙面，侧边会因点数不足退回先验。
  int start = along ? support.x : support.y;
  int end = start + (along ? support.width : support.height);
  if (along) {
    const auto low = std::min(quad[0].x, quad[1].x) - bounds.x;
    const auto high = std::max(quad[0].x, quad[1].x) - bounds.x;
    start = std::max(start, cvCeil(low));
    end = std::min(end, cvFloor(high) + 1);
  }
  const int extent = along ? mask.rows : mask.cols;
  const int support_start = along ? support.y : support.x;
  const int support_depth = along ? support.height : support.width;
  const int first_step = from_end ? extent - support_start - support_depth : support_start;
  std::vector<cv::Point2f> candidates;
  for (int pos = start; pos < end; ++pos) {
    int depth = support.y + support.height;
    if (!along) {
      const auto edgeX = [&](int far, int near) {
          const auto & a = quad[far];
          const auto & b = quad[near];
          const auto dy = b.y - a.y;
          if (std::abs(dy) < 1e-6) {return a.x;}
          const auto ratio = std::clamp((pos + bounds.y - a.y) / dy, 0.0f, 1.0f);
          return a.x + ratio * (b.x - a.x);
        };
      const float center = (edgeX(0, 3) + edgeX(1, 2)) * 0.5f - bounds.x;
      const float half = from_end ? extent - 1 - center : center;
      depth = cvCeil(std::clamp(half, 0.0f, float(extent)));
    }
    int run = 0;
    for (int step = first_step; step < depth; ++step) {
      const int inward = from_end ? (along ? mask.rows : mask.cols) - 1 - step : step;
      const bool hit = along ? mask.at<uchar>(inward, pos) != 0 : mask.at<uchar>(pos, inward) != 0;
      run = hit ? run + 1 : 0;
      if (run == kInteriorRunPx) {
        const int first = from_end ? inward + kInteriorRunPx - 1 : inward - kInteriorRunPx + 1;
        candidates.emplace_back(along ? cv::Point2f(float(pos), float(first)) : cv::Point2f(float(first), float(pos)));
        break;
      }
    }
  }
  return candidates;
}

std::vector<cv::Point2f> sampleTransitions(const std::vector<cv::Point2f> & candidates, const FieldConfig & cfg)
{
  const int samples = std::max(4, cfg.edge_bins);
  std::vector<cv::Point2f> points;
  int previous = -1;
  for (int k = 0; k < samples && !candidates.empty(); ++k) {
    const double t = cfg.corner_exclude_frac + (1.0 - 2.0 * cfg.corner_exclude_frac) * (k + 0.5) / samples;
    const int index = static_cast<int>(t * candidates.size());
    if (index == previous) {continue;}
    previous = index;  // 窄可见区的一行只算一次，不能靠重复采样满足实测内点门槛。
    points.push_back(candidates[index]);
  }
  return points;
}

bool fitAnchoredSide(const std::vector<cv::Point2f> & points, const cv::Point2f & anchor,
  const FieldConfig & cfg, Line & line, double edge_scale)
{
  if (int(points.size()) < cfg.min_side_points) {return false;}
  std::vector<cv::Point2f> best;
  for (const auto & point : points) {
    if (dist(anchor, point) < 1.0) {continue;}
    const auto candidate = lineThrough(anchor, point);
    std::vector<cv::Point2f> inliers;
    for (const auto & p : points) {
      if (pointLineDistance(candidate, p) <= cfg.fit_outlier_px * edge_scale) {inliers.push_back(p);}
    }
    if (inliers.size() > best.size()) {best = std::move(inliers);}
  }
  if (int(best.size()) < cfg.min_side_inliers) {return false;}
  cv::Matx22d covariance = cv::Matx22d::zeros();
  for (const auto & p : best) {
    const cv::Vec2d d(p.x - anchor.x, p.y - anchor.y);
    covariance += d * d.t();
  }
  cv::Mat values, vectors;
  cv::eigen(cv::Mat(covariance), values, vectors);
  const double a = vectors.at<double>(1, 0), b = vectors.at<double>(1, 1);
  line = normalizeLine(a, b, -a * anchor.x - b * anchor.y);
  int inliers = 0;
  for (const auto & p : points) {
    if (pointLineDistance(line, p) <= std::max(cfg.fit_outlier_px, kMinInlierBandPx) * edge_scale) {++inliers;}
  }
  return inliers >= cfg.min_side_inliers;
}
}  // namespace

InnerQuad fitInnerQuad(
  const cv::Mat & interior, const std::vector<cv::Point2f> & outer, const FieldConfig & cfg,
  const cv::Mat & lab, const cv::Mat & purple, int missing_purple_side)
{
  // 扫描用外沿鸟瞰（外沿四边形到米制外沿矩形的单应，像素密度与输出 BEV 相同）；只是图像的射影重参数化，
  // 直线仍是直线。外沿近边是近墙前立面底边（z=0），其余外沿边在墙顶（z=h），因此只借用近边。
  if (interior.empty() || !isConvexQuad(outer)) {return {};}
  const cv::Size inner = bevSize(cfg);
  const double sx = inner.width / (cfg.field_w_m - 2.0 * cfg.wall_thickness_m);
  const double sy = inner.height / (cfg.field_h_m - 2.0 * cfg.wall_thickness_m);
  const cv::Size size(static_cast<int>(std::lround(cfg.field_w_m * sx)),
    static_cast<int>(std::lround(cfg.field_h_m * sy)));
  const float w = size.width - 1.f, h = size.height - 1.f;
  const std::vector<cv::Point2f> rect{{0, 0}, {w, 0}, {w, h}, {0, h}};
  const cv::Mat forward = cv::getPerspectiveTransform(outer, rect);
  cv::Mat inverse;
  if (!cv::invert(forward, inverse) || !cv::checkRange(inverse)) {return {};}
  // 在处理图上保留独立像素证据，避免外框连着背景时，固定大小的鸟瞰把可见地面压成不足几行。
  auto scan_quad = outer;
  if (missing_purple_side == 1 || missing_purple_side == 3) {
    // 凸包的猜测边可能切进地面。仅在该侧放宽取证范围，仍要求真实的颜色终点。
    const int top = missing_purple_side == 1 ? 1 : 0;
    const int bottom = missing_purple_side == 1 ? 2 : 3;
    const float margin = static_cast<float>(cfg.expand_frac);
    scan_quad[top] += (outer[top] - outer[1 - top]) * margin;
    scan_quad[bottom] += (outer[bottom] - outer[5 - bottom]) * margin;
  }
  const cv::Rect bounds = cv::boundingRect(scan_quad) & cv::Rect(0, 0, interior.cols, interior.rows);
  if (bounds.empty()) {return {};}
  cv::Mat mask = cv::Mat::zeros(bounds.size(), CV_8U);
  std::vector<cv::Point> polygon;
  for (const auto & p : scan_quad) {polygon.emplace_back(cvRound(p.x) - bounds.x, cvRound(p.y) - bounds.y);}
  cv::fillConvexPoly(mask, polygon, cv::Scalar(255));
  cv::bitwise_and(mask, interior(bounds), mask);
  // 三条内沿使用同一张掩膜，非零支持范围只需扫描一次。
  const cv::Rect support = cv::boundingRect(mask);
  const double purple_hue = (cfg.purple_hue_lo_deg + cfg.purple_hue_hi_deg) * CV_PI / 360;
  const double inner_hue = (cfg.use_blue_interior ? cfg.blue_hue_lo_deg + cfg.blue_hue_hi_deg :
    cfg.red_hue_lo_deg + cfg.red_hue_hi_deg) * CV_PI / 360;
  const cv::Point2d contrast(std::cos(inner_hue) - std::cos(purple_hue),
    std::sin(inner_hue) - std::sin(purple_hue));
  const cv::Rect2f frame(0.f, 0.f, float(interior.cols), float(interior.rows));
  const bool observed_near = frame.contains(outer[2]) && frame.contains(outer[3]);
  const int radius = cfg.edge_probe_radius + cfg.interior_open_ksize;
  auto has_wall = [&](const cv::Point2f & p, int outward) {
      const int y = cvRound(p.y), center = cvRound(p.x);
      if (y < 0 || y >= purple.rows) {return false;}
      for (int step = 1; step <= radius; ++step) {
        const int x = center + outward * step;
        if (x >= 0 && x < purple.cols && purple.at<uchar>(y, x)) {return true;}
      }
      return false;
    };
  const auto transitions = [&](bool along, bool from_end) {
      auto points = innerTransitions(mask, support, along, from_end, scan_quad, bounds);
      const bool clipped_side = !along && !observed_near && !purple.empty();
      // 侧边可见行数较少，保留逐行证据，避免 JPEG 色度相位与固定采样间隔重合。
      // 近角出画时仍须先筛选紫墙支持的行，再均匀抽样。
      if (along) {points = sampleTransitions(points, cfg);}
      for (auto & p : points) {p += cv::Point2f(float(bounds.x), float(bounds.y));}
      if (!lab.empty()) {
        // 严格颜色判据负责确认内部身份；几何位置取附近的材质色度跃迁，
        // 不把混色、JPEG或开运算导致的阈值内缩当作物理边界。
        const cv::Point direction = along ? cv::Point(0, 1) : cv::Point(from_end ? -1 : 1, 0);
        for (auto & p : points) {
          const cv::Point seed(cvRound(p.x), cvRound(p.y));
          double best = 0;
          for (int step = -radius; step <= 1; ++step) {
            const auto b = seed + direction * step, a = b - direction;
            if (a.x < 0 || a.y < 0 || a.x >= lab.cols || a.y >= lab.rows ||
              b.x < 0 || b.y < 0 || b.x >= lab.cols || b.y >= lab.rows) {continue;}
            const auto before = lab.at<cv::Vec3b>(a), after = lab.at<cv::Vec3b>(b);
            const double gradient = contrast.x * (int(after[1]) - before[1]) +
              contrast.y * (int(after[2]) - before[2]);
            if (gradient > best) {best = gradient; p = 0.5f * cv::Point2f(a + b);}
          }
        }
      }
      if (clipped_side) {
        // 近角在画外时，错误斜率会放大到近边。先挑出逐行确有相邻紫墙的点，
        // 再均匀分槽；先抽样会把多数槽浪费在物块的外沿，只留下几行真边。
        std::vector<cv::Point2f> wall_points;
        for (const auto & p : points) {
          if (has_wall(p, from_end ? 1 : -1)) {wall_points.push_back(p);}
        }
        if (int(wall_points.size()) >= cfg.min_side_points ||
          (from_end ? 1 : 3) != missing_purple_side) {points = std::move(wall_points);}
        points = sampleTransitions(points, cfg);
      }
      if (!points.empty()) {cv::perspectiveTransform(points, points, forward);}
      return points;
    };
  const float tx = static_cast<float>(w * cfg.wall_thickness_m / cfg.field_w_m);
  const float ty = static_cast<float>(h * cfg.wall_thickness_m / cfg.field_h_m);
  // 远端与两侧内沿都在地面（远墙、侧墙内立面底边）；近端内沿被近墙挡住，不扫描。
  // 先验（没测到时）：外沿内缩围边厚度。
  struct Side {std::vector<cv::Point2f> scan; cv::Point2f a, b;};
  Side sides[3] = {
    {transitions(true, false), {tx, ty}, {w - tx, ty}},       // 远
    {transitions(false, true), {w - tx, ty}, {w - tx, h}},    // 右
    {transitions(false, false), {tx, ty}, {tx, h}}};          // 左
  InnerQuad out;
  Line lines[3];
  const double scale_x = 2.0 * w / (dist(outer[0], outer[1]) + dist(outer[2], outer[3]));
  const double scale_y = 2.0 * h / (dist(outer[0], outer[3]) + dist(outer[1], outer[2]));
  bool far_measured = false;
  int recovered_side = -1;
  for (int i = 0; i < 3; ++i) {
    // 远边的法向沿 Y，两条侧边的法向沿 X。
    const double edge_scale = i == 0 ? scale_y : scale_x;
    if (i > 0 && far_measured) {
      // 远内沿以上是远墙或凸起物块，不能把那里的内部颜色竖边当作地面侧内沿。
      auto & points = sides[i].scan;
      points.erase(std::remove_if(points.begin(), points.end(), [&](const cv::Point2f & p) {
        return (lines[0].a * p.x + lines[0].b * p.y + lines[0].c) * lines[0].b < 0;
      }), points.end());
    }
    Line line; int inliers = 0;
    const bool recover_side = i > 0 && (i == 1 ? 1 : 3) == missing_purple_side;
    const bool anchored = i > 0 && observed_near && !lab.empty() && !recover_side &&
      fitAnchoredSide(sides[i].scan, {i == 1 ? w - tx : tx, h}, cfg, line, edge_scale);
    bool measured = anchored ||
      (fitLineRobust(sides[i].scan, cfg, line, inliers, edge_scale) && inliers >= cfg.min_side_inliers);
    if (measured && i == 0 && std::abs(line.b) < 0.7) {measured = false;}
    if (measured && i > 0 && !anchored) {
      // 边缘被遮挡时，内部物块的竖边可能被误认为侧内沿；侧线不得穿入对侧区域。
      if (std::abs(line.a) < 1e-6) {
        measured = false;
      } else {
        bool intersected = false;
        const auto far = intersectLines(lines[0], line, intersected);
        const double far_x = far.x;
        const double near_x = -(line.b * h + line.c) / line.a;
        const double boundary = (i == 1 ? 0.75 : 0.25) * w;
        measured = intersected && std::isfinite(far_x) && std::isfinite(near_x) &&
          (i == 1 ? (far_x >= boundary && near_x >= boundary) :
          (far_x <= boundary && near_x <= boundary));
      }
    }
    if (measured && i > 0 && !purple.empty()) {
      // 高光/物块边界也有色度跃迁。实测侧线的内点必须有足量紫墙支持，
      // 不要求每个受模糊/JPEG影响的采样点都通过；沿用拟合的真实内点下限。
      std::vector<cv::Point2f> source;
      cv::perspectiveTransform(sides[i].scan, source, inverse);
      int supported = 0;
      int ground_transitions = 0;
      for (size_t k = 0; k < source.size(); ++k) {
        if (pointLineDistance(line, sides[i].scan[k]) > std::max(cfg.fit_outlier_px, kMinInlierBandPx) * edge_scale) {continue;}
        const int y = cvRound(source[k].y);
        const int x_center = cvRound(source[k].x);
        const int outward = i == 1 ? 1 : -1;
        if (has_wall(source[k], outward)) {++supported;}
        if (!recover_side || y < 0 || y >= interior.rows) {continue;}
        const int in = x_center - outward * radius, out = x_center + outward * radius;
        if (in >= 0 && in < interior.cols && out >= 0 && out < interior.cols &&
          interior.at<uchar>(y, in) && !interior.at<uchar>(y, out) &&
          !interior.at<uchar>(y, out - outward)) {++ground_transitions;}
      }
      measured = supported >= cfg.min_side_inliers;
      // 仅在其余三条外边已有紫色和几何约束时，缺紫边的一侧才可用独立的地面颜色边界。
      if (!measured && ground_transitions >= cfg.min_side_points) {
        measured = true;
        recovered_side = i;
      }
    }
    if (measured) {
      lines[i] = line;
      ++out.measured_edges;
      out.measured[i] = true;
    } else {
      lines[i] = lineThrough(sides[i].a, sides[i].b);
    }
    if (i == 0) {far_measured = measured;}
  }
  // 地面单应：内部地面 (0,0)/(W,0) 是远内沿与两侧内沿的交点。
  // 近边前立面底边位于地面，其端点与已知墙厚直接确定侧内沿在该边上的位置；
  // 不把仅露出很短一段的侧线外推到近边，否则亚像素角度误差会放大为明显偏移。
  // 由它求被近墙挡住的近端内沿角 (0,H)/(W,H)，四角都在地面。
  bool ok = true;
  std::vector<cv::Point2f> image(4);
  image[0] = intersectLines(lines[0], lines[2], ok);
  if (ok) {image[1] = intersectLines(lines[0], lines[1], ok);}
  image[2] = {w - tx, h};
  image[3] = {tx, h};
  // 缺少实测内沿时保留原交点一致性检查，不能用固定近锚掩盖不闭合的侧线。
  // 近角在画外时，墙顶侧线外推的端点也不能作为地面锚点；近视角可用较长的实测地面侧线。
  if (out.measured_edges != 3 || !frame.contains(outer[2]) || !frame.contains(outer[3])) {
    const Line near_outer = lineThrough(rect[3], rect[2]);
    if (ok) {image[2] = intersectLines(near_outer, lines[1], ok);}
    if (ok) {image[3] = intersectLines(near_outer, lines[2], ok);}
  } else if (ok && recovered_side > 0) {
    // 缺紫一侧的外框角不作近锚。用实测内色侧线与近墙底边的相交位置重建该侧。
    image[recovered_side + 1] = intersectLines(lineThrough(rect[3], rect[2]), lines[recovered_side], ok);
  }
  bool inside = ok && isConvexQuad(image);
  const double scan_margin = w * cfg.expand_frac;
  const double min_x = recovered_side == 2 ? -scan_margin - 1 : -1;
  const double max_x = recovered_side == 1 ? w + scan_margin + 1 : w + 1;
  for (const auto & c : image) {
    inside = inside && c.x >= min_x && c.y >= -1 && c.x <= max_x && c.y <= h + 1;
  }
  // 交点退化或不再是包在外沿内的凸四边形时，本帧内沿不可信，整体用内缩先验。
  if (!inside) {
    image = {{tx, ty}, {w - tx, ty}, {w - tx, h}, {tx, h}};
    out.measured_edges = 0;
    std::fill(std::begin(out.measured), std::end(out.measured), false);
  }
  const float iw = inner.width - 1.f, ih = inner.height - 1.f;
  const float near_y = static_cast<float>(ih *
    (1.0 + cfg.wall_thickness_m / (cfg.field_h_m - 2.0 * cfg.wall_thickness_m)));
  const auto project = [&](const std::vector<cv::Point2f> & points) {
      const cv::Mat ground = cv::getPerspectiveTransform(
        std::vector<cv::Point2f>{{0, 0}, {iw, 0}, {iw, near_y}, {0, near_y}}, points);
      std::vector<cv::Point2f> corners;
      cv::perspectiveTransform(std::vector<cv::Point2f>{{0, 0}, {iw, 0}, {iw, ih}, {0, ih}}, corners, ground);
      cv::perspectiveTransform(corners, out.quad, inverse);
      // isConvexQuad 同时拒绝非有限叉积，包括任一坐标非有限的情况。
      return isConvexQuad(out.quad);
    };
  if (!project(image)) {
    out = {};
    if (!inside || !project({{tx, ty}, {w - tx, ty}, {w - tx, h}, {tx, h}})) {return {};}
  }
  return out;
}

}  // namespace vision_field::detail
