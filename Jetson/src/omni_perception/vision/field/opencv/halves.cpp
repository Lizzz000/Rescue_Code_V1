#include "field/opencv/algorithm.hpp"
#include "field/quad_order.hpp"

#include <opencv2/imgproc.hpp>

#include <array>
#include <cmath>
#include <limits>
#include <optional>

namespace vision_field::detail {
namespace {

// 半区候选的两条色边界先校直到单位四边形。近墙挡住的地面仍沿两侧直线延伸。
using Projection = cv::Matx33d;
constexpr int kSamples = 32;
constexpr double kStep = 1.0 / 160.0;
constexpr float kUnprojectable = std::numeric_limits<float>::quiet_NaN();

cv::Point2f project(const Projection & transform, double x, double y)
{
  const auto p = transform * cv::Vec3d(x, y, 1.0);
  const double scale = std::abs(transform(2, 0) * x) + std::abs(transform(2, 1) * y) +
    std::abs(transform(2, 2));
  // 单元原点的齐次分母为正。非正值表示越过投影地平线。
  if (!std::isfinite(p[2]) || p[2] <= 1e-9 * scale) {return {kUnprojectable, kUnprojectable};}
  return {static_cast<float>(p[0] / p[2]), static_cast<float>(p[1] / p[2])};
}

cv::Point sample(const Projection & transform, const cv::Size & size, double x, double y)
{
  const auto p = project(transform, x, y);
  if (!(p.x >= 0 && p.y >= 0 && p.x < size.width - 1 && p.y < size.height - 1)) {
    return {-1, -1};
  }
  return {cvRound(p.x), cvRound(p.y)};
}

bool purpleNear(const cv::Mat & purple, const Projection & to_image,
  double x, double y, double dx, double dy)
{
  for (int step = 0; step <= 24; ++step) {
    const auto pixel = sample(to_image, purple.size(), x + step * dx, y + step * dy);
    if (pixel.x >= 0 && purple.at<uchar>(pixel)) {return true;}
  }
  return false;
}

constexpr double kNearStep = 1.0 / 96.0;
constexpr int kNearGap = 7;

// 测量近墙前立面底边。只接收从可见地面近端开始、且在图内结束的紫墙段。
double nearWallEnd(const cv::Mat & purple, const Projection & to_image, double x)
{
  int first = -1, last = -1;
  // 低视角时近墙的可见立面可能比露出的地面更高，搜索上限用可见深度的倍数。
  for (int step = 0; step < 640; ++step) {
    const double y = 0.92 + step * kNearStep;
    const auto pixel = sample(to_image, purple.size(), x, y);
    if (pixel.x < 0) {break;}
    if (purple.at<uchar>(pixel)) {
      if (first < 0) {first = step;}
      last = step;
    } else if (last >= 0 && step - last >= kNearGap) {
      if (last - first >= 5) {return 0.92 + (last + 0.5) * kNearStep;}
      first = last = -1;
    } else if (first < 0 && y > 1.17) {
      break;
    }
  }
  return -1;
}

int chroma(const cv::Vec3b & p)
{
  return std::abs(int(p[1]) - 128) + std::abs(int(p[2]) - 128);
}

// 同一横截面必须测到窄带的两个端点。宽阴影、画面裁切和整片暗背景没有这样的边缘对。
std::optional<double> bandMiddle(const cv::Mat & lab, const cv::Mat & floor, const Projection & to_image,
  double edge, double out, double row, double band_width, const FieldConfig & cfg)
{
  // 局部反光或遮挡可能只盖住一个取样点。仍从同一横截面的实测地面取色度基准。
  cv::Point reference_pixel(-1, -1);
  for (double inset : {0.16, 0.10, 0.24}) {
    const auto pixel = sample(to_image, lab.size(), edge - inset * out, row);
    if (pixel.x >= 0 && floor.at<uchar>(pixel)) {
      reference_pixel = pixel;
      break;
    }
  }
  if (reference_pixel.x < 0) {return std::nullopt;}
  const auto reference = lab.at<cv::Vec3b>(reference_pixel);
  const double max_chroma = chroma(reference) * (1 - cfg.black_min_depth);
  const double max_light = reference[0] * (1 + cfg.black_max_lift);
  const double min_width = std::max(kStep, 0.42 * band_width);
  const double max_width = std::min(2.10 * band_width, 2.0 * cfg.black_max_width_frac + 0.015);
  const double begin = -0.045;
  int first = -1;
  for (int i = 0; begin + i * kStep <= max_width + 0.075; ++i) {
    const double distance = begin + i * kStep;
    const auto pixel = sample(to_image, lab.size(), edge + out * distance, row);
    if (pixel.x < 0) {return std::nullopt;}
    const auto value = lab.at<cv::Vec3b>(pixel);
    const bool dark = chroma(value) <= max_chroma && value[0] <= max_light;
    if (i == 0 && dark) {return std::nullopt;}
    if (dark && first < 0) {first = i;}
    if (dark || first < 0) {continue;}
    const double width = (i - first) * kStep;
    if (width < min_width || width > max_width || std::abs(begin + first * kStep) > 0.045) {
      return std::nullopt;
    }
    return edge + out * (begin + 0.5 * (i + first - 1) * kStep);
  }
  return std::nullopt;
}

struct MeasuredLine
{
  double slope = 0, offset = 0, support = 0;
  double at(double independent) const {return offset + slope * independent;}
};

MeasuredLine fitMeasuredLine(const std::vector<cv::Point2f> & points,
  double lower, double upper, double minimum, double tolerance)
{
  if (points.size() < std::max(5.0, minimum * kSamples)) {return {};}
  cv::Vec4f fitted;
  cv::fitLine(points, fitted, cv::DIST_HUBER, 0, 0.01, 0.01);
  if (std::abs(fitted[0]) < 0.90) {return {};}
  MeasuredLine line;
  line.slope = fitted[1] / fitted[0];
  line.offset = fitted[3] - line.slope * fitted[2];
  std::array<int, 3> thirds{};
  int kept = 0;
  for (const auto & point : points) {
    if (std::abs(point.y - line.at(point.x)) > tolerance) {continue;}
    const auto section = std::clamp(int(3.0 * (point.x - lower) / (upper - lower)), 0, 2);
    ++thirds[section];
    ++kept;
  }
  if (kept < minimum * kSamples ||
    *std::min_element(thirds.begin(), thirds.end()) < kSamples * minimum / 6.0) {return {};}
  line.support = static_cast<double>(kept) / kSamples;
  return line;
}

struct HalfCandidate
{
  std::vector<cv::Point2f> region;
  std::vector<cv::Point2f> divider;
  double confidence = 0;
  bool near_clipped = false;
};

HalfCandidate measureHalf(const cv::Mat & lab, const cv::Mat & purple, const cv::Mat & floor,
  const std::vector<cv::Point2f> & visible, bool left, double width, const FieldConfig & cfg,
  double fitted_wall_support = 0.0)
{
  const std::vector<cv::Point2f> unit{{0, 0}, {1, 0}, {1, 1}, {0, 1}};
  const cv::Mat map = cv::getPerspectiveTransform(unit, visible);
  Projection projection;
  std::copy_n(map.ptr<double>(), 9, projection.val);
  const double band_edge = left ? 1.0 : 0.0;
  const double outer_side = 1.0 - band_edge;
  const double direction = left ? 1.0 : -1.0;
  const double band_width = cfg.black_width_m / width;
  const double row_first = cfg.black_row_lo, row_last = cfg.black_row_hi;
  const double side_step = std::clamp(cfg.wall_thickness_m / width, 0.05, 0.16) / 24;
  std::vector<cv::Point2f> band_points;
  band_points.reserve(kSamples);
  for (int i = 0; i < kSamples; ++i) {
    const double t = (i + 0.5) / kSamples;
    const double y = row_first + t * (row_last - row_first);
    const auto middle = bandMiddle(lab, floor, projection, band_edge, direction, y, band_width, cfg);
    if (middle) {band_points.emplace_back(y, *middle);}
  }
  const auto band = fitMeasuredLine(band_points, row_first, row_last,
    std::max(0.60, cfg.black_score_frac), std::max(0.016, 0.22 * band_width));
  if (band.support == 0 || std::abs(band.slope) > 0.16) {return {};}
  HalfCandidate result;
  result.divider = {project(projection, band.at(0), 0), project(projection, band.at(1), 1)};
  if (std::any_of(result.divider.begin(), result.divider.end(), [](const auto & p) {
    return !std::isfinite(p.x) || !std::isfinite(p.y);
  })) {return {};}

  const double minimum_wall = std::max(0.60, cfg.edge_support_strong);
  constexpr double first_col = 0.12, last_col = 0.88;
  int far_hits = 0, side_hits = 0;
  std::vector<cv::Point2f> near_points;
  near_points.reserve(kSamples);
  for (int i = 0; i < kSamples; ++i) {
    const double t = (i + 0.5) / kSamples;
    const double x = first_col + t * (last_col - first_col);
    const double y = row_first + t * (row_last - row_first);
    far_hits += purpleNear(purple, projection, x, 0.025, 0, -0.010);
    side_hits += purpleNear(purple, projection, outer_side + 0.025 * direction, y,
      -side_step * direction, 0);
    const double near_end = nearWallEnd(purple, projection, x);
    if (near_end > 0) {near_points.emplace_back(x, near_end);}
  }
  const double outer_support = std::max(fitted_wall_support,
    static_cast<double>(std::min(far_hits, side_hits)) / kSamples);
  if (outer_support < minimum_wall) {return result;}
  const auto near = fitMeasuredLine(near_points, first_col, last_col, minimum_wall, 0.075);
  const auto divider_far = result.divider[0];
  const auto outside_far = project(projection, outer_side, 0);
  cv::Point2f outside_near, divider_near;
  if (near.support > 0) {
    // 沿深度把实测近墙底边内推一段墙厚，得到被近墙遮挡的地面边。
    const double depth = cfg.field_h_m - 2.0 * cfg.wall_thickness_m;
    const double scale = depth / (depth + cfg.wall_thickness_m);
    const double divider_near_row = scale * near.at(band.offset) /
      (1.0 - scale * near.slope * band.slope);
    divider_near = project(projection, band.at(divider_near_row), divider_near_row);
    outside_near = project(projection, outer_side, scale * near.at(outer_side));
  } else if (cfg.camera && clippedGroundEdge(*cfg.camera, cfg, lab.size(), left,
    outside_far, result.divider, outside_near, divider_near))
  {
    result.near_clipped = true;
  } else {
    return result;
  }
  if (left) {result.region = {outside_far, divider_far, divider_near, outside_near};}
  else {result.region = {divider_far, outside_far, outside_near, divider_near};}
  if (!isConvexQuad(result.region)) {return {};}
  result.divider = {divider_far, divider_near};
  result.confidence = std::min(outer_support, band.support);
  if (!result.near_clipped) {result.confidence = std::min(result.confidence, near.support);}
  return result;
}

std::vector<cv::Point2f> floorQuad(const std::vector<cv::Point> & contour)
{
  std::vector<cv::Point> hull;
  cv::convexHull(contour, hull);
  const auto length = cv::arcLength(hull, true);
  for (double fraction : {0.012, 0.018, 0.025, 0.034, 0.045, 0.056}) {
    std::vector<cv::Point> simplified;
    cv::approxPolyDP(hull, simplified, fraction * length, true);
    if (simplified.size() < 4) {break;}
    if (simplified.size() == 4) {
      return orderCorners(std::vector<cv::Point2f>(simplified.begin(), simplified.end()));
    }
  }
  return {};
}

// 侧墙被物块遮挡时，底色凸包会沿物块边缘收缩。用同帧围栏的可见线段恢复侧边。
std::vector<cv::Point2f> fitOccludedFloor(const std::vector<cv::Point> & contour,
  const cv::Mat & lab, const cv::Mat & walls, const cv::Mat & ground,
  const std::vector<cv::Point2f> & visible, const std::vector<cv::Point2f> & divider,
  bool left, const FieldConfig & cfg, double & wall_support)
{
  const auto bounds = cv::boundingRect(contour);
  cv::Mat component = cv::Mat::zeros(bounds.size(), CV_8U);
  cv::drawContours(component, std::vector<std::vector<cv::Point>>{contour}, 0,
    cv::Scalar(255), cv::FILLED, cv::LINE_8, cv::noArray(), 0, -bounds.tl());
  std::vector<cv::Point2f> far, near;
  for (int i = 0; i < kSamples; ++i) {
    const int x = cvRound((0.10 + 0.80 * (i + 0.5) / kSamples) * (bounds.width - 1));
    int first = 0, last = component.rows - 1;
    while (first <= last && !component.at<uchar>(first, x)) {++first;}
    while (first <= last && !component.at<uchar>(last, x)) {--last;}
    if (first <= last) {
      far.emplace_back(bounds.x + x, bounds.y + first);
      near.emplace_back(bounds.x + x, bounds.y + last);
    }
  }
  if (far.size() < kSamples * 3 / 4) {return {};}
  cv::Vec4f far_line, near_line;
  cv::fitLine(far, far_line, cv::DIST_WELSCH, 0, 0.01, 0.01);
  cv::fitLine(near, near_line, cv::DIST_WELSCH, 0, 0.01, 0.01);
  if (std::min(std::abs(far_line[0]), std::abs(near_line[0])) < 0.85) {return {};}

  const cv::Point2f div_direction = divider[1] - divider[0];
  if (div_direction.y < 5) {return {};}
  const int x_margin = cvRound(0.50 * bounds.width);
  const cv::Rect expanded(bounds.x - x_margin, bounds.y - bounds.height,
    bounds.width + 2 * x_margin, 6 * bounds.height);
  const cv::Rect search = expanded & cv::Rect(0, 0, walls.cols, walls.rows);
  cv::Mat mask = walls(search).clone();
  for (int y = 0; y < mask.rows; ++y) {
    const double x = divider[0].x + div_direction.x * (y + search.y - divider[0].y) / div_direction.y;
    const int split = std::clamp(cvRound(x) - search.x, 0, mask.cols);
    if (left) {mask.row(y).colRange(split, mask.cols).setTo(0);}
    else {mask.row(y).colRange(0, split).setTo(0);}
  }
  QuadEvidence evidence;
  cv::findContours(mask, evidence.contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE, search.tl());
  for (const auto & run : evidence.contours) {
    if (run.size() < 8) {continue;}
    for (const auto & p : run) {
      const bool clipped = p.x <= 1 || p.x >= walls.cols - 2 || p.y <= 1 || p.y >= walls.rows - 2;
      (clipped ? evidence.clipped : evidence.pts).emplace_back(p);
    }
  }
  const auto outline = fitQuad(evidence, cfg);
  const int outer_edge = left ? 3 : 1;
  if (outline.quad.empty() || outline.edge_state[0] != EdgeState::MEASURED ||
    outline.edge_state[2] != EdgeState::MEASURED ||
    outline.edge_state[outer_edge] != EdgeState::MEASURED) {return {};}
  auto half_config = cfg;
  half_config.field_w_m = cfg.field_w_m * 0.5 + cfg.wall_thickness_m;
  std::string reason;
  if (!checkQuad(outline.quad, walls.size(), half_config, reason)) {return {};}
  CandidateScore score;
  scoreEdges(walls, outline.quad, cfg, score);
  wall_support = std::min({score.edge_support[0], score.edge_support[2], score.edge_support[outer_edge]});
  if (wall_support < std::max(0.60, cfg.edge_support_strong)) {return {};}
  const auto inner = fitInnerQuad(ground, outline.quad, half_config, lab, walls);
  if (!inner.measured[0]) {return {};}
  const int outside = left ? 0 : 1;
  const auto & side_at = inner.quad[outside];
  const auto side_direction = inner.quad[3 - outside] - side_at;
  const cv::Vec4f side_line{side_direction.x, side_direction.y, side_at.x, side_at.y};
  const int inside = 1 - outside;
  const auto div_dir = visible[3 - inside] - visible[inside];
  const auto & div_at = visible[inside];
  const cv::Vec4f approx_div{div_dir.x, div_dir.y, div_at.x, div_at.y};
  const auto point = [](const cv::Vec4f & line, const cv::Vec4f & side) {
      const cv::Point2f order(line[0], line[1]), other(side[0], side[1]);
      const cv::Point2f origin(line[2], line[3]), offset(side[2] - line[2], side[3] - line[3]);
      const double denominator = order.cross(other);
      const double scale = cv::norm(order) * cv::norm(other);
      if (!std::isfinite(denominator) || std::abs(denominator) <= 1e-6 * scale) {
        return cv::Point2f(kUnprojectable, kUnprojectable);
      }
      return origin + order * static_cast<float>(offset.cross(other) / denominator);
    };
  const auto top_outer = point(far_line, side_line), bottom_outer = point(near_line, side_line);
  const auto top_inner = point(far_line, approx_div), bottom_inner = point(near_line, approx_div);
  return left ? std::vector<cv::Point2f>{top_outer, top_inner, bottom_inner, bottom_outer} :
    std::vector<cv::Point2f>{top_inner, top_outer, bottom_outer, bottom_inner};
}

bool sameDivider(const HalfCandidate & a, const HalfCandidate & b)
{
  const double height = std::min(dist(a.divider[0], a.divider[1]), dist(b.divider[0], b.divider[1]));
  const double tolerance = std::max(3.0, 0.04 * height);
  return dist(a.divider[0], b.divider[0]) <= tolerance &&
         dist(a.divider[1], b.divider[1]) <= tolerance;
}

}  // namespace

// 投放时近墙底边会先出画。只从本帧实测远端内沿与黑带在地面上的交点和方向恢复深度，
// 不把画面下沿当作墙底。半区实际宽度、黑带方向、近墙确实出画三项须同时吻合。
bool clippedGroundEdge(const rescue::CameraProjection & camera, const FieldConfig & cfg,
  cv::Size size, bool left, const cv::Point2f & outside_far, const std::vector<cv::Point2f> & divider,
  cv::Point2f & outside_near, cv::Point2f & divider_near)
{
  const auto ground = [&](const cv::Point2f & pixel, cv::Point2d & xy) {
      return camera.imageToBodyAt(pixel.x / size.width, pixel.y / size.height, 0, xy.x, xy.y);
    };
  cv::Point2d outer, start, end;
  if (!ground(outside_far, outer) || !ground(divider[0], start) || !ground(divider[1], end)) {
    return false;
  }
  const auto across = left ? start - outer : outer - start;
  const double width = cv::norm(across);
  const double depth = cfg.field_h_m - 2.0 * cfg.wall_thickness_m;
  const double expected = cfg.field_w_m * 0.5 - cfg.wall_thickness_m;
  if (width <= 0 || std::abs(width - expected) > cfg.black_width_m) {return false;}
  const cv::Point2d toward(across.y / width, -across.x / width);
  const double measured = (end - start).dot(toward);
  if (measured < depth * 0.5 || measured > depth + cfg.black_width_m ||
    std::abs((end - start).cross(toward)) > cfg.black_width_m * 0.5) {return false;}

  const auto pixelAt = [&](const cv::Point2d & xy, cv::Point2f & pixel) {
      double x, y;
      if (!camera.bodyToImageAt(xy.x, xy.y, 0, x, y)) {return false;}
      pixel = {float(x * size.width), float(y * size.height)};
      return true;
    };
  // 近墙底边刚进入画面时，其下方仍不足 nearWallEnd 确认整段紫墙所需的采样长度。
  cv::Point2f last_sample;
  const auto mid = (start + outer) * 0.5;
  const double evidence_depth = depth + cfg.wall_thickness_m + measured * kNearStep * kNearGap;
  if (pixelAt(mid + toward * evidence_depth, last_sample) && last_sample.y < size.height - 1) {
    return false;
  }
  return pixelAt(outer + toward * depth, outside_near) &&
         pixelAt(start + toward * depth, divider_near);
}

VisibleHalves findVisibleHalves(const cv::Mat & lab, const cv::Mat & walls, const cv::Mat & ground,
  const FieldConfig & cfg)
{
  const double width = (cfg.field_w_m - 2.0 * cfg.wall_thickness_m - cfg.black_width_m) * 0.5;
  if (width <= 2.0 * cfg.black_width_m) {return {};}
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(ground, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  const double minimum_area = std::max(24.0, 0.35 * cfg.min_area_frac * lab.total());
  std::vector<std::pair<std::size_t, double>> floors;
  for (std::size_t i = 0; i < contours.size(); ++i) {
    const double area = cv::contourArea(contours[i]);
    if (area >= minimum_area) {floors.emplace_back(i, area);}
  }
  std::sort(floors.begin(), floors.end(), [](const auto & a, const auto & b) {
    return a.second > b.second;
  });

  std::array<HalfCandidate, 2> halves;
  std::array<std::vector<HalfCandidate>, 2> candidates;
  const auto limit = std::min(floors.size(), std::size_t(cfg.max_candidates_try));
  for (std::size_t i = 0; i < limit; ++i) {
    const auto [contour_index, area] = floors[i];
    const auto & contour = contours[contour_index];
    const auto visible = floorQuad(contour);
    if (!isConvexQuad(visible) || area < 0.46 * polyArea(visible)) {continue;}
    for (std::size_t side = 0; side < halves.size(); ++side) {
      auto candidate = measureHalf(lab, walls, ground, visible, side == 0, width, cfg);
      if (candidate.region.empty() && !candidate.divider.empty()) {
        double wall_support = 0.0;
        const auto refined = fitOccludedFloor(contour, lab, walls, ground, visible,
          candidate.divider, side == 0, cfg, wall_support);
        if (isConvexQuad(refined)) {
          candidate = measureHalf(lab, walls, ground, refined, side == 0, width, cfg, wall_support);
        }
      }
      if (candidate.region.empty()) {continue;}
      candidates[side].push_back(std::move(candidate));
    }
  }
  for (std::size_t side = 0; side < halves.size(); ++side) {
    auto & options = candidates[side];
    if (options.empty()) {continue;}
    const auto best = std::max_element(options.begin(), options.end(),
      [](const auto & a, const auto & b) {return a.confidence < b.confidence;});
    const bool ambiguous = std::any_of(options.begin(), options.end(), [&](const auto & other) {
      return best->confidence - other.confidence <= 0.08 && !sameDivider(*best, other);
    });
    if (!ambiguous) {halves[side] = std::move(*best);}
  }
  auto & left = halves[0];
  auto & right = halves[1];
  if (left.region.empty() && right.region.empty()) {return {};}
  if (!left.region.empty() && !right.region.empty() && !sameDivider(left, right)) {return {};}
  auto & divider = left.confidence >= right.confidence ? left.divider : right.divider;
  VisibleHalves answer{std::move(left.region), std::move(right.region), std::move(divider)};
  if (!answer.left.empty()) {
    answer.left[1] = answer.divider[0];
    answer.left[2] = answer.divider[1];
    if (!isConvexQuad(answer.left)) {answer.left.clear();}
  }
  if (!answer.right.empty()) {
    answer.right[0] = answer.divider[0];
    answer.right[3] = answer.divider[1];
    if (!isConvexQuad(answer.right)) {answer.right.clear();}
  }
  if (answer.left.empty() && answer.right.empty()) {return {};}
  answer.confidence = std::max(answer.left.empty() ? 0.0 : left.confidence,
    answer.right.empty() ? 0.0 : right.confidence);
  answer.near_clipped = (!answer.left.empty() && left.near_clipped) ||
    (!answer.right.empty() && right.near_clipped);
  return answer;
}

}  // namespace vision_field::detail
