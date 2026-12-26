#include "field/opencv/split_measure.hpp"
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>

// ---- 鸟瞰黑带证据与左右分区 ----
// 黑带按“相对两侧内部颜色的局部色度下陷”测量：反光或进光会把黑带提亮到接近内部亮度，
// 但不会给它红/蓝色度，因此判据只和同一行紧邻两侧比较，不依赖全局灰度阈值或绝对亮度。
// 至少一侧紧邻是内部颜色才有资格成为证据，紫色围边立面和场外自然排除；物块贴在一侧时用另一侧作参照。
// 宽于带宽上限的暗区（暗物块）按完整无色区测宽后丢弃；单侧贴线物块用同帧双边实测宽度校验未遮挡沿。
// 两侧都是内部颜色且本列也是内部颜色的位置，
// 才算“应见黑带却见红色”的反证；被物块盖住的行只缩小分母。跨行用投票 + 稳健直线拟合，
// 允许局部反光/遮挡行缺失，但覆盖率、首末分段、残差和选优歧义仍须满足。
namespace vision_field::detail {

bool splitWindow(const cv::Mat & bev, const FieldConfig & cfg, SplitWindow & out)
{
  const int bw = bev.cols, bh = bev.rows;
  const int x0 = int(cfg.black_search_lo * bw), x1 = int(cfg.black_search_hi * bw);
  const int y0 = int(cfg.black_row_lo * bh), y1 = int(cfg.black_row_hi * bh);
  // 带宽上限的一半同时决定两侧参照段的偏移与长度：超宽暗区的参照段落在暗区内，不形成下陷。
  out.half = std::max(2, cvRound(0.5 * cfg.black_max_width_frac * bw));
  if (bev.empty() || bev.type() != CV_8UC3 || x1 - x0 < 4 * out.half + 8 || y1 - y0 < 8) {return false;}
  out.window = cv::Rect(x0, y0, x1 - x0, y1 - y0);
  // 参照段可伸出搜索窗，但不超出 BEV。
  out.pad_lo = std::min(x0, 2 * out.half);
  const int pad_hi = std::min(bw - x1, 2 * out.half);
  out.context = cv::Rect(x0 - out.pad_lo, y0, out.window.width + out.pad_lo + pad_hi, out.window.height);
  return true;
}

// 参照资格：严格内部颜色，或非紫色、相对色度达到内部下限的 1/4 且色相接近本帧参照色相。
// 局部反光/阴影使红色略出扇区时仍可作参照；紫色围边、低色度地面与黑带、其他颜色物块不能。
bool splitEvidence(const cv::Mat & bgr, const FieldConfig & cfg, SplitEvidence & out)
{
  cv::Mat lab, purple;
  cv::cvtColor(bgr, lab, cv::COLOR_BGR2Lab);
  segmentLab(lab, cfg, purple, out.reference);
  // 严格内部颜色同时给出本帧的参照色相、亮度、色度以及 BGR 主通道。
  double sum_a = 0, sum_b = 0, sum_chroma = 0, sum_light = 0;
  std::int64_t blue = 0, red = 0;
  int count = 0;
  for (int y = 0; y < lab.rows; ++y) {
    const auto * pixels = lab.ptr<cv::Vec3b>(y);
    const auto * rgb = bgr.ptr<cv::Vec3b>(y);
    const auto * reference = out.reference.ptr<uchar>(y);
    for (int x = 0; x < lab.cols; ++x) {
      if (reference[x] == 0) {continue;}
      const int a = pixels[x][1] - kLabOffset, b = pixels[x][2] - kLabOffset;
      sum_a += a;
      sum_b += b;
      sum_chroma += std::abs(a) + std::abs(b);
      sum_light += pixels[x][0];
      blue += rgb[x][0];
      red += rgb[x][2];
      ++count;
    }
  }
  const double norm = std::hypot(sum_a, sum_b);
  if (count < kMinReferencePixels * lab.total() || norm < 1e-6) {return false;}
  const cv::Vec2d hue(sum_a / norm, sum_b / norm);
  const double mean_chroma = sum_chroma / count, mean_light = sum_light / count;
  const int primary = red >= blue ? 2 : 0;
  const double light_min = kLightTo8bit * (cfg.use_blue_interior ? cfg.blue_L_min : cfg.red_L_min);
  const double chroma_per_light = kReferenceChromaShare / kLightTo8bit *
    (cfg.use_blue_interior ? cfg.blue_chroma_ratio_min : cfg.red_chroma_ratio_min);
  out.chroma.create(lab.size(), CV_32F);
  out.light.create(lab.size(), CV_32F);
  out.opponent.create(lab.size(), CV_32F);
  out.difference.create(lab.size(), CV_32F);
  for (int y = 0; y < lab.rows; ++y) {
    const auto * pixel = lab.ptr<uchar>(y);
    const auto * violet = purple.ptr<uchar>(y);
    auto * reference = out.reference.ptr<uchar>(y);
    auto * opponent = out.opponent.ptr<float>(y);
    auto * difference = out.difference.ptr<float>(y);
    const auto * rgb = bgr.ptr<cv::Vec3b>(y);
    auto * c = out.chroma.ptr<float>(y);
    auto * l = out.light.ptr<float>(y);
    for (int x = 0; x < lab.cols; ++x, pixel += 3) {
      const int a = pixel[1] - kLabOffset, b = pixel[2] - kLabOffset;
      l[x] = pixel[0];
      c[x] = float(std::abs(a) + std::abs(b));
      // 主色相对绿色的归一化色差保留正负号；变暗的红、蓝或紫材质仍保留自身色度。
      // 仅在已经有两侧材质参照的行使用，避免把亮度阴影计入无色隔断。
      const int p = rgb[x][primary], g = rgb[x][1];
      difference[x] = float(p - g);
      opponent[x] = difference[x] / std::max(1, p + g);
      if (reference[x] != 0 || violet[x] != 0 || pixel[0] < light_min) {continue;}
      // 低亮度处须有真实色度，避免暖色黑块给自身窄边作证。
      if (pixel[0] < mean_light && c[x] < kReferenceChromaShare * mean_chroma) {continue;}
      // 阴影缩放 L 与色度，高光则把 L 推向白点并压低色度：分别用到黑/白点的距离归一化。
      // 仍须匹配本帧地面色相；纯白/纯灰没有色度，不能充当参照。
      const int light_range = std::max(1, std::min(int(pixel[0]), 255 - int(pixel[0])));
      if (c[x] > 0 && c[x] >= chroma_per_light * light_range &&
        a * hue[0] + b * hue[1] >= kReferenceHueCos * std::hypot(a, b)) {reference[x] = 255;}
    }
  }
  // 只沿黑带方向（纵向）平滑压缩噪声，横向不扩散，带宽保持实测。
  cv::blur(out.chroma, out.chroma, cv::Size(1, 3));
  cv::blur(out.light, out.light, cv::Size(1, 3));
  cv::blur(out.difference, out.difference, cv::Size(1, 3));
  return true;
}

// 从鸟瞰图近边向远查找连续的紫墙；没有这种跨画宽的实测遮挡，不改变取样范围。
int visibleFloorEnd(const cv::Mat & bev, const SplitWindow & window, const FieldConfig & cfg)
{
  const auto strip = bev.colRange(window.window.x, window.window.x + window.window.width);
  cv::Mat lab, purple, interior;
  cv::cvtColor(strip, lab, cv::COLOR_BGR2Lab);
  segmentLab(lab, cfg, purple, interior);
  int end = purple.rows;
  while (end > 0 && cv::countNonZero(purple.row(end - 1)) >= kReferenceShare * purple.cols) {--end;}
  return end;
}

SplitMeasurement measureSplit(const cv::Mat & bev, const FieldConfig & cfg,
  const cv::Mat & source, const FieldResult * field, bool on_wall, bool require_ground_edges)
{
  SplitWindow window;
  if (!splitWindow(bev, cfg, window)) {return {};}
  SplitEvidence evidence;
  if (!splitEvidence(bev(window.context), cfg, evidence)) {return {};}
  cv::Mat eligible = cv::Mat::zeros(window.window.size(), CV_8U);
  std::vector<SplitRun> runs;
  std::vector<SplitEdge> edges;
  const double calibrated_width = cfg.black_width_m * (bev.cols - 1) /
    (cfg.field_w_m - 2.0 * cfg.wall_thickness_m);
  RowSums sums(window.context.width);
  InteriorRows interior;
  const int search_end = window.pad_lo + window.window.width;
  const double min_floor_pixels = kInteriorRowShare * window.window.width;
  for (int y = 0; y < window.window.height; ++y) {
    const auto first_run = runs.size(), first_edge = edges.size();
    rowRuns(evidence, window, cfg, y, sums, runs, eligible.ptr<uchar>(y), edges);
    weakBoundaryRuns(evidence, window, cfg, calibrated_width, edges, first_edge, runs, first_run);
    // 当前行的参照前缀也用于统计搜索窗内的地面覆盖。
    if (sums.r[search_end] - sums.r[window.pad_lo] >= min_floor_pixels) {
      if (interior.count == 0) {interior.first = y;}
      interior.last = y;
      ++interior.count;
    }
  }
  const int min_rows = std::max(kMinRowsFloor, static_cast<int>(std::ceil(kMinRowsFrac * bev.rows)));
  // 地面与异色物块混色会形成 1–2 像素的低色度接缝，它也有两条材质边，
  // 但不是已标定宽度的黑带。只有一侧地面的段必须满足该物理宽度，
  // 两侧均为地面的完整带仍可用实测宽度处理浅灰/模糊后的边缘扩散。
  const double material_width = calibrated_width + 1.0;
  runs.erase(std::remove_if(runs.begin(), runs.end(), [&](const SplitRun & run) {
      return run.reference_side != 0 &&
        (run.width > kWidthSpread * material_width || run.width * kWidthSpread < material_width);
    }), runs.end());
  if (runs.empty()) {return {};}
  const WallProjection projection = field ? wallProjection(*field, cfg) : WallProjection{};
  auto lines = candidateLines(runs, eligible, cfg, min_rows, interior, edges, calibrated_width, projection.scale);
  if (lines.empty() && !require_ground_edges && !on_wall &&
    interior.count * cfg.black_score_frac < min_rows) {
    const int floor_end = visibleFloorEnd(bev, window, cfg);
    // 近墙挡住大半地面时，按可见地面深度保留远端边距。仍须达到原有绝对行数，
    // 并且远近均有两侧地面的完整分界；单边、暗块与远墙自身不能利用扩窗。
    if (floor_end < bev.rows && (floor_end - window.window.y) * cfg.black_score_frac < min_rows) {
      auto visible = cfg;
      visible.black_row_lo *= double(floor_end) / bev.rows;
      if (int(visible.black_row_lo * bev.rows) < window.window.y) {
        return measureSplit(bev, visible, source, field, false, true);
      }
    }
  }
  if (lines.empty()) {return {};}
  // 中线应位于场地中部。过滤偏心暗条后，再在仍可能是真的分界之间判断歧义。
  const double bev_center = 0.5 * (bev.cols - 1);
  const double search_middle_y = 0.5 * (bev.rows - 1) - window.window.y;
  const double max_offset = cfg.black_max_offset_frac * bev.cols;
  lines.erase(std::remove_if(lines.begin(), lines.end(), [&](const SplitLine & line) {
      const double center = window.window.x + line.top + line.slope * search_middle_y;
      return std::abs(center - bev_center) > max_offset;
    }), lines.end());
  if (lines.empty()) {
    SplitMeasurement result;
    result.suspect = true;
    return result;
  }
  std::sort(lines.begin(), lines.end(),
    [](const SplitLine & a, const SplitLine & b) {return a.confidence > b.confidence;});
  // 宽度计数包含两端像素，故标定宽度加一。缺少窄材质芯的超宽条不是分界候选。
  const double width_tolerance = bandWidthTolerance(calibrated_width);
  const double expected_width = calibrated_width + 1.0;
  const auto wide_artifact = [&](const SplitLine & line) {
      return line.width - expected_width > width_tolerance && !line.measured_core;
    };
  const auto best = std::find_if(lines.begin(), lines.end(),
    [&](const SplitLine & line) {return !wide_artifact(line);});
  if (best == lines.end()) {return {};}
  // 只排除与分界在可见地面内完全分离的宽暗条。相交或接触会混淆带宽，仍保留歧义。
  for (auto other = lines.begin(); other != lines.end(); ++other) {
    if (other->confidence < kAmbiguityRatio * best->confidence) {break;}
    if (other == best) {continue;}
    if (!wide_artifact(*other)) {return {};}
    const double top_difference = other->top - best->top;
    const double slope_difference = other->slope - best->slope;
    const double far = top_difference + slope_difference * interior.first;
    const double near = top_difference + slope_difference * interior.last;
    const double separation = 0.5 * (other->width + best->width);
    if (std::min(far, near) <= separation && std::max(far, near) >= -separation) {return {};}
  }
  const auto & line = *best;
  if (require_ground_edges && !line.ground_edges_spanning) {return {};}
  // 窗内直线外推到 BEV 顶/底边，端点须落在鸟瞰图内。
  const int x0 = window.window.x, y0 = window.window.y;
  SplitMeasurement measurement;
  const double top = line.ground_edges_spanning ? line.edge_top : line.top;
  const double slope = line.ground_edges_spanning ? line.edge_slope : line.slope;
  if (std::abs(x0 + top + slope * search_middle_y - bev_center) > max_offset) {return {};}
  measurement.top_x = x0 + top - slope * y0;
  measurement.bottom_x = measurement.top_x + slope * (bev.rows - 1);
  if (!(measurement.top_x >= 0 && measurement.top_x <= bev.cols - 1 &&
    measurement.bottom_x >= 0 && measurement.bottom_x <= bev.cols - 1)) {return {};}
  if (std::abs(line.width - expected_width) > width_tolerance) {
    if (line.width < expected_width) {return {};}
    if (!on_wall && (!field ||
      !confirmedOnFarWall(source, *field, cfg, measurement, calibrated_width, projection))) {return {};}
  }
  measurement.valid = true;
  measurement.confidence = line.confidence;
  return measurement;
}

}  // namespace vision_field::detail
