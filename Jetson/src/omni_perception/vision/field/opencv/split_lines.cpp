// 使用有效行和独立材质边缘拟合候选分界线。
// 按覆盖、连续性、宽度及残差检查每条线。
#include "field/opencv/split_measure.hpp"
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace vision_field::detail {

/** @brief 统计直线沿线的资格行与支持行，检查覆盖、分段、残差，并用 Huber 拟合精修。 */
SplitLine acceptLine(
  const std::vector<SplitRun> & runs, const cv::Mat & eligible, double top, double slope,
  const FieldConfig & cfg, int min_rows, const InteriorRows & interior_rows,
  const std::vector<SplitEdge> & edges, double calibrated_width, double top_scale)
{
  SplitLine result;
  const int rows = eligible.rows, cols = eligible.cols;
  // 每行最多取一个离线最近的段；同一行多段只算一次支持。
  std::vector<int> best(rows, -1);
  std::vector<double> best_distance(rows, kLineTolerancePx);
  for (int i = 0; i < static_cast<int>(runs.size()); ++i) {
    const auto & run = runs[i];
    const double distance = std::abs(run.x - (top + slope * run.y));
    if (distance <= best_distance[run.y]) {
      best[run.y] = i; best_distance[run.y] = distance;
    }
  }
  // 黑带在 BEV 中宽度恒定：宽度偏离沿线中位数超过 kWidthSpread 倍的段是贴线物块或噪声，不算支持。
  std::vector<float> line_widths;
  std::vector<float> anchor_widths;
  bool have_strong_boundary = false;
  for (int y = 0; y < rows; ++y) {
    if (best[y] >= 0) {
      const auto & run = runs[best[y]];
      line_widths.push_back(run.width);
      if (!run.weak_boundary && run.reference_side == 0) {anchor_widths.push_back(run.width);}
    }
  }
  if (line_widths.empty()) {return result;}
  const double measured_width = upperMedian(anchor_widths.empty() ? line_widths : anchor_widths);
  // 完整双边行不足时，物理宽度只补“宽度”，不能补一条根本未测到的分界。
  // 仍须至少一个宽度相符的真实双边段来区分黑带与贴邻物块的外沿。
  // 弱边和只有一侧地面的段不能充当完整双边锚点；数量再多也不能解锁实测带宽。
  const bool calibrated = anchor_widths.size() < kMinRowsFloor;
  // 段宽按像素个数计，物理宽度是两边坐标间距，因此对应个数为该间距 + 1。
  const double typical_width = calibrated ? calibrated_width + 1.0 : measured_width;
  if (calibrated && (measured_width > kWidthSpread * typical_width ||
    measured_width * kWidthSpread < typical_width)) {return result;}
  std::vector<SplitRun> continued(rows);
  std::vector<bool> have_continued(rows, false);
  std::vector<bool> visible_edge(rows, false);
  // 双边充分时宽度和方向均实测；少量双边时标定宽度约束身份，方向由整段可见沿拟合。
  std::vector<cv::Point2f> anchors;
  std::vector<double> left_offsets, right_offsets;
  for (int y = 0; y < rows; ++y) {
    if (best[y] < 0) {continue;}
    const auto & run = runs[best[y]];
    if (run.width > kWidthSpread * typical_width || run.width * kWidthSpread < typical_width) {continue;}
    // 少量双地面段靠标定宽度辨认身份，续接前须核对真实边距；阈值段的像素
    // 宽度会受光照扩散影响，1.5 倍粗筛不能代替与弱边搜索相同的物理宽度容差。
    const bool physical_identity = !calibrated ||
      std::abs((run.right - run.left) - calibrated_width) <= kLineTolerancePx;
    have_strong_boundary |= !run.weak_boundary && run.reference_side == 0 && physical_identity;
    if (run.reference_side == 0) {
      anchors.emplace_back(run.x, float(y));
      left_offsets.push_back(run.x - run.left);
      right_offsets.push_back(run.right - run.x);
    }
  }
  // 单边的位置由色度梯度测量；用同帧锚点测量“该边到中心”的偏移，
  // 不能把完整扩展段的像素个数直接除二，否则混色边会产生半像素台阶并在外推时放大。
  const double left_offset = anchors.size() >= kMinRowsFloor ? upperMedian(left_offsets) : calibrated_width * 0.5;
  const double right_offset = anchors.size() >= kMinRowsFloor ? upperMedian(right_offsets) : calibrated_width * 0.5;
  {
    // Hough 网格斜率只用于找候选；续接必须服从实际双边锚点拟合的方向。
    // 否则短直线的斜投票峰会斜接到遮挡物外沿，伪造一条完整分界。
    double anchor_slope = slope, anchor_top = top;
    if (anchors.size() >= kMinRowsFloor) {
      cv::Vec4f anchor_line;
      cv::fitLine(anchors, anchor_line, cv::DIST_HUBER, 0, 0.01, 0.01);
      if (std::abs(anchor_line[1]) >= 1e-6f) {
        anchor_slope = double(anchor_line[0]) / anchor_line[1];
        anchor_top = anchor_line[2] - anchor_slope * anchor_line[3];
        // 精修方向后重新收齐该线的双边段，不能把初始斜投票漏掉的真测量降成单边续接。
        std::fill(best.begin(), best.end(), -1);
        std::fill(best_distance.begin(), best_distance.end(), kLineTolerancePx);
        for (int i = 0; i < static_cast<int>(runs.size()); ++i) {
          const auto & run = runs[i];
          const double distance = std::abs(run.x - (anchor_top + anchor_slope * run.y));
          if (distance <= best_distance[run.y]) {best[run.y] = i; best_distance[run.y] = distance;}
        }
      }
    }
    top = anchor_top; slope = anchor_slope;
    for (const auto & edge : edges) {
      const double center = edge.side < 0 ? edge.x + left_offset : edge.x - right_offset;
      const double distance = std::abs(center - (anchor_top + anchor_slope * edge.y));
      if (distance <= kLineTolerancePx) {visible_edge[edge.y] = true;}
      // 弱边须沿行累积真实支持；可见强边旁未测到阶跃的行是反证，不能自动续接。
      if (!have_strong_boundary || best[edge.y] >= 0) {continue;}
      if (distance <= best_distance[edge.y]) {
        best_distance[edge.y] = distance;
        continued[edge.y] = {edge.y, float(center), float(typical_width), edge.depth};
        have_continued[edge.y] = true;
      }
    }
  }
  std::vector<int> eligible_rows;
  for (int y = 0; y < rows; ++y) {
    const int x = cvRound(top + slope * y);
    if (best[y] >= 0 || have_continued[y] || visible_edge[y] ||
      (x >= 0 && x < cols && eligible.at<uchar>(y, x) != 0)) {eligible_rows.push_back(y);}
  }
  if (static_cast<int>(eligible_rows.size()) < min_rows) {return result;}
  auto consistent = [&](int y) {
      if (have_continued[y]) {return true;}
      if (best[y] < 0) {return false;}
      const double width = runs[best[y]].width;
      return width <= kWidthSpread * typical_width && width * kWidthSpread >= typical_width;
    };
  std::vector<cv::Point2f> centers;
  std::vector<double> widths;
  std::vector<double> peak_widths;
  int first_peak_row = -1, last_peak_row = -1;
  double depth_sum = 0;
  const int first = eligible_rows.front(), span = eligible_rows.back() - first + 1;
  int thirds_total[3] = {}, thirds_hit[3] = {};
  int core_hits[2][3] = {};
  for (int y : eligible_rows) {
    const int third = std::min(2, (y - first) * 3 / span);
    ++thirds_total[third];
    if (!consistent(y)) {continue;}
    ++thirds_hit[third];
    auto run = have_continued[y] ? continued[y] : runs[best[y]];
    if (run.core_width > 0 &&
      std::abs(run.core_width / top_scale - calibrated_width) <= bandWidthTolerance(calibrated_width)) {
      const bool narrow = run.material_peak_width > 0 &&
        std::abs(run.material_peak_width / top_scale - calibrated_width) <= bandWidthTolerance(calibrated_width);
      if (narrow || run.sharp_left) {++core_hits[0][third];}
      if (narrow || run.sharp_right) {++core_hits[1][third];}
    }
    if (run.peak_width > 0) {
      peak_widths.push_back(run.peak_width);
      if (first_peak_row < 0) {first_peak_row = y;}
      last_peak_row = y;
    }
    if (run.reference_side < 0) {run.x = float(run.left + left_offset);}
    if (run.reference_side > 0) {run.x = float(run.right - right_offset);}
    centers.emplace_back(run.x, float(y)); widths.push_back(run.width); depth_sum += run.depth;
  }
  const double coverage = double(centers.size()) / eligible_rows.size();
  if (centers.empty() || coverage < cfg.black_score_frac) {return result;}
  // 支持行的首末跨度也须达到内部行的同一比例：物块盖住一端时，剩下的短暗条与场内暗物体无法区分。
  const double support_span = centers.back().y - centers.front().y + 1;
  if (support_span < cfg.black_score_frac * interior_rows.count) {return result;}
  // 分段必须覆盖实际内部区域的远、近端；不能只把残存短线自身分成三段。
  const double interior_span = interior_rows.last - interior_rows.first + 1.0;
  if (interior_rows.count == 0 || centers.front().y >= interior_rows.first + interior_span / 3.0 ||
    centers.back().y < interior_rows.first + 2.0 * interior_span / 3.0) {return result;}
  // 首末两段必须有支持，中段被物块整段遮住时可以没有资格行；有资格行的分段都要达到覆盖率的一半。
  // 局部反光或物块可以缺行，但只在一端出现的短暗物体不能替代完整分界。
  if (thirds_hit[0] == 0 || thirds_hit[2] == 0) {return result;}
  for (int i = 0; i < 3; ++i) {
    if (thirds_hit[i] < 0.5 * cfg.black_score_frac * thirds_total[i]) {return result;}
  }
  cv::Vec4f line;
  cv::fitLine(centers, line, cv::DIST_HUBER, 0, 0.01, 0.01);
  if (!std::isfinite(line[1]) || std::abs(line[1]) < 1e-6) {return result;}
  result.slope = double(line[0]) / line[1];
  result.top = line[2] - result.slope * line[3];
  std::vector<double> residuals;
  residuals.reserve(centers.size());
  for (const auto & point : centers) {residuals.push_back(std::abs(point.x - result.top - result.slope * point.y));}
  const auto tail = residuals.begin() + static_cast<long>(residuals.size() * kResidualQuantile);
  std::nth_element(residuals.begin(), tail, residuals.end());
  if (*tail > std::max(kResidualFloorPx, upperMedian(widths) * kResidualWidthShare)) {return result;}
  const double depth = depth_sum / centers.size();
  result.valid = true;
  result.width = measured_width;
  // 整像素宽度刚超过上限时，用同帧双地面行的实测双峰距离复核。
  // 两侧各只容许一个混色像素；贯通远近的多数行须实测，
  // 单边续接、弱边、整个像素都属于黑带的宽暗条不能借此缩窄。
  const double max_width = calibrated_width + 1.0 + bandWidthTolerance(calibrated_width);
  const int required_peak_rows = std::max(min_rows, int(std::ceil(cfg.black_score_frac * interior_rows.count)));
  for (const auto & hits : core_hits) {
    bool sufficient = hits[0] + hits[1] + hits[2] >= required_peak_rows;
    for (int i = 0; i < 3; ++i) {
      sufficient &= hits[i] >= std::max(1.0, 0.5 * cfg.black_score_frac * thirds_total[i]);
    }
    result.measured_core |= sufficient;
  }
  if (measured_width > max_width && measured_width <= max_width + 2.0 &&
    int(peak_widths.size()) >= required_peak_rows &&
    first_peak_row >= 0 && first_peak_row < interior_rows.first + interior_span / 3.0 &&
    last_peak_row >= interior_rows.first + 2.0 * interior_span / 3.0) {
    result.width = upperMedian(peak_widths);
  }
  // 阈值色度质心适合验收。短促可见的黑带受水平模糊时，质心会随混色像素
  // 进出阈值跳变，外推到近端会放大误差。两侧地面均实测且跨越远近时，
  // 用成对亚像素材质边缘的中点精修位置；物块旁的单边续接仍只用于验收。
  std::vector<cv::Point2f> edge_centers;
  for (int y : eligible_rows) {
    if (best[y] < 0 || !consistent(y)) {continue;}
    const auto & run = runs[best[y]];
    // JPEG 色度子采样可能整体偏移两侧边缘，精修时只使用亮度半高交点。
    if (!std::isfinite(run.light_center)) {continue;}
    const float center = run.light_center;
    if (run.reference_side == 0 && !run.weak_boundary && std::abs(center - run.x) <= kLineTolerancePx) {
      edge_centers.emplace_back(center, float(y));
    }
  }
  if (measured_width <= max_width && int(edge_centers.size()) >= required_peak_rows &&
    edge_centers.front().y < interior_rows.first + interior_span / 3.0 &&
    edge_centers.back().y >= interior_rows.first + 2.0 * interior_span / 3.0) {
    cv::fitLine(edge_centers, line, cv::DIST_HUBER, 0, 0.01, 0.01);
    if (std::abs(line[1]) > 1e-6f) {
      result.ground_edges_spanning = true;
      result.edge_slope = double(line[0]) / line[1];
      result.edge_top = line[2] - result.edge_slope * line[3];
    }
  }
  // 置信度 = 下陷强度 × 资格行覆盖率 × 资格行占内部行比例：被遮挡越多、证据越短，置信度越低，
  // 选优时完整分界线优先于只在物块高度内成立的短暗边。
  result.confidence = std::min(1.0, depth / cfg.black_conf_depth) * coverage *
    std::min(1.0, double(eligible_rows.size()) / std::max(1, interior_rows.count));
  return result;
}

// 投票：每段对 (中点列, 斜率) 网格投一票；只合并测量容差内的重复峰，保留邻近分界的歧义。
std::vector<SplitLine> candidateLines(
  const std::vector<SplitRun> & runs, const cv::Mat & eligible, const FieldConfig & cfg,
  int min_rows, const InteriorRows & interior_rows, const std::vector<SplitEdge> & edges,
  double calibrated_width, double top_scale)
{
  const int rows = eligible.rows, cols = eligible.cols;
  const double middle = 0.5 * (rows - 1);
  auto slopeOf = [](int bin) {return kMaxSlope * (2.0 * bin / (kSlopeBins - 1) - 1.0);};
  cv::Mat votes = cv::Mat::zeros(kSlopeBins, cols, CV_32F);
  for (const auto & run : runs) {
    for (int k = 0; k < kSlopeBins; ++k) {
      const int x = cvRound(run.x - slopeOf(k) * (run.y - middle));
      if (x >= 0 && x < cols) {votes.at<float>(k, x) += 1.0f;}
    }
  }
  // 少量双边片段无法独自形成投票峰时，让已标定宽度的真实单边参与找线。
  // acceptLine 仍核对同帧双边片段、完整行数、跨度、反证和歧义；无双边片段不进入此路径。
  if (runs.size() < static_cast<std::size_t>(min_rows)) {
    for (const auto & edge : edges) {
      for (int k = 0; k < kSlopeBins; ++k) {
        const int x = cvRound(edge.x - edge.side * calibrated_width * 0.5 - slopeOf(k) * (edge.y - middle));
        if (x >= 0 && x < cols) {votes.at<float>(k, x) += 1.0f;}
      }
    }
  }
  cv::blur(votes, votes, cv::Size(3, 1), cv::Point(-1, -1), cv::BORDER_CONSTANT);
  std::vector<SplitLine> accepted;
  for (int attempt = 0; attempt < kPeakAttempts; ++attempt) {
    cv::Point peak;
    double peak_votes = 0;
    cv::minMaxLoc(votes, nullptr, &peak_votes, nullptr, &peak);
    // 峰值票数低于“三段之一达到覆盖率”所需的行数时，后面的峰只会更弱。
    if (peak_votes * 3.0 < min_rows * cfg.black_score_frac) {break;}
    const double slope = slopeOf(peak.y);
    const auto line = acceptLine(runs, eligible, peak.x - slope * middle, slope, cfg, min_rows,
      interior_rows, edges, calibrated_width, top_scale);
    // 只抑制实际内部首末位置都相近的直线，不能整列清空不同斜率：
    // 两条交叉黑带可以有相同中点，却是两种同样成立的分界解释。
    auto suppress = [&](double line_top, double line_slope) {
        for (int k = 0; k < kSlopeBins; ++k) {
          const double candidate_slope = slopeOf(k);
          const double slope_delta = candidate_slope - line_slope;
          const double origin = line_top + candidate_slope * middle;
          const double near_x = origin - slope_delta * interior_rows.last;
          const double far_x = origin - slope_delta * interior_rows.first;
          // 内部首末行各限制一段列号。只扫交集，边界列沿用原残差比较。
          const int first = std::max(0, cvFloor(std::max(near_x, far_x) - kLineTolerancePx));
          const int last = std::min(cols - 1, cvCeil(std::min(near_x, far_x) + kLineTolerancePx));
          auto * row = votes.ptr<float>(k);
          for (int x = first; x <= last; ++x) {
            const double candidate_top = x - candidate_slope * middle;
            auto distance = [&](int y) {
                return std::abs(candidate_top - line_top + slope_delta * y);
              };
            if (distance(interior_rows.first) <= kLineTolerancePx &&
              distance(interior_rows.last) <= kLineTolerancePx) {row[x] = 0;}
          }
        }
      };
    suppress(peak.x - slope * middle, slope);
    if (line.valid) {suppress(line.top, line.slope);}
    if (line.valid) {
      // 不同斜率峰可被同一批真实锚点精修到同一条线；这不是第二条物理分界。
      auto same = std::find_if(accepted.begin(), accepted.end(), [&](const SplitLine & prior) {
          auto distance = [&](int y) {return std::abs(prior.top + prior.slope * y - line.top - line.slope * y);};
          return distance(interior_rows.first) <= kLineTolerancePx &&
            distance(interior_rows.last) <= kLineTolerancePx;
        });
      if (same == accepted.end()) {accepted.push_back(line);}
      else if (line.confidence > same->confidence) {*same = line;}
    }
  }
  return accepted;
}

}  // namespace vision_field::detail
