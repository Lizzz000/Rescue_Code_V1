// 逐行测量黑带与周围地面色度差。
// 记录独立材质边缘，供后续候选直线评分。
#include "field/opencv/split_measure.hpp"
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace vision_field::detail {

/** @brief 单列相对参照的色度下陷；two_sided 表示两侧参照都合格。 */
struct ColumnDip {double depth = 0, reference = 0, max_light = 0; bool two_sided = false;};

// 参照段 [cx-2h, cx-h) 与 (cx+h, cx+2h]，各长 h 像素。合格的一侧或两侧给出参照色度（两侧取小）与亮度上限；
// 高光条带也会失去色度，但亮度明显高于参照，超过 (1+black_max_lift) 倍不算下陷。
ColumnDip columnDip(
  const RowSums & sums, const float * chroma, const float * light, int cx, int half,
  int min_reference_pixels, double max_lift)
{
  ColumnDip dip;
  const int la = cx - 2 * half, lb = cx - half, ra = cx + half + 1, rb = cx + 2 * half + 1;
  const bool left = sums.r[lb] - sums.r[la] >= min_reference_pixels;
  const bool right = sums.r[rb] - sums.r[ra] >= min_reference_pixels;
  if (!left && !right) {return dip;}
  dip.two_sided = left && right;
  double reference = left ? sums.c[lb] - sums.c[la] : sums.c[rb] - sums.c[ra];
  double brightest = left ? sums.l[lb] - sums.l[la] : sums.l[rb] - sums.l[ra];
  if (dip.two_sided) {
    reference = std::min(reference, sums.c[rb] - sums.c[ra]);
    brightest = std::max(brightest, sums.l[rb] - sums.l[ra]);
  }
  reference /= half;
  brightest /= half;
  // 中性反光越亮，地面色度也按到白点的距离衰减；先消除宽缓高光坡的这部分色度变化。
  // 黑带仍须比该局部地面参照再下降 black_min_depth，浅灰带可比地面略亮。
  if (light[cx] > brightest) {
    reference *= (255.0 - light[cx]) / std::max(1.0, 255.0 - brightest);
  }
  const double max_light = brightest * max_lift;
  if (reference > 1.0 && light[cx] <= max_light) {
    dip.depth = 1.0 - chroma[cx] / reference;
    dip.reference = reference;
    dip.max_light = max_light;
  }
  return dip;
}

// 两侧边界必须由像素变化测出，至少一侧紧邻内部颜色；另一侧可以是有明确边界的异色物块。
double bandReferenceChroma(
  const float * chroma, const float * light, double max_light, const uchar * reference,
  int left, int right, int context_width, int & reference_side)
{
  auto mean = [&](int from, int step) {
      double sum = 0; int count = 0;
      for (int k = 0; k < kBandEdgeProbePx; ++k) {
        const int x = from + step * k;
        if (x >= 0 && x < context_width && reference[x] != 0) {sum += chroma[x]; ++count;}
      }
      return count ? sum / count : -1.0;
    };
  const double l = mean(left - 1, -1), r = mean(right, 1);
  reference_side = l < 0 ? 1 : r < 0 ? -1 : 0;
  if ((l < 0) != (r < 0)) {
    // 非地面的一侧必须确实测到不同材质边界：异色块色度回升，白块亮度超出黑带上限。
    // 灰黑物块内部的小波动不算另一条边，不能凭一侧地面把物块误分成窄带。
    const int from = l < 0 ? left - 1 : right, step = l < 0 ? -1 : 1;
    const double ground = std::max(l, r);
    bool material_edge = false;
    for (int i = 0; i < kBandEdgeProbePx; ++i) {
      const int x = from + i * step;
      if (x >= 0 && x < context_width && (chroma[x] >= ground || light[x] > max_light)) {
        material_edge = true;
      }
    }
    if (!material_edge) {return -1;}
  }
  return l < 0 ? r : r < 0 ? l : std::min(l, r);
}

// 色度阈值只定位边缘邻域；用邻域内实际色度梯度的重心测量亚像素边界，
// 避免参照亮度变化使二值阈值边缘跳动一个像素。
double measuredEdge(const float * chroma, int boundary, int side, int width)
{
  double weight = 0, moment = 0;
  for (int x = std::max(1, boundary - kBandEdgeProbePx);
    x <= std::min(width - 1, boundary + kBandEdgeProbePx); ++x) {
    const double w = std::max(0.0, side * double(chroma[x] - chroma[x - 1]));
    weight += w; moment += w * (x - 0.5);
  }
  return weight > 0 ? moment / weight : boundary - 0.5;
}

// JPEG 色度子采样会把两条色度边一起移开，亮度仍有完整分辨率。仅在两侧
// 实测地面比暗芯更亮、亮差超出各自局部噪声时，在半高度交点间定位。
double darkBandCenter(const float * light, const uchar * floor, int cols, int mid, int half)
{
  if (mid - 2 * half < 0 || mid + 2 * half >= cols) {return NAN;}
  const float core = *std::min_element(light + mid - half / 3, light + mid + half / 3 + 1);
  double crossing[2];
  for (int side = 0; side < 2; ++side) {
    const int direction = 2 * side - 1;
    double sum = 0, noise = 0; int count = 0;
    for (int d = half; d < 2 * half; ++d) {
      const int x = mid + direction * d;
      if (!floor[x]) {continue;}
      sum += light[x]; noise += std::abs(light[x] - light[x + direction]); ++count;
    }
    if (count < kReferenceShare * half || sum / count - core <= 3 * std::max(1.0, noise / count)) {return NAN;}
    const double level = 0.5 * (sum / count + core);
    if (light[mid] >= level) {return NAN;}
    int at = mid;
    while (std::abs(at - mid) < half && light[at + direction] < level) {at += direction;}
    if (std::abs(at - mid) >= half) {return NAN;}
    crossing[side] = at + direction * (level - light[at]) / (light[at + direction] - light[at]);
  }
  return 0.5 * (crossing[0] + crossing[1]);
}

// 混色会让边界像素落入下陷段。找紧邻实测边界的同向色度梯度峰，
// 对峰顶及相邻两个梯度作抛物线插值；单调坡或没有阶跃时不给出边界。
double edgePeak(const float * chroma, int boundary, int side, int width)
{
  auto gradient = [&](int x) {return side * (chroma[x] - chroma[x - 1]);};
  int best = -1;
  float peak = 0;
  for (int x = std::max(2, boundary - kBandEdgeProbePx);
    x <= std::min(width - 2, boundary + kBandEdgeProbePx); ++x) {
    const float g = gradient(x);
    if (g > peak) {best = x; peak = g;}
  }
  if (best < 0) {return -1;}
  const float left = gradient(best - 1), right = gradient(best + 1);
  if (left > peak || right > peak || (left == peak && right == peak)) {return -1;}
  return best - 0.5 + (right - left) / (2.0 * (2.0 * peak - left - right));
}

// 同行两侧实际材质给出色度参照。用阈值交点插值，避免把混色像素整列算入实体。
void measureMaterialCore(const float * opponent, const float * difference, const uchar * reference,
  int width, double center, int half, SplitRun & run)
{
  const int x = cvRound(center);
  if (x - 2 * half < 0 || x + 2 * half >= width) {return;}
  auto side = [&](int direction) {
      double sum = 0; int count = 0;
      for (int i = half + 1; i <= 2 * half; ++i) {
        const int at = x + direction * i;
        if (reference[at]) {sum += opponent[at]; ++count;}
      }
      return count >= kReferenceShare * half ? sum / count : 0.0;
    };
  const double floor = std::min(side(-1), side(1));
  if (floor <= 0) {return;}
  auto edges = [&](double level, double & left, double & right) {
      const double threshold = level * floor;
      if (opponent[x] >= threshold) {return false;}
      int lo = x, hi = x;
      while (lo > 1 && opponent[lo - 1] < threshold) {--lo;}
      while (hi + 2 < width && opponent[hi + 1] < threshold) {++hi;}
      if (lo < 2 || hi + 2 >= width || opponent[lo - 2] < threshold || opponent[hi + 2] < threshold) {return false;}
      left = lo - (threshold - opponent[lo]) / (opponent[lo - 1] - opponent[lo]);
      right = hi + (threshold - opponent[hi]) / (opponent[hi + 1] - opponent[hi]);
      return true;
    };
  double left, right;
  if (!edges(kReferenceChromaShare, left, right) ||
    std::abs(0.5 * (left + right) - center) > kLineTolerancePx) {return;}
  run.core_width = float(right - left);
  // 对称失焦能缩窄中性芯，线性通道差的梯度峰仍能测量其真实材质边距。
  const double left_peak = edgePeak(difference, int(std::ceil(left)), -1, width);
  const double right_peak = edgePeak(difference, int(std::ceil(right)), 1, width);
  if (left_peak >= 0 && right_peak > left_peak) {run.material_peak_width = float(right_peak - left_peak);}
  // 单侧地面阴影只扩展一侧的色度过渡。另一侧边界跨多个色度层的位置变动
  // 应在一个采样间隔内；远中近多行还须在同一侧保有这种可定位的材质边。
  double inner_l, inner_r, outer_l, outer_r;
  if (edges(0.5 * kReferenceChromaShare, inner_l, inner_r) &&
    edges(2.0 * kReferenceChromaShare, outer_l, outer_r)) {
    const double l = inner_l - outer_l, r = outer_r - inner_r;
    run.sharp_left = l <= 1.0;
    run.sharp_right = r <= 1.0;
  }
}

// 连续下陷段 [start,end)（上下文列号）收尾：宽度按同一色度门槛向两侧延伸的完整无色区测量，
// 不受参照资格截断，宽暗物块中心恰有资格的一两列不能冒充窄黑带。
// 至少一端须紧邻地面、另一端须有真实材质边界；中心按无色区内的下陷加权。
bool measureRun(
  const float * chroma, const float * light, const uchar * reference_mask,
  const float * opponent, const float * difference,
  int width_limit, int context_width,
  int start, int end, double reference, double max_light, double depth, const FieldConfig & cfg, int y, int pad_lo,
  SplitRun & run)
{
  const double limit = (1.0 - cfg.black_min_depth) * reference;
  int left = start, right = end;
  while (left > 0 && chroma[left - 1] <= limit && light[left - 1] <= max_light &&
    right - left <= width_limit) {--left;}
  while (right < context_width && chroma[right] <= limit && light[right] <= max_light &&
    right - left <= width_limit) {++right;}
  if (right - left > width_limit) {return false;}
  // 远处参照用于发现下陷，真正的窄带还须比紧邻地面更少色度。
  // 阴影的缓坡或物块边缘量化噪声不能借远处较亮红色把 1 像素小波动放大成深谷。
  int reference_side;
  const double local_reference = bandReferenceChroma(
    chroma, light, max_light, reference_mask, left, right, context_width, reference_side);
  if (local_reference <= 0) {return false;}
  double weight = 0, moment = 0, sum_chroma = 0;
  for (int x = left; x < right; ++x) {
    const double w = std::max(0.0, reference - chroma[x]);
    weight += w; moment += w * x; sum_chroma += chroma[x];
  }
  if (sum_chroma / (right - left) > (1.0 - cfg.black_min_depth) * local_reference) {return false;}
  if (weight <= 0) {return false;}
  run = {y, float(moment / weight - pad_lo), float(right - left), float(depth),
    float(measuredEdge(chroma, start, -1, context_width) - pad_lo),
    float(measuredEdge(chroma, end, 1, context_width) - pad_lo), reference_side};
  if (reference_side == 0) {
    const double center = darkBandCenter(light, reference_mask, context_width,
      cvRound(run.x + pad_lo), width_limit / 2);
    if (std::isfinite(center) && std::abs(center - pad_lo - run.x) <= kLineTolerancePx) {
      run.light_center = float(center - pad_lo);
    }
    const double left_peak = edgePeak(chroma, left, -1, context_width);
    const double right_peak = edgePeak(chroma, right, 1, context_width);
    if (left_peak >= 0 && right_peak > left_peak) {run.peak_width = float(right_peak - left_peak);}
    measureMaterialCore(opponent, difference, reference_mask, context_width, run.x + pad_lo, width_limit / 2, run);
  }
  return true;
}

// 一行内的下陷段写入 runs；两侧参照都合格且本列也有内部颜色资格的位置记入 eligible（可作反证）。
void rowRuns(
  const SplitEvidence & evidence, const SplitWindow & window, const FieldConfig & cfg, int y,
  RowSums & sums, std::vector<SplitRun> & runs, uchar * eligible, std::vector<SplitEdge> & edges)
{
  const auto * chroma = evidence.chroma.ptr<float>(y);
  const auto * light = evidence.light.ptr<float>(y);
  const auto * reference = evidence.reference.ptr<uchar>(y);
  const int width = window.context.width, half = window.half, pad_lo = window.pad_lo;
  sums.set(chroma, light, reference);
  const int min_reference_pixels = cvCeil(kReferenceShare * half);
  const double max_lift = 1.0 + cfg.black_max_lift;
  int start = -1;
  double depth_sum = 0, reference_sum = 0, light_limit_sum = 0;
  auto close = [&](int end) {
      SplitRun run;
      const int count = end - start;
      if (measureRun(chroma, light, reference, evidence.opponent.ptr<float>(y), evidence.difference.ptr<float>(y),
        2 * half, width, start + pad_lo, end + pad_lo,
        reference_sum / count, light_limit_sum / count, depth_sum / count, cfg, y, pad_lo, run)) {runs.push_back(run);}
      if (start + pad_lo > 0 && reference[start + pad_lo - 1] != 0) {
        edges.push_back({y, float(measuredEdge(chroma, start + pad_lo, -1, width) - pad_lo),
          float(depth_sum / count), -1});
      }
      if (end + pad_lo < width && reference[end + pad_lo] != 0) {
        edges.push_back({y, float(measuredEdge(chroma, end + pad_lo, 1, width) - pad_lo),
          float(depth_sum / count), 1});
      }
      start = -1; depth_sum = reference_sum = light_limit_sum = 0;
    };
  for (int x = 0; x < window.window.width; ++x) {
    const int cx = x + pad_lo;
    ColumnDip dip;
    if (cx - 2 * half >= 0 && cx + 2 * half + 1 <= width) {
      dip = columnDip(sums, chroma, light, cx, half, min_reference_pixels, max_lift);
      if (dip.two_sided && reference[cx] != 0) {eligible[x] = 255;}
    }
    if (dip.depth >= cfg.black_min_depth) {
      if (start < 0) {start = x;}
      depth_sum += dip.depth; reference_sum += dip.reference; light_limit_sum += dip.max_light;
    } else if (start >= 0) {
      close(x);
    }
  }
  if (start >= 0) {close(window.window.width);}
}

// 深色物块贴住黑带时，色度只能给出地面侧强边；另一边仍可能有微弱但真实的亮度阶跃。
// 20 mm 只限定搜索邻域，实际边界须超过两侧局部噪声；已有带段只与当前行查重。
void weakBoundaryRuns(
  const SplitEvidence & evidence, const SplitWindow & window, const FieldConfig & cfg,
  double calibrated_width, const std::vector<SplitEdge> & edges, std::size_t first_edge,
  std::vector<SplitRun> & runs, std::size_t first_run)
{
  // 单侧地面段的另一侧可以靠异色物料的色度回升定位。若只有亮度越界，
  // 宽缓反光也会截出一个似乎带宽正确的短段，须由下方的亮度阶跃重新实测。
  runs.erase(std::remove_if(runs.begin() + first_run, runs.end(), [&](const SplitRun & run) {
      if (run.reference_side == 0) {return false;}
      const int side = run.reference_side;
      const double ground_edge = side < 0 ? run.left : run.right;
      const double other_edge = side < 0 ? run.right : run.left;
      const int ground = cvRound(ground_edge + side * 2) + window.pad_lo;
      const int other = cvRound(other_edge - side * 2) + window.pad_lo;
      if (ground < 0 || other < 0 || ground >= evidence.chroma.cols || other >= evidence.chroma.cols) {
        return true;
      }
      const auto * chroma = evidence.chroma.ptr<float>(run.y);
      return chroma[other] < (1.0 - cfg.black_min_depth) * chroma[ground];
    }), runs.end());
  for (std::size_t i = first_edge; i < edges.size(); ++i) {
    const auto & edge = edges[i];
    const auto * light = evidence.light.ptr<float>(edge.y);
    const auto * chroma = evidence.chroma.ptr<float>(edge.y);
    const int ground = cvRound(edge.x + edge.side * 2 + window.pad_lo);
    if (ground < 0 || ground >= evidence.chroma.cols) {continue;}
    const double chroma_limit = (1.0 - cfg.black_min_depth) * chroma[ground];
    const double light_limit = (1.0 + cfg.black_max_lift) * light[ground];
    const double expected = edge.x - edge.side * calibrated_width + window.pad_lo;
    const int first = std::max(4, int(std::floor(expected - kLineTolerancePx)));
    const int last = std::min(evidence.light.cols - 6, int(std::ceil(expected + kLineTolerancePx)));
    double best_signal = 0, boundary = 0;
    for (int x = first; x <= last; ++x) {
      // x 是阶跃左侧最后一个像素。跳过混色的边界像素，从两侧平台分别估计信号和噪声。
      const double left = 0.5 * (light[x - 2] + light[x - 1]);
      const double right = 0.5 * (light[x + 2] + light[x + 3]);
      const double difference = std::abs(right - left);
      const double noise = std::hypot(light[x - 1] - light[x - 2], light[x + 3] - light[x + 2]);
      // 平台均值之差不能代替 x 与 x+1 之间的真实边界。暗块上的光照坡和 JPEG
      // 阶梯可在两侧给出低噪声平台，中间却平坦或反向；必须把边定位在同向局部梯度峰。
      // 相邻峰相等仍保留，允许透视插值把一条真实弱边分摊到两个像素。
      const double step = light[x + 1] - light[x];
      if (step * (right - left) <= 0 || std::abs(step) <
        std::max(std::abs(light[x] - light[x - 1]), std::abs(light[x + 2] - light[x + 1]))) {continue;}
      // 两侧各四个未混色像素必须形成两块分离的平台：净间隔和中心阶跃
      // 都要超过任一平台的亮度摆幅，排除高光坡上偶然出现的局部梯度峰。
      const auto left_range = std::minmax_element(light + x - 4, light + x);
      const auto right_range = std::minmax_element(light + x + 2, light + x + 6);
      const double gap = right > left ? *right_range.first - *left_range.second :
        *left_range.first - *right_range.second;
      const double variation = std::max(*left_range.second - *left_range.first,
        *right_range.second - *right_range.first);
      if (gap <= variation || std::abs(step) <= variation) {continue;}
      // 局部平台均值的差须超过三倍噪声。若单点抖动抬高这个估计，四点
      // 平台之间仍有超过三个 Lab 量化级的净间隔也足以直接分辨材质。
      if (difference <= 3.0 * std::max(1.0, noise) && gap <= 3.0) {continue;}
      // 与常规完整带相同：整段必须比紧邻地面缺色且不明显更亮。
      // 仅检查边界两点会把阴影红地面和远处黑块边拼成一条假黑带。
      const double strong = edge.x + window.pad_lo, other = x + 0.5;
      const int from = int(std::ceil(std::min(strong, other)));
      const int to = int(std::floor(std::max(strong, other)));
      double band_chroma = 0, band_light = 0;
      for (int pixel = from; pixel <= to; ++pixel) {
        band_chroma += chroma[pixel]; band_light += light[pixel];
      }
      const int count = to - from + 1;
      if (count <= 0 || band_chroma > chroma_limit * count || band_light > light_limit * count) {continue;}
      if (difference > best_signal) {
        best_signal = difference;
        boundary = x + 0.5;
      }
    }
    if (best_signal == 0) {continue;}
    const double other = boundary - window.pad_lo;
    const double left = edge.side < 0 ? edge.x : other;
    const double right = edge.side < 0 ? other : edge.x;
    if (std::any_of(runs.begin() + first_run, runs.end(), [&](const SplitRun & run) {
        return std::abs(run.x - 0.5 * (left + right)) <= kLineTolerancePx;
      })) {continue;}
    runs.push_back({edge.y, float(0.5 * (left + right)), float(right - left + 1.0), edge.depth,
      float(left), float(right), edge.side, true});
  }
}

}  // namespace vision_field::detail
