#pragma once
// 同帧地面与远墙测量共享的剖面、候选线和投影数据。
// 宽度与行坐标使用鸟瞰图像素。远墙测量禁止再次递归复核。
#include "field/opencv/algorithm.hpp"
#include <cmath>

namespace vision_field::detail {

// 黑带测量的算法常量集中在此；可调的物理量（深度、覆盖率、带宽、亮度抬升）在 FieldConfig。
// 参照段中内部颜色占比下限：允许参照段边缘一两列被噪声或混色占掉。
inline constexpr double kReferenceShare = 0.8;
// 放宽参照资格：与本帧内部平均色相夹角 ≤ 约 35°（cos 0.82），相对色度达到内部下限的 1/4。
inline constexpr double kReferenceHueCos = 0.82;
inline constexpr double kReferenceChromaShare = 0.25;
// 本帧内部颜色像素少于窗口 2% 时没有可靠参照色相。
inline constexpr double kMinReferencePixels = 0.02;
// 一行内部颜色达到搜索窗宽 1/4 才算“内部行”，用于置信度中的遮挡比例。
inline constexpr double kInteriorRowShare = 0.25;
// 验收所需的最少行数：BEV 高度的 12%，且不少于 8 行。
inline constexpr double kMinRowsFrac = 0.12;
inline constexpr int kMinRowsFloor = 8;
// 投票斜率网格：BEV 已按外框矫正，黑带斜率在 ±0.25 内；21 格步长 0.025，在内部行内约 1 px。
inline constexpr int kSlopeBins = 21;
inline constexpr double kMaxSlope = 0.25;
// 段中心离候选线的容差，覆盖斜率步长带来的约 1 px 偏差。
inline constexpr double kLineTolerancePx = 2.0;
// 最多依次验收的投票峰数；次优达到最优该比例时两条都像分界，判歧义。
inline constexpr int kPeakAttempts = 4;
inline constexpr double kAmbiguityRatio = 0.8;
// 残差验收：90% 分位不超过 max(1.5 px, 带宽中位数的一半)。
inline constexpr double kResidualQuantile = 0.9;
inline constexpr double kResidualFloorPx = 1.5;
inline constexpr double kResidualWidthShare = 0.5;
// 沿线支持段的宽度须在中位宽度的 [1/1.5, 1.5] 倍内。
inline constexpr double kWidthSpread = 1.5;
// 完整带宽测量的两端外侧在该像素数内须出现内部颜色；单侧可见沿另行按同帧带宽校验。
inline constexpr int kBandEdgeProbePx = 2;
// 八位 Lab 的 L8 = L×2.55，a、b 偏移 128。
inline constexpr double kLightTo8bit = 2.55;

inline double bandWidthTolerance(double calibrated_width)
{
  return std::max(2.0, 0.35 * calibrated_width);
}

/** @brief 单行内一段连续色度下陷，坐标是搜索窗内列号。 */
struct SplitRun {
  int y; float x, width, depth;
  float left = 0, right = 0;
  int reference_side = 0; // 0=两侧地面；-1/+1=只有左/右侧为地面。
  bool weak_boundary = false;
  float peak_width = 0; // 两侧地面之间实测的相反色度梯度峰间距（像素）。
  float core_width = 0; // 两侧材质色度阶跃之间的连续中性芯宽度（亚像素）。
  float material_peak_width = 0;
  bool sharp_left = false, sharp_right = false;
  float light_center = NAN; // 搜索窗左缘的有效亚像素中心可能略小于 0。
};
// 一侧仍可见的色度边；side=-1 为左沿，+1 为右沿。只有同帧双边段给出宽度后才能用。
struct SplitEdge {int y; float x, depth; int side;};

/** @brief 候选直线 x = top + slope * y（搜索窗内坐标）的验收结果。 */
struct SplitLine {
  bool valid = false, measured_core = false, ground_edges_spanning = false;
  double top = 0, slope = 0, confidence = 0, width = 0;
  double edge_top = 0, edge_slope = 0;
};

/** @brief 搜索窗与带参照余量的上下文窗（BEV 坐标），half 是带宽上限的一半。 */
struct SplitWindow {cv::Rect window, context; int half = 0, pad_lo = 0;};

/** @brief 上下文窗内的逐像素证据：纵向平滑后的色度与亮度、放宽后的内部颜色（参照资格）。 */
struct SplitEvidence {cv::Mat chroma, light, reference, opponent, difference;};

/** @brief 一行的前缀和，参照段均值 O(1)。 */
struct RowSums
{
  explicit RowSums(int width) : c(width + 1), l(width + 1), r(width + 1) {}

  void set(const float * chroma, const float * light, const uchar * reference)
  {
    for (std::size_t x = 0; x + 1 < c.size(); ++x) {
      c[x + 1] = c[x] + chroma[x];
      l[x + 1] = l[x] + light[x];
      r[x + 1] = r[x] + (reference[x] != 0);
    }
  }
  std::vector<double> c, l;
  std::vector<int> r;
};


struct InteriorRows {int count = 0, first = -1, last = -1;};

struct WallProjection {double scale = 1, far_y = 0;};

SplitMeasurement measureSplit(const cv::Mat & bev, const FieldConfig & cfg, const cv::Mat & source,
  const FieldResult * field, bool on_wall, bool require_ground_edges = false);

bool splitWindow(const cv::Mat & bev, const FieldConfig & cfg, SplitWindow & out);
bool splitEvidence(const cv::Mat & bgr, const FieldConfig & cfg, SplitEvidence & out);
void rowRuns(
  const SplitEvidence & evidence, const SplitWindow & window, const FieldConfig & cfg, int y,
  RowSums & sums, std::vector<SplitRun> & runs, uchar * eligible, std::vector<SplitEdge> & edges);
void weakBoundaryRuns(
  const SplitEvidence & evidence, const SplitWindow & window, const FieldConfig & cfg,
  double calibrated_width, const std::vector<SplitEdge> & edges, std::size_t first_edge,
  std::vector<SplitRun> & runs, std::size_t first_run);
std::vector<SplitLine> candidateLines(
  const std::vector<SplitRun> & runs, const cv::Mat & eligible, const FieldConfig & cfg,
  int min_rows, const InteriorRows & interior_rows, const std::vector<SplitEdge> & edges,
  double calibrated_width, double top_scale);
WallProjection wallProjection(const FieldResult & field, const FieldConfig & cfg);
bool confirmedOnFarWall(const cv::Mat & source, const FieldResult & field, const FieldConfig & cfg,
  const SplitMeasurement & ground, double calibrated_width, const WallProjection & projection);

}  // namespace vision_field::detail
