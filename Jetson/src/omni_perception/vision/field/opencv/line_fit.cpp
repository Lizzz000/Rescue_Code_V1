// 处理图缩放、直线拟合与四边形度量。
// 外沿直接使用处理图像素，内沿传入鸟瞰换算尺度。
#include "field/opencv/line_fit.hpp"
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#endif

// 缩放、直线拟合和四边形。评分在 score.cpp，形态学在 morphology.cpp。

namespace vision_field::detail {

// ---- 图像缩放与几何拟合 ----
// 严格3:2面积缩小把每个3×3源块变成2×2目标块；四组权重均为整数/9。
// 内核只读输入，返回新分配的独占输出，不复用调用方缓冲，避免ROI或外部数据别名被覆盖。
namespace {
#if defined(__aarch64__) && defined(__ARM_NEON)
inline uint8x8_t divide9(uint16x8_t sum) {
  // 加权和范围0..2295；分母9没有半整数，整数舍入与面积采样一致。乘法倒数在此范围精确。
  sum = vaddq_u16(sum, vdupq_n_u16(4));
  const auto lo = vmull_n_u16(vget_low_u16(sum), 7282);
  const auto hi = vmull_n_u16(vget_high_u16(sum), 7282);
  return vmovn_u16(vcombine_u16(vshrn_n_u32(lo, 16), vshrn_n_u32(hi, 16)));
}
inline uint8x16_t weighted(uint8x16_t a, uint8x16_t b, uint8x16_t c, uint8x16_t d,
                          int wa, int wb, int wc, int wd) {
  auto low = vmulq_n_u16(vmovl_u8(vget_low_u8(a)), wa);
  low = vmlaq_n_u16(low, vmovl_u8(vget_low_u8(b)), wb);
  low = vmlaq_n_u16(low, vmovl_u8(vget_low_u8(c)), wc);
  low = vmlaq_n_u16(low, vmovl_u8(vget_low_u8(d)), wd);
  auto high = vmulq_n_u16(vmovl_u8(vget_high_u8(a)), wa);
  high = vmlaq_n_u16(high, vmovl_u8(vget_high_u8(b)), wb);
  high = vmlaq_n_u16(high, vmovl_u8(vget_high_u8(c)), wc);
  high = vmlaq_n_u16(high, vmovl_u8(vget_high_u8(d)), wd);
  return vcombine_u8(divide9(low), divide9(high));
}
struct Phases { uint8x16_t v[3][3]; };
inline Phases phases(const uchar * row) {
  const auto a = vld3q_u8(row), b = vld3q_u8(row + 48), c = vld3q_u8(row + 96);
  static const uint8_t indices[16] = {0,3,6,9,12,15,18,21,24,27,30,33,36,39,42,45};
  const auto first = vld1q_u8(indices);
  Phases result;
  for (int channel = 0; channel < 3; ++channel) {
    uint8x16x3_t table{{a.val[channel], b.val[channel], c.val[channel]}};
    for (int phase = 0; phase < 3; ++phase) {
      result.v[channel][phase] = vqtbl3q_u8(table, vaddq_u8(first, vdupq_n_u8(phase)));
    }
  }
  return result;
}
#endif
}  // namespace

cv::Mat resizeForField(const cv::Mat & source, cv::Size target)
{
  cv::Mat output;
  // 用64位比例判定避免尺寸乘法溢出；其他类型/比例和异常参数沿用原OpenCV处理及异常。
  if (source.empty() || source.dims != 2 || source.type() != CV_8UC3 || target.width <= 0 || target.height <= 0 ||
    std::int64_t(source.cols) * 2 != std::int64_t(target.width) * 3 ||
    std::int64_t(source.rows) * 2 != std::int64_t(target.height) * 3 ||
    source.cols % 3 != 0 || source.rows % 3 != 0) {
    cv::resize(source, output, target, 0, 0, cv::INTER_AREA);
    return output;
  }
  output.create(target, CV_8UC3);
  cv::parallel_for_(cv::Range(0, source.rows / 3), [&](const cv::Range & range) {
    for (int block_y = range.start; block_y < range.end; ++block_y) {
      const auto * r0 = source.ptr<uchar>(block_y * 3);
      const auto * r1 = source.ptr<uchar>(block_y * 3 + 1);
      const auto * r2 = source.ptr<uchar>(block_y * 3 + 2);
      auto * top = output.ptr<uchar>(block_y * 2);
      auto * bottom = output.ptr<uchar>(block_y * 2 + 1);
      int block_x = 0;
#if defined(__aarch64__) && defined(__ARM_NEON)
      for (; block_x + 16 <= source.cols / 3; block_x += 16) {
        const auto a = phases(r0 + std::size_t(block_x) * 9), b = phases(r1 + std::size_t(block_x) * 9), c = phases(r2 + std::size_t(block_x) * 9);
        uint8x16x3_t top0{}, top1{}, bottom0{}, bottom1{};
        for (int channel = 0; channel < 3; ++channel) {
          const auto tl = weighted(a.v[channel][0], a.v[channel][1], b.v[channel][0], b.v[channel][1], 4,2,2,1);
          const auto tr = weighted(a.v[channel][1], a.v[channel][2], b.v[channel][1], b.v[channel][2], 2,4,1,2);
          const auto bl = weighted(b.v[channel][0], b.v[channel][1], c.v[channel][0], c.v[channel][1], 2,1,4,2);
          const auto br = weighted(b.v[channel][1], b.v[channel][2], c.v[channel][1], c.v[channel][2], 1,2,2,4);
          const auto t = vzipq_u8(tl, tr), d = vzipq_u8(bl, br);
          top0.val[channel] = t.val[0]; top1.val[channel] = t.val[1];
          bottom0.val[channel] = d.val[0]; bottom1.val[channel] = d.val[1];
        }
        vst3q_u8(top + std::size_t(block_x) * 6, top0); vst3q_u8(top + std::size_t(block_x) * 6 + 48, top1);
        vst3q_u8(bottom + std::size_t(block_x) * 6, bottom0); vst3q_u8(bottom + std::size_t(block_x) * 6 + 48, bottom1);
      }
#endif
      for (; block_x < source.cols / 3; ++block_x) {
        for (int channel = 0; channel < 3; ++channel) {
          const std::size_t x = std::size_t(block_x) * 9 + channel, out = std::size_t(block_x) * 6 + channel;
          top[out] = (4*r0[x]+2*r0[x+3]+2*r1[x]+r1[x+3]+4)/9;
          top[out+3] = (2*r0[x+3]+4*r0[x+6]+r1[x+3]+2*r1[x+6]+4)/9;
          bottom[out] = (2*r1[x]+r1[x+3]+4*r2[x]+2*r2[x+3]+4)/9;
          bottom[out+3] = (r1[x+3]+2*r1[x+6]+2*r2[x+3]+4*r2[x+6]+4)/9;
        }
      }
    }
  }, std::max(1.0, double(output.total()) / 65536.0));
  return output;
}

Line normalizeLine(double a, double b, double c)
{
  Line l;
  const double n = std::sqrt(a * a + b * b);
  if (n < 1e-9) {return Line{1, 0, 0};}
  l.a = a / n; l.b = b / n; l.c = c / n;
  return l;
}

Line lineThrough(const cv::Point2f & p, const cv::Point2f & q)
{
  const double dx = q.x - p.x, dy = q.y - p.y;
  return normalizeLine(-dy, dx, dy * p.x - dx * p.y);
}

double pointLineDistance(const Line & l, const cv::Point2f & p)
{
  // 法线已归一化，所以残差可直接与 fit_outlier_px 比较，单位是当前处理图像素。
  return std::abs(l.a * p.x + l.b * p.y + l.c);
}

// 一致性初值：按 1/4、1/3、1/2 边长间距取点对连线，取 fit_outlier_px 带内点数最多（同数取残差和最小）的直线。
// 残差中位数剔除对集中在一端的污染（凸包截角处的斜点、贴边物块）没有抵抗力，会把整条线带歪；
// 一致性初值让拟合跟随最长的共线段。点按分箱顺序排列，点对数随点数线性增长。
std::vector<cv::Point2f> consensusInliers(const std::vector<cv::Point2f> & pts, double band)
{
  const size_t n = pts.size();
  size_t best_count = 0;
  double best_cost = 0;
  Line best;
  size_t last_gap = 0;
  for (size_t gap : {std::max<size_t>(1, n / 4), std::max<size_t>(1, n / 3), std::max<size_t>(1, n / 2)}) {
    if (gap == last_gap) {continue;}
    last_gap = gap;
    for (size_t i = 0; i + gap < n; ++i) {
      const auto delta = pts[i + gap] - pts[i];
      if (delta.ddot(delta) < 1.0) {continue;}
      const Line line = lineThrough(pts[i], pts[i + gap]);
      size_t count = 0;
      double cost = 0;
      for (const auto & p : pts) {
        const double d = pointLineDistance(line, p);
        if (d <= band) {++count; cost += d;}
      }
      if (count > best_count || (count == best_count && cost < best_cost)) {
        best_count = count; best_cost = cost; best = line;
      }
    }
  }
  if (best_count == 0) {return pts;}
  std::vector<cv::Point2f> inliers;
  inliers.reserve(best_count);
  for (const auto & p : pts) {
    if (pointLineDistance(best, p) <= band) {inliers.push_back(p);}
  }
  return inliers;
}

// 一致性初值 + 总最小二乘／主成分直线拟合：用较小特征值方向作法线，逐轮剔除残差离群点。
bool fitLineRobust(
  const std::vector<cv::Point2f> & pts, const FieldConfig & cfg, Line & out,
  int & inliers, double pixel_scale)
{
  inliers = 0;
  if (static_cast<int>(pts.size()) < cfg.min_side_points) {return false;}
  std::vector<cv::Point2f> P = consensusInliers(pts, cfg.fit_outlier_px * pixel_scale);
  if (static_cast<int>(P.size()) < cfg.min_side_inliers) {return false;}
  Line line;
  std::vector<double> res;
  std::vector<cv::Point2f> keep;
  res.reserve(P.size());
  keep.reserve(P.size());
  for (int it = 0; it < std::max(1, cfg.fit_iterations); ++it) {
    const cv::Scalar mean = cv::mean(P);
    cv::Matx22d cov = cv::Matx22d::zeros();
    for (const auto & p : P) {
      const double dx = p.x - mean[0], dy = p.y - mean[1];
      cov(0, 0) += dx * dx;
      cov(0, 1) += dx * dy;
      cov(1, 1) += dy * dy;
    }
    cov(1, 0) = cov(0, 1);
    const double divisor = std::max<std::size_t>(P.size() - 1, 1);
    cov /= divisor;
    cv::Vec2d eigenvalues;
    cv::Matx22d eigenvectors;
    cv::eigen(cov, eigenvalues, eigenvectors);
    const double nx = eigenvectors(1, 0), ny = eigenvectors(1, 1);  // 最小特征值方向为法线
    line = normalizeLine(nx, ny, -(nx * mean[0] + ny * mean[1]));
    res.clear();
    for (const auto & p : P) {
      res.push_back(pointLineDistance(line, p));
    }
    const double med = upperMedian(res);
    // 用残差中位数自适应裁掉离群点；fit_outlier_px 是下限，保留胶带厚度造成的小偏差。
    const double thr = std::max(cfg.fit_outlier_px * pixel_scale, 2.5 * med);
    keep.clear();
    for (size_t i = 0; i < P.size(); ++i) {
      if (res[i] <= thr) {keep.push_back(P[i]);}}
    if (static_cast<int>(keep.size()) < cfg.min_side_points || keep.size() == P.size()) {break;}
    P.swap(keep);
  }
  out = line;
  // 最后回到原始点集统计内点，避免迭代删点后把稀疏边误记成拥有足够实测证据。
  const double inlier_band = std::max(cfg.fit_outlier_px, kMinInlierBandPx) * pixel_scale;
  for (const auto & p : pts) {
    if (pointLineDistance(line, p) <= inlier_band) {++inliers;}
  }
  return true;
}

cv::Point2f intersectLines(const Line & l1, const Line & l2, bool & ok)
{
  const double det = l1.a * l2.b - l2.a * l1.b;
  ok = false;
  if (!std::isfinite(det) || std::abs(det) < 1e-9) {return {};}
  const auto x = static_cast<float>((l1.b * l2.c - l2.b * l1.c) / det);
  const auto y = static_cast<float>((l2.a * l1.c - l1.a * l2.c) / det);
  ok = std::isfinite(x) && std::isfinite(y);
  return ok ? cv::Point2f(x, y) : cv::Point2f{};
}

double polyArea(const std::vector<cv::Point2f> & q)
{
  double s = 0;
  for (size_t i = 0; i < q.size(); ++i) {
    const cv::Point2f & p = q[i];
    const cv::Point2f & r = q[(i + 1) % q.size()];
    s += p.x * r.y - r.x * p.y;
  }
  return std::abs(s) * 0.5;
}

double dist(const cv::Point2f & p, const cv::Point2f & q) {return cv::norm(p - q);}

bool isConvexQuad(const std::vector<cv::Point2f> & q)
{
  if (q.size() != 4) {return false;}
  bool pos = true, neg = true;
  for (size_t i = 0; i < q.size(); ++i) {
    const cv::Point2f & p = q[i];
    const cv::Point2f & r = q[(i + 1) % q.size()];
    const cv::Point2f & n = q[(i + 2) % q.size()];
    const double cross = (r.x - p.x) * (n.y - r.y) - (r.y - p.y) * (n.x - r.x);
    if (!std::isfinite(cross)) {return false;}
    if (cross <= 1e-6) {pos = false;}
    if (cross >= -1e-6) {neg = false;}
  }
  return pos || neg;
}

std::pair<double, double> quadSize(const std::vector<cv::Point2f> & q)
{
  const double w = 0.5 * (dist(q[0], q[1]) + dist(q[3], q[2]));
  const double h = 0.5 * (dist(q[1], q[2]) + dist(q[0], q[3]));
  return {std::max(w, h), std::min(w, h)};
}


// 两个四边形的"跳变程度": 平均角点距离 / 对角线长度
double quadJumpRatio(const std::vector<cv::Point2f> & a, const std::vector<cv::Point2f> & b)
{
  if (a.size() != 4 || b.size() != 4) {return 1e9;}
  double d = 0;
  for (int i = 0; i < 4; ++i) {
    d += cv::norm(a[i] - b[i]);
  }
  d /= 4.0;
  // 归一化基准取第一个参数的对角线，因此交换 a、b 后数值未必完全相同。
  const double diag = cv::norm(a[0] - a[2]);
  return diag > 1e-6 ? d / diag : 1e9;
}

}  // namespace vision_field::detail
