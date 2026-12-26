#pragma once
// 外沿和内沿拟合共用的单位法线与像素距离。
// 外沿在处理图拟合，内沿在鸟瞰图拟合时显式传入法向尺度。
#include "field/opencv/algorithm.hpp"

namespace vision_field::detail {
struct Line
{
  double a = 1, b = 0, c = 0;     // ax + by + c = 0, a^2+b^2 = 1
};

// 内点计数带宽下限（像素）：胶带边缘的亚像素抖动与 JPEG 振铃约 ±1.5 px。
inline constexpr double kMinInlierBandPx = 3.0;

Line normalizeLine(double a, double b, double c);
Line lineThrough(const cv::Point2f & p, const cv::Point2f & q);
double pointLineDistance(const Line & l, const cv::Point2f & p);
bool fitLineRobust(
  const std::vector<cv::Point2f> & pts, const FieldConfig & cfg, Line & out,
  int & inliers, double pixel_scale = 1.0);
cv::Point2f intersectLines(const Line & l1, const Line & l2, bool & ok);

}  // namespace vision_field::detail
