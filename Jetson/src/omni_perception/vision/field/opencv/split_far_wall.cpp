// 将远墙立面投影到地面鸟瞰坐标系。
// 只用独立墙面证据复核地面上的宽暗带。
#include "field/opencv/split_measure.hpp"
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace vision_field::detail {

// 隔断与远墙同高。地面两侧都有连续的窄材质芯，而阴影/侧面使暗带看起来偏宽时，
// 再在远墙紫色立面独立查找同一窄黑带。两种材质上的观测都必须来自本帧。
WallProjection wallProjection(const FieldResult & field, const FieldConfig & cfg)
{
  if (field.outline.size() != 4 || field.inner_measured_edges < 2 ||
    field.edge_state[0] != EdgeState::MEASURED || field.edge_state[1] != EdgeState::MEASURED ||
    field.edge_state[3] != EdgeState::MEASURED) {return {};}
  const int w = field.bev.cols, h = field.bev.rows;
  std::vector<cv::Point2f> far{field.outline[0], field.outline[1]};
  if (field.corners.size() != 4 || field.homography.empty()) {return {};}
  const auto denominator = [&](const cv::Point2f & point) {
    const auto * row = field.homography.ptr<double>(2);
    return row[0] * point.x + row[1] * point.y + row[2];
  };
  const double ground = denominator(field.corners[0]);
  if (!std::isfinite(ground) || std::abs(ground) < 1e-9) {return {};}
  for (const auto & point : far) {
    const double depth = denominator(point);
    if (!std::isfinite(depth) || std::abs(depth) < 1e-9 || depth * ground <= 0) {return {};}
  }
  cv::perspectiveTransform(far, far, field.homography);
  const double inner_w = cfg.field_w_m - 2.0 * cfg.wall_thickness_m;
  const double scale = (far[1].x - far[0].x) * inner_w / ((w - 1) * cfg.field_w_m);
  if (!std::isfinite(scale) || scale <= 1) {return {};}
  // 外沿顶角换算到内沿顶面；地面单应中 y=0 是远墙脚。裁掉上沿混色和下沿红底。
  const double far_y = 0.5 * (far[0].y + far[1].y) + scale * cfg.wall_thickness_m * (h - 1) /
    (cfg.field_h_m - 2.0 * cfg.wall_thickness_m);
  if (!std::isfinite(far_y) || far_y < -h || far_y >= 0) {return {};}
  return {scale, far_y};
}

bool confirmedOnFarWall(const cv::Mat & source, const FieldResult & field, const FieldConfig & cfg,
  const SplitMeasurement & ground, double calibrated_width, const WallProjection & projection)
{
  if (source.empty() || projection.scale <= 1) {return false;}
  const int w = field.bev.cols, h = field.bev.rows;
  // 仅用立面中央的一半，两端分别与墙顶和地面混色；投影高度仍来自本帧实测墙角。
  const int y0 = cvRound(0.75 * projection.far_y), y1 = cvRound(0.25 * projection.far_y);
  if (y1 - y0 < kMinRowsFloor) {return false;}
  cv::Mat translation = cv::Mat::eye(3, 3, CV_64F);
  translation.at<double>(1, 2) = -y0;
  cv::Mat wall;
  cv::warpPerspective(source, wall, translation * field.homography, {w, y1 - y0});
  auto wall_cfg = cfg;
  wall_cfg.use_blue_interior = false;
  wall_cfg.red_hue_lo_deg = cfg.purple_hue_lo_deg;
  wall_cfg.red_hue_hi_deg = cfg.purple_hue_hi_deg;
  wall_cfg.red_chroma_ratio_min = cfg.purple_chroma_ratio_min;
  wall_cfg.red_L_min = cfg.purple_L_min;
  // 红底对应 z=0，隔断顶面与远墙顶边处在同一高度；按本帧顶边放大率比较实物宽度。
  wall_cfg.black_width_m *= projection.scale;
  wall_cfg.black_max_width_frac = std::min(0.25, cfg.black_max_width_frac * projection.scale);
  wall_cfg.black_row_lo = 0;
  wall_cfg.black_row_hi = 1;
  const auto mark = measureSplit(wall, wall_cfg, cv::Mat(), nullptr, true);
  if (!mark.valid) {return false;}
  auto aligned = [&](double x, int y) {
      const double ground_x = ground.top_x + (ground.bottom_x - ground.top_x) * y / (h - 1);
      return std::abs(x - ground_x) <= 0.5 * calibrated_width;
    };
  return aligned(mark.top_x, y0) && aligned(mark.bottom_x, y1 - 1);
}


SplitMeasurement detectSplitBlack(const cv::Mat & bev, const FieldConfig & cfg,
  const cv::Mat & source, const FieldResult * field)
{
  return measureSplit(bev, cfg, source, field, false);
}

}  // namespace vision_field::detail
