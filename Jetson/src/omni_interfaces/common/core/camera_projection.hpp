#pragma once

#include <cmath>

namespace rescue
{

// 夹取前的选块预测与闭爪后的验收使用同一物理范围，单位为米。
struct GripperRegion
{
  double x_min_m{0.08};
  double x_max_m{0.20};
  double half_width_m{0.045};

  bool contains(double forward, double left) const
  {
    return forward >= x_min_m && forward <= x_max_m && std::abs(left) <= half_width_m;
  }
};

// 车体系到图像的投影。x 向前、y 向左、z 向上；pitch 向下为正。
struct CameraProjection
{
  double fx_px{780.0};
  double fy_px{780.0};
  double cx_px{967.392};
  double cy_px{540.0};
  double x_m{0.05};
  double y_m{0.0};
  double z_m{0.25};
  double pitch_rad{0.7167464306780242};
  double image_width_px{1920.0};
  double image_height_px{1080.0};
  // 检测框中心所在水平面，物块中心约高出地面 3 cm。
  double plane_z_m{0.03};

  bool validProjection() const
  {
    return std::isfinite(fx_px) && fx_px > 0.0 &&
           std::isfinite(fy_px) && fy_px > 0.0 &&
           std::isfinite(cx_px) && std::isfinite(cy_px) &&
           std::isfinite(x_m) && std::isfinite(y_m) && std::isfinite(z_m) &&
           std::isfinite(pitch_rad) &&
           std::isfinite(image_width_px) && image_width_px > 0.0 &&
           std::isfinite(image_height_px) && image_height_px > 0.0;
  }

  bool imageToBodyAt(
    double norm_x, double norm_y, double plane_z, double & body_x, double & body_y) const
  {
    if (!validProjection() || !std::isfinite(norm_x) || !std::isfinite(norm_y) ||
      !std::isfinite(plane_z))
    {
      return false;
    }
    const double u = norm_x * image_width_px;
    const double v = norm_y * image_height_px;
    const double x_opt = (u - cx_px) / fx_px;
    const double y_opt = (v - cy_px) / fy_px;
    const double s = std::sin(pitch_rad);
    const double c = std::cos(pitch_rad);
    const double dir_x = y_opt * (-s) + c;
    const double dir_y = -x_opt;
    const double dir_z = y_opt * (-c) - s;
    if (std::fabs(dir_z) < 1e-9) {
      return false;
    }
    const double travel = (plane_z - z_m) / dir_z;
    if (!(travel > 0.0)) {
      return false;
    }
    body_x = x_m + travel * dir_x;
    body_y = y_m + travel * dir_y;
    return std::isfinite(body_x) && std::isfinite(body_y);
  }

  bool imageToBody(double norm_x, double norm_y, double & body_x, double & body_y) const
  {
    return imageToBodyAt(norm_x, norm_y, plane_z_m, body_x, body_y);
  }

  // 目标像素是停靠时看到的地标。先将该向量旋到当前车体系，避免把转向引起的
  // 图像横移当成车身侧移。结果是当前车心到停靠点的前向、左向位移。
  bool dockOffset(
    double image_x, double image_y, double target_x, double target_y, double yaw_error,
    double & forward_m, double & left_m) const
  {
    double seen_x, seen_y, ref_x, ref_y;
    if (!std::isfinite(yaw_error) ||
      !imageToBodyAt(image_x, image_y, 0.0, seen_x, seen_y) ||
      !imageToBodyAt(target_x, target_y, 0.0, ref_x, ref_y))
    {
      return false;
    }
    const double c = std::cos(yaw_error);
    const double s = std::sin(yaw_error);
    forward_m = seen_x - (c * ref_x - s * ref_y);
    left_m = seen_y - (s * ref_x + c * ref_y);
    return std::isfinite(forward_m) && std::isfinite(left_m);
  }

  double opticalDepth(double forward, double height) const
  {
    return std::cos(pitch_rad) * (forward - x_m) - std::sin(pitch_rad) * (height - z_m);
  }

  bool bodyToImageAt(
    double body_x, double body_y, double plane_z, double & norm_x, double & norm_y) const
  {
    if (!validProjection() || !std::isfinite(body_x) || !std::isfinite(body_y) ||
      !std::isfinite(plane_z))
    {
      return false;
    }
    const double px = body_x - x_m;
    const double py = body_y - y_m;
    const double pz = plane_z - z_m;
    const double s = std::sin(pitch_rad);
    const double c = std::cos(pitch_rad);
    const double opt_x = -py;
    const double opt_y = -s * px - c * pz;
    const double opt_z = opticalDepth(body_x, plane_z);
    if (opt_z <= 1e-4) {
      return false;
    }
    norm_x = (fx_px * opt_x / opt_z + cx_px) / image_width_px;
    norm_y = (fy_px * opt_y / opt_z + cy_px) / image_height_px;
    return std::isfinite(norm_x) && std::isfinite(norm_y);
  }

  bool bodyToImage(double body_x, double body_y, double & norm_x, double & norm_y) const
  {
    return bodyToImageAt(body_x, body_y, plane_z_m, norm_x, norm_y);
  }
};

}  // namespace rescue
