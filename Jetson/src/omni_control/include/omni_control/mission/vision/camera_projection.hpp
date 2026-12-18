#pragma once

#include <cmath>

namespace omni_control_mission
{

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

  bool imageToBodyAt(
    double norm_x, double norm_y, double plane_z, double & body_x, double & body_y) const
  {
    if (!std::isfinite(norm_x) || !std::isfinite(norm_y)) {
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
    return true;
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
    if (!imageToBodyAt(image_x, image_y, 0.0, seen_x, seen_y) ||
      !imageToBodyAt(target_x, target_y, 0.0, ref_x, ref_y))
    {
      return false;
    }
    const double c = std::cos(yaw_error);
    const double s = std::sin(yaw_error);
    forward_m = seen_x - (c * ref_x - s * ref_y);
    left_m = seen_y - (s * ref_x + c * ref_y);
    return true;
  }

  bool bodyToImageAt(
    double body_x, double body_y, double plane_z, double & norm_x, double & norm_y) const
  {
    const double px = body_x - x_m;
    const double py = body_y - y_m;
    const double pz = plane_z - z_m;
    const double s = std::sin(pitch_rad);
    const double c = std::cos(pitch_rad);
    const double opt_x = -py;
    const double opt_y = -s * px - c * pz;
    const double opt_z = c * px - s * pz;
    if (opt_z <= 1e-4) {
      return false;
    }
    norm_x = (fx_px * opt_x / opt_z + cx_px) / image_width_px;
    norm_y = (fy_px * opt_y / opt_z + cy_px) / image_height_px;
    return true;
  }

  bool bodyToImage(double body_x, double body_y, double & norm_x, double & norm_y) const
  {
    return bodyToImageAt(body_x, body_y, plane_z_m, norm_x, norm_y);
  }
};

}  // namespace omni_control_mission
