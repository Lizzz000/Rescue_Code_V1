#pragma once

#include <cmath>
#include <cstdint>

namespace omni_control_mission
{

struct Pose2D
{
  double x_m{0.0};
  double y_m{0.0};
  double yaw_rad{0.0};
  bool valid{false};
};

// 用视觉停靠位求二维刚体变换。旋转只在标定航向时更新。
class OdometryCalibrator
{
public:
  void reset() noexcept
  {
    *this = OdometryCalibrator{};
  }

  bool anchored() const noexcept { return anchored_; }

  // 首次视觉对准半区或需要连航向一起校准时，用已知场地位姿求完整刚体变换。
  void anchorFullPose(const Pose2D & raw, const Pose2D & known_arena)
  {
    if (!finite(raw) || !finite(known_arena)) {return;}
    dpsi_ = wrapAngle(known_arena.yaw_rad - raw.yaw_rad);
    cos_yaw_ = std::cos(dpsi_);
    sin_yaw_ = std::sin(dpsi_);
    recalibratePosition(raw, known_arena.x_m, known_arena.y_m);
  }

  // 保持当前 Δψ（信任 IMU），只平移，使当前原始位姿落到已知场地坐标。
  void recalibratePosition(const Pose2D & raw, double known_arena_x, double known_arena_y)
  {
    if (!finite(raw) || !std::isfinite(known_arena_x) || !std::isfinite(known_arena_y)) {return;}
    dx_ = known_arena_x - (cos_yaw_ * raw.x_m - sin_yaw_ * raw.y_m);
    dy_ = known_arena_y - (sin_yaw_ * raw.x_m + cos_yaw_ * raw.y_m);
    anchored_ = true;
  }

  Pose2D toArenaPose(const Pose2D & raw) const
  {
    Pose2D arena;
    arena.x_m = cos_yaw_ * raw.x_m - sin_yaw_ * raw.y_m + dx_;
    arena.y_m = sin_yaw_ * raw.x_m + cos_yaw_ * raw.y_m + dy_;
    arena.yaw_rad = wrapAngle(raw.yaw_rad + dpsi_);
    arena.valid = anchored_ && raw.valid && finite(raw) && finite(arena);
    return arena;
  }

private:
  static bool finite(const Pose2D & pose)
  {
    return std::isfinite(pose.x_m) && std::isfinite(pose.y_m) && std::isfinite(pose.yaw_rad);
  }

  static double wrapAngle(double rad)
  {
    constexpr double kPi = 3.14159265358979323846;
    if (!std::isfinite(rad)) {
      return 0.0;
    }
    return std::remainder(rad, 2.0 * kPi);
  }

  double dx_{0.0};
  double dy_{0.0};
  double dpsi_{0.0};
  double cos_yaw_{1.0};
  double sin_yaw_{0.0};
  bool anchored_{false};
};

}  // namespace omni_control_mission
