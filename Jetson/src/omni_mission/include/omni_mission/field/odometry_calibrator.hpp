#pragma once

#include <cmath>

namespace omni_mission
{

struct Pose2D
{
  double x_m{0.0};
  double y_m{0.0};
  double yaw_rad{0.0};
  bool valid{false};
};

// 把 STM32 原始里程计映射到场地全局坐标。内存里只存二维刚体 (Δx, Δy, Δψ)。
class OdometryCalibrator
{
public:
  void reset() noexcept
  {
    dx_ = 0.0;
    dy_ = 0.0;
    dpsi_ = 0.0;
    anchored_ = false;
  }

  bool anchored() const noexcept { return anchored_; }

  // 首次视觉对准半区或需要连航向一起校准时，用已知场地位姿求完整刚体变换。
  void anchorFullPose(const Pose2D & raw, const Pose2D & known_arena)
  {
    dpsi_ = wrapAngle(known_arena.yaw_rad - raw.yaw_rad);
    const double c = std::cos(dpsi_);
    const double s = std::sin(dpsi_);
    const double rotated_x = c * raw.x_m - s * raw.y_m;
    const double rotated_y = s * raw.x_m + c * raw.y_m;
    dx_ = known_arena.x_m - rotated_x;
    dy_ = known_arena.y_m - rotated_y;
    anchored_ = true;
  }

  // 保持当前 Δψ（信任 IMU），只平移，使当前原始位姿落到已知场地坐标。
  void recalibratePosition(const Pose2D & raw, double known_arena_x, double known_arena_y)
  {
    const double c = std::cos(dpsi_);
    const double s = std::sin(dpsi_);
    dx_ = known_arena_x - (c * raw.x_m - s * raw.y_m);
    dy_ = known_arena_y - (s * raw.x_m + c * raw.y_m);
    anchored_ = true;
  }

  Pose2D toArenaPose(const Pose2D & raw) const
  {
    Pose2D arena;
    const double c = std::cos(dpsi_);
    const double s = std::sin(dpsi_);
    arena.x_m = c * raw.x_m - s * raw.y_m + dx_;
    arena.y_m = s * raw.x_m + c * raw.y_m + dy_;
    arena.yaw_rad = wrapAngle(raw.yaw_rad + dpsi_);
    arena.valid = raw.valid;
    return arena;
  }

private:
  static double wrapAngle(double rad)
  {
    constexpr double kPi = 3.14159265358979323846;
    while (rad > kPi) {
      rad -= 2.0 * kPi;
    }
    while (rad < -kPi) {
      rad += 2.0 * kPi;
    }
    return rad;
  }

  double dx_{0.0};
  double dy_{0.0};
  double dpsi_{0.0};
  bool anchored_{false};
};

}  // namespace omni_mission
