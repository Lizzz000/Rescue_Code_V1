#pragma once

#include <cmath>

namespace omni_control_mission
{

// 车辆前沿和安全区横边平行，且车体已基本停止转动，才允许累计对准帧。
inline bool parallelToZone(double yaw_error, double yaw_rate, double tolerance)
{
  return std::isfinite(yaw_error) && std::abs(yaw_error) <= tolerance &&
         std::isfinite(yaw_rate) && std::abs(yaw_rate) <= 0.10;
}

}  // namespace omni_control_mission
