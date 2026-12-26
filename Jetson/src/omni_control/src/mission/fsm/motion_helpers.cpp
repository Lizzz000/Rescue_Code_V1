#include "omni_control/mission/fsm/mission_fsm.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace omni_control_mission
{

double OmniMissionStateMachine::wrapAngle(double rad)
{
  if (!std::isfinite(rad)) {
    return 0.0;
  }
  return std::remainder(rad, 2.0 * kPi);
}

double OmniMissionStateMachine::clampAbs(double v, double limit)
{
  if (!std::isfinite(v) || !(limit > 0.0)) {
    return 0.0;
  }
  return std::max(-limit, std::min(limit, v));
}

Twist2D OmniMissionStateMachine::holonomic(
  double dx, double dy, double yaw, double dyaw) const
{
  const double wz = clampAbs(cfg_.nav_kp_yaw * dyaw, cfg_.nav_max_wz_rad_s);
  if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(yaw)) {
    return {0.0, 0.0, wz};
  }
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double ex_b = c * dx + s * dy;
  const double ey_b = -s * dx + c * dy;
  // 同比例限速，避免斜向移动时两个分量分别饱和，把直线路径拉成弧线。
  const double distance = std::hypot(dx, dy);
  if (!std::isfinite(distance)) {
    return {0.0, 0.0, wz};
  }
  double gain = cfg_.nav_kp_xy;
  if (distance > 0.0 && gain * distance > cfg_.nav_max_speed_mps) {
    gain = std::max(0.0, cfg_.nav_max_speed_mps) / distance;
  }
  return {gain * ex_b, gain * ey_b, wz};
}

bool OmniMissionStateMachine::driveTo(
  MissionOutput & out, const Pose2D & pose, double x, double y, double yaw, bool require_yaw) const
{
  if (!pose.valid || !std::isfinite(pose.x_m) || !std::isfinite(pose.y_m) ||
    !std::isfinite(pose.yaw_rad) || !std::isfinite(x) || !std::isfinite(y) ||
    !std::isfinite(yaw))
  {
    out.twist = {};
    return false;
  }
  const double dx = x - pose.x_m;
  const double dy = y - pose.y_m;
  const double dyaw = require_yaw ? wrapAngle(yaw - pose.yaw_rad) : 0.0;
  const double dist = std::hypot(dx, dy);
  if (!std::isfinite(dist)) {
    out.twist = {};
    return false;
  }
  const bool pos_ok = dist <= cfg_.nav_pos_tol_m;
  const bool yaw_ok = !require_yaw || std::fabs(dyaw) <= cfg_.nav_yaw_tol_rad;
  out.publish_twist = true;
  if (pos_ok && yaw_ok) {
    out.twist = {};
    return true;
  }
  out.twist = holonomic(dx, dy, pose.yaw_rad, dyaw);
  return false;
}

void OmniMissionStateMachine::clampArenaGoal(double & x, double & y) const
{
  const double extent = cfg_.arena_half_extent_m;
  if (std::isfinite(extent) && extent > 0.0) {
    x = std::max(-extent, std::min(extent, x));
    y = std::max(-extent, std::min(extent, y));
  }
  if (!cfg_.avoid_opponent_safe_zone || !cfg_.safe_zone_pose.valid) {
    return;
  }
  // 对方安全区贴在场地纵轴中段。红方不进入 x>0.85，蓝方不进入 x<-0.85。
  constexpr double kOpponentX = 0.85;
  constexpr double kOpponentHalfY = 0.50;
  if (cfg_.safe_zone_pose.x_m < 0.0) {
    if (x > kOpponentX && std::fabs(y) < kOpponentHalfY) {
      x = kOpponentX;
    }
  } else if (cfg_.safe_zone_pose.x_m > 0.0) {
    if (x < -kOpponentX && std::fabs(y) < kOpponentHalfY) {
      x = -kOpponentX;
    }
  }
}

double OmniMissionStateMachine::arenaFacingYaw() const
{
  const double dx = cfg_.pile_x_m - cfg_.safe_zone_pose.x_m;
  const double dy = cfg_.pile_y_m - cfg_.safe_zone_pose.y_m;
  if (std::hypot(dx, dy) > 1e-6) {
    return std::atan2(dy, dx);
  }
  return wrapAngle(cfg_.safe_zone_pose.yaw_rad + kPi);
}

void OmniMissionStateMachine::patrolGoal(double & x, double & y, double & yaw) const
{
  const double facing = arenaFacingYaw();
  double radius = std::max(cfg_.center_search_standoff_m, 0.25);
  if (state_ == MissionState::RoiFailRecovery) {
    // 对准失败后从堆边向外留出夹取视距，让近侧物块重新进入画面。
    double forward, left;
    if (cfg_.camera.imageToBody(cfg_.cargo_target_x, cfg_.cargo_target_y, forward, left)) {
      radius += std::max(0.0, forward);
    }
  }
  const double offsets[3] = {0.9, -0.9, 0.0};
  const double azimuth = facing + offsets[search_.patrol_slot % 3U];
  x = cfg_.pile_x_m - radius * std::cos(azimuth);
  y = cfg_.pile_y_m - radius * std::sin(azimuth);
  yaw = wrapAngle(azimuth);
  clampArenaGoal(x, y);
}

void OmniMissionStateMachine::applyCargoScan(MissionOutput & out, const Pose2D & pose)
{
  out.publish_twist = true;
  out.twist.vx = 0.0;
  out.twist.vy = 0.0;
  if (!(cfg_.safe_zone_pose.valid && pose.valid)) {
    out.twist.wz = cfg_.scan_wz_rad_s;
    return;
  }
  // 朝向物块堆，只在扇区内往复，不转回出发区。
  const double arena_yaw = arenaFacingYaw();
  const double rel = wrapAngle(pose.yaw_rad - arena_yaw);
  if (rel > cfg_.scan_half_sector_rad) {
    search_.scan_dir = -1.0;
  } else if (rel < -cfg_.scan_half_sector_rad) {
    search_.scan_dir = 1.0;
  }
  out.twist.wz = search_.scan_dir * cfg_.scan_wz_rad_s;
}

double OmniMissionStateMachine::holdYaw(const Pose2D & pose) const
{
  if (!pose.valid || !cfg_.safe_zone_pose.valid) {
    return 0.0;
  }
  return wrapAngle(cfg_.safe_zone_pose.yaw_rad - pose.yaw_rad);
}

void OmniMissionStateMachine::halfGoal(double & x, double & y, double & yaw) const
{
  const double lateral = delivery_.drop_side == DropSide::Right ?
    cfg_.right_half_lateral_offset_m : cfg_.left_half_lateral_offset_m;
  const double psi = cfg_.safe_zone_pose.yaw_rad;
  x = cfg_.safe_zone_pose.x_m - lateral * std::sin(psi);
  y = cfg_.safe_zone_pose.y_m + lateral * std::cos(psi);
  yaw = psi;
}

void OmniMissionStateMachine::centerGoal(double & x, double & y, double & yaw) const
{
  const double dx = cfg_.safe_zone_pose.x_m - cfg_.pile_x_m;
  const double dy = cfg_.safe_zone_pose.y_m - cfg_.pile_y_m;
  const double length = std::hypot(dx, dy);
  double ux = std::cos(cfg_.safe_zone_pose.yaw_rad);
  double uy = std::sin(cfg_.safe_zone_pose.yaw_rad);
  if (length > 1e-6) {
    ux = dx / length;
    uy = dy / length;
  }
  x = cfg_.pile_x_m + ux * cfg_.center_search_standoff_m;
  y = cfg_.pile_y_m + uy * cfg_.center_search_standoff_m;
  yaw = arenaFacingYaw();
  clampArenaGoal(x, y);
}

bool OmniMissionStateMachine::confirmAlignment(std::uint64_t seq, std::uint32_t required)
{
  // 控制循环可以复用最近的测量来伺服，但一帧只能确认一次。
  if (seq == delivery_.last_align_seq) {
    return false;
  }
  delivery_.last_align_seq = seq;
  return ++delivery_.align_confirm_count >= required;
}

bool OmniMissionStateMachine::alignedNorm(double ex, double ey) const
{
  return std::fabs(ex) <= cfg_.zone_align_tol_x && std::fabs(ey) <= cfg_.zone_align_tol_y;
}

}  // namespace omni_control_mission
