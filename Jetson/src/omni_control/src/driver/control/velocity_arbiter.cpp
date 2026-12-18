#include "omni_control/driver/control/velocity_arbiter.hpp"

#include <algorithm>
#include <cmath>

namespace omni_control_driver
{

VelocityArbiter::VelocityArbiter(ArbiterLimits limits)
: limits_(limits)
{
}

void VelocityArbiter::clearCommands() noexcept
{
  teleop_ = {};
  autonomy_ = {};
  has_last_sample_ = false;
  resetRamp();
}

bool VelocityArbiter::setDriveMode(DriveMode mode)
{
  mode_ = mode;
  if (mode_ == DriveMode::Disabled || mode_ == DriveMode::Estop) {
    clearCommands();
  }
  return true;
}

void VelocityArbiter::updateTwist(
  CommandSource source, const Twist2D & twist, Clock::time_point now)
{
  if (mode_ == DriveMode::Disabled || mode_ == DriveMode::Estop) {
    return;
  }
  const Twist2D sanitized = clampTwist(twist);
  switch (source) {
    case CommandSource::Teleop:
      teleop_ = {sanitized, now, true};
      break;
    case CommandSource::Autonomy:
      autonomy_ = {sanitized, now, true};
      break;
    case CommandSource::None:
      break;
  }
}

bool VelocityArbiter::isFresh(
  const Slot & slot, Clock::time_point now, std::chrono::milliseconds timeout) const
{
  return slot.has_value && (now - slot.stamp) <= timeout;
}

ArbitratedCommand VelocityArbiter::sample(Clock::time_point now)
{
  ArbitratedCommand out{};
  out.velocity.seq = ++seq_;

  double dt_s = 0.01;
  if (has_last_sample_) {
    const double dt = std::chrono::duration<double>(now - last_sample_time_).count();
    dt_s = std::max(0.001, std::min(0.1, dt));
  }
  last_sample_time_ = now;
  has_last_sample_ = true;

  if (mode_ == DriveMode::Estop) {
    last_output_ = {};
    out.velocity.mode = ChassisMode::EstopBrake;
    return out;
  }
  if (mode_ == DriveMode::Disabled) {
    last_output_ = {};
    out.velocity.mode = ChassisMode::Disable;
    return out;
  }

  Twist2D target{};
  if (isFresh(teleop_, now, limits_.teleop_timeout)) {
    target = teleop_.twist;
    out.active_source = CommandSource::Teleop;
  } else if (mode_ == DriveMode::Auto && isFresh(autonomy_, now, limits_.cmd_timeout)) {
    target = autonomy_.twist;
    out.active_source = CommandSource::Autonomy;
  }

  // 用两轴所需时间的较大值同步插值，避免斜向起步或制动时偏离目标方向。
  const double dx = target.vx - last_output_.vx;
  const double dy = target.vy - last_output_.vy;
  const double ax = limits_.max_acc_vx_mps2;
  const double ay = limits_.max_acc_vy_mps2;
  const double ramp_s = std::max(ax > 0 ? std::abs(dx) / ax : 0.0,
    ay > 0 ? std::abs(dy) / ay : 0.0);
  if (ramp_s <= dt_s) {
    last_output_.vx = target.vx;
    last_output_.vy = target.vy;
  } else {
    const double fraction = dt_s / ramp_s;
    last_output_.vx += dx * fraction;
    last_output_.vy += dy * fraction;
  }
  last_output_.wz = slewToward(last_output_.wz, target.wz, limits_.max_acc_wz_rad_s2, dt_s);
  last_output_ = clampTwist(last_output_);

  out.velocity.mode = ChassisMode::Enable;
  out.velocity.vx_mps = last_output_.vx;
  out.velocity.vy_mps = last_output_.vy;
  out.velocity.wz_rad_s = last_output_.wz;
  return out;
}

Twist2D VelocityArbiter::clampTwist(const Twist2D & in) const
{
  double vx = std::isfinite(in.vx) ? in.vx : 0.0;
  double vy = std::isfinite(in.vy) ? in.vy : 0.0;
  double wz = std::isfinite(in.wz) ? in.wz : 0.0;

  const double speed = std::hypot(vx, vy);
  if (speed > limits_.max_linear_mps && speed > 1e-9) {
    const double scale = limits_.max_linear_mps / speed;
    vx *= scale;
    vy *= scale;
  }
  wz = std::max(-limits_.max_wz_rad_s, std::min(limits_.max_wz_rad_s, wz));
  return {vx, vy, wz};
}

double VelocityArbiter::slewToward(double current, double target, double max_rate, double dt_s)
{
  if (max_rate <= 0.0) {
    return target;
  }
  const double step = max_rate * dt_s;
  const double delta = target - current;
  if (std::fabs(delta) <= step) {
    return target;
  }
  return current + (delta > 0.0 ? step : -step);
}

}  // namespace omni_control_driver
