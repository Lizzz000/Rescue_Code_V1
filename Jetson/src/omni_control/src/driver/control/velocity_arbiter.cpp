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
      // 遥控接管前的自主指令可能比遥控本身更晚过期，交还时不能重放。
      autonomy_ = {};
      teleop_ = {sanitized, now, true};
      break;
    case CommandSource::Autonomy:
      // 只接受接管结束后的新命令，与 sample 的优先级和超时边界一致。
      if (mode_ != DriveMode::Auto || isFresh(teleop_, now, limits_.teleop_timeout)) {return;}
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
    last_accel_ = {};
    out.velocity.mode = ChassisMode::EstopBrake;
    return out;
  }
  if (mode_ == DriveMode::Disabled) {
    last_output_ = {};
    last_accel_ = {};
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
  target = applyMinSpeedFloor(target);

  const double ax = limits_.max_acc_vx_mps2;
  const double ay = limits_.max_acc_vy_mps2;
  if (limits_.max_jerk_linear_mps3 > 0.0 && ax > 0.0 && ay > 0.0) {
    // 二维向量加加速度受限 S 曲线，消除起步、制动与换向时的加速度阶跃。
    const double ex = target.vx - last_output_.vx;
    const double ey = target.vy - last_output_.vy;
    const double e_norm = std::hypot(ex, ey);
    const double j_max = limits_.max_jerk_linear_mps3;
    const double jdt = j_max * dt_s;
    const double a_prev_norm = std::hypot(last_accel_.vx, last_accel_.vy);
    if (e_norm <= 1e-6 && a_prev_norm <= jdt) {
      last_output_.vx = target.vx;
      last_output_.vy = target.vy;
      last_accel_.vx = 0.0;
      last_accel_.vy = 0.0;
    } else {
      double ux = 0.0;
      double uy = 0.0;
      double a_des_x = 0.0;
      double a_des_y = 0.0;
      if (e_norm > 1e-9) {
        ux = ex / e_norm;
        uy = ey / e_norm;
        const double inv_a = std::max(std::fabs(ux) / ax, std::fabs(uy) / ay);
        const double a_dir = inv_a > 1e-9 ? (1.0 / inv_a) : std::min(ax, ay);
        const double a_proj = std::max(0.0, last_accel_.vx * ux + last_accel_.vy * uy);
        const double e_rem = e_norm - 0.5 * a_proj * dt_s;
        const double a_brake = e_rem <= 0.0 ?
          0.0 : std::min(a_dir, 0.5 * (-jdt + std::sqrt(jdt * jdt + 8.0 * j_max * e_rem)));
        a_des_x = ux * a_brake;
        a_des_y = uy * a_brake;
      }
      const double dax = a_des_x - last_accel_.vx;
      const double day = a_des_y - last_accel_.vy;
      const double da_norm = std::hypot(dax, day);
      double a_next_x = a_des_x;
      double a_next_y = a_des_y;
      if (da_norm > jdt && da_norm > 1e-12) {
        const double frac = jdt / da_norm;
        a_next_x = last_accel_.vx + dax * frac;
        a_next_y = last_accel_.vy + day * frac;
      }
      const double a_next_norm = std::hypot(a_next_x, a_next_y);
      if (a_next_norm <= jdt && a_prev_norm <= jdt &&
        e_norm <= 0.5 * (a_prev_norm + jdt) * dt_s)
      {
        last_output_.vx = target.vx;
        last_output_.vy = target.vy;
        last_accel_.vx = 0.0;
        last_accel_.vy = 0.0;
      } else {
        last_output_.vx += 0.5 * (last_accel_.vx + a_next_x) * dt_s;
        last_output_.vy += 0.5 * (last_accel_.vy + a_next_y) * dt_s;
        last_accel_.vx = a_next_x;
        last_accel_.vy = a_next_y;
      }
    }
  } else if (ax > 0.0 && ay > 0.0) {
    // 用两轴所需时间的较大值同步插值，避免斜向起步或制动时偏离目标方向。
    const double dx = target.vx - last_output_.vx;
    const double dy = target.vy - last_output_.vy;
    const double ramp_s = std::max(std::abs(dx) / ax, std::abs(dy) / ay);
    if (ramp_s <= dt_s) {
      last_output_.vx = target.vx;
      last_output_.vy = target.vy;
    } else {
      const double fraction = dt_s / ramp_s;
      last_output_.vx += dx * fraction;
      last_output_.vy += dy * fraction;
    }
    last_accel_.vx = 0.0;
    last_accel_.vy = 0.0;
  } else {
    last_output_.vx = slewToward(last_output_.vx, target.vx, ax, dt_s);
    last_output_.vy = slewToward(last_output_.vy, target.vy, ay, dt_s);
    last_accel_.vx = 0.0;
    last_accel_.vy = 0.0;
  }

  const double az = limits_.max_acc_wz_rad_s2;
  if (limits_.max_jerk_wz_rad_s3 > 0.0 && az > 0.0) {
    const double ew = target.wz - last_output_.wz;
    const double ew_abs = std::fabs(ew);
    const double j_max = limits_.max_jerk_wz_rad_s3;
    const double jdt = j_max * dt_s;
    const double a_prev_abs = std::fabs(last_accel_.wz);
    if (ew_abs <= 1e-6 && a_prev_abs <= jdt) {
      last_output_.wz = target.wz;
      last_accel_.wz = 0.0;
    } else {
      const double sign = ew >= 0.0 ? 1.0 : -1.0;
      const double a_proj = std::max(0.0, last_accel_.wz * sign);
      const double e_rem = ew_abs - 0.5 * a_proj * dt_s;
      const double a_brake = e_rem <= 0.0 ?
        0.0 : std::min(az, 0.5 * (-jdt + std::sqrt(jdt * jdt + 8.0 * j_max * e_rem)));
      const double a_des = ew != 0.0 ? sign * a_brake : 0.0;
      const double daw = a_des - last_accel_.wz;
      const double a_next = (std::fabs(daw) <= jdt) ? a_des : (last_accel_.wz + (daw > 0.0 ? jdt : -jdt));
      if (std::fabs(a_next) <= jdt && a_prev_abs <= jdt &&
        ew_abs <= 0.5 * (a_prev_abs + jdt) * dt_s)
      {
        last_output_.wz = target.wz;
        last_accel_.wz = 0.0;
      } else {
        last_output_.wz += 0.5 * (last_accel_.wz + a_next) * dt_s;
        last_accel_.wz = a_next;
      }
    }
  } else {
    last_output_.wz = slewToward(last_output_.wz, target.wz, az, dt_s);
    last_accel_.wz = 0.0;
  }

  const double raw_speed = std::hypot(last_output_.vx, last_output_.vy);
  const double raw_wz = last_output_.wz;
  last_output_ = clampTwist(last_output_);
  if (raw_speed > limits_.max_linear_mps && raw_speed > 1e-9) {
    if (limits_.max_linear_mps <= 1e-9) {
      last_accel_.vx = 0.0;
      last_accel_.vy = 0.0;
    } else {
      const double rx = last_output_.vx / limits_.max_linear_mps;
      const double ry = last_output_.vy / limits_.max_linear_mps;
      const double radial = last_accel_.vx * rx + last_accel_.vy * ry;
      if (radial > 0.0) {
        last_accel_.vx -= radial * rx;
        last_accel_.vy -= radial * ry;
      }
    }
  }
  if (std::fabs(raw_wz) > limits_.max_wz_rad_s && (last_accel_.wz * raw_wz > 0.0)) {
    last_accel_.wz = 0.0;
  }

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

Twist2D VelocityArbiter::applyMinSpeedFloor(const Twist2D & in) const
{
  constexpr double kMotionEps = 1e-3;
  Twist2D out = in;
  double lin = std::hypot(out.vx, out.vy);
  const double wz_abs = std::fabs(out.wz);
  const bool wz_moving = wz_abs >=
    (limits_.min_wz_rad_s > 0.0 ? limits_.min_wz_rad_s : kMotionEps);
  // 仅在底盘尚未克服静摩擦滚动时按原方向抬升最小线速度/角速度，避免直行微调纠偏时左右摆动。
  if (limits_.min_linear_mps > 0.0 && lin > kMotionEps && lin < limits_.min_linear_mps &&
    !wz_moving)
  {
    const double floor_lin = std::min(limits_.min_linear_mps, limits_.max_linear_mps);
    if (floor_lin > lin) {
      const double scale = floor_lin / lin;
      out.vx *= scale;
      out.vy *= scale;
      lin = floor_lin;
    }
  }
  const bool lin_moving = lin >=
    (limits_.min_linear_mps > 0.0 ? limits_.min_linear_mps : kMotionEps);
  if (limits_.min_wz_rad_s > 0.0 && wz_abs > kMotionEps && wz_abs < limits_.min_wz_rad_s &&
    !lin_moving)
  {
    const double floor_wz = std::min(limits_.min_wz_rad_s, limits_.max_wz_rad_s);
    if (floor_wz > wz_abs) {
      out.wz = std::copysign(floor_wz, out.wz);
    }
  }
  return out;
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
