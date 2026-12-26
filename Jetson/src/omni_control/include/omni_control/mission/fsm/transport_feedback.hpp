#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include "omni_control/mission/fsm/mission_fsm.hpp"

namespace omni_control_mission
{
// 只修正自主任务的设定值。最终速度、加速度、jerk 和急停仍由底盘仲裁器约束。
class TransportFeedback
{
public:
  void reset() { *this = {}; }

  bool expired(double now_s) const
  {
    if (!std::isfinite(now_s)) {
      return true;
    }
    return received_ && (now_s < arrival_ || now_s - arrival_ >= 0.20);
  }

  void observe(std::uint32_t stamp_ms, double now_s, Twist2D wheels, double gyro,
    bool imu_ready, bool autonomous)
  {
    if (!std::isfinite(wheels.vx) || !std::isfinite(wheels.vy) ||
      !std::isfinite(wheels.wz) || !std::isfinite(now_s))
    {
      reset();
      return;
    }
    double dt = 0.0;
    if (received_ && now_s >= arrival_ && now_s - arrival_ < 0.25) {
      const auto delta = static_cast<std::int32_t>(stamp_ms - stamp_);
      if (delta <= 0 && delta >= -50) {return;}
      if (delta > 0 && delta < 250) {
        dt = delta * 0.001;
        // 两端时钟不同步，只估算相对最快到达路径新增的排队时间，允许少量时钟漂移。
        // 排队估计只用于降速。正常到帧时逐步遗忘抖动，避免晶振频差积成永久失联。
        const double interval = now_s - arrival_;
        backlog_ = std::clamp(backlog_ * std::exp(-interval / 0.5) +
          interval - dt / 0.98, 0.0, 0.25);
      }
    }
    if (dt == 0.0) {reset();}
    received_ = true;
    arrival_ = now_s;
    stamp_ = stamp_ms;
    wheels_ = wheels;
    gyro_ = gyro;
    trusted_ = autonomous && imu_ready && std::isfinite(gyro);
    if (!trusted_) {
      slip_ = 0.0;
      clearLoad();
      return;
    }
    // 轮速逆解与陀螺仪的差只能提示转向滑移，不能观测三轮共同的平移空转。
    const double residual = std::abs(wheels.wz - gyro);
    const double risk = std::clamp((residual - 0.12) / 0.55, 0.0, 1.0);
    const double tau = risk > slip_ ? 0.065 : 0.30;
    slip_ += (risk - slip_) * (1.0 - std::exp(-dt / tau));
  }

  Twist2D apply(Twist2D request, MissionState state, bool loaded, double now_s,
    const MissionConfig & cfg)
  {
    if (!std::isfinite(now_s) || !std::isfinite(request.vx) ||
      !std::isfinite(request.vy) || !std::isfinite(request.wz))
    {
      clearLoad();
      return {};
    }
    const double speed = std::hypot(request.vx, request.vy);
    if (!std::isfinite(speed)) {
      clearLoad();
      return {};
    }
    const double delay_s = cfg.command_delay_s;
    const double max_speed = cfg.nav_max_speed_mps;
    const double age = received_ ? now_s - arrival_ + backlog_ : 0.0;
    const double dt = has_last_control_ ? (now_s - last_control_) : 0.0;
    last_control_ = now_s;
    has_last_control_ = true;
    const bool navigation = state == MissionState::NavToSafeZone ||
      state == MissionState::ReturnToCenter;
    if (expired(now_s)) {
      clearLoad();
      return {};
    }
    // 坡前轮速不能代表推进距离，投放由视觉控制，退坡只保持航向。
    if (state == MissionState::VisualReleaseRetreat) {
      clearLoad();
      return request;
    }
    const double freshness = std::clamp((0.20 - age) / 0.12, 0.0, 1.0);
    double scale = freshness * (1.0 - 0.45 * slip_);
    double turn = freshness * (1.0 - 0.55 * slip_);
    if (loaded && navigation) {
      // 持物转弯时限制横向加速度 v·ω，保留原平移方向。
      const double lateral = speed * std::abs(request.wz);
      if (lateral > 0.65) {scale *= 0.65 / lateral;}
    }
    const bool pickup = state == MissionState::SearchAndServoCargo;
    const bool docking = state == MissionState::AlignSafeHalfZone;
    if ((navigation || pickup || docking) && trusted_ && age < 0.08) {
      // 接近停靠点时按当前同向速度预留延迟距离。禁止预测越过零点或抬高反向指令。
      const double horizon = delay_s + age;
      if (speed > 0.0 && speed < 0.6 * max_speed) {
        const double along = (request.vx * wheels_.vx + request.vy * wheels_.vy) / speed;
        double gain = cfg.nav_kp_xy;
        if (pickup) {gain = cfg.servo_kp_cargo;}
        if (docking) {gain = cfg.servo_kp_zone;}
        scale *= 1.0 - std::clamp(gain * horizon * along / speed, 0.0, 0.25);
      }
      if (!pickup && std::abs(request.wz) < 0.8 && request.wz * gyro_ > 0.0) {
        turn *= 1.0 - std::clamp(cfg.nav_kp_yaw * horizon * gyro_ / request.wz, 0.0, 0.30);
      }
    }

    // 起步、转弯、堵转、换向、反馈积压或打滑时，速度差不能作为阻力证据。
    const double along = speed > 0.0 ?
      (request.vx * wheels_.vx + request.vy * wheels_.vy) / speed : 0.0;
    const double cross = std::abs(request.vx * wheels_.vy - request.vy * wheels_.vx);
    if (!loaded || !navigation || !trusted_ || dt <= 0.0 || dt > 0.08 ||
      age > 0.05 || slip_ > 0.03 || speed < 0.16 || scale < 0.999 ||
      std::abs(request.wz) > 0.20 || std::abs(wheels_.wz) > 0.30 ||
      along < 0.55 * speed || along >= speed || cross > 0.15 * speed * speed)
    {
      clearLoad();
    } else {
      if (state != stable_state_ ||
        std::hypot(request.vx - reference_.vx, request.vy - reference_.vy) > 0.015)
      {
        clearLoad();
        reference_ = request;
        stable_state_ = state;
      }
      stable_s_ += dt;
      if (stable_s_ >= 0.18 + delay_s) {
        const double deficit = std::max(0.0, speed - along - 0.004);
        boost_ += (deficit - boost_) * (1.0 - std::exp(-dt / 0.12));
        const double headroom = std::max(0.0, max_speed - speed);
        scale += std::min({boost_, cfg.load_boost_limit * speed, headroom}) / speed;
      }
    }
    return {request.vx * scale, request.vy * scale, request.wz * turn};
  }

private:
  void clearLoad()
  {
    stable_s_ = 0.0;
    boost_ = 0.0;
    stable_state_ = MissionState::Idle;
  }

  bool received_{false};
  bool trusted_{false};
  bool has_last_control_{false};
  std::uint32_t stamp_{0};
  double arrival_{0.0};
  double backlog_{0.0};
  double gyro_{0.0};
  double slip_{0.0};
  double last_control_{0.0};
  Twist2D wheels_{};
  Twist2D reference_{};
  MissionState stable_state_{MissionState::Idle};
  double stable_s_{0.0};
  double boost_{0.0};
};
}  // namespace omni_control_mission
