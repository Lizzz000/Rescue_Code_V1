#pragma once

#include <chrono>
#include <cstdint>
#include "omni_control/driver/protocol/chassis_protocol.hpp"

namespace omni_control_driver
{

enum class DriveMode : std::uint8_t
{
  Disabled = 0U,
  TeleopOnly = 1U,
  Auto = 2U,
  Estop = 3U
};

enum class CommandSource : std::uint8_t
{
  None = 0U,
  Autonomy = 1U,
  Teleop = 2U
};

struct Twist2D
{
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct ArbiterLimits
{
  double max_linear_mps{0.80};
  double max_wz_rad_s{3.50};
  double max_acc_vx_mps2{2.00};
  double max_acc_vy_mps2{2.00};
  double max_acc_wz_rad_s2{6.00};
  std::chrono::milliseconds teleop_timeout{250};
  std::chrono::milliseconds cmd_timeout{300};
};

struct ArbitratedCommand
{
  VelocityCmd velocity;
  CommandSource active_source{CommandSource::None};
};

class VelocityArbiter
{
public:
  using Clock = std::chrono::steady_clock;

  explicit VelocityArbiter(ArbiterLimits limits = {});

  bool setDriveMode(DriveMode mode);
  DriveMode driveMode() const noexcept { return mode_; }
  void clearCommands() noexcept;
  void resetRamp() noexcept { last_output_ = {}; }

  void updateTwist(CommandSource source, const Twist2D & twist, Clock::time_point now);
  ArbitratedCommand sample(Clock::time_point now);

private:
  struct Slot
  {
    Twist2D twist;
    Clock::time_point stamp{};
    bool has_value{false};
  };

  Twist2D clampTwist(const Twist2D & in) const;
  static double slewToward(double current, double target, double max_rate, double dt_s);
  bool isFresh(const Slot & slot, Clock::time_point now, std::chrono::milliseconds timeout) const;

  ArbiterLimits limits_;
  DriveMode mode_{DriveMode::Auto};
  Slot teleop_;
  Slot autonomy_;
  Twist2D last_output_{};
  Clock::time_point last_sample_time_{};
  bool has_last_sample_{false};
  std::uint16_t seq_{0U};
};

}  // namespace omni_control_driver
