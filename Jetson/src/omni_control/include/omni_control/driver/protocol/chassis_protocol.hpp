#pragma once

#include <algorithm>
#include <array>
#include <optional>
#include <cmath>
#include <cstdint>
#include <vector>
#include "omni_control/driver/protocol/serial_frame.hpp"

namespace omni_control_driver
{

// 底盘使能模式（失能 / 使能 / 急停抱闸）。
enum class ChassisMode : std::uint8_t
{
  Disable = 0U,
  Enable = 1U,
  EstopBrake = 2U
};

// 夹爪动作指令枚举。
enum class GripperAction : std::uint8_t
{
  Stop = 0U,
  Open = 1U,
  Close = 2U,
  Reset = 3U
};

// 夹爪执行状态枚举。
enum class GripperState : std::uint8_t
{
  Idle = 0U,
  Moving = 1U,
  Reached = 2U,
  Stalled = 3U,
  Timeout = 4U,
  Rejected = 5U
};

struct VelocityCmd
{
  std::uint16_t seq{0U};
  ChassisMode mode{ChassisMode::Disable};
  double vx_mps{0.0};
  double vy_mps{0.0};
  double wz_rad_s{0.0};
};

struct GripperCmd
{
  std::uint32_t req_id{0U};
  GripperAction action{GripperAction::Stop};
  double target_deg{0.0};
  std::uint16_t timeout_ms{1500U};
};

// STM32 上行遥测数据结构（里程计、IMU、电压与故障标志）。
struct WheelFeedback
{
  std::uint32_t stamp_ms{};
  std::uint16_t command_seq{};
  std::array<double, 3> angle_rad{};
  std::array<double, 3> rate_rad_s{};
};

struct Stm32Telemetry
{
  std::uint32_t stamp_ms{0U};
  std::optional<WheelFeedback> wheels;
  double odom_x_m{0.0};
  double odom_y_m{0.0};
  double yaw_rad{0.0};
  double vx_mps{0.0};
  double vy_mps{0.0};
  double wz_rad_s{0.0};
  double gyro_z_rad_s{0.0};
  double battery_v{0.0};
  double gripper_pos_deg{0.0};
  bool stm32_enabled{false};
  bool watchdog_latched{false};
  bool imu_ready{false};
  bool motor_fault{false};
  GripperState gripper_state{GripperState::Idle};
};

struct GripperAck
{
  std::uint32_t req_id{0U};
  GripperState status{GripperState::Idle};
  double gripper_pos_deg{0.0};
};

// 底盘二进制协议编解码器（v2，消息 ID 0x01/0x02/0x10/0x11）。
class ChassisProtocol
{
public:
  static constexpr std::uint8_t kMsgVelocityCmd = 0x01U;
  static constexpr std::uint8_t kMsgGripperCmd = 0x02U;
  static constexpr std::uint8_t kMsgTelemetry = 0x10U;
  static constexpr std::uint8_t kMsgGripperAck = 0x11U;

  static constexpr std::size_t kVelocityCmdLen = 9U;
  static constexpr std::size_t kGripperCmdLen = 9U;
  static constexpr std::size_t kTelemetryLen = 28U;
  static constexpr std::size_t kGripperAckLen = 7U;

  static constexpr std::uint8_t kFlagEnabled = 1U << 0U;
  static constexpr std::uint8_t kFlagWatchdog = 1U << 1U;
  static constexpr std::uint8_t kFlagImuReady = 1U << 2U;
  static constexpr std::uint8_t kFlagMotorFault = 1U << 3U;

  static std::vector<std::uint8_t> encodeVelocity(const VelocityCmd & cmd)
  {
    std::vector<std::uint8_t> p(kVelocityCmdLen, 0U);
    writeU16(p.data(), cmd.seq);
    p[2] = static_cast<std::uint8_t>(cmd.mode);
    const std::int16_t vx = (cmd.mode == ChassisMode::Enable) ? clampI16(cmd.vx_mps * 1000.0) : 0;
    const std::int16_t vy = (cmd.mode == ChassisMode::Enable) ? clampI16(cmd.vy_mps * 1000.0) : 0;
    const std::int16_t wz = (cmd.mode == ChassisMode::Enable) ? clampI16(cmd.wz_rad_s * 1000.0) : 0;
    writeI16(&p[3], vx);
    writeI16(&p[5], vy);
    writeI16(&p[7], wz);
    return SerialFrameCodec::encode(kMsgVelocityCmd, p);
  }

  static std::vector<std::uint8_t> encodeGripper(const GripperCmd & cmd)
  {
    std::vector<std::uint8_t> p(kGripperCmdLen, 0U);
    writeU32(p.data(), cmd.req_id);
    p[4] = static_cast<std::uint8_t>(cmd.action);
    writeI16(&p[5], clampI16(cmd.target_deg * 10.0));
    writeU16(&p[7], cmd.timeout_ms);
    return SerialFrameCodec::encode(kMsgGripperCmd, p);
  }

  static constexpr std::uint8_t kMsgWheels = 0x12U;

  static std::optional<WheelFeedback> decodeWheels(const SerialFrame & frame)
  {
    if (frame.msg_id != kMsgWheels || frame.payload.size() != 30U) {
      return std::nullopt;
    }
    const auto * data = frame.payload.data();
    WheelFeedback wheels;
    wheels.stamp_ms = readU32(data);
    wheels.command_seq = readU16(data + 4);
    for (std::size_t i = 0; i < 3; ++i) {
      wheels.angle_rad[i] = readI32(data + 6 + 4 * i) * 0.001;
      wheels.rate_rad_s[i] = readI32(data + 18 + 4 * i) * 0.001;
    }
    return wheels;
  }

  static bool decodeTelemetry(const SerialFrame & frame, Stm32Telemetry & out)
  {
    if (frame.msg_id != kMsgTelemetry || frame.payload.size() != kTelemetryLen) {
      return false;
    }
    const auto * d = frame.payload.data();
    out.stamp_ms = readU32(d);
    out.odom_x_m = static_cast<double>(readI32(d + 4)) * 1e-3;
    out.odom_y_m = static_cast<double>(readI32(d + 8)) * 1e-3;
    out.yaw_rad = static_cast<double>(readI16(d + 12)) * 1e-3;
    out.vx_mps = static_cast<double>(readI16(d + 14)) * 1e-3;
    out.vy_mps = static_cast<double>(readI16(d + 16)) * 1e-3;
    out.wz_rad_s = static_cast<double>(readI16(d + 18)) * 1e-3;
    out.gyro_z_rad_s = static_cast<double>(readI16(d + 20)) * 1e-3;
    out.battery_v = static_cast<double>(readU16(d + 22)) * 1e-3;
    out.gripper_pos_deg = static_cast<double>(readI16(d + 24)) * 0.1;
    const std::uint8_t flags = d[26];
    out.stm32_enabled = (flags & kFlagEnabled) != 0U;
    out.watchdog_latched = (flags & kFlagWatchdog) != 0U;
    out.imu_ready = (flags & kFlagImuReady) != 0U;
    out.motor_fault = (flags & kFlagMotorFault) != 0U;
    if (d[27] > static_cast<std::uint8_t>(GripperState::Rejected)) {
      return false;
    }
    out.gripper_state = static_cast<GripperState>(d[27]);
    return true;
  }

  static bool decodeGripperAck(const SerialFrame & frame, GripperAck & out)
  {
    if (frame.msg_id != kMsgGripperAck || frame.payload.size() != kGripperAckLen) {
      return false;
    }
    const auto * d = frame.payload.data();
    if (d[4] > static_cast<std::uint8_t>(GripperState::Rejected)) {
      return false;
    }
    out.req_id = readU32(d);
    out.status = static_cast<GripperState>(d[4]);
    out.gripper_pos_deg = static_cast<double>(readI16(d + 5)) * 0.1;
    return true;
  }

private:
  static std::int16_t clampI16(double val)
  {
    if (!std::isfinite(val)) {
      return 0;
    }
    const double rounded = std::round(val);
    return static_cast<std::int16_t>(std::max(-32768.0, std::min(32767.0, rounded)));
  }

  static void writeU16(std::uint8_t * dst, std::uint16_t v)
  {
    dst[0] = static_cast<std::uint8_t>(v & 0xFFU);
    dst[1] = static_cast<std::uint8_t>((v >> 8U) & 0xFFU);
  }

  static void writeI16(std::uint8_t * dst, std::int16_t v)
  {
    writeU16(dst, static_cast<std::uint16_t>(v));
  }

  static void writeU32(std::uint8_t * dst, std::uint32_t v)
  {
    dst[0] = static_cast<std::uint8_t>(v & 0xFFU);
    dst[1] = static_cast<std::uint8_t>((v >> 8U) & 0xFFU);
    dst[2] = static_cast<std::uint8_t>((v >> 16U) & 0xFFU);
    dst[3] = static_cast<std::uint8_t>((v >> 24U) & 0xFFU);
  }

  static std::uint16_t readU16(const std::uint8_t * src)
  {
    return static_cast<std::uint16_t>(src[0] | (static_cast<std::uint16_t>(src[1]) << 8U));
  }

  static std::int16_t readI16(const std::uint8_t * src)
  {
    return static_cast<std::int16_t>(readU16(src));
  }

  static std::uint32_t readU32(const std::uint8_t * src)
  {
    return static_cast<std::uint32_t>(src[0]) |
           (static_cast<std::uint32_t>(src[1]) << 8U) |
           (static_cast<std::uint32_t>(src[2]) << 16U) |
           (static_cast<std::uint32_t>(src[3]) << 24U);
  }

  static std::int32_t readI32(const std::uint8_t * src)
  {
    return static_cast<std::int32_t>(readU32(src));
  }
};

}  // namespace omni_control_driver
