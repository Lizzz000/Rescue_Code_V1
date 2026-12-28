#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include "omni_control/driver/control/velocity_arbiter.hpp"
#include "omni_control/driver/protocol/chassis_protocol.hpp"
#include "omni_control/driver/transport/serial_port.hpp"

namespace omni_control_driver
{

// 底盘会话配置：串口设备、波特率、速度仲裁限制及超时参数。
struct SessionConfig
{
  std::string device{"/dev/ttyUSB0"};
  std::uint32_t baudrate{921600U};
  ArbiterLimits arbiter_limits{};
  std::chrono::milliseconds reconnect_interval{500};
  std::chrono::milliseconds telemetry_timeout{250};
};

// 会话运行统计信息（收发帧数、CRC 错误与当前控制源）。
struct SessionStats
{
  bool link_online{false};
  std::uint32_t baudrate{921600U};
  std::uint64_t rx_frames{0U};
  std::uint64_t tx_frames{0U};
  std::uint64_t crc_errors{0U};
  CommandSource active_source{CommandSource::None};
  DriveMode drive_mode{DriveMode::Auto};
  std::uint32_t last_gripper_req_id{0U};
  GripperState last_gripper_ack_status{GripperState::Idle};
  std::string last_error;
};

// 底盘串口会话：管理收发协议、重连、看门狗解锁及夹爪事务重试。
class ChassisSession
{
public:
  using Clock = VelocityArbiter::Clock;
  using TelemetryCallback = std::function<void(const Stm32Telemetry &)>;
  using GripperAckCallback = std::function<void(const GripperAck &)>;

  ChassisSession(std::unique_ptr<SerialPort> port, SessionConfig cfg);

  // 控制台和任务请求分开仲裁，急停只能经独立的解除操作回到禁用。
  bool setDriveMode(DriveMode mode);
  bool requestMissionMode(DriveMode mode);
  bool clearEstop();
  bool operatorOverride() const noexcept { return operator_override_; }
  DriveMode driveMode() const noexcept { return arbiter_.driveMode(); }

  void updateTwist(CommandSource source, const Twist2D & twist, Clock::time_point now);
  std::uint32_t requestGripper(
    GripperAction action, double target_deg, std::uint16_t timeout_ms, Clock::time_point now);
  void requestClearWatchdog();
  // 生命周期重新激活时也要丢弃旧命令，等配对反馈证实已停稳。
  void requireStopFeedback();

  void step(
    Clock::time_point now,
    const TelemetryCallback & on_telemetry,
    const GripperAckCallback & on_gripper_ack);
  void shutdownSafe();

  SessionStats stats() const;
  bool linkOnline() const { return port_ && port_->isOpen() && last_telemetry_rx_.has_value(); }
  const Stm32Telemetry & latestTelemetry() const noexcept { return latest_telemetry_; }

private:
  void observeStop(const Stm32Telemetry & st, Clock::time_point now);
  void sendDisable(std::uint16_t seq, Clock::time_point now);
  void stopGripperRetries();
  bool acceptGripperAck(const GripperAck & ack, Clock::time_point now);
  void serviceGripper(Clock::time_point now, const GripperAckCallback & on_gripper_ack);
  void closePortOnError(const std::string & err);
  bool sendBytes(const std::vector<std::uint8_t> & bytes);

  std::unique_ptr<SerialPort> port_;
  SessionConfig cfg_;
  VelocityArbiter arbiter_;
  bool operator_override_{false};
  SerialFrameParser parser_;
  std::optional<WheelFeedback> pending_wheels_;
  Clock::time_point pending_wheels_rx_{};

  Clock::time_point last_reconnect_try_{};
  bool reconnect_attempted_{false};

  std::uint32_t next_req_id_{1U};
  struct GripperTransaction
  {
    GripperCmd command{};
    GripperState status{GripperState::Idle};
    Clock::time_point deadline{};
    std::optional<Clock::time_point> first_sent;
    Clock::time_point next_send{};
    int attempts_left{0};
    bool acknowledged{false};
    GripperState prev_telemetry_state{GripperState::Idle};
    Clock::time_point ack_time{};
    bool saw_telemetry_moving{false};
  };
  GripperTransaction gripper_;

  int unlock_burst_remaining_{0};
  bool prev_watchdog_latched_{false};
  Clock::time_point last_unlock_attempt_{};

  // 成功写入失能帧与车轮停稳是两件事。只允许本轮失能的近期回显参与判定。
  struct StopFeedback
  {
    std::optional<std::uint16_t> disable_seq;
    std::optional<Clock::time_point> since;
  };
  std::optional<StopFeedback> stop_feedback_;
  bool drive_issued_{false};

  bool has_stm32_stamp_{false};
  std::uint32_t last_stm32_stamp_ms_{0U};
  Clock::time_point last_stamp_advance_time_{};

  Stm32Telemetry latest_telemetry_{};
  std::optional<Clock::time_point> last_telemetry_rx_;
  CommandSource active_source_{CommandSource::None};
  std::uint64_t rx_frames_{0U};
  std::uint64_t tx_frames_{0U};
  std::string last_error_;
};

}  // namespace omni_control_driver
