#include "omni_control/driver/chassis_session.hpp"

#include <array>
#include <cmath>
#include <utility>

namespace omni_control_driver
{

ChassisSession::ChassisSession(std::unique_ptr<SerialPort> port, SessionConfig cfg)
: port_(std::move(port)), cfg_(std::move(cfg)), arbiter_(cfg_.arbiter_limits)
{
}

bool ChassisSession::setDriveMode(DriveMode mode)
{
  return arbiter_.setDriveMode(mode);
}

void ChassisSession::updateTwist(
  CommandSource source, const Twist2D & twist, Clock::time_point now)
{
  arbiter_.updateTwist(source, twist, now);
}

std::uint32_t ChassisSession::requestGripper(
  GripperAction action, double target_deg, std::uint16_t timeout_ms, Clock::time_point now)
{
  if (!std::isfinite(target_deg)) {
    return 0U;
  }
  const std::uint16_t effective_timeout_ms = timeout_ms > 0U ? timeout_ms : 1500U;
  GripperCmd cmd;
  cmd.req_id = next_req_id_++;
  cmd.action = action;
  cmd.target_deg = target_deg;
  cmd.timeout_ms = effective_timeout_ms;
  pending_gripper_ = cmd;
  last_gripper_req_id_ = cmd.req_id;
  last_gripper_ack_status_ = GripperState::Moving;
  last_gripper_tx_ = now - std::chrono::milliseconds(100);
  gripper_req_start_ = now;
  // 串口丢了即时 ACK 时，在命令超时后再留 500 ms，避免状态永远停在 Moving。
  gripper_timeout_ =
    std::chrono::milliseconds(effective_timeout_ms) + std::chrono::milliseconds(500);
  gripper_retries_ = 3;
  return cmd.req_id;
}

void ChassisSession::requestClearWatchdog()
{
  if (arbiter_.driveMode() == DriveMode::Estop) {
    return;
  }
  unlock_burst_remaining_ = 3;
}

void ChassisSession::shutdownSafe()
{
  if (port_ && port_->isOpen()) {
    VelocityCmd disable{};
    disable.mode = ChassisMode::Disable;
    for (int i = 0; i < 2; ++i) {
      disable.seq = static_cast<std::uint16_t>(i + 1);
      sendBytes(ChassisProtocol::encodeVelocity(disable));
    }
    port_->close();
  }
  arbiter_.resetRamp();
  unlock_burst_remaining_ = 0;
  prev_watchdog_latched_ = false;
  last_telemetry_rx_.reset();
}

std::array<double, 3> ChassisSession::wheelVelocitiesRadS(
  double vx_mps, double vy_mps, double wz_rad_s,
  double chassis_radius_m, double wheel_radius_m)
{
  if (wheel_radius_m <= 1e-5) {
    return {0.0, 0.0, 0.0};
  }
  // Wheels at 0 deg (front), 120 deg (left), 240 deg (right); tangent directions:
  // v_i = -sin(theta_i)*vx + cos(theta_i)*vy + R*wz
  constexpr double kSin120 = 0.8660254037844386;
  constexpr double kCos120 = -0.5;
  const double v_front = vy_mps + chassis_radius_m * wz_rad_s;
  const double v_left = -kSin120 * vx_mps + kCos120 * vy_mps + chassis_radius_m * wz_rad_s;
  const double v_right = kSin120 * vx_mps + kCos120 * vy_mps + chassis_radius_m * wz_rad_s;
  return {v_front / wheel_radius_m, v_left / wheel_radius_m, v_right / wheel_radius_m};
}

bool ChassisSession::sendBytes(const std::vector<std::uint8_t> & bytes)
{
  if (!port_ || !port_->isOpen() || bytes.empty()) {
    return false;
  }
  std::string err;
  const auto res = port_->writeAll(bytes.data(), bytes.size(), err);
  if (res == SerialPort::IoResult::Ok) {
    ++tx_frames_;
    return true;
  } else if (res == SerialPort::IoResult::Failed) {
    last_error_ = err;
    port_->close();
  }
  return false;
}

void ChassisSession::step(
  Clock::time_point now,
  const TelemetryCallback & on_telemetry,
  const GripperAckCallback & on_gripper_ack)
{
  if (!port_) {
    return;
  }
  if (!port_->isOpen()) {
    last_telemetry_rx_.reset();
    if (!reconnect_attempted_ || (now - last_reconnect_try_) >= cfg_.reconnect_interval) {
      reconnect_attempted_ = true;
      last_reconnect_try_ = now;
      std::string err;
      if (port_->open(cfg_.device, cfg_.baudrate, err)) {
        parser_.resetBuffer();
        prev_watchdog_latched_ = false;
        unlock_burst_remaining_ = 0;
        last_unlock_attempt_ = {};
        arbiter_.resetRamp();
        last_error_.clear();
      } else {
        last_error_ = err;
      }
    }
    return;
  }

  // 只有本次连接收到的有效 0x10 能证明位姿仍然可用，夹爪回执不续期。
  if (last_telemetry_rx_ && now - *last_telemetry_rx_ >= cfg_.telemetry_timeout) {
    last_telemetry_rx_.reset();
  }
  std::array<std::uint8_t, 512> rx_buf{};
  for (int i = 0; i < 8; ++i) {
    std::size_t n = 0U;
    std::string err;
    const auto res = port_->readSome(rx_buf.data(), rx_buf.size(), n, err);
    if (res == SerialPort::IoResult::WouldBlock || res == SerialPort::IoResult::Interrupted) {
      break;
    }
    if (res == SerialPort::IoResult::Failed) {
      last_error_ = err;
      port_->close();
      return;
    }
    for (const auto & frame : parser_.feed(rx_buf.data(), n)) {
      ++rx_frames_;
      if (frame.msg_id == ChassisProtocol::kMsgTelemetry) {
        Stm32Telemetry st;
        if (ChassisProtocol::decodeTelemetry(frame, st)) {
          const bool allow_unlock = arbiter_.driveMode() == DriveMode::Auto ||
            arbiter_.driveMode() == DriveMode::TeleopOnly;
          if (st.watchdog_latched && allow_unlock) {
            arbiter_.resetRamp();
            if (!prev_watchdog_latched_ ||
              (unlock_burst_remaining_ == 0 &&
              (now - last_unlock_attempt_) >= std::chrono::milliseconds(250)))
            {
              unlock_burst_remaining_ = 3;
              last_unlock_attempt_ = now;
            }
          }
          prev_watchdog_latched_ = st.watchdog_latched;
          latest_telemetry_ = st;
          last_telemetry_rx_ = now;
          // 下位机可能只回一帧即时 Moving，终态写在 0x10 里。
          if (last_gripper_req_id_ != 0U && !pending_gripper_.has_value() &&
            last_gripper_ack_status_ == GripperState::Moving &&
            (st.gripper_state == GripperState::Reached ||
            st.gripper_state == GripperState::Stalled ||
            st.gripper_state == GripperState::Timeout ||
            st.gripper_state == GripperState::Rejected))
          {
            last_gripper_ack_status_ = st.gripper_state;
          }
          if (on_telemetry) {
            on_telemetry(st);
          }
        }
      } else if (frame.msg_id == ChassisProtocol::kMsgGripperAck) {
        GripperAck ack;
        if (ChassisProtocol::decodeGripperAck(frame, ack) &&
          static_cast<std::uint8_t>(ack.status) <= static_cast<std::uint8_t>(GripperState::Rejected))
        {
          if (last_gripper_req_id_ != 0U && ack.req_id != last_gripper_req_id_) {
            continue;
          }
          last_gripper_req_id_ = ack.req_id;
          last_gripper_ack_status_ = ack.status;
          // Idle 不算受理。Moving 和任何终态都说明 STM32 已经收到这一帧 0x02。
          if (pending_gripper_.has_value() && pending_gripper_->req_id == ack.req_id &&
            ack.status != GripperState::Idle)
          {
            pending_gripper_.reset();
            gripper_retries_ = 0;
          }
          if (on_gripper_ack) {
            on_gripper_ack(ack);
          }
        }
      }
    }
  }

  auto arb = arbiter_.sample(now);
  active_source_ = arb.active_source;
  if (arbiter_.driveMode() == DriveMode::Estop) {
    unlock_burst_remaining_ = 0;
    sendBytes(ChassisProtocol::encodeVelocity(arb.velocity));
  } else if (unlock_burst_remaining_ > 0) {
    arbiter_.resetRamp();
    arb.velocity.mode = ChassisMode::Disable;
    arb.velocity.vx_mps = 0.0;
    arb.velocity.vy_mps = 0.0;
    arb.velocity.wz_rad_s = 0.0;
    if (sendBytes(ChassisProtocol::encodeVelocity(arb.velocity))) {
      --unlock_burst_remaining_;
      last_unlock_attempt_ = now;
    }
  } else {
    sendBytes(ChassisProtocol::encodeVelocity(arb.velocity));
  }

  if (last_gripper_ack_status_ == GripperState::Moving && gripper_timeout_.count() > 0 &&
    (now - gripper_req_start_) >= gripper_timeout_)
  {
    pending_gripper_.reset();
    gripper_retries_ = 0;
    last_gripper_ack_status_ = GripperState::Timeout;
  }

  if (pending_gripper_.has_value() && gripper_retries_ > 0 &&
    (now - last_gripper_tx_) >= std::chrono::milliseconds(50))
  {
    sendBytes(ChassisProtocol::encodeGripper(*pending_gripper_));
    last_gripper_tx_ = now;
    --gripper_retries_;
  }
}

SessionStats ChassisSession::stats() const
{
  SessionStats s;
  s.link_online = linkOnline();
  s.baudrate = cfg_.baudrate;
  s.rx_frames = rx_frames_;
  s.tx_frames = tx_frames_;
  s.crc_errors = parser_.crcErrors();
  s.active_source = active_source_;
  s.drive_mode = arbiter_.driveMode();
  s.last_gripper_req_id = last_gripper_req_id_;
  s.last_gripper_ack_status = last_gripper_ack_status_;
  s.last_error = last_error_;
  return s;
}

}  // namespace omni_control_driver
