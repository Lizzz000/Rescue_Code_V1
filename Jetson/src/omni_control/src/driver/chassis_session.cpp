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
  if (next_req_id_ == 0U) {
    next_req_id_ = 1U;
  }
  cmd.action = action;
  cmd.target_deg = target_deg;
  cmd.timeout_ms = effective_timeout_ms;
  const auto prev_tlm_state = latest_telemetry_.gripper_state;
  gripper_ = {};
  gripper_.command = cmd;
  gripper_.status = GripperState::Moving;
  gripper_.next_send = now;
  // 给即时 ACK 丢失后的遥测回执留 500 ms。
  gripper_.deadline = now + std::chrono::milliseconds(effective_timeout_ms + 500);
  gripper_.attempts_left = 3;
  gripper_.prev_telemetry_state = prev_tlm_state;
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
  arbiter_.clearCommands();
  active_source_ = CommandSource::None;
  gripper_ = {};
  unlock_burst_remaining_ = 0;
  prev_watchdog_latched_ = false;
  has_stm32_stamp_ = false;
  last_stm32_stamp_ms_ = 0U;
  last_stamp_advance_time_ = {};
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
        has_stm32_stamp_ = false;
        last_stm32_stamp_ms_ = 0U;
        last_stamp_advance_time_ = {};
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
  constexpr double kPi = 3.14159265358979323846;
  for (int i = 0; i < 16; ++i) {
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
          if (std::fabs(st.yaw_rad) > 3.2) {
            st.yaw_rad = std::remainder(st.yaw_rad, 2.0 * kPi);
          }
          if (st.stamp_ms != 0U && has_stm32_stamp_ && last_stm32_stamp_ms_ != 0U) {
            const std::int32_t dt_ms = static_cast<std::int32_t>(st.stamp_ms - last_stm32_stamp_ms_);
            if (dt_ms < -50) {
              last_error_ = "stm32 timestamp reset detected";
              arbiter_.resetRamp();
              last_stm32_stamp_ms_ = st.stamp_ms;
              last_stamp_advance_time_ = now;
              last_telemetry_rx_ = now;
            } else if (dt_ms > 0) {
              if (last_error_ == "stm32 telemetry timestamp frozen") {
                last_error_.clear();
              }
              last_stm32_stamp_ms_ = st.stamp_ms;
              last_stamp_advance_time_ = now;
              last_telemetry_rx_ = now;
            } else if ((now - last_stamp_advance_time_) < cfg_.telemetry_timeout) {
              last_telemetry_rx_ = now;
            } else {
              last_telemetry_rx_.reset();
              last_error_ = "stm32 telemetry timestamp frozen";
              continue;
            }
          } else {
            last_telemetry_rx_ = now;
            last_stm32_stamp_ms_ = st.stamp_ms;
            has_stm32_stamp_ = (st.stamp_ms != 0U);
            last_stamp_advance_time_ = now;
          }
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
          // 下位机可能只回一帧即时 Moving，终态写在 0x10 里。
          if (st.gripper_state == GripperState::Moving) {
            gripper_.saw_telemetry_moving = true;
          }
          if (gripper_.acknowledged &&
            gripper_.status == GripperState::Moving &&
            (st.gripper_state == GripperState::Reached ||
            st.gripper_state == GripperState::Stalled ||
            st.gripper_state == GripperState::Timeout ||
            st.gripper_state == GripperState::Rejected))
          {
            const bool stale_prev_state =
              st.gripper_state == gripper_.prev_telemetry_state &&
              !gripper_.saw_telemetry_moving &&
              (now - gripper_.ack_time) < std::chrono::milliseconds(80);
            if (!stale_prev_state) {
              gripper_.status = st.gripper_state;
              if (on_gripper_ack) {
                on_gripper_ack({gripper_.command.req_id, st.gripper_state, st.gripper_pos_deg});
              }
            }
          }
          if (on_telemetry) {
            on_telemetry(st);
          }
        }
      } else if (frame.msg_id == ChassisProtocol::kMsgGripperAck) {
        GripperAck ack;
        if (ChassisProtocol::decodeGripperAck(frame, ack) && acceptGripperAck(ack, now) &&
          on_gripper_ack)
        {
          on_gripper_ack(ack);
        }
      }
    }
  }

  auto arb = arbiter_.sample(now);
  active_source_ = arb.active_source;
  if (arbiter_.driveMode() == DriveMode::Estop) {
    unlock_burst_remaining_ = 0;
    sendBytes(ChassisProtocol::encodeVelocity(arb.velocity));
  } else if (!linkOnline()) {
    arbiter_.resetRamp();
    active_source_ = CommandSource::None;
    arb.velocity.mode = ChassisMode::Disable;
    arb.velocity.vx_mps = 0.0;
    arb.velocity.vy_mps = 0.0;
    arb.velocity.wz_rad_s = 0.0;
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

  serviceGripper(now, on_gripper_ack);
}

bool ChassisSession::acceptGripperAck(const GripperAck & ack, Clock::time_point now)
{
  if (gripper_.command.req_id == 0U || ack.req_id != gripper_.command.req_id ||
    ack.status == GripperState::Idle || ack.status > GripperState::Rejected)
  {
    return false;
  }
  gripper_.status = ack.status;
  gripper_.acknowledged = true;
  gripper_.ack_time = now;
  return true;
}

void ChassisSession::serviceGripper(
  Clock::time_point now, const GripperAckCallback & on_gripper_ack)
{
  if (gripper_.status != GripperState::Moving) {
    return;
  }
  if (now >= gripper_.deadline) {
    gripper_.status = GripperState::Timeout;
    if (on_gripper_ack) {
      on_gripper_ack({gripper_.command.req_id, GripperState::Timeout, latest_telemetry_.gripper_pos_deg});
    }
    return;
  }
  if (gripper_.acknowledged || gripper_.attempts_left == 0 || now < gripper_.next_send) {
    return;
  }
  if (sendBytes(ChassisProtocol::encodeGripper(gripper_.command))) {
    gripper_.next_send = now + std::chrono::milliseconds(50);
    --gripper_.attempts_left;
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
  s.last_gripper_req_id = gripper_.command.req_id;
  s.last_gripper_ack_status = gripper_.status;
  s.last_error = last_error_;
  return s;
}

}  // namespace omni_control_driver
