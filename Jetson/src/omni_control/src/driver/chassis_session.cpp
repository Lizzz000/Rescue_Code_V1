#include "omni_control/driver/chassis_session.hpp"

#include <algorithm>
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
  if (driveMode() == DriveMode::Estop && mode != DriveMode::Estop) {
    return false;
  }
  // 人工切换控制权时，旧来源的缓存和速度斜坡不能带入新模式。
  if (mode != driveMode()) {
    if (mode == DriveMode::Auto || mode == DriveMode::TeleopOnly) {
      arbiter_.clearCommands();
    }
    active_source_ = CommandSource::None;
    stopGripperRetries();
  }
  operator_override_ = mode != DriveMode::Auto;
  if (mode == DriveMode::Disabled && drive_issued_) {requireStopFeedback();}
  if (mode == DriveMode::Estop) {
    unlock_burst_remaining_ = 0;
    active_source_ = CommandSource::None;
    if (gripper_.status == GripperState::Moving) {
      gripper_.status = GripperState::Rejected;
      gripper_.attempts_left = 0;
    }
  }
  return arbiter_.setDriveMode(mode);
}

bool ChassisSession::requestMissionMode(DriveMode mode)
{
  if (operator_override_ || (mode != DriveMode::Auto && mode != DriveMode::Disabled)) {
    return false;
  }
  if (mode == DriveMode::Disabled) {
    if (drive_issued_) {requireStopFeedback();}
    active_source_ = CommandSource::None;
    stopGripperRetries();
  }
  return arbiter_.setDriveMode(mode);
}

bool ChassisSession::clearEstop()
{
  if (driveMode() != DriveMode::Estop) {
    return false;
  }
  // 保留人工接管，防止排队中的任务请求在解除后立即重新使能。
  if (!arbiter_.setDriveMode(DriveMode::Disabled)) {return false;}
  // 即便同一周期内再次切到遥控，也先发失能帧并验证回显与实际停转。
  requireStopFeedback();
  requestClearWatchdog();
  return true;
}

void ChassisSession::updateTwist(
  CommandSource source, const Twist2D & twist, Clock::time_point now)
{
  // 断链期间的速度不能在首帧遥测恢复时重新生效。
  if (stop_feedback_ || !linkOnline() || !latest_telemetry_.imu_ready || latest_telemetry_.watchdog_latched ||
    latest_telemetry_.motor_fault) {
    return;
  }
  if (source == CommandSource::Teleop && driveMode() == DriveMode::Auto &&
    active_source_ != CommandSource::Teleop)
  {
    stopGripperRetries();
  }
  arbiter_.updateTwist(source, twist, now);
}

std::uint32_t ChassisSession::requestGripper(
  GripperAction action, double target_deg, std::uint16_t timeout_ms, Clock::time_point now)
{
  if (!linkOnline() || now - *last_telemetry_rx_ >= cfg_.telemetry_timeout ||
    !latest_telemetry_.imu_ready || latest_telemetry_.watchdog_latched ||
    latest_telemetry_.motor_fault ||
    driveMode() == DriveMode::Estop || !std::isfinite(target_deg))
  {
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
  gripper_ = {};
  gripper_.command = cmd;
  gripper_.status = GripperState::Moving;
  gripper_.next_send = now;
  // 给即时 ACK 丢失后的遥测回执留 500 ms。
  gripper_.deadline = now + std::chrono::milliseconds(effective_timeout_ms + 500);
  gripper_.attempts_left = 3;
  return cmd.req_id;
}

void ChassisSession::requestClearWatchdog()
{
  if (arbiter_.driveMode() == DriveMode::Estop) {
    return;
  }
  unlock_burst_remaining_ = 3;
}

void ChassisSession::requireStopFeedback()
{
  drive_issued_ = false;
  stop_feedback_.emplace();
  active_source_ = CommandSource::None;
  arbiter_.clearCommands();
}

void ChassisSession::observeStop(const Stm32Telemetry & st, Clock::time_point now)
{
  using namespace std::chrono_literals;
  if (!stop_feedback_) {return;}
  auto & check = *stop_feedback_;
  const bool stopped = check.disable_seq && st.wheels && !st.stm32_enabled &&
    !st.watchdog_latched && !st.motor_fault && st.imu_ready && std::abs(st.gyro_z_rad_s) < 0.08 &&
    static_cast<std::uint16_t>(*check.disable_seq - st.wheels->command_seq) <= 3U &&
    std::all_of(st.wheels->rate_rad_s.begin(), st.wheels->rate_rad_s.end(),
      [](double rate) {return std::abs(rate) < 0.25;});
  if (!stopped || unlock_burst_remaining_ > 0) {
    check.since.reset();
  } else if (!check.since || now - last_stamp_advance_time_ > 40ms ||
    st.stamp_ms - last_stm32_stamp_ms_ > 30U)
  {
    check.since = now;
  }
}

void ChassisSession::sendDisable(std::uint16_t seq, Clock::time_point now)
{
  if (drive_issued_) {requireStopFeedback();}
  active_source_ = CommandSource::None;
  arbiter_.clearCommands();
  if (!sendBytes(ChassisProtocol::encodeVelocity({seq, ChassisMode::Disable, 0, 0, 0}))) {return;}
  if (stop_feedback_) {stop_feedback_->disable_seq = seq;}
  if (unlock_burst_remaining_ > 0) {
    --unlock_burst_remaining_;
    last_unlock_attempt_ = now;
  }
}

void ChassisSession::shutdownSafe()
{
  if (drive_issued_ || stop_feedback_) {requireStopFeedback();}
  if (port_ && port_->isOpen()) {
    VelocityCmd disable{};
    disable.mode = driveMode() == DriveMode::Estop ?
      ChassisMode::EstopBrake : ChassisMode::Disable;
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

void ChassisSession::closePortOnError(const std::string & err)
{
  last_error_ = err;
  gripper_ = {};
  pending_wheels_.reset();
  arbiter_.clearCommands();
  active_source_ = CommandSource::None;
  last_telemetry_rx_.reset();
  port_->close();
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
    closePortOnError(err);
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
    gripper_ = {};
    pending_wheels_.reset();
    active_source_ = CommandSource::None;
    arbiter_.clearCommands();
    last_telemetry_rx_.reset();
    if (!reconnect_attempted_ || (now - last_reconnect_try_) >= cfg_.reconnect_interval) {
      reconnect_attempted_ = true;
      last_reconnect_try_ = now;
      std::string err;
      if (port_->open(cfg_.device, cfg_.baudrate, err)) {
        if (drive_issued_ || stop_feedback_) {requireStopFeedback();}
        parser_.resetBuffer();
        prev_watchdog_latched_ = false;
        // 短暂断链后继续未完成的失能序列。重新急停和主动关闭仍会清除它。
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
    if (drive_issued_ || stop_feedback_) {requireStopFeedback();}
    gripper_ = {};
    arbiter_.clearCommands();
    last_telemetry_rx_.reset();
  }
  std::array<std::uint8_t, 512> rx_buf{};
  constexpr double kPi = 3.14159265358979323846;
  bool rebooted = false;
  bool fresh_telemetry = false;
  for (int i = 0; i < 16 && !rebooted; ++i) {
    std::size_t n = 0U;
    std::string err;
    const auto res = port_->readSome(rx_buf.data(), rx_buf.size(), n, err);
    if (res == SerialPort::IoResult::WouldBlock || res == SerialPort::IoResult::Interrupted) {
      break;
    }
    if (res == SerialPort::IoResult::Failed) {
      closePortOnError(err);
      return;
    }
    for (const auto & frame : parser_.feed(rx_buf.data(), n)) {
      ++rx_frames_;
      if (frame.msg_id == ChassisProtocol::kMsgWheels) {
        pending_wheels_ = ChassisProtocol::decodeWheels(frame);
        pending_wheels_rx_ = now;
        continue;
      }
      if (frame.msg_id == ChassisProtocol::kMsgTelemetry) {
        Stm32Telemetry st;
        if (ChassisProtocol::decodeTelemetry(frame, st)) {
          // 两帧可能跨读取周期，首帧遥测到达前也要限制待配对轮帧的寿命。
          if (pending_wheels_ && pending_wheels_->stamp_ms == st.stamp_ms && !st.motor_fault &&
            now - pending_wheels_rx_ < cfg_.telemetry_timeout)
          {
            st.wheels = pending_wheels_;
          }
          pending_wheels_.reset();
          if (std::fabs(st.yaw_rad) > 3.2) {
            st.yaw_rad = std::remainder(st.yaw_rad, 2.0 * kPi);
          }
          // 使用模 2^32 的差区分正常回绕和重启。零也是有效时间戳。
          const auto dt_ms = static_cast<std::int32_t>(st.stamp_ms - last_stm32_stamp_ms_);
          if (has_stm32_stamp_ && (dt_ms < -50 || (dt_ms < 0 && st.stamp_ms == 0U))) {
            last_error_ = "stm32 timestamp reset detected";
            if (drive_issued_ || stop_feedback_) {requireStopFeedback();}
            arbiter_.clearCommands();
            gripper_ = {};
            last_telemetry_rx_.reset();
            last_stm32_stamp_ms_ = st.stamp_ms;
            last_stamp_advance_time_ = now;
            latest_telemetry_ = st;
            rebooted = true;
            // 至少发一拍 Disable，再接受新启动周期的递增遥测。
            break;
          }
          if (has_stm32_stamp_ && dt_ms <= 0) {
            if (now - last_stamp_advance_time_ >= cfg_.telemetry_timeout) {
              last_telemetry_rx_.reset();
              gripper_ = {};
              last_error_ = "stm32 telemetry timestamp frozen";
            }
            continue;
          } else {
            if (last_error_ == "stm32 telemetry timestamp frozen" ||
              last_error_ == "stm32 timestamp reset detected")
            {
              last_error_.clear();
            }
            observeStop(st, now);
            fresh_telemetry = true;
            last_stm32_stamp_ms_ = st.stamp_ms;
            has_stm32_stamp_ = true;
            last_stamp_advance_time_ = now;
            last_telemetry_rx_ = now;
          }
          const bool allow_unlock = arbiter_.driveMode() == DriveMode::Auto ||
            arbiter_.driveMode() == DriveMode::TeleopOnly;
          if (!st.imu_ready || st.watchdog_latched || st.motor_fault) {
            // 恢复时必须等新的控制指令，不能把故障前的速度继续送进下位机。
            arbiter_.clearCommands();
            stopGripperRetries();
          }
          if (st.watchdog_latched && allow_unlock) {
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
          if (gripper_.first_sent && st.gripper_state == GripperState::Moving) {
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

  // 一次读取可能包含多组反馈。后续回转会撤销静止窗口，空读不能靠时间放行。
  if (fresh_telemetry && stop_feedback_ && stop_feedback_->since &&
    now - *stop_feedback_->since >= std::chrono::milliseconds(150))
  {
    stop_feedback_.reset();
  }
  auto arb = arbiter_.sample(now);
  active_source_ = arb.active_source;
  if (arbiter_.driveMode() == DriveMode::Estop) {
    unlock_burst_remaining_ = 0;
    sendBytes(ChassisProtocol::encodeVelocity(arb.velocity));
  } else if (!linkOnline() || !latest_telemetry_.imu_ready || latest_telemetry_.motor_fault ||
    latest_telemetry_.watchdog_latched || unlock_burst_remaining_ > 0 || stop_feedback_ ||
    arb.velocity.mode == ChassisMode::Disable ||
    (!drive_issued_ && arb.active_source == CommandSource::None))
  {
    // 启动、失能和故障恢复后，模式本身不能唤醒轮组。必须有新的速度来源。
    sendDisable(arb.velocity.seq, now);
  } else if (sendBytes(ChassisProtocol::encodeVelocity(arb.velocity))) {
    drive_issued_ = true;
  }

  serviceGripper(now, on_gripper_ack);
}

void ChassisSession::stopGripperRetries()
{
  // 交接控制权时不补发旧动作，已发出的请求仍等待其对应回执。
  if (gripper_.status != GripperState::Moving) {return;}
  gripper_.attempts_left = 0;
  if (!gripper_.first_sent) {gripper_.status = GripperState::Rejected;}
}

bool ChassisSession::acceptGripperAck(const GripperAck & ack, Clock::time_point now)
{
  if (gripper_.status != GripperState::Moving || !gripper_.first_sent ||
    ack.req_id != gripper_.command.req_id ||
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
  // 与 STM32 的 CHASSIS_CORE_GRIPPER_RETRY_MS 一致，跨出去重窗口会重启动作。
  if (gripper_.acknowledged || gripper_.attempts_left == 0 || now < gripper_.next_send ||
    (gripper_.first_sent && now - *gripper_.first_sent > std::chrono::milliseconds(200)))
  {
    return;
  }
  if (sendBytes(ChassisProtocol::encodeGripper(gripper_.command))) {
    if (!gripper_.first_sent) {
      gripper_.first_sent = now;
      gripper_.prev_telemetry_state = latest_telemetry_.gripper_state;
    }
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
