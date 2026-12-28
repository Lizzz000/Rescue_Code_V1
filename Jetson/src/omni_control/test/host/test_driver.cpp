#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <vector>

#include "omni_control/driver/chassis_session.hpp"
#include "omni_control/mission/fsm/mission_fsm.hpp"
#include "omni_control/mission/node/gripper_bridge.hpp"
#include "omni_control/driver/control/velocity_arbiter.hpp"
#include "omni_control/driver/protocol/chassis_protocol.hpp"

using namespace omni_control_driver;

namespace
{
std::vector<std::uint8_t> hexToBytes(const char * hex)
{
  std::vector<std::uint8_t> out;
  const std::size_t n = std::strlen(hex);
  for (std::size_t i = 0U; i + 1U < n; i += 2U) {
    unsigned int val = 0U;
    std::sscanf(hex + i, "%2x", &val);
    out.push_back(static_cast<std::uint8_t>(val));
  }
  return out;
}

class MockSerialPort : public SerialPort
{
public:
  bool open(const std::string &, std::uint32_t, std::string &) override { open_ = !fail_open_; return open_; }
  void close() override { open_ = false; }
  bool isOpen() const noexcept override { return open_; }

  IoResult readSome(
    std::uint8_t * dst, std::size_t capacity, std::size_t & out_bytes, std::string &) override
  {
    if (fail_read_) {return IoResult::Failed;}
    if (rx_queue_.empty()) {
      out_bytes = 0U;
      return IoResult::WouldBlock;
    }
    out_bytes = 0U;
    while (!rx_queue_.empty() && out_bytes < capacity) {
      dst[out_bytes++] = rx_queue_.front();
      rx_queue_.pop_front();
    }
    return IoResult::Ok;
  }

  IoResult writeAll(const std::uint8_t * data, std::size_t len, std::string &) override
  {
    if (fail_write_) {return IoResult::Failed;}
    if (len > 2U && data[2] == block_next_message_) {
      block_next_message_ = 0U;
      return IoResult::WouldBlock;
    }
    tx_frames_.emplace_back(data, data + len);
    return IoResult::Ok;
  }

  std::uint8_t block_next_message_{0U};

  void pushRx(const std::vector<std::uint8_t> & bytes)
  {
    rx_queue_.insert(rx_queue_.end(), bytes.begin(), bytes.end());
  }

  bool fail_open_{false};
  bool fail_read_{false};
  bool fail_write_{false};
  bool open_{false};
  std::deque<std::uint8_t> rx_queue_;
  std::vector<std::vector<std::uint8_t>> tx_frames_;
};

void checkVelocityFrame(const MockSerialPort & port, ChassisMode mode, double vx = 0.0)
{
  assert(!port.tx_frames_.empty());
  const auto & frame = port.tx_frames_.back();
  assert(frame.size() == ChassisProtocol::kVelocityCmdLen + 6U);
  const auto seq = static_cast<std::uint16_t>(frame[4] | (frame[5] << 8));
  assert(frame == ChassisProtocol::encodeVelocity({seq, mode, vx, 0, 0}));
}

void testGoldenVectors()
{
  const VelocityCmd vel{1U, ChassisMode::Enable, 0.30, -0.15, 1.50};
  assert(ChassisProtocol::encodeVelocity(vel) == hexToBytes("A50201090100012C016AFFDC05DB01"));

  const GripperCmd grp{42U, GripperAction::Close, -50.0, 1500U};
  assert(ChassisProtocol::encodeGripper(grp) == hexToBytes("A50202092A000000020CFEDC052290"));

  SerialFrameParser parser;
  const auto tlm_frames = parser.feed(
    hexToBytes("A502101C39300000DC05000012FDFFFF460CFA009CFFF401EF01C05D0CFE07025CCC").data(), 34U);
  assert(tlm_frames.size() == 1U);
  Stm32Telemetry st{};
  assert(ChassisProtocol::decodeTelemetry(tlm_frames[0], st));
  assert(st.stamp_ms == 12345U);
  assert(std::fabs(st.vy_mps + 0.10) < 1e-4);
  assert(st.stm32_enabled && st.watchdog_latched && st.imu_ready && !st.motor_fault);

  const auto ack_frames = parser.feed(hexToBytes("A50211072A000000020CFEFEF9").data(), 13U);
  assert(ack_frames.size() == 1U);
  GripperAck ack{};
  assert(ChassisProtocol::decodeGripperAck(ack_frames[0], ack));
  assert(ack.req_id == 42U && ack.status == GripperState::Reached);
}

void testOmniVectorClampAndPriority()
{
  ArbiterLimits limits;
  limits.max_linear_mps = 0.50;
  limits.max_wz_rad_s = 2.0;
  limits.max_acc_vx_mps2 = 0.0;
  limits.max_acc_vy_mps2 = 0.0;
  limits.max_acc_wz_rad_s2 = 0.0;

  VelocityArbiter arb(limits);
  const auto t0 = VelocityArbiter::Clock::now();
  arb.updateTwist(CommandSource::Autonomy, {0.60, 0.80, 0.50}, t0);
  auto out = arb.sample(t0 + std::chrono::milliseconds(10));
  assert(out.active_source == CommandSource::Autonomy);
  assert(std::fabs(std::hypot(out.velocity.vx_mps, out.velocity.vy_mps) - 0.50) < 1e-4);
  assert(std::fabs(out.velocity.vx_mps - 0.30) < 1e-4);
  assert(std::fabs(out.velocity.vy_mps - 0.40) < 1e-4);

  // Teleop overrides Servo
  arb.updateTwist(CommandSource::Teleop, {0.0, -0.25, 1.0}, t0 + std::chrono::milliseconds(20));
  out = arb.sample(t0 + std::chrono::milliseconds(30));
  assert(out.active_source == CommandSource::Teleop);
  assert(std::fabs(out.velocity.vy_mps + 0.25) < 1e-4);
}

void testTeleopDoesNotReplayAutonomy()
{
  using namespace std::chrono_literals;
  const auto t = VelocityArbiter::Clock::now();
  for (const auto offset : {-10ms, 0ms, 200ms, 250ms}) {
    VelocityArbiter arb;
    const Twist2D automatic{0.4, 0, 0};
    // 覆盖接管前的残留命令、同一拍先后到达的两种顺序、接管中和超时边界。
    arb.updateTwist(CommandSource::Autonomy, automatic, t - 10ms);
    if (offset == 0ms) {arb.updateTwist(CommandSource::Autonomy, automatic, t);}
    arb.updateTwist(CommandSource::Teleop, {}, t);
    if (offset >= 0ms) {arb.updateTwist(CommandSource::Autonomy, automatic, t + offset);}
    assert(arb.sample(t + 250ms).active_source == CommandSource::Teleop);
    const auto released = arb.sample(t + 251ms);
    assert(released.active_source == CommandSource::None && released.velocity.vx_mps == 0);
    arb.updateTwist(CommandSource::Autonomy, automatic, t + 252ms);
    const auto resumed = arb.sample(t + 260ms);
    assert(resumed.active_source == CommandSource::Autonomy && resumed.velocity.vx_mps > 0);
  }
}

void testTelemetryWatchdog()
{
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  const auto t0 = ChassisSession::Clock::now();
  session.step(t0, nullptr, nullptr);
  raw->pushRx(hexToBytes("A502101C39300000DC05000012FDFFFF460CFA009CFFF401EF01C05D0CFE07025CCC"));
  session.step(t0 + std::chrono::milliseconds(10), nullptr, nullptr);
  assert(!raw->tx_frames_.empty() && raw->tx_frames_.back()[6] == 0U);
}

std::size_t countMsg(const MockSerialPort & port, std::uint8_t msg_id)
{
  std::size_t count = 0U;
  for (const auto & frame : port.tx_frames_) {
    if (frame.size() > 2U && frame[2] == msg_id) {
      ++count;
    }
  }
  return count;
}

std::vector<std::uint8_t> gripperAckFrame(std::uint32_t req_id, std::uint8_t status)
{
  std::vector<std::uint8_t> payload(7U, 0U);
  payload[0] = static_cast<std::uint8_t>(req_id & 0xFFU);
  payload[1] = static_cast<std::uint8_t>((req_id >> 8U) & 0xFFU);
  payload[2] = static_cast<std::uint8_t>((req_id >> 16U) & 0xFFU);
  payload[3] = static_cast<std::uint8_t>((req_id >> 24U) & 0xFFU);
  payload[4] = status;
  return SerialFrameCodec::encode(ChassisProtocol::kMsgGripperAck, payload);
}

std::vector<std::uint8_t> telemetryFrameWithStamp(
  std::uint32_t stamp_ms, std::uint8_t gripper_state, std::uint8_t flags = ChassisProtocol::kFlagImuReady)
{
  std::vector<std::uint8_t> payload(ChassisProtocol::kTelemetryLen, 0U);
  payload[0] = static_cast<std::uint8_t>(stamp_ms & 0xFFU);
  payload[1] = static_cast<std::uint8_t>((stamp_ms >> 8U) & 0xFFU);
  payload[2] = static_cast<std::uint8_t>((stamp_ms >> 16U) & 0xFFU);
  payload[3] = static_cast<std::uint8_t>((stamp_ms >> 24U) & 0xFFU);
  payload[26] = flags;
  payload[27] = gripper_state;
  return SerialFrameCodec::encode(ChassisProtocol::kMsgTelemetry, payload);
}

std::vector<std::uint8_t> telemetryFrame(std::uint8_t gripper_state)
{
  return telemetryFrameWithStamp(0U, gripper_state);
}

// 与实际 C 板一致，0x12 在同时间戳的 0x10 前到达，回显上一次速度帧序号。
void pushWheelFeedback(
  MockSerialPort & port, std::uint32_t stamp, std::int32_t rate = 0, bool wrong_echo = false)
{
  std::vector<std::uint8_t> payload(30U, 0U);
  const auto & cmd = port.tx_frames_.back();
  assert(cmd[2] == ChassisProtocol::kMsgVelocityCmd);
  for (unsigned int i = 0; i < 4; ++i) {
    payload[i] = static_cast<std::uint8_t>(stamp >> (8U * i));
    payload[26 + i] = static_cast<std::uint8_t>(static_cast<std::uint32_t>(rate) >> (8U * i));
  }
  payload[4] = cmd[4];
  payload[5] = cmd[5] ^ (wrong_echo ? 0x80 : 0);
  port.pushRx(SerialFrameCodec::encode(ChassisProtocol::kMsgWheels, payload));
}

void confirmStop(
  ChassisSession & session, MockSerialPort & port, ChassisSession::Clock::time_point start,
  std::uint32_t first_ms)
{
  for (std::uint32_t i = first_ms; i <= first_ms + 150U; i += 10U) {
    pushWheelFeedback(port, i);
    port.pushRx(telemetryFrameWithStamp(i, 0U));
    session.step(start + std::chrono::milliseconds(i), nullptr, nullptr);
    checkVelocityFrame(port, ChassisMode::Disable);
    assert(session.stats().active_source == CommandSource::None);
  }
}

void testDisconnectClearsSource()
{
  using namespace std::chrono_literals;
  for (const auto source : {CommandSource::Autonomy, CommandSource::Teleop}) {
    for (const bool fail_read : {true, false}) {
      auto port = std::make_unique<MockSerialPort>();
      auto * raw = port.get();
      ChassisSession session(std::move(port), SessionConfig{});
      const auto t = ChassisSession::Clock::now();
      session.step(t, nullptr, nullptr);
      raw->pushRx(telemetryFrame(0));
      session.step(t + 10ms, nullptr, nullptr);
      session.updateTwist(source, {0.4, 0, 0}, t + 10ms);
      session.step(t + 20ms, nullptr, nullptr);
      assert(session.stats().active_source == source);
      raw->fail_read_ = fail_read;
      raw->fail_write_ = !fail_read;
      raw->fail_open_ = true;
      session.step(t + 30ms, nullptr, nullptr);
      assert(!session.linkOnline() && session.stats().active_source == CommandSource::None);
      session.step(t + 600ms, nullptr, nullptr);
      assert(!raw->isOpen() && session.stats().active_source == CommandSource::None);
    }
  }
}

void testStopFeedbackBeforeRearm()
{
  using namespace std::chrono_literals;
  const auto t = ChassisSession::Clock::now();
  for (int fault = 0; fault < 6; ++fault) {
    auto mock = std::make_unique<MockSerialPort>();
    auto * port = mock.get();
    ChassisSession session(std::move(mock), SessionConfig{});
    session.requireStopFeedback();
    session.step(t, nullptr, nullptr);
    port->pushRx(telemetryFrameWithStamp(10U, 0U));
    session.step(t + 10ms, nullptr, nullptr);
    checkVelocityFrame(*port, ChassisMode::Disable);
    for (std::uint32_t ms = 20U; ms <= 300U; ms += 10U) {
      const auto now = t + std::chrono::milliseconds(ms);
      session.updateTwist(CommandSource::Teleop, {0.25, 0, 0}, now);
      const bool disturb = ms == 160U;
      if (disturb && fault == 5) {ms += 40U; continue;}
      if (!disturb || fault != 1) {
        pushWheelFeedback(*port, ms + (disturb && fault == 2 ? 1U : 0U),
          disturb && fault == 0 ? -3858 : 0, disturb && fault == 3);
      }
      const auto flags = ChassisProtocol::kFlagImuReady |
        (disturb && fault == 4 ? ChassisProtocol::kFlagEnabled : 0);
      port->pushRx(telemetryFrameWithStamp(ms, 0, flags));
      session.step(now, nullptr, nullptr);
      checkVelocityFrame(*port, ChassisMode::Disable);
    }
    // 门槛恢复后不重放最近的指令，只有新请求才能使能。
    confirmStop(session, *port, t, 310U);
    session.updateTwist(CommandSource::Teleop, {0.02, 0, 0}, t + 461ms);
    session.step(t + 470ms, nullptr, nullptr);
    checkVelocityFrame(*port, ChassisMode::Enable, 0.02);
    assert(session.setDriveMode(DriveMode::Disabled));
    assert(session.setDriveMode(DriveMode::TeleopOnly));
    session.updateTwist(CommandSource::Teleop, {0.02, 0, 0}, t + 471ms);
    session.step(t + 480ms, nullptr, nullptr);
    checkVelocityFrame(*port, ChassisMode::Disable);
    assert(session.setDriveMode(DriveMode::Estop));
    session.step(t + 490ms, nullptr, nullptr);
    checkVelocityFrame(*port, ChassisMode::EstopBrake);
  }
}

void testStopFeedbackAcrossBatches()
{
  using namespace std::chrono_literals;
  enum class Batch { Quiet, Rebound, Empty };
  for (const auto batch : {Batch::Quiet, Batch::Rebound, Batch::Empty}) {
    auto mock = std::make_unique<MockSerialPort>();
    auto * port = mock.get();
    ChassisSession session(std::move(mock), SessionConfig{});
    const auto t = ChassisSession::Clock::now();
    session.requireStopFeedback();
    session.step(t, nullptr, nullptr);
    port->pushRx(telemetryFrameWithStamp(20U, 0U));
    session.step(t + 20ms, nullptr, nullptr);
    checkVelocityFrame(*port, ChassisMode::Disable);
    // 主机 50 Hz 每拍读取两组 100 Hz 反馈，首次静止从主机时刻 40 ms 起算。
    const auto poll = [&](std::uint32_t ms) {
      if (ms != 200U || batch != Batch::Empty) {
        pushWheelFeedback(*port, ms - 10U);
        port->pushRx(telemetryFrameWithStamp(ms - 10U, 0U));
        pushWheelFeedback(*port, ms, ms == 200U && batch == Batch::Rebound ? -3858 : 0);
        port->pushRx(telemetryFrameWithStamp(ms, 0U));
      }
      session.step(t + std::chrono::milliseconds(ms), nullptr, nullptr);
    };
    for (std::uint32_t ms = 40U; ms <= 200U; ms += 20U) {
      poll(ms);
      checkVelocityFrame(*port, ChassisMode::Disable);
    }
    // 200 ms 这批只有两组均合格才可放行，首组达标后回弹、整批空读均不可。
    session.updateTwist(CommandSource::Teleop, {0.02, 0, 0}, t + 201ms);
    poll(220U);
    if (batch == Batch::Quiet) {
      checkVelocityFrame(*port, ChassisMode::Enable, 0.02);
    } else {
      checkVelocityFrame(*port, ChassisMode::Disable);
      confirmStop(session, *port, t, 230U);
      session.updateTwist(CommandSource::Teleop, {0.02, 0, 0}, t + 381ms);
      session.step(t + 390ms, nullptr, nullptr);
      checkVelocityFrame(*port, ChassisMode::Enable, 0.02);
    }
  }
}

void testWatchdogWaitsForClearTelemetry()
{
  using namespace std::chrono_literals;
  auto port = std::make_unique<MockSerialPort>();
  auto * raw = port.get();
  ChassisSession session(std::move(port), SessionConfig{});
  const auto t = ChassisSession::Clock::now();
  session.step(t, nullptr, nullptr);
  raw->pushRx(telemetryFrameWithStamp(10, 0));
  session.step(t + 10ms, nullptr, nullptr);
  session.updateTwist(CommandSource::Autonomy, {0.2, 0, 0}, t + 20ms);
  session.step(t + 20ms, nullptr, nullptr);
  assert(session.stats().active_source == CommandSource::Autonomy);
  raw->pushRx(telemetryFrameWithStamp(30, 0,
    ChassisProtocol::kFlagWatchdog | ChassisProtocol::kFlagImuReady));
  for (int tick = 3; tick <= 6; ++tick) {
    session.step(t + tick * 10ms, nullptr, nullptr);
    assert(raw->tx_frames_.size() == static_cast<std::size_t>(tick));
    assert(raw->tx_frames_.back()[6] == static_cast<std::uint8_t>(ChassisMode::Disable));
    assert(session.stats().active_source == CommandSource::None);
  }
  raw->pushRx(telemetryFrameWithStamp(70, 0));
  session.step(t + 70ms, nullptr, nullptr);
  checkVelocityFrame(*raw, ChassisMode::Disable);
  confirmStop(session, *raw, t, 80U);
  session.updateTwist(CommandSource::Autonomy, {0.02, 0, 0}, t + 231ms);
  session.step(t + 240ms, nullptr, nullptr);
  checkVelocityFrame(*raw, ChassisMode::Enable, 0.02);
}

void testGripperRequiresReadyImu()
{
  auto port = std::make_unique<MockSerialPort>();
  auto * raw = port.get();
  ChassisSession session(std::move(port), SessionConfig{});
  const auto t = ChassisSession::Clock::now();
  session.step(t, nullptr, nullptr);
  raw->pushRx(telemetryFrameWithStamp(10, 0, 0));
  session.step(t, nullptr, nullptr);
  assert(session.linkOnline());
  assert(session.requestGripper(GripperAction::Close, -50, 1500, t) == 0U);
}

void testWheelPairing()
{
  using namespace std::chrono_literals;
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  const auto t = ChassisSession::Clock::now();
  session.step(t, nullptr, nullptr);
  const auto wheel = hexToBytes("A502121E39300000FFFF18FCFFFFB80B0000F401000090EEFEFF0000000039300000141F");
  raw->pushRx(wheel);
  session.step(t + 1ms, nullptr, nullptr);
  assert(!session.linkOnline());
  raw->pushRx(telemetryFrameWithStamp(12345, 0));
  session.step(t + 2ms, nullptr, nullptr);
  const auto & measured = session.latestTelemetry().wheels;
  assert(measured && measured->command_seq == 65535);
  assert(measured->angle_rad[0] == -1 && measured->angle_rad[2] == 0.5);
  assert(measured->rate_rad_s[0] == -70 && measured->rate_rad_s[1] == 0);
  raw->pushRx(wheel);
  raw->pushRx(telemetryFrameWithStamp(12355, 0, 0));
  session.step(t + 12ms, nullptr, nullptr);
  assert(!session.latestTelemetry().wheels);
  session.updateTwist(CommandSource::Autonomy, {0.4, 0, 0}, t + 13ms);
  raw->pushRx(telemetryFrameWithStamp(12365, 0));
  session.step(t + 22ms, nullptr, nullptr);
  assert(session.stats().active_source == CommandSource::None);

  // 下次连接的首个轮帧不应跨越遥测超时后再拼入同时间戳的数据。
  session.shutdownSafe();
  session.step(t + 500ms, nullptr, nullptr);
  raw->pushRx(wheel);
  session.step(t + 510ms, nullptr, nullptr);
  raw->pushRx(telemetryFrameWithStamp(12345, 0));
  session.step(t + 760ms, nullptr, nullptr);
  assert(session.linkOnline() && !session.latestTelemetry().wheels);
}

void testEstopRejectsMovingGripper()
{
  using namespace std::chrono_literals;
  auto port = std::make_unique<MockSerialPort>();
  auto * raw = port.get();
  ChassisSession session(std::move(port), SessionConfig{});
  const auto now = ChassisSession::Clock::now();
  session.step(now, nullptr, nullptr);
  raw->pushRx(telemetryFrameWithStamp(10, 0));
  session.step(now + 10ms, nullptr, nullptr);
  session.updateTwist(CommandSource::Autonomy, {0.2, 0, 0}, now + 20ms);
  const auto id = session.requestGripper(GripperAction::Close, -50, 1500, now + 20ms);
  assert(id != 0);
  session.step(now + 20ms, nullptr, nullptr);
  assert(session.stats().last_gripper_ack_status == GripperState::Moving);
  assert(session.setDriveMode(DriveMode::Estop));
  session.step(now + 30ms, nullptr, nullptr);
  assert(session.stats().last_gripper_req_id == id);
  assert(session.stats().last_gripper_ack_status == GripperState::Rejected);
}

void testMissionCannotReleaseEstop()
{
  using namespace std::chrono_literals;
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  const auto t = ChassisSession::Clock::now();
  session.step(t, nullptr, nullptr);
  omni_control_mission::OmniMissionStateMachine mission;
  omni_control_mission::MissionInput input;
  input.link_online = true;
  input.imu_ready = true;
  input.raw_robot_pose = {0, 0, 0, true};
  input.chassis_disabled = true;
  const auto start = mission.step(input);
  assert(start.desired_drive_mode == 0U && start.request_gripper_close);
  input.gripper_ack_seq = start.gripper_cmd_seq;
  input.gripper_state = omni_control_mission::GripperFeedback::Reached;
  const auto running = mission.step(input);
  const auto requested = static_cast<DriveMode>(running.desired_drive_mode);
  assert(requested == DriveMode::Auto);
  assert(session.setDriveMode(DriveMode::Estop));
  // 模拟急停前已在途的自动请求，以及遥测触发的重试。
  assert(!session.setDriveMode(requested));
  assert(!session.requestMissionMode(requested));
  assert(!session.requestMissionMode(DriveMode::Disabled));
  assert(!session.setDriveMode(DriveMode::TeleopOnly));
  assert(!session.setDriveMode(DriveMode::Disabled));
  assert(session.requestGripper(GripperAction::Close, -50, 1500, t) == 0U);
  session.requestClearWatchdog();
  input.now_s = 0.31;
  input.operator_override = session.operatorOverride();
  const auto stopped = mission.step(input);
  assert(mission.state() == omni_control_mission::MissionState::Idle);
  assert(!stopped.publish_twist && stopped.gripper_cmd_seq == 0U);
  raw->pushRx(telemetryFrame(0U));
  session.step(t + 310ms, nullptr, nullptr);
  assert(raw->tx_frames_.back()[6] == static_cast<std::uint8_t>(ChassisMode::EstopBrake));
  session.shutdownSafe();
  assert(session.driveMode() == DriveMode::Estop);
  assert(raw->tx_frames_.back()[6] == static_cast<std::uint8_t>(ChassisMode::EstopBrake));
  session.step(t + 600ms, nullptr, nullptr);
  assert(!session.requestMissionMode(requested));
  assert(session.clearEstop());
  assert(!session.clearEstop());
  assert(!session.requestMissionMode(requested));
  assert(session.driveMode() == DriveMode::Disabled);
  session.updateTwist(CommandSource::Autonomy, {0.5, 0, 0}, t + 610ms);
  assert(session.setDriveMode(DriveMode::Auto));
  input.operator_override = session.operatorOverride();
  input.now_s = 0.62;
  mission.step(input);
  assert(mission.state() == omni_control_mission::MissionState::Idle);
  for (int ms : {620, 625, 630}) {
    raw->pushRx(telemetryFrameWithStamp(ms, 0U));
    session.step(t + std::chrono::milliseconds(ms), nullptr, nullptr);
    assert(raw->tx_frames_.back()[6] == static_cast<std::uint8_t>(ChassisMode::Disable));
    assert(session.stats().active_source == CommandSource::None);
  }
  assert(mission.handleControl(omni_control_mission::MissionControlCmd::Start, input.now_s));
  assert(session.requestMissionMode(requested));
  assert(session.setDriveMode(DriveMode::TeleopOnly));
  assert(!session.requestMissionMode(requested));
  assert(session.driveMode() == DriveMode::TeleopOnly);
  // 接管期间到达的自主速度不能在交还控制权时重放。
  session.updateTwist(CommandSource::Autonomy, {0.5, 0, 0}, t + 630ms);
  assert(session.setDriveMode(DriveMode::Auto));
  session.step(t + 640ms, nullptr, nullptr);
  assert(session.stats().active_source == CommandSource::None);
  confirmStop(session, *raw, t, 650U);
  session.updateTwist(CommandSource::Autonomy, {0.5, 0, 0}, t + 810ms);
  session.step(t + 820ms, nullptr, nullptr);
  assert(session.stats().active_source == CommandSource::Autonomy);
}

void testMissionMotionYieldsToTeleop()
{
  using namespace std::chrono_literals;
  namespace mission = omni_control_mission;
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  mission::OmniMissionStateMachine fsm;
  mission::GripperBridge gripper;
  mission::MissionInput in;
  const auto t = ChassisSession::Clock::now();
  session.step(t, nullptr, nullptr);
  const auto tick = [&](std::chrono::milliseconds ms) {
    raw->pushRx(telemetryFrameWithStamp(static_cast<std::uint32_t>(ms.count()), 0U));
    session.step(t + ms, nullptr, nullptr);
    const auto stats = session.stats();
    const auto & st = session.latestTelemetry();
    in.now_s = ms.count() * 0.001;
    in.link_online = stats.link_online;
    in.imu_ready = st.imu_ready;
    in.chassis_disabled = stats.drive_mode == DriveMode::Disabled && !st.stm32_enabled;
    in.raw_robot_pose = {st.odom_x_m, st.odom_y_m, st.yaw_rad, stats.link_online};
    in.operator_override = session.operatorOverride() || stats.active_source == CommandSource::Teleop;
    gripper.observe(stats.last_gripper_req_id,
      static_cast<std::uint8_t>(stats.last_gripper_ack_status), in);
  };
  tick(10ms);
  const auto waiting = fsm.step(in);
  assert(waiting.desired_drive_mode == 0U && waiting.gripper_cmd_seq == 0U);
  assert(session.requestMissionMode(static_cast<DriveMode>(waiting.desired_drive_mode)));
  tick(15ms);
  checkVelocityFrame(*raw, ChassisMode::Disable);
  const auto start = fsm.step(in);
  assert(start.request_gripper_close && start.gripper_cmd_seq && !start.publish_twist);
  assert(session.requestMissionMode(static_cast<DriveMode>(start.desired_drive_mode)));
  gripper.dispatch(start.gripper_cmd_seq, in);
  const auto id = session.requestGripper(GripperAction::Close, -50, 1500, t + 15ms);
  assert(id != 0U);
  gripper.acceptResponse(start.gripper_cmd_seq, id, in);
  tick(20ms);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1);
  raw->pushRx(gripperAckFrame(id, static_cast<std::uint8_t>(GripperState::Reached)));
  tick(30ms);
  checkVelocityFrame(*raw, ChassisMode::Disable);
  const auto ready = fsm.step(in);
  assert(ready.desired_drive_mode == 2U && !ready.publish_twist);
  assert(session.requestMissionMode(static_cast<DriveMode>(ready.desired_drive_mode)));
  assert(fsm.state() == mission::MissionState::TransitToPile);
  tick(40ms);
  const auto drive = fsm.step(in);
  assert(drive.publish_twist && drive.twist.vx > 0);
  const Twist2D forward{drive.twist.vx, drive.twist.vy, drive.twist.wz};
  session.updateTwist(CommandSource::Autonomy, forward, t + 40ms);
  tick(50ms);
  assert(session.stats().active_source == CommandSource::Autonomy);
  checkVelocityFrame(*raw, ChassisMode::Enable, 0.02);

  // AUTO 下外部遥控抢占。任务发出的停车零速和迟到的自主指令均不能覆盖遥控。
  session.updateTwist(CommandSource::Teleop, {-0.02, 0, 0}, t + 50ms);
  tick(60ms);
  checkVelocityFrame(*raw, ChassisMode::Enable, 0.0);
  assert(in.operator_override && !fsm.step(in).publish_twist);
  assert(fsm.state() == mission::MissionState::Idle);
  session.updateTwist(CommandSource::Autonomy, {}, t + 60ms);
  tick(70ms);
  assert(session.stats().active_source == CommandSource::Teleop);
  checkVelocityFrame(*raw, ChassisMode::Enable, -0.02);
  session.updateTwist(CommandSource::Autonomy, forward, t + 80ms);
  tick(300ms);
  assert(session.stats().active_source == CommandSource::Teleop);
  checkVelocityFrame(*raw, ChassisMode::Enable, -0.02);
  tick(310ms);
  assert(!in.operator_override && session.stats().active_source == CommandSource::None);
  checkVelocityFrame(*raw, ChassisMode::Enable, 0.0);
  const auto paused = fsm.step(in);
  assert(!paused.publish_twist && paused.desired_drive_mode == 0U);
  assert(session.requestMissionMode(static_cast<DriveMode>(paused.desired_drive_mode)));
  tick(320ms);
  checkVelocityFrame(*raw, ChassisMode::Disable);
  assert(fsm.handleControl(mission::MissionControlCmd::Start, in.now_s));
  const auto resume = fsm.step(in);
  assert(resume.publish_twist && resume.twist.vx > 0);
  assert(session.requestMissionMode(static_cast<DriveMode>(resume.desired_drive_mode)));
  session.updateTwist(CommandSource::Autonomy, {resume.twist.vx, 0, 0}, t + 320ms);
  confirmStop(session, *raw, t, 330U);
  session.updateTwist(CommandSource::Autonomy, {resume.twist.vx, 0, 0}, t + 481ms);
  tick(490ms);
  assert(session.stats().active_source == CommandSource::Autonomy);
  checkVelocityFrame(*raw, ChassisMode::Enable, 0.02);
  assert(session.setDriveMode(DriveMode::Estop));
  assert(!session.requestMissionMode(DriveMode::Auto));
  tick(500ms);
  checkVelocityFrame(*raw, ChassisMode::EstopBrake);
  assert(in.operator_override && !fsm.step(in).publish_twist);
}

void testEstopReleaseSurvivesReconnect()
{
  using namespace std::chrono_literals;
  for (int sent_before_failure : {0, 1}) {
    auto mock = std::make_unique<MockSerialPort>();
    auto * raw = mock.get();
    SessionConfig cfg;
    cfg.reconnect_interval = 10ms;
    ChassisSession session(std::move(mock), cfg);
    const auto t = ChassisSession::Clock::now();
    auto elapsed = 0ms;
    session.step(t, nullptr, nullptr);
    const auto step = [&]() {
      elapsed += 10ms;
      // 始终上报健康、未锁存，避免看门狗替急停逻辑补发失能帧。
      raw->pushRx(telemetryFrameWithStamp(static_cast<std::uint32_t>(elapsed.count()), 0U));
      session.step(t + elapsed, nullptr, nullptr);
    };
    const auto expect = [&](ChassisMode mode, double vx = 0.0) {
      const auto count = raw->tx_frames_.size();
      step();
      assert(session.linkOnline() && raw->tx_frames_.size() == count + 1);
      checkVelocityFrame(*raw, mode, vx);
      const auto source = vx == 0.0 ? CommandSource::None : CommandSource::Teleop;
      assert(session.stats().active_source == source);
    };

    assert(session.setDriveMode(DriveMode::Estop));
    expect(ChassisMode::EstopBrake);
    assert(session.clearEstop());
    assert(session.setDriveMode(DriveMode::TeleopOnly));
    session.updateTwist(CommandSource::Teleop, {0.4, 0, 0}, t + elapsed);
    if (sent_before_failure) {expect(ChassisMode::Disable);}
    raw->fail_write_ = true;
    const auto sent = raw->tx_frames_.size();
    step();
    assert(!raw->isOpen() && !session.linkOnline() && raw->tx_frames_.size() == sent);
    raw->fail_write_ = false;
    elapsed += 10ms;
    session.step(t + elapsed, nullptr, nullptr);
    assert(raw->isOpen() && !session.linkOnline() && raw->tx_frames_.size() == sent);
    for (int i = sent_before_failure; i < 3; ++i) {expect(ChassisMode::Disable);}

    // 旧指令仍在遥控有效期内，重连必须丢弃它。新指令可以正常驱动。
    assert(elapsed < cfg.arbiter_limits.teleop_timeout);
    expect(ChassisMode::Disable);
    confirmStop(session, *raw, t, static_cast<std::uint32_t>(elapsed.count() + 10));
    elapsed += 160ms;
    session.updateTwist(CommandSource::Teleop, {-0.01, 0, 0}, t + elapsed);
    expect(ChassisMode::Enable, -0.01);
  }
}

void testLinkGapDropsOldVelocity()
{
  using namespace std::chrono_literals;
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  const auto t = ChassisSession::Clock::now();
  session.step(t, nullptr, nullptr);
  raw->pushRx(telemetryFrame(0U));
  session.step(t + 1ms, nullptr, nullptr);
  session.updateTwist(CommandSource::Autonomy, {0.4, 0, 0}, t + 2ms);
  session.step(t + 3ms, nullptr, nullptr);
  assert(session.stats().active_source == CommandSource::Autonomy);
  // 遥测已断 250 ms，但最后一条自主速度仍在 300 ms 有效期内。
  raw->pushRx(telemetryFrameWithStamp(255, 0U));
  session.step(t + 255ms, nullptr, nullptr);
  assert(session.stats().link_online && session.stats().active_source == CommandSource::None);
  session.updateTwist(CommandSource::Autonomy, {0.4, 0, 0}, t + 256ms);
  session.step(t + 257ms, nullptr, nullptr);
  checkVelocityFrame(*raw, ChassisMode::Disable);
  confirmStop(session, *raw, t, 265U);
  session.updateTwist(CommandSource::Autonomy, {0.4, 0, 0}, t + 416ms);
  session.step(t + 425ms, nullptr, nullptr);
  assert(session.stats().active_source == CommandSource::Autonomy);
}

void testStopDiscardsCommands()
{
  using namespace std::chrono_literals;
  const auto t = VelocityArbiter::Clock::now();
  for (auto stop : {DriveMode::Estop, DriveMode::Disabled}) {
    for (auto source : {CommandSource::Teleop, CommandSource::Autonomy}) {
      VelocityArbiter arb;
      const Twist2D cmd{0.5, -0.2, 1.0};
      arb.updateTwist(source, cmd, t);
      assert(arb.sample(t).active_source == source);
      arb.setDriveMode(stop);
      arb.sample(t + 10ms);
      arb.setDriveMode(DriveMode::Auto);
      assert(arb.sample(t + 15ms).active_source == CommandSource::None);
      arb.setDriveMode(stop);
      arb.updateTwist(source, cmd, t + 20ms);
      arb.setDriveMode(DriveMode::Auto);
      const auto out = arb.sample(t + 60ms);
      assert(out.active_source == CommandSource::None);
      assert(out.velocity.vx_mps == 0 && out.velocity.vy_mps == 0 && out.velocity.wz_rad_s == 0);
      arb.updateTwist(source, cmd, t + 70ms);
      assert(arb.sample(t + 70ms).active_source == source);
    }
  }
}

void testGripperRequiresFreshLinkAndSentRequest()
{
  using namespace std::chrono_literals;
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  const auto t = ChassisSession::Clock::now();
  session.step(t, nullptr, nullptr);
  assert(session.requestGripper(GripperAction::Open, 0, 1500, t) == 0U);
  raw->pushRx(telemetryFrameWithStamp(1U, 0));
  session.step(t + 1ms, nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 0);
  const auto id = session.requestGripper(GripperAction::Close, -50, 1500, t + 2ms);
  assert(id != 0U);
  raw->block_next_message_ = ChassisProtocol::kMsgGripperCmd;
  session.step(t + 5ms, nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 0);
  // 上位机重启后可能复用编号，首次实际写出前到达的同号回执属于旧事务。
  raw->pushRx(gripperAckFrame(id, static_cast<std::uint8_t>(GripperState::Reached)));
  session.step(t + 10ms, nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1);
  assert(session.stats().last_gripper_ack_status == GripperState::Moving);
  // 执行线程卡顿后，不能在下位机 200 ms 去重窗之外重发并重新启动机械动作。
  raw->pushRx(telemetryFrameWithStamp(220U, 1));
  session.step(t + 220ms, nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1);
  raw->pushRx(gripperAckFrame(id, static_cast<std::uint8_t>(GripperState::Reached)));
  session.step(t + 225ms, nullptr, nullptr);
  assert(session.stats().last_gripper_ack_status == GripperState::Reached);
  assert(session.requestGripper(GripperAction::Open, 0, 1500, t + 470ms) == 0U);
}

void testGripperTransferOfControl()
{
  using namespace std::chrono_literals;
  for (bool via_mode : {false, true}) {
    auto mock = std::make_unique<MockSerialPort>();
    auto * raw = mock.get();
    ChassisSession session(std::move(mock), SessionConfig{});
    const auto t = ChassisSession::Clock::now();
    session.step(t, nullptr, nullptr);
    raw->pushRx(telemetryFrame(0U));
    session.step(t + 1ms, nullptr, nullptr);
    const auto id = session.requestGripper(GripperAction::Close, -50, 1500, t + 2ms);
    session.step(t + 10ms, nullptr, nullptr);
    // 正常抓取时底盘保持零速，不影响等待回执的事务。
    session.updateTwist(CommandSource::Autonomy, {}, t + 20ms);
    session.step(t + 60ms, nullptr, nullptr);
    assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 2);
    if (via_mode) {
      assert(session.setDriveMode(DriveMode::TeleopOnly));
    } else {
      session.updateTwist(CommandSource::Teleop, {0, 0.1, 0}, t + 70ms);
    }
    session.step(t + 110ms, nullptr, nullptr);
    assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 2);
    raw->pushRx(gripperAckFrame(id, static_cast<std::uint8_t>(GripperState::Stalled)));
    session.step(t + 120ms, nullptr, nullptr);
    assert(session.stats().last_gripper_req_id == id);
    assert(session.stats().last_gripper_ack_status == GripperState::Stalled);
    // 接管完成后，上位机新发的调试动作仍可执行。
    const auto manual = session.requestGripper(GripperAction::Open, 0, 1500, t + 121ms);
    session.updateTwist(CommandSource::Teleop, {}, t + 122ms);
    session.step(t + 130ms, nullptr, nullptr);
    assert(manual != 0U && manual != id);
    assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 3);
    raw->pushRx(gripperAckFrame(manual, static_cast<std::uint8_t>(GripperState::Moving)));
    raw->pushRx(telemetryFrameWithStamp(140U, static_cast<std::uint8_t>(GripperState::Moving)));
    session.step(t + 140ms, nullptr, nullptr);
    // 重复的 0x10 不得让新请求提前完成。
    raw->pushRx(telemetryFrameWithStamp(140U, static_cast<std::uint8_t>(GripperState::Reached)));
    session.step(t + 150ms, nullptr, nullptr);
    assert(session.stats().last_gripper_ack_status == GripperState::Moving);
    raw->pushRx(telemetryFrameWithStamp(160U, static_cast<std::uint8_t>(GripperState::Reached)));
    session.step(t + 160ms, nullptr, nullptr);
    assert(session.stats().last_gripper_ack_status == GripperState::Reached);
  }
}

void testMissionDisableStopsGripperRetries()
{
  using namespace std::chrono_literals;
  for (bool sent : {false, true}) {
    auto mock = std::make_unique<MockSerialPort>();
    auto * raw = mock.get();
    ChassisSession session(std::move(mock), SessionConfig{});
    const auto t = ChassisSession::Clock::now();
    session.step(t, nullptr, nullptr);
    raw->pushRx(telemetryFrame(0));
    session.step(t + 1ms, nullptr, nullptr);
    const auto id = session.requestGripper(GripperAction::Close, -50, 1500, t + 2ms);
    assert(id != 0U);
    if (sent) {session.step(t + 10ms, nullptr, nullptr);}
    assert(session.requestMissionMode(DriveMode::Disabled));
    session.step(t + 70ms, nullptr, nullptr);
    assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == (sent ? 1U : 0U));
    if (sent) {
      raw->pushRx(gripperAckFrame(id, static_cast<std::uint8_t>(GripperState::Stalled)));
      session.step(t + 80ms, nullptr, nullptr);
      assert(session.stats().last_gripper_ack_status == GripperState::Stalled);
    } else {
      assert(session.stats().last_gripper_ack_status == GripperState::Rejected);
    }
    assert(session.requestMissionMode(DriveMode::Auto));
  }
}

void testFaultClearsVelocity()
{
  using namespace std::chrono_literals;
  for (const auto fault : {ChassisProtocol::kFlagWatchdog, ChassisProtocol::kFlagMotorFault}) {
    auto mock = std::make_unique<MockSerialPort>();
    auto * raw = mock.get();
    ChassisSession session(std::move(mock), SessionConfig{});
    const auto t = ChassisSession::Clock::now();
    session.step(t, nullptr, nullptr);
    raw->pushRx(telemetryFrame(0));
    session.step(t + 1ms, nullptr, nullptr);
    session.updateTwist(CommandSource::Autonomy, {0.4, 0, 0}, t + 2ms);
    raw->pushRx(telemetryFrameWithStamp(10U, 0, fault));
    session.step(t + 10ms, nullptr, nullptr);
    assert(raw->tx_frames_.back()[6] == static_cast<std::uint8_t>(ChassisMode::Disable));
    // 已发出的上位机命令可能在故障期间才到达，不能在解除后恢复。
    session.updateTwist(CommandSource::Autonomy, {0.4, 0, 0}, t + 15ms);
    assert(session.requestGripper(GripperAction::Close, -50, 1500, t + 15ms) == 0U);
    raw->pushRx(telemetryFrameWithStamp(20U, 0));
    session.step(t + 20ms, nullptr, nullptr);
    session.step(t + 30ms, nullptr, nullptr);
    session.step(t + 40ms, nullptr, nullptr);
    assert(session.stats().active_source == CommandSource::None);
    assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 0);
    session.updateTwist(CommandSource::Autonomy, {0.4, 0, 0}, t + 41ms);
    session.step(t + 50ms, nullptr, nullptr);
    assert(session.stats().active_source == CommandSource::Autonomy);
  }
}

void testShutdownCancelsGripper()
{
  using namespace std::chrono_literals;
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  const auto t = ChassisSession::Clock::now();
  session.step(t, nullptr, nullptr);
  raw->pushRx(telemetryFrame(0U));
  session.step(t, nullptr, nullptr);
  const auto old_id = session.requestGripper(GripperAction::Close, -50, 1500, t);
  session.step(t + 10ms, nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1);
  session.shutdownSafe();
  session.step(t + 500ms, nullptr, nullptr);
  session.step(t + 510ms, nullptr, nullptr);
  assert(raw->isOpen() && countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1);
  raw->pushRx(gripperAckFrame(old_id, static_cast<std::uint8_t>(GripperState::Reached)));
  raw->pushRx(telemetryFrameWithStamp(520, 0));
  session.step(t + 520ms, nullptr, nullptr);
  assert(session.stats().last_gripper_req_id == 0);
  assert(session.stats().last_gripper_ack_status == GripperState::Idle);
  const auto id = session.requestGripper(GripperAction::Open, 0, 1500, t + 530ms);
  assert(id != 0 && id != old_id);
  session.step(t + 540ms, nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 2);
}

void testIdleAckDoesNotCancelTimeout()
{
  using namespace std::chrono_literals;
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  const auto t = ChassisSession::Clock::now();
  session.step(t, nullptr, nullptr);
  raw->pushRx(telemetryFrame(0U));
  session.step(t, nullptr, nullptr);
  const auto id = session.requestGripper(GripperAction::Close, -50, 100, t);
  session.step(t + 10ms, nullptr, nullptr);
  raw->pushRx(gripperAckFrame(id, static_cast<std::uint8_t>(GripperState::Idle)));
  session.step(t + 59ms, nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1);
  session.step(t + 60ms, nullptr, nullptr);
  session.step(t + 110ms, nullptr, nullptr);
  for (auto elapsed : {200ms, 400ms}) {
    raw->pushRx(telemetryFrameWithStamp(elapsed.count(), 0));
    session.step(t + elapsed, nullptr, nullptr);
  }
  session.step(t + 599ms, nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 3);
  assert(session.stats().last_gripper_ack_status == GripperState::Moving);
  session.step(t + 600ms, nullptr, nullptr);
  assert(session.stats().last_gripper_ack_status == GripperState::Timeout);
  raw->pushRx(gripperAckFrame(id, static_cast<std::uint8_t>(GripperState::Moving)));
  session.step(t + 610ms, nullptr, nullptr);
  assert(session.stats().last_gripper_ack_status == GripperState::Timeout);
}

void testPlanarRampPreservesDirection()
{
  using namespace std::chrono_literals;
  ArbiterLimits limits;
  limits.max_acc_vx_mps2 = 1.0;
  limits.max_acc_vy_mps2 = 3.0;
  VelocityArbiter arb(limits);
  const auto t = VelocityArbiter::Clock::now();
  arb.updateTwist(CommandSource::Autonomy, {0.4, -0.2, 1.0}, t);
  const auto v = arb.sample(t).velocity;
  assert(std::fabs(v.vx_mps - 0.01) < 1e-9);
  assert(std::fabs(v.vy_mps + 0.005) < 1e-9);
  assert(std::fabs(v.wz_rad_s - 0.06) < 1e-9);
  arb.updateTwist(CommandSource::Autonomy, {0.01, 0.5, 0}, t + 10ms);
  assert(std::fabs(arb.sample(t + 10ms).velocity.vy_mps - 0.025) < 1e-9);
}

void testLinkRequiresFreshTelemetry()
{
  using namespace std::chrono_literals;
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  const auto t0 = ChassisSession::Clock::now();
  session.step(t0, nullptr, nullptr);
  assert(raw->isOpen() && !session.stats().link_online);

  raw->pushRx(telemetryFrame(0U));
  session.step(t0 + 10ms, nullptr, nullptr);
  assert(session.stats().link_online);
  raw->pushRx(gripperAckFrame(1U, 1U));
  session.step(t0 + 259ms, nullptr, nullptr);
  assert(session.stats().link_online);
  session.step(t0 + 260ms, nullptr, nullptr);
  assert(!session.stats().link_online);

  raw->pushRx(telemetryFrameWithStamp(490, 0U));
  session.step(t0 + 490ms, nullptr, nullptr);
  assert(session.stats().link_online);
  raw->close();
  assert(!session.stats().link_online);
  session.step(t0 + 500ms, nullptr, nullptr);
  assert(raw->isOpen() && !session.stats().link_online);
}

void testGripperMovingAckStopsRetryAndTelemetryPromotes()
{
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  const auto t0 = ChassisSession::Clock::now();
  session.step(t0, nullptr, nullptr);
  raw->pushRx(telemetryFrame(0U));
  session.step(t0, nullptr, nullptr);

  const auto req = session.requestGripper(GripperAction::Close, -50.0, 1500U, t0);
  assert(req != 0U);
  session.step(t0 + std::chrono::milliseconds(60), nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1U);

  raw->pushRx(gripperAckFrame(req, static_cast<std::uint8_t>(GripperState::Moving)));
  session.step(t0 + std::chrono::milliseconds(80), nullptr, nullptr);
  session.step(t0 + std::chrono::milliseconds(200), nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1U);
  assert(session.stats().last_gripper_ack_status == GripperState::Moving);

  raw->pushRx(telemetryFrameWithStamp(220U, static_cast<std::uint8_t>(GripperState::Stalled)));
  session.step(t0 + std::chrono::milliseconds(220), nullptr, nullptr);
  assert(session.stats().last_gripper_ack_status == GripperState::Stalled);

  const auto second = session.requestGripper(GripperAction::Open, 0.0, 1500U, t0 + std::chrono::milliseconds(300));
  session.step(t0 + std::chrono::milliseconds(360), nullptr, nullptr);
  raw->pushRx(gripperAckFrame(second, static_cast<std::uint8_t>(GripperState::Moving)));
  session.step(t0 + std::chrono::milliseconds(380), nullptr, nullptr);
  raw->pushRx(telemetryFrameWithStamp(400U, static_cast<std::uint8_t>(GripperState::Reached)));
  session.step(t0 + std::chrono::milliseconds(400), nullptr, nullptr);
  assert(session.stats().last_gripper_ack_status == GripperState::Reached);
}

void testEstopSuppressesUnlockAndSlewClampedAndStaleAckIgnored()
{
  // 1. Post-slew linear clamp prevents diagonal overshoot above max_linear_mps
  ArbiterLimits lim;
  lim.max_linear_mps = 0.80;
  lim.max_acc_vx_mps2 = 2.0;
  lim.max_acc_vy_mps2 = 2.0;
  VelocityArbiter arb(lim);
  const auto t0 = VelocityArbiter::Clock::now();
  arb.updateTwist(CommandSource::Autonomy, {0.565, 0.565, 0.0}, t0);
  for (int i = 1; i <= 50; ++i) {
    arb.updateTwist(CommandSource::Autonomy, {0.565, 0.565, 0.0}, t0 + std::chrono::milliseconds(10 * i));
    arb.sample(t0 + std::chrono::milliseconds(10 * i));
  }
  const auto t1 = t0 + std::chrono::milliseconds(510);
  arb.updateTwist(CommandSource::Autonomy, {0.80, 0.0, 0.0}, t1);
  const auto step_out = arb.sample(t1);
  assert(std::hypot(step_out.velocity.vx_mps, step_out.velocity.vy_mps) <= 0.80 + 1e-6);

  // 2. ESTOP suppresses watchdog unlock & clear_watchdog, and stale 0x11 ACK is ignored
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  session.step(t0, nullptr, nullptr);  // opens mock port
  session.setDriveMode(DriveMode::Estop);
  session.requestClearWatchdog();
  // Push latched telemetry (flags=0x02)
  std::vector<std::uint8_t> tlm_payload(28, 0U);
  tlm_payload[26] = 0x02U;
  raw->pushRx(SerialFrameCodec::encode(ChassisProtocol::kMsgTelemetry, tlm_payload));
  session.step(t0 + std::chrono::milliseconds(10), nullptr, nullptr);
  assert(raw->tx_frames_.size() == 1U);
  SerialFrameParser parser;
  auto frames = parser.feed(raw->tx_frames_[0].data(), raw->tx_frames_[0].size());
  assert(frames.size() == 1U);
  assert(frames[0].payload[2] == static_cast<std::uint8_t>(ChassisMode::EstopBrake));

  // Stale 0x11 ACK for req 1 does not clobber req 2
  assert(session.clearEstop());
  assert(session.setDriveMode(DriveMode::Auto));
  raw->pushRx(telemetryFrameWithStamp(11U, 0));
  session.step(t0 + std::chrono::milliseconds(11), nullptr, nullptr);
  const auto req1 = session.requestGripper(GripperAction::Close, -50.0, 0U, t0 + std::chrono::milliseconds(12));
  const auto req2 = session.requestGripper(GripperAction::Open, 0.0, 0U, t0 + std::chrono::milliseconds(13));
  assert(req1 != 0U && req2 != 0U && req1 != req2);
  raw->pushRx(gripperAckFrame(req1, static_cast<std::uint8_t>(GripperState::Stalled)));
  session.step(t0 + std::chrono::milliseconds(20), nullptr, nullptr);
  assert(session.stats().last_gripper_req_id == req2);
  assert(session.stats().last_gripper_ack_status == GripperState::Moving);

  // 3. shutdownSafe sends Disable and closes port
  session.shutdownSafe();
  assert(!session.linkOnline());
}

void testInvalidGripperStateAndTimeoutCallbackAndWouldBlock()
{
  // 1. Out-of-range gripper_state in 0x10 and 0x11 must be rejected
  std::vector<std::uint8_t> bad_tlm(ChassisProtocol::kTelemetryLen, 0U);
  bad_tlm[27] = 99U;
  Stm32Telemetry tlm{};
  assert(!ChassisProtocol::decodeTelemetry({ChassisProtocol::kMsgTelemetry, bad_tlm}, tlm));

  std::vector<std::uint8_t> bad_ack(ChassisProtocol::kGripperAckLen, 0U);
  bad_ack[4] = 99U;
  GripperAck ack{};
  assert(!ChassisProtocol::decodeGripperAck({ChassisProtocol::kMsgGripperAck, bad_ack}, ack));

  // 2. WouldBlock does not consume a retry attempt; timeout invokes callback
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  const auto t0 = ChassisSession::Clock::now();
  session.step(t0, nullptr, nullptr);
  raw->pushRx(telemetryFrame(0U));
  session.step(t0, nullptr, nullptr);

  const auto req = session.requestGripper(GripperAction::Close, -50.0, 200U, t0);
  raw->block_next_message_ = ChassisProtocol::kMsgVelocityCmd;
  session.step(t0 + std::chrono::milliseconds(1), nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1U);

  // Block the gripper retry once, then let it succeed on the next tick (still 3 total attempts)
  raw->block_next_message_ = ChassisProtocol::kMsgGripperCmd;
  session.step(t0 + std::chrono::milliseconds(55), nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1U);
  session.step(t0 + std::chrono::milliseconds(60), nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 2U);
  session.step(t0 + std::chrono::milliseconds(110), nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 3U);

  bool saw_timeout = false;
  for (int ms : {200, 400, 600}) {
    raw->pushRx(telemetryFrameWithStamp(ms, 0));
    session.step(t0 + std::chrono::milliseconds(ms), nullptr, nullptr);
  }
  session.step(
    t0 + std::chrono::milliseconds(701),
    nullptr,
    [&](const GripperAck & cb_ack) {
      if (cb_ack.req_id == req && cb_ack.status == GripperState::Timeout) {
        saw_timeout = true;
      }
    });
  assert(saw_timeout);
  assert(session.stats().last_gripper_ack_status == GripperState::Timeout);
}

void testReconnectAndTimestampReset()
{
  using namespace std::chrono_literals;
  auto port = std::make_unique<MockSerialPort>();
  auto * raw = port.get();
  ChassisSession session(std::move(port), SessionConfig{});
  const auto t = ChassisSession::Clock::now();
  session.step(t, nullptr, nullptr);
  raw->pushRx(telemetryFrameWithStamp(125, 0));
  session.step(t + 10ms, nullptr, nullptr);
  session.requestGripper(GripperAction::Close, -50, 1500, t + 10ms);
  session.step(t + 20ms, nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1);
  raw->close();
  session.step(t + 600ms, nullptr, nullptr);
  raw->pushRx(telemetryFrameWithStamp(900, 0));
  session.step(t + 610ms, nullptr, nullptr);
  assert(session.linkOnline());
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1);
  session.updateTwist(CommandSource::Autonomy, {0.4, 0, 0}, t + 615ms);
  raw->pushRx(telemetryFrameWithStamp(0, 0));
  session.step(t + 620ms, nullptr, nullptr);
  assert(!session.linkOnline() && session.stats().last_error.find("reset") != std::string::npos);
  assert(raw->tx_frames_.back()[6] == static_cast<std::uint8_t>(ChassisMode::Disable));
  raw->pushRx(telemetryFrameWithStamp(0, 0));
  session.step(t + 630ms, nullptr, nullptr);
  assert(!session.linkOnline());
  raw->pushRx(telemetryFrameWithStamp(10, 0));
  session.step(t + 640ms, nullptr, nullptr);
  assert(session.linkOnline() && session.stats().last_error.empty());
  assert(session.stats().active_source == CommandSource::None);
  session.shutdownSafe();
  session.step(t + 1200ms, nullptr, nullptr);
  raw->pushRx(telemetryFrameWithStamp(0xfffffff6U, 0));
  session.step(t + 1210ms, nullptr, nullptr);
  raw->pushRx(telemetryFrameWithStamp(0U, 0));
  session.step(t + 1220ms, nullptr, nullptr);
  assert(session.linkOnline() && session.stats().last_error.empty());
}

void testScurveAndDriverHardening()
{
  using namespace std::chrono_literals;

  // 1. 2D vector jerk-limited S-curve: straight diagonal, zero overshoot, smooth reversal
  ArbiterLimits lim;
  lim.max_linear_mps = 0.80;
  lim.max_wz_rad_s = 3.50;
  lim.max_acc_vx_mps2 = 2.0;
  lim.max_acc_vy_mps2 = 2.0;
  lim.max_acc_wz_rad_s2 = 6.0;
  lim.max_jerk_linear_mps3 = 20.0;
  lim.max_jerk_wz_rad_s3 = 60.0;
  VelocityArbiter arb(lim);
  const auto t0 = VelocityArbiter::Clock::now();
  arb.updateTwist(CommandSource::Autonomy, {0.40, 0.30, 1.50}, t0);
  double prev_vx = 0.0;
  double prev_vy = 0.0;
  double prev_wz = 0.0;
  for (int i = 0; i <= 60; ++i) {
    const auto ti = t0 + std::chrono::milliseconds(10 * i);
    arb.updateTwist(CommandSource::Autonomy, {0.40, 0.30, 1.50}, ti);
    const auto v = arb.sample(ti).velocity;
    assert(v.vx_mps >= prev_vx - 1e-9 && v.vx_mps <= 0.40 + 1e-6);
    assert(v.vy_mps >= prev_vy - 1e-9 && v.vy_mps <= 0.30 + 1e-6);
    assert(v.wz_rad_s >= prev_wz - 1e-9 && v.wz_rad_s <= 1.50 + 1e-6);
    if (std::hypot(v.vx_mps, v.vy_mps) > 1e-6) {
      assert(std::fabs(v.vx_mps * 0.30 - v.vy_mps * 0.40) < 1e-6);
    }
    prev_vx = v.vx_mps;
    prev_vy = v.vy_mps;
    prev_wz = v.wz_rad_s;
  }
  assert(std::fabs(prev_vx - 0.40) < 1e-4);
  assert(std::fabs(prev_vy - 0.30) < 1e-4);
  assert(std::fabs(prev_wz - 1.50) < 1e-4);
  arb.resetRamp();
  arb.clearCommands();
  assert(std::fabs(arb.sample(t0 + 620ms).velocity.vx_mps) < 1e-9);

  // 2. Link offline sends Disable, ESTOP still sends EstopBrake
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  session.step(t0, nullptr, nullptr);  // open port, no telemetry yet
  session.updateTwist(CommandSource::Autonomy, {0.5, 0.0, 0.0}, t0 + 10ms);
  session.step(t0 + 10ms, nullptr, nullptr);
  assert(!raw->tx_frames_.empty());
  assert(raw->tx_frames_.back()[6] == static_cast<std::uint8_t>(ChassisMode::Disable));
  session.setDriveMode(DriveMode::Estop);
  session.step(t0 + 20ms, nullptr, nullptr);
  assert(raw->tx_frames_.back()[6] == static_cast<std::uint8_t>(ChassisMode::EstopBrake));
  assert(session.clearEstop());
  assert(session.setDriveMode(DriveMode::Auto));

  // 3. Stale 0x10 terminal state matching prev_telemetry_state ignored within 80 ms
  raw->pushRx(telemetryFrameWithStamp(100U, static_cast<std::uint8_t>(GripperState::Stalled)));
  session.step(t0 + 30ms, nullptr, nullptr);
  const auto req = session.requestGripper(GripperAction::Close, -50.0, 1500U, t0 + 40ms);
  session.step(t0 + 45ms, nullptr, nullptr);
  raw->pushRx(gripperAckFrame(req, static_cast<std::uint8_t>(GripperState::Moving)));
  raw->pushRx(telemetryFrameWithStamp(110U, static_cast<std::uint8_t>(GripperState::Stalled)));
  session.step(t0 + 50ms, nullptr, nullptr);
  assert(session.stats().last_gripper_ack_status == GripperState::Moving);
  // Once 0x10 reports Moving, subsequent terminal Stalled is accepted
  raw->pushRx(telemetryFrameWithStamp(120U, static_cast<std::uint8_t>(GripperState::Moving)));
  session.step(t0 + 60ms, nullptr, nullptr);
  bool saw_promoted = false;
  raw->pushRx(telemetryFrameWithStamp(130U, static_cast<std::uint8_t>(GripperState::Stalled)));
  session.step(
    t0 + 70ms,
    nullptr,
    [&](const GripperAck & ack) {
      if (ack.req_id == req && ack.status == GripperState::Stalled) {
        saw_promoted = true;
      }
    });
  assert(saw_promoted);
  assert(session.stats().last_gripper_ack_status == GripperState::Stalled);

  // 4. STM32 timestamp backward reboot detection & frozen timestamp link drop + recovery
  raw->pushRx(telemetryFrameWithStamp(10U, static_cast<std::uint8_t>(GripperState::Idle)));
  session.step(t0 + 80ms, nullptr, nullptr);
  assert(session.stats().last_error.find("reset") != std::string::npos);
  raw->pushRx(telemetryFrameWithStamp(10U, static_cast<std::uint8_t>(GripperState::Idle)));
  session.step(t0 + 340ms, nullptr, nullptr);
  assert(!session.stats().link_online);
  assert(session.stats().last_error.find("frozen") != std::string::npos);
  raw->pushRx(telemetryFrameWithStamp(20U, static_cast<std::uint8_t>(GripperState::Idle)));
  session.step(t0 + 350ms, nullptr, nullptr);
  assert(session.stats().link_online);
  assert(session.stats().last_error.empty());

  // 5. Zero max_linear_mps with S-curve enabled produces finite 0.0 (no NaN)
  ArbiterLimits zero_lim;
  zero_lim.max_linear_mps = 0.0;
  zero_lim.max_acc_vx_mps2 = 2.0;
  zero_lim.max_acc_vy_mps2 = 2.0;
  zero_lim.max_jerk_linear_mps3 = 30.0;
  VelocityArbiter zero_arb(zero_lim);
  zero_arb.updateTwist(CommandSource::Autonomy, {0.5, 0.5, 0.0}, t0);
  const auto z_out = zero_arb.sample(t0 + 10ms).velocity;
  assert(std::isfinite(z_out.vx_mps) && std::isfinite(z_out.vy_mps));
  assert(z_out.vx_mps == 0.0 && z_out.vy_mps == 0.0);

  // 6. Anti-stiction floor lifts tiny standalone commands, preserves ratio, avoids zig-zag
  ArbiterLimits floor_lim;
  floor_lim.max_linear_mps = 0.80;
  floor_lim.max_wz_rad_s = 3.50;
  floor_lim.min_linear_mps = 0.06;
  floor_lim.min_wz_rad_s = 0.25;
  floor_lim.max_acc_vx_mps2 = 0.0;
  floor_lim.max_acc_vy_mps2 = 0.0;
  floor_lim.max_acc_wz_rad_s2 = 0.0;
  VelocityArbiter floor_arb(floor_lim);
  floor_arb.updateTwist(CommandSource::Autonomy, {0.0, 0.0, 0.0}, t0);
  auto f_out = floor_arb.sample(t0).velocity;
  assert(f_out.vx_mps == 0.0 && f_out.vy_mps == 0.0 && f_out.wz_rad_s == 0.0);

  floor_arb.updateTwist(CommandSource::Autonomy, {0.015, 0.020, 0.0}, t0 + 10ms);
  f_out = floor_arb.sample(t0 + 10ms).velocity;
  assert(std::fabs(std::hypot(f_out.vx_mps, f_out.vy_mps) - 0.06) < 1e-6);
  assert(std::fabs(f_out.vx_mps - 0.036) < 1e-6 && std::fabs(f_out.vy_mps - 0.048) < 1e-6);

  floor_arb.updateTwist(CommandSource::Autonomy, {0.0, 0.0, -0.10}, t0 + 20ms);
  f_out = floor_arb.sample(t0 + 20ms).velocity;
  assert(std::fabs(f_out.wz_rad_s + 0.25) < 1e-6);

  // Rolling forward with tiny heading trim must NOT boost wz
  floor_arb.updateTwist(CommandSource::Autonomy, {0.50, 0.0, 0.02}, t0 + 30ms);
  f_out = floor_arb.sample(t0 + 30ms).velocity;
  assert(std::fabs(f_out.vx_mps - 0.50) < 1e-6 && std::fabs(f_out.wz_rad_s - 0.02) < 1e-6);

  floor_lim.min_linear_mps = 0.0;
  VelocityArbiter linear_arb(floor_lim);
  linear_arb.updateTwist(CommandSource::Autonomy, {0.50, 0.0, 0.02}, t0);
  assert(std::fabs(linear_arb.sample(t0).velocity.wz_rad_s - 0.02) < 1e-6);

  floor_lim.min_linear_mps = 0.06;
  floor_lim.min_wz_rad_s = 0.0;
  VelocityArbiter angular_arb(floor_lim);
  angular_arb.updateTwist(CommandSource::Autonomy, {0.02, 0.0, 0.50}, t0);
  assert(std::fabs(angular_arb.sample(t0).velocity.vx_mps - 0.02) < 1e-6);

  // Floor never exceeds max_linear_mps / max_wz_rad_s
  floor_lim.max_linear_mps = 0.04;
  floor_lim.max_wz_rad_s = 0.15;
  VelocityArbiter cap_arb(floor_lim);
  cap_arb.updateTwist(CommandSource::Autonomy, {0.01, 0.0, 0.05}, t0);
  f_out = cap_arb.sample(t0).velocity;
  assert(f_out.vx_mps <= 0.04 + 1e-9 && f_out.wz_rad_s <= 0.15 + 1e-9);
}
}  // namespace

int main()
{
  testEstopRejectsMovingGripper();
  testMissionCannotReleaseEstop();
  testMissionMotionYieldsToTeleop();
  testEstopReleaseSurvivesReconnect();
  testLinkGapDropsOldVelocity();
  testStopDiscardsCommands();
  testGripperRequiresFreshLinkAndSentRequest();
  testGripperTransferOfControl();
  testMissionDisableStopsGripperRetries();
  testFaultClearsVelocity();
  testShutdownCancelsGripper();
  testIdleAckDoesNotCancelTimeout();
  testPlanarRampPreservesDirection();
  testGoldenVectors();
  testWheelPairing();
  testOmniVectorClampAndPriority();
  testTeleopDoesNotReplayAutonomy();
  testTelemetryWatchdog();
  testDisconnectClearsSource();
  testStopFeedbackBeforeRearm();
  testStopFeedbackAcrossBatches();
  testWatchdogWaitsForClearTelemetry();
  testGripperRequiresReadyImu();
  testLinkRequiresFreshTelemetry();
  testGripperMovingAckStopsRetryAndTelemetryPromotes();
  testEstopSuppressesUnlockAndSlewClampedAndStaleAckIgnored();
  testInvalidGripperStateAndTimeoutCallbackAndWouldBlock();
  testReconnectAndTimestampReset();
  testScurveAndDriverHardening();
  std::printf("test_control_driver PASSED\n");
  return 0;
}
