#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <vector>

#include "omni_control/driver/chassis_session.hpp"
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
  bool open(const std::string &, std::uint32_t, std::string &) override { open_ = true; return true; }
  void close() override { open_ = false; }
  bool isOpen() const noexcept override { return open_; }

  IoResult readSome(
    std::uint8_t * dst, std::size_t capacity, std::size_t & out_bytes, std::string &) override
  {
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
    tx_frames_.emplace_back(data, data + len);
    return IoResult::Ok;
  }

  void pushRx(const std::vector<std::uint8_t> & bytes)
  {
    rx_queue_.insert(rx_queue_.end(), bytes.begin(), bytes.end());
  }

  bool open_{false};
  std::deque<std::uint8_t> rx_queue_;
  std::vector<std::vector<std::uint8_t>> tx_frames_;
};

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

void testOmniKinematicsAndWatchdog()
{
  const auto w = ChassisSession::wheelVelocitiesRadS(0.0, 0.0, 1.0, 0.16, 0.04);
  assert(std::fabs(w[0] - 4.0) < 1e-6);
  assert(std::fabs(w[1] - 4.0) < 1e-6);
  assert(std::fabs(w[2] - 4.0) < 1e-6);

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

std::vector<std::uint8_t> telemetryFrame(std::uint8_t gripper_state)
{
  std::vector<std::uint8_t> payload(28U, 0U);
  payload[27] = gripper_state;
  return SerialFrameCodec::encode(ChassisProtocol::kMsgTelemetry, payload);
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

void testShutdownCancelsGripper()
{
  using namespace std::chrono_literals;
  auto mock = std::make_unique<MockSerialPort>();
  auto * raw = mock.get();
  ChassisSession session(std::move(mock), SessionConfig{});
  const auto t = ChassisSession::Clock::now();
  session.step(t, nullptr, nullptr);
  const auto old_id = session.requestGripper(GripperAction::Close, -50, 1500, t);
  session.step(t + 10ms, nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1);
  session.shutdownSafe();
  session.step(t + 500ms, nullptr, nullptr);
  session.step(t + 510ms, nullptr, nullptr);
  assert(raw->isOpen() && countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1);
  raw->pushRx(gripperAckFrame(old_id, static_cast<std::uint8_t>(GripperState::Reached)));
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
  const auto id = session.requestGripper(GripperAction::Close, -50, 100, t);
  session.step(t + 10ms, nullptr, nullptr);
  raw->pushRx(gripperAckFrame(id, static_cast<std::uint8_t>(GripperState::Idle)));
  session.step(t + 59ms, nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1);
  session.step(t + 60ms, nullptr, nullptr);
  session.step(t + 110ms, nullptr, nullptr);
  session.step(t + 599ms, nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 3);
  assert(session.stats().last_gripper_ack_status == GripperState::Moving);
  session.step(t + 600ms, nullptr, nullptr);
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

  raw->pushRx(telemetryFrame(0U));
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

  const auto req = session.requestGripper(GripperAction::Close, -50.0, 1500U, t0);
  assert(req != 0U);
  session.step(t0 + std::chrono::milliseconds(60), nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1U);

  raw->pushRx(gripperAckFrame(req, static_cast<std::uint8_t>(GripperState::Moving)));
  session.step(t0 + std::chrono::milliseconds(80), nullptr, nullptr);
  session.step(t0 + std::chrono::milliseconds(200), nullptr, nullptr);
  assert(countMsg(*raw, ChassisProtocol::kMsgGripperCmd) == 1U);
  assert(session.stats().last_gripper_ack_status == GripperState::Moving);

  raw->pushRx(telemetryFrame(static_cast<std::uint8_t>(GripperState::Stalled)));
  session.step(t0 + std::chrono::milliseconds(220), nullptr, nullptr);
  assert(session.stats().last_gripper_ack_status == GripperState::Stalled);

  const auto second = session.requestGripper(GripperAction::Open, 0.0, 1500U, t0 + std::chrono::milliseconds(300));
  session.step(t0 + std::chrono::milliseconds(360), nullptr, nullptr);
  raw->pushRx(gripperAckFrame(second, static_cast<std::uint8_t>(GripperState::Moving)));
  session.step(t0 + std::chrono::milliseconds(380), nullptr, nullptr);
  raw->pushRx(telemetryFrame(static_cast<std::uint8_t>(GripperState::Reached)));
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
  session.setDriveMode(DriveMode::Auto);
  const auto req1 = session.requestGripper(GripperAction::Close, -50.0, 0U, t0);
  const auto req2 = session.requestGripper(GripperAction::Open, 0.0, 0U, t0 + std::chrono::milliseconds(10));
  raw->pushRx(gripperAckFrame(req1, static_cast<std::uint8_t>(GripperState::Stalled)));
  session.step(t0 + std::chrono::milliseconds(20), nullptr, nullptr);
  assert(session.stats().last_gripper_req_id == req2);
  assert(session.stats().last_gripper_ack_status == GripperState::Moving);

  // 3. shutdownSafe sends Disable and closes port
  session.shutdownSafe();
  assert(!session.linkOnline());
}
}  // namespace

int main()
{
  testStopDiscardsCommands();
  testShutdownCancelsGripper();
  testIdleAckDoesNotCancelTimeout();
  testPlanarRampPreservesDirection();
  testGoldenVectors();
  testOmniVectorClampAndPriority();
  testOmniKinematicsAndWatchdog();
  testLinkRequiresFreshTelemetry();
  testGripperMovingAckStopsRetryAndTelemetryPromotes();
  testEstopSuppressesUnlockAndSlewClampedAndStaleAckIgnored();
  std::printf("test_control_driver PASSED\n");
  return 0;
}
