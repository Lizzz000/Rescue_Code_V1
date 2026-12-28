// Jetson v2 字节流 -> C 板控制拍 -> 达妙 CAN -> 实测轮速 -> Jetson 遥测。
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include "omni_control/driver/chassis_session.hpp"
extern "C" {
#include "chassis_task.h"
#include "BMI088driver.h"
#include "bsp_adc.h"
#include "bsp_led.h"
#include "bsp_usart.h"
#include "detect_task.h"
#include "dm_motor_ctrl.h"
}

using namespace omni_control_driver;
hcan_t hcan1{};

namespace
{
struct Frame
{
  uint16_t id;
  uint32_t len;
  uint8_t data[8];
};
std::vector<Frame> can_tx;
std::vector<uint8_t> rx;
std::vector<uint8_t> uart_tx_raw;
Stm32Telemetry telemetry;
GripperAck ack;
uint32_t now;
uint32_t first_poll_ms;
bool imu_valid;
float gyro;
float imu_yaw;
uint16_t battery_mv_stub = 24600U;
uint32_t last_led_color = 0U;
std::optional<WheelFeedback> wheels;
bool lost, busy, fail_can, pending;

void tick()
{
  can_tx.clear();
  chassis_task_tick(++now);
  assert(can_tx.size() <= 3);
}

void feedback(int index, int state, double rad_s)
{
  const int raw = static_cast<int>(std::lround((rad_s + 280.0) * 4095.0 / 560.0));
  uint8_t bytes[8] = {static_cast<uint8_t>((state << 4) | (index + 1)), 128, 0,
    static_cast<uint8_t>(raw >> 4), static_cast<uint8_t>((raw & 15) << 4), 0, 32, 35};
  dm_motor_rx_frame(&motor[index], bytes, 8, now);
}

void checkRegisterRequest(uint8_t rid, bool write)
{
  tick();
  assert(can_tx.size() == 3);
  for (int i = 0; i < 3; ++i) {
    const auto & frame = can_tx[i];
    assert(frame.id == 0x7ff && frame.data[0] == i + 1 && frame.data[1] == 0);
    assert(frame.data[3] == rid);
    assert(frame.len == (write ? 8U : 4U) && frame.data[2] == (write ? 0x55 : 0x33));
  }
}

void boot(uint8_t wrong_rid = 0xff)
{
  chassis_task_init();
  now = 0;
  wheels.reset();
  telemetry = {};
  for (const auto rid : {RID_MST_ID, RID_CMODE, RID_TIMEOUT, RID_KP_ASR, RID_KI_ASR}) {
    checkRegisterRequest(rid, true);
    auto writes = can_tx;
    for (int i = 0; i < 3; ++i) {
      auto & frame = writes[i];
      uint32_t value;
      std::memcpy(&value, frame.data + 4, sizeof(value));
      if (rid == RID_MST_ID) {
        assert(value == 0x11U + i && value == motor[i].mst_id);
      } else if (rid == RID_CMODE) {
        assert(value == 3U);
      } else if (rid == RID_TIMEOUT) {
        assert(value == 2000U);
      } else {
        float gain;
        std::memcpy(&gain, frame.data + 4, sizeof(gain));
        assert(std::isfinite(gain) && gain > 0);
        assert(std::memcmp(writes[0].data + 4, frame.data + 4, sizeof(gain)) == 0);
      }
      dm_motor_rx_frame(&motor[i], frame.data, 8, now);
      assert(!motor[i].para.online);
    }
    checkRegisterRequest(rid, false);
    for (int i = 0; i < 3; ++i) {
      auto frame = can_tx[i];
      std::memcpy(frame.data + 4, writes[i].data + 4, 4);
      if (rid == wrong_rid && i == 1) {frame.data[4] ^= 1U;}
      dm_motor_rx_frame(&motor[i], frame.data, 8, now);
      assert(!motor[i].para.online);
    }
  }
  for (const auto rid : {RID_PMAX, RID_VMAX, RID_TMAX}) {
    checkRegisterRequest(rid, false);
    for (int i = 0; i < 3; ++i) {
      auto frame = can_tx[i];
      float value = rid == RID_PMAX ? 12.5f : (rid == RID_VMAX ? 280.0f : 1.0f);
      if (rid == wrong_rid && i == 1) {value = 0.0f;}
      std::memcpy(frame.data + 4, &value, sizeof(value));
      dm_motor_rx_frame(&motor[i], frame.data, 8, now);
      assert(!motor[i].para.online);
    }
  }
  tick();  // 配置完成后立即查询反馈
  if (wrong_rid != 0xff) {
    assert(telemetry.motor_fault && can_tx.empty());
    return;
  }
  first_poll_ms = now;
  assert(can_tx.size() == 3);
  for (int i = 0; i < 3; ++i) {
    assert(can_tx[i].id == 0x7ff && can_tx[i].data[2] == 0xcc);
    feedback(i, DM_STATE_DISABLE, 0);
  }
  while (now < first_poll_ms + 9) {tick();}
}

void command(ChassisMode mode, double x = 0, double y = 0, double w = 0)
{
  rx = ChassisProtocol::encodeVelocity({static_cast<uint16_t>(now), mode, x, y, w});
  tick();
}

void checkSpecial(uint8_t code)
{
  assert(can_tx.size() == 3);
  for (int i = 0; i < 3; ++i) {
    assert(can_tx[i].id == 0x201 + i && can_tx[i].len == 8);
    assert(can_tx[i].data[7] == code);
  }
}

void checkSpeed(const std::array<double, 3> & expected)
{
  assert(can_tx.size() == 3);
  for (int i = 0; i < 3; ++i) {
    assert(can_tx[i].id == 0x201 + i && can_tx[i].len == 4);
    float speed;
    std::memcpy(&speed, can_tx[i].data, 4);
    assert(std::abs(speed - expected[i]) < 1e-4);
  }
}

void runLoaded()
{
  boot();
  gyro = 1500;
  const auto bytes = ChassisProtocol::encodeVelocity({1, ChassisMode::Enable, 0.3, -0.15, 1.5});
  rx.assign(bytes.begin(), bytes.begin() + 6);
  tick();
  assert(can_tx.size() == 3 && can_tx.front().id == 0x7ff);
  rx.assign(bytes.begin() + 6, bytes.end());
  tick();
  checkSpecial(0xfc);
  for (int i = 0; i < 2; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
  tick();
  tick();
  checkSpeed({0, 0, 0});
  const std::array<double, 3> expected = {
    322.5 / 35, (300 * std::sqrt(0.75) + 97.5) / 35, (-300 * std::sqrt(0.75) + 97.5) / 35};
  for (int t = 0; t < 101; ++t) {
    for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0.8 * expected[i]);}
    tick();
    if (!can_tx.empty()) {checkSpeed(expected);}
  }
  assert(telemetry.stm32_enabled && !telemetry.motor_fault && telemetry.imu_ready);
  assert(telemetry.stamp_ms == first_poll_ms + 110 && telemetry.gyro_z_rad_s == 1.5);
  assert(std::abs(telemetry.battery_v - 24.6) < 0.01);
  assert(!toe_is_error(CHASSIS_MOTOR1_TOE) && !toe_is_error(BOARD_GYRO_TOE));
  assert(last_led_color == 0x8000FF00U);
  assert(std::abs(telemetry.vx_mps - 0.24) < 0.004);
  assert(std::abs(telemetry.vy_mps + 0.12) < 0.004);
  assert(std::abs(telemetry.wz_rad_s - 1.2) < 0.02);
  assert(std::abs(telemetry.odom_x_m - 0.025) < 0.002);
  const double elapsed_s = (telemetry.stamp_ms - first_poll_ms - 13U) * 0.001;
  assert(std::abs(telemetry.yaw_rad - 1.5 * (elapsed_s + 0.004)) < 0.003);

  assert(wheels && wheels->stamp_ms == telemetry.stamp_ms && wheels->command_seq == 1);
  for (unsigned i = 0; i < 3; ++i) {
    assert(std::abs(wheels->rate_rad_s[i] - expected[i] * 0.8) < 0.07);
    assert(std::abs(wheels->angle_rad[i] - wheels->rate_rad_s[i] * elapsed_s) < 0.02);
  }
  rx = ChassisProtocol::encodeVelocity({2, ChassisMode::Enable, -0.6, 0, 0});
  rx.back() ^= 1;
  tick();
  checkSpeed(expected);
  command(ChassisMode::EstopBrake, 0.5);
  tick();
  checkSpeed({0, 0, 0});
  command(ChassisMode::Disable);
  checkSpecial(0xfd);
}

void testFaults()
{
  for (const auto rid : {RID_MST_ID, RID_CMODE, RID_TIMEOUT, RID_KP_ASR, RID_KI_ASR,
                         RID_PMAX, RID_VMAX, RID_TMAX}) {
    boot(rid);
    command(ChassisMode::Enable, 0.4);
    assert(can_tx.empty() && !telemetry.stm32_enabled);
  }
  boot();
  command(ChassisMode::Enable, 0.4);
  for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
  tick();
  tick();
  checkSpeed({0, 400 * std::sqrt(0.75) / 35, -400 * std::sqrt(0.75) / 35});
  for (int t = 0; t < 42; ++t) {
    feedback(0, DM_STATE_ENABLE, 1);
    feedback(1, DM_STATE_ENABLE, 2);
    tick();
  }
  assert(telemetry.motor_fault && !telemetry.stm32_enabled);
  assert(telemetry.vx_mps == 0 && telemetry.wz_rad_s == 0);
  const auto frozen = telemetry.yaw_rad;
  for (int t = 0; t < 10; ++t) {tick();}
  assert(telemetry.yaw_rad == frozen);
  for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_DISABLE, 0);}
  tick();
  assert(can_tx.empty());
  command(ChassisMode::Enable, 0.2);
  checkSpecial(0xfc);
  for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
  tick();
  fail_can = true;
  tick();
  assert(telemetry.motor_fault && !telemetry.stm32_enabled);
  fail_can = false;
  tick();
  checkSpecial(0xfd);
}

void testReenableRequiresNewFeedback()
{
  boot();
  command(ChassisMode::Enable, 0.4);
  for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
  tick();
  tick();
  command(ChassisMode::Disable);
  checkSpecial(0xfd);
  // 失能回包丢失。前次使能状态仍在 30 ms 在线窗口内。
  command(ChassisMode::Enable, 0.4);
  checkSpecial(0xfc);
  for (int i = 0; i < 2; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
  tick();
  tick();
  checkSpeed({0, 0, 0});
  feedback(2, DM_STATE_ENABLE, 0);
  tick();
  tick();
  checkSpeed({0, 400 * std::sqrt(0.75) / 35, -400 * std::sqrt(0.75) / 35});
}

void testWatchdog()
{
  boot();
  command(ChassisMode::Enable, 0.4);
  for (int t = 1; t <= 262; ++t) {
    for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
    tick();
    if (t == 251) {checkSpecial(0xfd);}
  }
  assert(telemetry.watchdog_latched && !telemetry.stm32_enabled);
  assert(telemetry.odom_x_m == 0 && telemetry.yaw_rad == 0);
}

void testArbitrationTimeout()
{
  boot();
  command(ChassisMode::Enable, 0.4);
  for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
  tick();
  tick();
  pending = true;
  tick();
  checkSpecial(0xfd);
  assert(!pending && telemetry.motor_fault && !telemetry.stm32_enabled);
}

void testLimitsAndStall()
{
  boot();
  command(ChassisMode::Enable, 3.8, 0.0, 0.0);
  for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
  tick();
  tick();
  checkSpeed({0, 1202.5 / 35, -1202.5 / 35});
  while (now < first_poll_ms + 20) {tick();}
  assert(telemetry.stm32_enabled && telemetry.odom_x_m == 0.0);
  feedback(1, DM_ERR_OVERLOAD, 0);
  tick();
  checkSpecial(0xfd);
  assert(telemetry.motor_fault && !telemetry.stm32_enabled);
}

void testStandaloneHeading()
{
  for (bool one_reply : {false, true}) {
    chassis_task_init();
    now = 0;
    telemetry = {};
    tick();
    assert(can_tx.size() == 3);
    if (one_reply) {
      auto response = can_tx.front();
      dm_motor_rx_frame(&motor[0], response.data, 8, now);
    }
    gyro = 2.0f;
    while (now < 3000) {tick();}
    assert(telemetry.imu_ready && telemetry.motor_fault && !telemetry.stm32_enabled);
    assert(std::abs(telemetry.gyro_z_rad_s - (one_reply ? 0.002 : 0.0)) < 1e-6);
  }
}

void testHeadingFeedback()
{
  // 架空静置，模拟 4 mrad/s 温漂。只有持续更新的三轮零速反馈允许学习。
  boot();
  gyro = 4.0f;
  for (int i = 0; i < 3000; ++i) {
    if (i % 10 == 0) {
      for (int m = 0; m < 3; ++m) {feedback(m, DM_STATE_DISABLE, 0.0);}
    }
    tick();
  }
  assert(telemetry.imu_ready && !telemetry.motor_fault);
  assert(telemetry.gyro_z_rad_s == 0.0 && std::abs(telemetry.yaw_rad) < 0.005);

  // 非零速度指令下，电机堵转时的零速码不能当成静止标定依据。
  boot();
  gyro = 4.0f;
  command(ChassisMode::Enable, 0.2);
  for (int i = 0; i < 2000; ++i) {
    for (int m = 0; m < 3; ++m) {feedback(m, DM_STATE_ENABLE, 0.0);}
    if (i % 100 == 0) {command(ChassisMode::Enable, 0.2);}
    else {tick();}
  }
  assert(telemetry.stm32_enabled && std::abs(telemetry.gyro_z_rad_s - 0.004) < 1e-6);
  assert(std::abs(telemetry.yaw_rad - 0.008) < 0.001);

  gyro = 8500.0f;
  tick();
  checkSpecial(0xfd);
  for (int i = 0; i < 10; ++i) {tick();}
  assert(!telemetry.imu_ready && !telemetry.stm32_enabled);
}

void testImuLoss()
{
  boot();
  command(ChassisMode::Enable, 0.2);
  for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
  gyro = 400;
  tick();
  tick();
  const double correction = -0.15 * 0.4 * 115 / 35;
  const double speed = 200 * std::sqrt(0.75) / 35;
  checkSpeed({correction, speed + correction, -speed + correction});
  imu_valid = false;
  tick();
  checkSpecial(0xfd);
  for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_DISABLE, 0);}
  while (now < first_poll_ms + 20) {command(ChassisMode::Enable, 0.2);}
  assert(!telemetry.imu_ready && !telemetry.stm32_enabled);
}

void testSerial()
{
  boot();
  const auto bytes = ChassisProtocol::encodeVelocity({3, ChassisMode::Enable, 0.5});
  rx.assign(bytes.begin(), bytes.begin() + 7);
  tick();
  lost = true;
  tick();
  rx.assign(bytes.begin() + 7, bytes.end());
  tick();
  assert(can_tx.empty());
  busy = true;
  rx = ChassisProtocol::encodeGripper({7, GripperAction::Close, -50.0, 1500});
  tick();
  assert(ack.req_id == 0);
  busy = false;
  tick();
  assert(ack.req_id == 7 && ack.status == GripperState::Rejected);
  assert(telemetry.stamp_ms == first_poll_ms + 10);
}

class LoopbackPort : public SerialPort
{
public:
  bool open(const std::string &, std::uint32_t, std::string &) override {open_ = true; return true;}
  void close() override {open_ = false;}
  bool isOpen() const noexcept override {return open_;}
  IoResult readSome(std::uint8_t * dst, std::size_t cap, std::size_t & out, std::string &) override
  {
    if (uart_tx_raw.empty()) {out = 0U; return IoResult::WouldBlock;}
    out = std::min(cap, uart_tx_raw.size());
    std::memcpy(dst, uart_tx_raw.data(), out);
    uart_tx_raw.erase(uart_tx_raw.begin(), uart_tx_raw.begin() + static_cast<std::ptrdiff_t>(out));
    return IoResult::Ok;
  }
  IoResult writeAll(const std::uint8_t * data, std::size_t len, std::string &) override
  {
    last_tx.assign(data, data + len);
    rx.insert(rx.end(), data, data + len);
    return IoResult::Ok;
  }
  bool open_{false};
  std::vector<std::uint8_t> last_tx;
};

void testSessionMotorFaultAndCanPollFailure()
{
  using namespace std::chrono_literals;
  boot();
  uart_tx_raw.clear();

  auto port = std::make_unique<LoopbackPort>();
  auto * wire = port.get();
  ChassisSession session(std::move(port), SessionConfig{});
  const auto t0 = ChassisSession::Clock::now();
  session.step(t0, nullptr, nullptr);  // open loopback port

  // 1. Cross-module loop: Jetson ChassisSession <-> STM32 chassis_task_tick
  for (int t = 1; t <= 10; ++t) {
    for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_DISABLE, 0);}
    tick();
  }
  session.step(t0 + 10ms, nullptr, nullptr);
  assert(session.linkOnline() && session.latestTelemetry().imu_ready);

  session.updateTwist(CommandSource::Autonomy, {0.3, 0.0, 0.0}, t0 + 11ms);
  session.step(t0 + 20ms, nullptr, nullptr);
  assert(wire->last_tx.size() >= 7 &&
    wire->last_tx[6] == static_cast<std::uint8_t>(ChassisMode::Enable));

  // Let STM32 enable motors and run with feedback
  tick();
  checkSpecial(0xfc);
  for (int t = 1; t <= 20; ++t) {
    for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, i == 0 ? 0.0 : (i == 1 ? 5.0 : -5.0));}
    tick();
  }
  assert(wheels.has_value());
  const auto angles_before_fault = wheels->angle_rad;

  // 2. Motor 2 enters DM_ERR_OVERLOAD while motors 0 & 1 report speed:
  //    STM32 must fault immediately without skewing motors 0 & 1 angles,
  //    and ChassisSession must switch downlink to ChassisMode::Disable.
  feedback(0, DM_STATE_ENABLE, 10.0);
  feedback(1, DM_STATE_ENABLE, 10.0);
  feedback(2, DM_ERR_OVERLOAD, 0.0);
  tick();
  checkSpecial(0xfd);
  assert(telemetry.motor_fault && !telemetry.stm32_enabled);

  session.step(t0 + 40ms, nullptr, nullptr);
  assert(session.latestTelemetry().motor_fault);
  assert(wire->last_tx.size() >= 7 &&
    wire->last_tx[6] == static_cast<std::uint8_t>(ChassisMode::Disable));

  // Recover all 3 motors in DISABLED state and verify wheel 0 & 1 angles were not skewed by the fault tick
  for (int t = 1; t <= 10; ++t) {
    for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_DISABLE, 0.0);}
    tick();
  }
  assert(!telemetry.motor_fault && wheels.has_value());
  assert(std::abs(wheels->angle_rad[0] - angles_before_fault[0]) < 0.02);
  assert(std::abs(wheels->angle_rad[1] - angles_before_fault[1]) < 0.02);

  // 3. CAN TX failure on 0xCC feedback poll while DISABLED must immediately raise motor_fault
  for (int t = 0; t < 15; ++t) {
    for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_DISABLE, 0.0);}
    fail_can = true;
    tick();
    if (!can_tx.empty() && can_tx.front().id == 0x7ff && can_tx.front().data[2] == 0xcc) {
      assert(telemetry.motor_fault);
      fail_can = false;
      return;
    }
  }
  fail_can = false;
  assert(false && "expected 0xCC feedback poll during DISABLED");
}
}  // namespace

extern "C" void bsp_adc_init(void) {}
extern "C" uint16_t bsp_adc_read_battery_mv(void) {return battery_mv_stub;}
extern "C" void bsp_led_init(void) {last_led_color = 0U;}
extern "C" void aRGB_led_show(uint32_t aRGB) {last_led_color = aRGB;}
extern "C" void BMI088_gyro_init(void) {gyro = 0; imu_yaw = 0; imu_valid = true;}
extern "C" bool BMI088_ins_read(uint32_t ms, InsSample *out)
{
  *out = {};
  out->stamp_ms = ms;
  out->time_us = ms * 1000U;
  out->ready = imu_valid;
  out->yaw_rate_rad_s = imu_valid ? gyro * 0.001f : 0.0f;
  out->still_valid = ms % 500 == 0;
  out->still_end_us = out->time_us;
  out->still_rate_rad_s = out->yaw_rate_rad_s;
  imu_yaw = std::remainder(imu_yaw + out->yaw_rate_rad_s * 0.001f, 6.28318530718f);
  out->yaw_rad = imu_yaw;
  return imu_valid;
}

extern "C" size_t bsp_usart_read(uint8_t *dst, size_t size)
{
  if (lost) {lost = false; return BSP_USART_RX_LOST;}
  assert(rx.size() <= size);
  auto len = rx.size();
  if (len) {std::memcpy(dst, rx.data(), len);}
  rx.clear();
  return len;
}

extern "C" bool bsp_usart_write(const uint8_t *src, size_t size)
{
  if (busy) {return false;}
  uart_tx_raw.insert(uart_tx_raw.end(), src, src + size);
  SerialFrameParser parser;
  for (const auto & frame : parser.feed(src, size)) {
    if (frame.msg_id == ChassisProtocol::kMsgWheels) {
      wheels = ChassisProtocol::decodeWheels(frame);
      assert(wheels);
    } else if (!ChassisProtocol::decodeTelemetry(frame, telemetry)) {
      assert(ChassisProtocol::decodeGripperAck(frame, ack));
    }
  }
  return true;
}

extern "C" uint8_t canx_send_data(hcan_t *, uint16_t id, uint8_t *data, uint32_t len)
{
  Frame frame{id, len, {}};
  assert(len <= 8);
  std::memcpy(frame.data, data, len);
  can_tx.push_back(frame);
  return fail_can ? 1 : 0;
}

extern "C" uint8_t bsp_can_abort_pending()
{
  const auto value = pending;
  pending = false;
  return value;
}

extern "C" uint8_t canx_receive(hcan_t *, uint16_t *, uint8_t *) {return 0;}

int main()
{
  testStandaloneHeading();
  runLoaded();
  testFaults();
  testReenableRequiresNewFeedback();
  testWatchdog();
  testLimitsAndStall();
  testArbitrationTimeout();
  testSerial();
  testImuLoss();
  testHeadingFeedback();
  testSessionMotorFaultAndCanPollFailure();
  std::puts("test_motor_loop PASSED");
}
