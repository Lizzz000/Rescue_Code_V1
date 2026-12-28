// Jetson v2 字节流 -> C 板控制拍 -> 达妙 CAN -> 实测轮速 -> Jetson 遥测。
#include <array>
#include <algorithm>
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
std::vector<uint8_t> debug_tx_raw;
bool debug_busy;
Stm32Telemetry telemetry;
GripperAck ack;
uint32_t now;
uint32_t first_poll_ms;
bool imu_valid;
float gyro;
float imu_yaw;
uint16_t battery_mv_stub = 24600U;
uint32_t last_led_color = 0U;
unsigned imu_reads, led_updates;
std::optional<WheelFeedback> wheels;
bool lost, busy, fail_can, pending;
bool inject_old_enable;
Frame can_rx;

void tick()
{
  can_tx.clear();
  dm_motor_process_rx();
  chassis_task_tick(++now);
  assert(can_tx.size() <= 3);
}

void feedback(int index, int state, double rad_s, double position_rad = 0)
{
  const double vmax = motor[index].tmp.VMAX;
  const int raw = static_cast<int>(std::lround((rad_s / vmax + 1.0) * 4095.0 / 2.0));
  const auto p = static_cast<uint16_t>(std::lround((std::remainder(position_rad, 25.) + 12.5) * 65535 / 25.));
  uint8_t bytes[8] = {static_cast<uint8_t>((state << 4) | (index + 1)),
    static_cast<uint8_t>(p >> 8), static_cast<uint8_t>(p),
    static_cast<uint8_t>(raw >> 4), static_cast<uint8_t>((raw & 15) << 4), 0, 32, 35};
  dm_motor_rx_frame(&motor[index], bytes, 8, now);
}

enum class Startup {Normal, LatePower, Retry};

void checkRegisterRequest(uint8_t rid, bool write, Startup startup = Startup::Normal)
{
  const bool retry = startup == Startup::Retry && !(rid == RID_MST_ID && write);
  fail_can = retry && rid == RID_CMODE && write;  // 模拟握手后发送入队失败
  tick();
  fail_can = false;
  if (retry) {
    // 每一步都丢掉前三次请求，在最后一次重试才响应。重试预算不能跨步骤共享。
    for (unsigned attempt = 0; attempt < 3; ++attempt) {
      for (unsigned ms = 0; ms < DM_MOTOR_OFFLINE_MS; ++ms) {
        tick();
        assert(can_tx.empty());
        assert(imu_reads == now && now - telemetry.stamp_ms < 10U);
        assert(telemetry.motor_fault && !telemetry.stm32_enabled && !wheels);
      }
      tick();
      assert(can_tx.size() == 3 && can_tx[0].data[3] == rid);
    }
  }
  assert(can_tx.size() == 3);
  for (int i = 0; i < 3; ++i) {
    const auto & frame = can_tx[i];
    assert(frame.id == 0x7ff && frame.data[0] == i + 1 && frame.data[1] == 0);
    assert(frame.data[3] == rid);
    assert(frame.len == (write ? 8U : 4U) && frame.data[2] == (write ? 0x55 : 0x33));
  }
}

// 持续错误只重读该轮的同一寄存器。重试耗尽后不再发配置或使能帧。
void checkBadReadback(Frame reply)
{
  for (unsigned attempt = 0; attempt < 3; ++attempt) {
    for (unsigned ms = 0; ms < DM_MOTOR_OFFLINE_MS; ++ms) {tick(); assert(can_tx.empty());}
    tick();
    assert(can_tx.size() == 1 && can_tx[0].id == 0x7ff && can_tx[0].len == 4);
    assert(std::memcmp(can_tx[0].data, reply.data, 4) == 0);
    dm_motor_rx_frame(&motor[1], reply.data, 8, now);
  }
  for (unsigned ms = 0; ms < 120; ++ms) {tick(); assert(can_tx.empty());}
  assert(telemetry.motor_fault && !telemetry.stm32_enabled && last_led_color == 0xFFFF0000U);
}

void boot(uint8_t wrong_rid = 0xff, Startup startup = Startup::Normal, float gain_error = 2e-6f,
          std::array<float, 3> can_vmax = {280.0f, 280.0f, 280.0f})
{
  chassis_task_init();
  now = 0;
  wheels.reset();
  telemetry = {};
  const bool delayed_power = startup == Startup::LatePower;
  Frame bad{};
  for (const auto rid : {RID_MST_ID, RID_CMODE, RID_TIMEOUT, RID_KP_ASR, RID_KI_ASR}) {
    checkRegisterRequest(rid, true, startup);
    auto writes = can_tx;
    if (delayed_power && rid == RID_MST_ID) {
      const auto first = now;
      while (now - first < 500U) {
        tick();
        if (now - first < 500U) {assert(can_tx.empty());}
      }
      assert(can_tx.size() == 3 && telemetry.motor_fault && !telemetry.stm32_enabled);
      for (int i = 0; i < 3; ++i) {
        assert(can_tx[i].id == 0x7ff && can_tx[i].len == 8);
        assert(std::memcmp(can_tx[i].data, writes[i].data, 8) == 0);
      }
      // 前两台先上电。等待期间故意发非零指令，不得带入恢复后的控制拍。
      for (int i = 0; i < 2; ++i) {dm_motor_rx_frame(&motor[i], writes[i].data, 8, now);}
      while (now - first < 1000U) {
        rx = ChassisProtocol::encodeVelocity({static_cast<uint16_t>(now), ChassisMode::Enable, 0.25});
        tick();
        assert(telemetry.motor_fault && !telemetry.stm32_enabled);
        if (now - first < 1000U) {assert(can_tx.empty());}
      }
      assert(can_tx.size() == 1 && can_tx.front().id == 0x7ff && can_tx.front().len == 8);
      assert(std::memcmp(can_tx.front().data, writes[2].data, 8) == 0);
    }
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
        assert(gain == (rid == RID_KP_ASR ? 0.013f : 0.002f));
        assert(std::memcmp(writes[0].data + 4, frame.data + 4, sizeof(gain)) == 0);
      }
      if (!delayed_power || rid != RID_MST_ID || i == 2) {
        dm_motor_rx_frame(&motor[i], frame.data, 8, now);
      }
      assert(!motor[i].para.online);
    }
    checkRegisterRequest(rid, false, startup);
    for (int i = 0; i < 3; ++i) {
      auto frame = can_tx[i];
      std::memcpy(frame.data + 4, writes[i].data + 4, 4);
      if (i == 1 && (rid == RID_KP_ASR || rid == RID_KI_ASR)) {
        float value;
        std::memcpy(&value, frame.data + 4, sizeof(value));
        value += rid == wrong_rid ? gain_error : (rid == RID_KP_ASR ? 5e-7f : -5e-7f);
        std::memcpy(frame.data + 4, &value, sizeof(value));
      } else if (rid == wrong_rid && i == 1) {frame.data[4] ^= 1U;}
      if (rid == wrong_rid && i == 1) {bad = frame;}
      dm_motor_rx_frame(&motor[i], frame.data, 8, now);
      assert(!motor[i].para.online);
    }
    if (rid == wrong_rid) {return checkBadReadback(bad);}
  }
  for (const auto rid : {RID_PMAX, RID_VMAX, RID_TMAX}) {
    checkRegisterRequest(rid, false, startup);
    for (int i = 0; i < 3; ++i) {
      auto frame = can_tx[i];
      float value = rid == RID_PMAX ? 12.5f : (rid == RID_VMAX ? can_vmax[i] : 1.0f);
      if (rid == wrong_rid && i == 1) {value = 0.0f;}
      std::memcpy(frame.data + 4, &value, sizeof(value));
      if (rid == wrong_rid && i == 1) {bad = frame;}
      dm_motor_rx_frame(&motor[i], frame.data, 8, now);
      assert(!motor[i].para.online);
    }
    if (rid == wrong_rid) {return checkBadReadback(bad);}
  }
  if (startup == Startup::Retry) {
    assert(led_updates > 1 && last_led_color == 0x80800080U);
  }
  tick();  // 配置完成后立即查询反馈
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

// 始终按总线发送顺序比较 CAN 1/2/3，测试桩不调用固件的轮序或极性映射。
void checkSpeed(const std::array<double, 3> & expected)
{
  assert(can_tx.size() == 3);
  for (int i = 0; i < 3; ++i) {
    assert(can_tx[i].id == 0x201 + i && can_tx[i].len == 4);
    float speed;
    std::memcpy(&speed, can_tx[i].data, 4);
    if (std::abs(speed - expected[i]) >= 1e-4) {
      std::fprintf(stderr, "tick %u CAN %d: speed %.8g expected %.8g gyro %.8g\n",
                   now, i + 1, speed, expected[i], gyro);
    }
    assert(std::abs(speed - expected[i]) < 1e-4);
  }
}

void checkRamp(const std::array<double, 3> & target, double & peak)
{
  double goal = 0;
  for (double wheel : target) {goal = std::max(goal, std::abs(wheel));}
  peak = goal - peak <= 0.001 ? goal : peak + std::min(0.30, (goal - peak) * 0.5);
  checkSpeed({target[0] * peak / goal, target[1] * peak / goal, target[2] * peak / goal});
}

void testWheelAxes()
{
  using Triple = std::array<double, 3>;
  const auto check = [](Triple cmd, Triple can_target, Triple can_measured,
                        Triple logical_rate, Triple body_measured) {
    boot();
    gyro = static_cast<float>(cmd[2] * 1000.0);  // 角速度跟随指令，消除航向环修正。
    const auto seq = now;
    command(ChassisMode::Enable, cmd[0], cmd[1], cmd[2]);
    checkSpecial(0xfc);
    double peak = 0;
    // 斜行峰值 13.66 rad/s，经过限加速度和末段滤波需 54 个发送拍才能到达目标。
    for (unsigned t = 1; t <= 120; ++t) {
      for (int i = 0; i < 3; ++i) {
        feedback(i, DM_STATE_ENABLE, can_measured[i], can_measured[i] * (t - 1) * .001);
      }
      tick();
      if (t % 2 == 0) {checkRamp(can_target, peak);}
      else {assert(can_tx.empty());}
      if (t % 10 != 0) {continue;}
      assert(telemetry.stm32_enabled && !telemetry.motor_fault && telemetry.stamp_ms == now);
      assert(wheels && wheels->stamp_ms == now && wheels->command_seq == seq);
      assert(std::abs(telemetry.vx_mps - body_measured[0]) < 1e-6);
      assert(std::abs(telemetry.vy_mps - body_measured[1]) < 1e-6);
      assert(std::abs(telemetry.wz_rad_s - body_measured[2]) < 1e-6);
      for (unsigned i = 0; i < 3; ++i) {
        assert(motor[i].id == i + 1 && motor[i].para.id == static_cast<int>(i + 1));
        assert(std::abs(motor[i].para.vel - can_measured[i]) < 0.069);
        assert(std::abs(wheels->rate_rad_s[i] - logical_rate[i]) < 1e-6);
        // 速度码与位置码各自量化，角度来自位置码。首尾差允差一位置码加半毫弧度。
        const int id = std::array<int, 3>{0, 2, 1}[i];
        const double angle = -can_measured[id] * (t - 1) * 0.001;
        assert(std::abs(wheels->angle_rad[i] - angle) < 0.000882);
      }
    }
    checkSpeed(can_target);
    command(ChassisMode::Disable);
    checkSpecial(0xfd);
  };
  // 原始指令和反馈按 CAN 1/2/3，0x12 按后、右前、左前。反馈刻意与目标不同。
  // VMAX=280 的 12 位速度码可精确表示 ±8，-4 量化为 -4.034 rad/s。
  const double front = 350 * std::sqrt(0.75) / 35;
  const double spin = -3 * 100.4 / 35;
  check({0.35, 0, 0}, {0, front, -front}, {0, 8, -8}, {0, 8, -8}, {0.323, 0, 0});
  check({0, 0.35, 0}, {10, -5, -5}, {8, -4, -4}, {-8, 4.034, 4.034}, {0, 0.281, 0.008});
  check({0, 0, 3}, {spin, spin, spin}, {-8, -8, -8}, {8, 8, 8}, {0, 0, 2.789});
  check({0.35, 0.35, 0}, {10, front - 5, -front - 5},
        {8, 0, -8}, {-8, 8, 0}, {0.162, 0.280, 0});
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
  const double spin = 100.4 * 1.5;
  const double front = 300 * std::sqrt(0.75);
  const std::array<double, 3> expected = {
    -(150 + spin) / 35, (front + 75 - spin) / 35, (-front + 75 - spin) / 35};
  const std::array<double, 3> logical = {
    (150 + spin) / 35, (front - 75 + spin) / 35, (-front - 75 + spin) / 35};
  double peak = 0;
  for (int t = 0; t < 101; ++t) {
    for (int i = 0; i < 3; ++i) {
      feedback(i, DM_STATE_ENABLE, 0.8 * expected[i], 0.8 * expected[i] * t * .001);
    }
    tick();
    if (!can_tx.empty()) {checkRamp(expected, peak);}
  }
  assert(telemetry.stm32_enabled && !telemetry.motor_fault && telemetry.imu_ready);
  assert(telemetry.stamp_ms == first_poll_ms + 110 && telemetry.gyro_z_rad_s == 1.5);
  assert(std::abs(telemetry.battery_v - 24.6) < 0.01);
  assert(last_led_color == 0x8000FF00U);
  assert(std::abs(telemetry.vx_mps - 0.24) < 0.004);
  assert(std::abs(telemetry.vy_mps + 0.12) < 0.004);
  assert(std::abs(telemetry.wz_rad_s - 1.2) < 0.02);
  assert(std::abs(telemetry.odom_x_m - 0.025) < 0.002);
  const double elapsed_s = (telemetry.stamp_ms - first_poll_ms - 13U) * 0.001;
  assert(std::abs(telemetry.yaw_rad - 1.5 * (elapsed_s + 0.004)) < 0.003);

  assert(wheels && wheels->stamp_ms == telemetry.stamp_ms && wheels->command_seq == 1);
  for (unsigned i = 0; i < 3; ++i) {
    const auto & fb = motor[i].para;
    assert(fb.online && fb.state == DM_STATE_ENABLE && now - fb.last_rx_tick == 1U);
    assert(std::abs(wheels->rate_rad_s[i] - logical[i] * 0.8) < 0.07);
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
  // 首次寄存器帧入队失败时立即终止配置，不得等待超时后误判为未接电机。
  chassis_task_init();
  now = 0;
  telemetry = {};
  fail_can = true;
  tick();
  fail_can = false;
  assert(can_tx.size() == 1 && can_tx.front().id == 0x7ff);
  for (const auto & m : motor) {assert(!m.tmp.pending_reg_cmd);}
  for (int i = 0; i < 12; ++i) {tick(); assert(can_tx.empty());}
  assert(telemetry.motor_fault && !telemetry.stm32_enabled);
  command(ChassisMode::Enable, 0.4);
  assert(can_tx.empty());

  for (const auto rid : {RID_MST_ID, RID_CMODE, RID_TIMEOUT, RID_KP_ASR, RID_KI_ASR,
                         RID_PMAX, RID_VMAX, RID_TMAX}) {
    boot(rid);
    command(ChassisMode::Enable, 0.4);
    assert(can_tx.empty() && !telemetry.stm32_enabled);
  }
  boot(RID_KP_ASR, Startup::Normal, NAN);
  boot(RID_KI_ASR, Startup::Normal, -INFINITY);
  boot();
  command(ChassisMode::Enable, 0.4);
  for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
  tick();
  tick();
  checkSpeed({0, 0.30, -0.30});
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

void testReenableRequiresNewFeedback(bool brake_first)
{
  boot();
  command(ChassisMode::Enable, 0.4);
  for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
  tick();
  tick();
  checkSpeed({0, 0.30, -0.30});
  if (brake_first) {
    // 一次串口读取拿到急停和排队的使能。确认第二帧已解析，三轮仍主动制动。
    const auto seq = static_cast<uint16_t>(now + 2U);
    rx = ChassisProtocol::encodeVelocity({static_cast<uint16_t>(seq - 1U), ChassisMode::EstopBrake});
    const auto queued = ChassisProtocol::encodeVelocity({seq, ChassisMode::Enable, -0.4});
    rx.insert(rx.end(), queued.begin(), queued.end());
    for (int t = 0; t < 8; ++t) {
      for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
      tick();
      tick();
      checkSpeed({0, 0, 0});
    }
    assert(wheels && wheels->command_seq == seq);
    assert(!telemetry.stm32_enabled && !telemetry.motor_fault);
    command(ChassisMode::Enable, 0.4);
    tick();
    checkSpeed({0, 0, 0});
  }
  command(ChassisMode::Disable);
  checkSpecial(0xfd);
  // 失能回包丢失。前次使能状态仍在 30 ms 在线窗口内。
  // 模拟在切换 CAN 接收槽之后、本次 0xFC 发出之前收到第三轮的旧使能回包。
  inject_old_enable = brake_first;
  command(ChassisMode::Enable, 0.4);
  checkSpecial(0xfc);
  for (int i = 0; i < 2; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
  tick();
  tick();
  checkSpeed({0, 0, 0});
  if (brake_first) {can1_rx_callback(now);}
  else {feedback(2, DM_STATE_ENABLE, 0);}
  tick();
  tick();
  checkSpeed({0, 0.30, -0.30});
}

void testDisableConfirmation()
{
  boot();
  command(ChassisMode::Enable, 0.06);
  for (int m = 0; m < 3; ++m) {feedback(m, DM_STATE_ENABLE, 0);}
  tick();
  tick();
  command(ChassisMode::Disable);
  checkSpecial(0xfd);
  for (unsigned t = 1; t <= DM_MOTOR_OFFLINE_MS + 10U; ++t) {
    if (t % 10 == 1) {
      for (int m = 0; m < 3; ++m) {feedback(m, m == 1 ? DM_STATE_ENABLE : DM_STATE_DISABLE, 0);}
    }
    tick();
    if (t % 10 == 0) {
      assert(can_tx.size() == 3 && can_tx[1].id == 0x202 && can_tx[1].data[7] == 0xfd);
    }
    assert(telemetry.motor_fault == (t > DM_MOTOR_OFFLINE_MS));
  }
  assert(telemetry.motor_fault && !telemetry.stm32_enabled);
  command(ChassisMode::Enable, 0.06);
  assert(can_tx.empty());
  for (int m = 0; m < 3; ++m) {feedback(m, DM_STATE_DISABLE, m == 1 ? -3.0 : 0);}
  for (int t = 0; t < 12; ++t) {tick();}
  assert(!telemetry.motor_fault && !telemetry.stm32_enabled);
  // 已确认失能，CAN 2 的负向回转仍须报告为逻辑左前轮正转。
  assert(wheels && wheels->rate_rad_s[2] > 2.9);
  assert(wheels->rate_rad_s[0] == 0 && wheels->rate_rad_s[1] == 0);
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
  const std::array<double, 3> target{0, 1151.4 / 35, -1151.4 / 35};
  double peak = 0;
  command(ChassisMode::Enable, 3.8);
  for (int t = 1; t <= 270; ++t) {
    for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
    if (t % 100 == 0) {command(ChassisMode::Enable, 3.8);}
    else {tick();}
    if (!can_tx.empty()) {checkRamp(target, peak);}
  }
  checkSpeed(target);
  assert(telemetry.stm32_enabled && telemetry.odom_x_m == 0.0);
  feedback(1, DM_ERR_OVERLOAD, 0);
  tick();
  checkSpecial(0xfd);
  assert(telemetry.motor_fault && !telemetry.stm32_enabled);
}

void testFrontWheelLimits()
{
  // CAN 2 是左前轮，CAN 3 是右前轮。两次斜行分别仅有一只前轮需要限速。
  const double front = 350 * std::sqrt(0.75) / 35;
  for (const int direction : {-1, 1}) {
    boot(0xff, Startup::Normal, 2e-6f, {280, 6, 10});
    assert(motor[1].tmp.VMAX == 6 && motor[2].tmp.VMAX == 10);
    command(ChassisMode::Enable, 0.35, direction * 0.35);
    checkSpecial(0xfc);
    const double scale = (direction < 0 ? 6.0 : 10.0) / (front + 5);
    const std::array<double, 3> target = {
      direction * 10 * scale, (front - direction * 5) * scale, (-front - direction * 5) * scale};
    double peak = 0;
    for (unsigned t = 1; t <= 100; ++t) {
      for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
      tick();
      if (t % 2 == 0) {checkRamp(target, peak);}
    }
    checkSpeed(target);
    assert(telemetry.stm32_enabled && !telemetry.motor_fault);
    command(ChassisMode::Disable);
    checkSpecial(0xfd);
  }
}

void testSpeedReversalAndStop()
{
  boot();
  command(ChassisMode::Enable, 0.8);
  checkSpecial(0xfc);
  const auto send = [](double vx, double can2) {
    for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
    command(ChassisMode::Enable, vx);
    tick();
    checkSpeed({0, can2, -can2});
  };
  send(0.8, 0.30);
  send(0.8, 0.60);
  send(-0.8, 0.30);
  send(-0.8, 0.00);
  send(-0.8, -0.30);
  send(-0.8, -0.60);
  send(0.0, 0.00);  // 零速指令不经过斜坡。
  send(0.8, 0.30);
  command(ChassisMode::Disable);
  checkSpecial(0xfd);
  for (const auto & m : motor) {assert(m.ctrl.vel_set == 0.0f);}
}

void testSpinCorrectionDoesNotReverse()
{
  for (const int direction : {1, -1}) {
    boot();
    gyro = direction * 160.0f;
    command(ChassisMode::Enable, 0, 0, direction * 0.160);
    checkSpecial(0xfc);
    for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
    tick();
    tick();
    // 三轮原始 CAN 极性与逻辑自转相反，首个发送拍滤波系数为 0.5。
    const double start = -direction * 0.5 * 0.160 * 100.4 / 35;
    checkSpeed({start, start, start});

    // spin2 末段及其镜像。46 + 0.15 × (46 − 705) = −52.85 mrad/s。
    gyro = direction * 705.0f;
    command(ChassisMode::Enable, 0, 0, direction * 0.046);
    tick();
    checkSpeed({0, 0, 0});
    for (int i = 0; i < 4; ++i) {
      tick();
      tick();
      checkSpeed({0, 0, 0});
    }
    assert(telemetry.stm32_enabled && telemetry.imu_ready && !telemetry.motor_fault);
    assert(std::abs(telemetry.gyro_z_rad_s - direction * 0.705) < 1e-6);

    // 同一陀螺仪读数下，明确反转仍须保留比例修正并输出反向速度。
    command(ChassisMode::Enable, 0, 0, -direction * 0.046);
    tick();
    const double reverse = direction * 0.5 * (0.046 + 0.15 * (0.046 + 0.705)) * 100.4 / 35;
    checkSpeed({reverse, reverse, reverse});
    command(ChassisMode::Disable);
    checkSpecial(0xfd);
  }
}

void testEncoderTravelAndTracking()
{
  // 速度码完全相同，但 1 号轮不动、2 号轮超前、3 号轮按指令转动。
  for (const int sign : {1, -1}) {
    boot(0xff, Startup::Normal, 2e-6f, {40, 40, 40});
    const double wz = sign * .16;
    const double speed = -wz * 100.4 / 35;
    gyro = static_cast<float>(1000 * wz);
    command(ChassisMode::Enable, 0, 0, wz);
    checkSpecial(0xfc);
    for (unsigned t = 1; t <= 200; ++t) {
      const double distance = speed * (t - 1) * .001;
      feedback(0, DM_STATE_ENABLE, speed, 0);
      feedback(1, DM_STATE_ENABLE, speed, 2 * distance);
      feedback(2, DM_STATE_ENABLE, speed, distance);
      tick();
    }
    assert(wheels && wheels->angle_rad[0] == 0);
    assert(std::abs(wheels->angle_rad[1] + speed * .199) < .001);
    assert(std::abs(wheels->angle_rad[2] + 2 * speed * .199) < .001);
    // 无论正转还是反转，滞后加速，超前减速。限幅不能把同向速度变成反向。
    checkSpeed({1.15 * speed, .85 * speed, speed});
    // 同一个旧样本不反复累加误差。超过三次发送周期后取消整个修正。
    for (int t = 0; t < 8; ++t) {tick();}
    checkSpeed({speed, speed, speed});
    assert(!telemetry.motor_fault);
    // 突然跳码不能补走一大段，收零立即退出闭环。
    for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0, 9.0);}
    tick(); tick();
    checkSpeed({speed, speed, speed});
    gyro = 0;
    command(ChassisMode::Enable);
    tick();
    checkSpeed({0, 0, 0});
    for (int t = 1; t <= 50; ++t) {
      for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0, 9.0 + t * .001);}
      tick();
      if (!can_tx.empty()) {checkSpeed({0, 0, 0});}
    }
    command(ChassisMode::Disable);
    checkSpecial(0xfd);
    const double before = wheels->angle_rad[0];
    for (int t = 1; t <= 40; ++t) {
      for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_DISABLE, 0, 9.050 - .002 * t);}
      tick();
      for (const auto & f : can_tx) {assert(f.id == 0x7ff && f.data[2] == 0xcc);}
    }
    assert(!telemetry.stm32_enabled && wheels->rate_rad_s[0] == 0);
    assert(wheels->angle_rad[0] > before + .055);  // 原始位置有回弹，零速码不可吞掉。
  }

  // 原地保持使能零速。向前手推时即使电调速度码保持在中点，也按位置增量计算里程。
  boot(0xff, Startup::Normal, 2e-6f, {40, 40, 40});
  command(ChassisMode::Enable);
  for (int t = 0; t < 200; ++t) {
    feedback(0, DM_STATE_ENABLE, 0);
    feedback(1, DM_STATE_ENABLE, 0, .002 * t);
    feedback(2, DM_STATE_ENABLE, 0, -.002 * t);
    tick();
    if (!can_tx.empty()) {checkSpeed({0, 0, 0});}
  }
  assert(telemetry.vx_mps == 0 && telemetry.odom_y_m == 0);
  assert(std::abs(telemetry.odom_x_m - .016) < .0005);
  command(ChassisMode::Disable);
  checkSpecial(0xfd);
}

void testEncoderOverspeedAndReverse()
{
  boot(0xff, Startup::Normal, 2e-6f, {40, 40, 40});
  gyro = 400;
  command(ChassisMode::Enable, 0, 0, .4);
  const auto drive = [](double requested, float measured, int steps) {
    gyro = measured;
    for (int t = 0; t < steps; ++t) {
      for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_ENABLE, 0);}
      const double before = motor[0].ctrl.vel_set;
      command(ChassisMode::Enable, 0, 0, requested);
      tick();
      const double after = motor[0].ctrl.vel_set;
      assert(std::abs(after - before) < .30001);
      checkSpeed({after, after, after});
    }
  };
  drive(.4, 400, 45);
  const double base = -.4 * 100.4 / 35;
  assert(std::abs(motor[0].ctrl.vel_set - (base - .094)) < .0001);
  // IMU 明确超速时，不允许用轮角滞后继续加速。
  drive(.4, 510, 16);
  assert(std::abs(motor[0].ctrl.vel_set - (-.4 + .110 * .15) * 100.4 / 35) < .0001);
  drive(.4, 400, 12);
  assert(motor[0].ctrl.vel_set < base - .09);
  drive(-.4, -400, 4);
  assert(motor[0].ctrl.vel_set < 0.0f);
  drive(-.4, -400, 1);
  assert(motor[0].ctrl.vel_set > 0.0f);
  command(ChassisMode::EstopBrake);
  tick();
  checkSpeed({0, 0, 0});
  command(ChassisMode::Disable);
  checkSpecial(0xfd);
}

void testStationaryWheels()
{
  boot();
  for (auto & m : motor) {m.tmp.VMAX = 40.0f;}
  const auto observe = [](int position, int code) {
    for (int i = 0; i < 3; ++i) {
      uint8_t bytes[8] = {static_cast<uint8_t>(i + 1),
        static_cast<uint8_t>(position >> 8), static_cast<uint8_t>(position),
        static_cast<uint8_t>(code >> 4), static_cast<uint8_t>((code & 15) << 4), 0, 32, 35};
      dm_motor_rx_frame(&motor[i], bytes, 8, now);
    }
    for (int j = 0; j < 10; ++j) {tick();}
  };
  for (int n = 0; n < 20; ++n) {observe(32000 + n % 6, 2045);}
  assert(wheels && !telemetry.motor_fault);
  const auto angles = wheels->angle_rad;
  for (int n = 0; n < 100; ++n) {
    observe(32000 + n % 6, n % 2 ? 2043 : 2051);
    for (int i = 0; i < 3; ++i) {
      assert(wheels->rate_rad_s[i] == 0 && wheels->angle_rad[i] == angles[i]);
    }
  }
  // 仍处于失能，慢转每包改变 2 个编码器码值，不能仅靠低速阈值吞掉。
  for (int n = 1; n <= 20; ++n) {observe(32000 + n * 2, 2051);}
  assert(wheels->rate_rad_s[0] < -0.06 && wheels->angle_rad[0] < angles[0] - 0.01);
  for (int n = 0; n < 20; ++n) {observe(32040, 2046);}
  assert(wheels->rate_rad_s[0] == 0);
  observe(32040, 2020);
  assert(wheels->rate_rad_s[0] > 0.5);

  // 16 位位置码在零点两侧静置抖动。相对锚点 ±7 码仍静止，±8 码须恢复实测速度。
  for (int n = 0; n < 20; ++n) {observe(n % 2 ? 1 : 65534, 2051);}
  assert(wheels->rate_rad_s[0] == 0);
  observe(6, 2051);  // 65534 + 7，正负 PMAX 为同一位置
  assert(wheels->rate_rad_s[0] == 0);
  observe(7, 2051);  // 65534 + 8，更新锚点
  assert(wheels->rate_rad_s[0] < -0.06);
  for (int n = 0; n < 12; ++n) {observe(7, 2044);}
  observe(65535, 2044);  // 7 - 7
  assert(wheels->rate_rad_s[0] == 0);
  observe(65534, 2044);  // 7 - 8
  assert(wheels->rate_rad_s[0] > 0.06);

  // 轮速量化在零速码，编码器仍在缓慢移动，不能把慢转当成静止零偏。
  boot();
  for (auto & m : motor) {m.tmp.VMAX = 40.0f;}
  gyro = 4.0f;
  for (int n = 0; n < 300; ++n) {observe(32000 + n / 3, 2048);}
  assert(std::abs(telemetry.gyro_z_rad_s - 0.004) < 1e-6);
  for (int n = 0; n < 300; ++n) {observe(32100, 2048);}
  assert(telemetry.gyro_z_rad_s == 0.0);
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

void testDelayedPower()
{
  boot(0xff, Startup::Retry);
  tick();
  assert(wheels && !telemetry.motor_fault && !telemetry.stm32_enabled);
  boot(0xff, Startup::LatePower);
  tick();
  assert(wheels && !telemetry.motor_fault && !telemetry.stm32_enabled);
  assert(can_tx.size() == 3 && can_tx.front().data[2] == 0xcc);
  for (int i = 0; i < 3; ++i) {command(ChassisMode::Disable);}
  command(ChassisMode::Enable, 0.05);
  checkSpecial(0xfc);
  command(ChassisMode::Disable);
  checkSpecial(0xfd);

  // 握手后的读回应答丢失只允许三次重试，不得回到无限等待上电。
  chassis_task_init();
  now = 0;
  checkRegisterRequest(RID_MST_ID, true);
  for (int i = 0; i < 3; ++i) {dm_motor_rx_frame(&motor[i], can_tx[i].data, 8, now);}
  checkRegisterRequest(RID_MST_ID, false);
  unsigned retries = 0;
  while (now < 1100) {
    tick();
    if (can_tx.empty()) {continue;}
    assert(can_tx.size() == 3 && can_tx[0].data[2] == 0x33 && can_tx[0].data[3] == RID_MST_ID);
    ++retries;
  }
  assert(retries == 3);
  assert(telemetry.motor_fault && !telemetry.stm32_enabled);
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
  const double correction = 0.15 * 0.4 * 100.4 / 35;  // 负向航向修正在原始 CAN 上取反。
  const double speed = 200 * std::sqrt(0.75) / 35;
  double peak = 0;
  checkRamp({correction, speed + correction, -speed + correction}, peak);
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

// 离线模拟低速带载、零目标及失能后两次回包的反向位移。所有原始码按 CAN 1/2/3。
void testMotorDiagnostics(const char * capture)
{
  boot(0xff, Startup::Normal, 2e-6f, {40, 40, 40});
  motor[2].tmp.TMAX = 2.0f;
  gyro = 160.0f;
  command(ChassisMode::Enable, 0, 0, 0.16);
  checkSpecial(0xfc);
  uart_tx_raw.clear();
  debug_tx_raw.clear();
  std::array<int, 3> pos = {20, 32000, 51000};
  constexpr unsigned groups = 56;
  for (unsigned t = 1; t <= groups * 10; ++t) {
    const bool run = t <= 200, enabled = t <= 340;
    gyro = run ? 160.0f : 0.0f;
    if (t % 10 == 1) {
      rx = ChassisProtocol::encodeVelocity({static_cast<uint16_t>(1000 + t),
        enabled ? ChassisMode::Enable : ChassisMode::Disable, 0, 0, run ? 0.16 : 0.0});
    }
    const bool rebound = t == 360 || t == 370;
    std::array<std::array<uint8_t, 8>, 3> sent{};
    if (t % (enabled ? 2 : 10) == 0) {
      for (int i = 0; i < 3; ++i) {
        pos[i] += run ? -2 : (rebound ? 50 + i : 0);
        const auto p = static_cast<uint16_t>((pos[i] + 65535) % 65535);
        const int v = run ? 2024 : (rebound ? 2145 : 2047 + (i & 1));
        const int tor = enabled ? 1701 + 61 * i : 2048;
        sent[i] = {static_cast<uint8_t>((enabled ? 0x10 : 0) | (i + 1)),
          static_cast<uint8_t>(p >> 8), static_cast<uint8_t>(p),
          static_cast<uint8_t>(v >> 4), static_cast<uint8_t>((v << 4) | (tor >> 8)),
          static_cast<uint8_t>(tor), 30, 30};
        dm_motor_rx_frame(&motor[i], sent[i].data(), 8, now);
      }
    }
    tick();
    if (t % 10) {continue;}
    assert(!telemetry.motor_fault && telemetry.stm32_enabled == enabled);
    assert(uart_tx_raw.size() == t / 10 * 70 && debug_tx_raw.size() == t / 10 * 144);
    const auto * group = debug_tx_raw.data() + debug_tx_raw.size() - 144;
    assert(std::memcmp(group, uart_tx_raw.data() + uart_tx_raw.size() - 70, 70) == 0);
    SerialFrameParser parser;
    const auto frames = parser.feed(group, 144);
    assert(frames.size() == 4 && frames[0].msg_id == 0x12 && frames[1].msg_id == 0x10 &&
      frames[2].msg_id == 0x13 && frames[3].msg_id == 0x14);
    const auto & raw = frames[2].payload;
    const auto & set = frames[3].payload;
    assert(raw.size() == 32 && set.size() == 30 && raw[6] == (enabled ? 1 : 0));
    assert(std::memcmp(raw.data(), frames[0].payload.data(), 6) == 0 &&
      std::memcmp(raw.data(), set.data(), 6) == 0);
    for (int i = 0; i < 3; ++i) {
      assert(std::memcmp(raw.data() + 8 + 8 * i, sent[i].data(), 6) == 0);
      assert(raw[14 + 8 * i] == 1 && raw[15 + 8 * i] == (motor[i].para.rx_cnt & 255U));
      const auto speed = static_cast<int16_t>(set[6 + 2*i] | (set[7 + 2*i] << 8));
      assert(std::abs(speed / 500.0 - motor[i].ctrl.vel_set) <= 0.00101);
      if (!run) {assert(speed == 0 && !set[12 + 2*i] && !set[13 + 2*i]);}
    }
    const unsigned scale_id = (t / 10) % 3 + 1;  // 使能指令所在拍已发送 ID 1
    assert(raw[7] == scale_id);
    const float limits[] = {12.5f, 40.0f, scale_id == 3 ? 2.f : 1.f};
    assert(std::memcmp(set.data() + 18, limits, sizeof(limits)) == 0);
  }
  if (capture) {
    auto * out = std::fopen(capture, "wb");
    assert(out && std::fwrite(debug_tx_raw.data(), 1, debug_tx_raw.size(), out) == debug_tx_raw.size());
    assert(std::fclose(out) == 0);
  }
  debug_busy = true;
  for (int i = 0; i < 10; ++i) {tick();}
  debug_busy = false;
  assert(!telemetry.motor_fault && !telemetry.stm32_enabled);
  assert(uart_tx_raw.size() == (groups + 1) * 70 && debug_tx_raw.size() == groups * 144 + 70);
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

  // Recover all 3 motors in DISABLED state and verify all logical wheel angles stayed consistent.
  for (int t = 1; t <= 10; ++t) {
    for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_DISABLE, 0.0);}
    tick();
  }
  assert(!telemetry.motor_fault && wheels.has_value());
  for (unsigned i = 0; i < 3; ++i) {
    assert(std::abs(wheels->angle_rad[i] - angles_before_fault[i]) < 0.02);
  }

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
extern "C" void bsp_led_init(void) {last_led_color = 0U; led_updates = 0;}
extern "C" void aRGB_led_show(uint32_t aRGB) {last_led_color = aRGB; ++led_updates;}
extern "C" void BMI088_gyro_init(void) {gyro = 0; imu_yaw = 0; imu_valid = true; imu_reads = 0;}
extern "C" bool BMI088_ins_read(InsSample *out)
{
  const uint32_t ms = now;
  ++imu_reads;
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
  if (inject_old_enable) {
    inject_old_enable = false;
    can_rx = {0x13, 8, {0x13, 128, 0, 128, 0, 0, 32, 35}};
    can1_rx_callback(now);
  }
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
  debug_tx_raw.insert(debug_tx_raw.end(), src, src + size);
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

extern "C" bool bsp_usart_debug_write(const uint8_t *src, size_t size)
{
  if (debug_busy) {return false;}
  assert(size == 74);
  debug_tx_raw.insert(debug_tx_raw.end(), src, src + size);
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

extern "C" uint8_t canx_receive(hcan_t *, uint16_t *id, uint8_t *data)
{
  *id = can_rx.id;
  std::memcpy(data, can_rx.data, can_rx.len);
  return static_cast<uint8_t>(can_rx.len);
}

int main(int argc, char **argv)
{
  testWheelAxes();
  testFrontWheelLimits();
  testStationaryWheels();
  testSpeedReversalAndStop();
  testSpinCorrectionDoesNotReverse();
  testEncoderTravelAndTracking();
  testEncoderOverspeedAndReverse();
  testStandaloneHeading();
  testDelayedPower();
  runLoaded();
  testFaults();
  testReenableRequiresNewFeedback(false);
  testReenableRequiresNewFeedback(true);
  testDisableConfirmation();
  testWatchdog();
  testLimitsAndStall();
  testArbitrationTimeout();
  testSerial();
  testImuLoss();
  testHeadingFeedback();
  testSessionMotorFaultAndCanPollFailure();
  testMotorDiagnostics(argc > 1 ? argv[1] : nullptr);
  std::puts("test_motor_loop PASSED");
}
