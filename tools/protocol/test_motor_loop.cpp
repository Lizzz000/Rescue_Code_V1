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
#include "chassis_mit.h"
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
unsigned abort_count;
bool imu_valid;
float gyro;
float imu_yaw;
uint16_t battery_mv_stub = 24600U;
uint32_t last_led_color = 0U;
unsigned imu_reads, led_updates;
std::optional<WheelFeedback> wheels;
bool lost, busy, fail_can;
unsigned free_mailboxes;
uint16_t fail_id;
bool release_between_checks;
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

using Triple = std::array<double, 3>;
constexpr double front = 1000.0 * 0.8660254037844386 / 35;
constexpr double arm_ratio = 100.4 / 35;

void allFeedback(int state, const Triple & rates = {}, const Triple & positions = {})
{
  for (int i = 0; i < 3; ++i) {feedback(i, state, rates[i], positions[i]);}
}

void checkPoll(int i)
{
  const auto & f = can_tx.at(i);
  assert(f.id == 0x7ff && f.len == 4 && f.data[0] == i + 1 && f.data[1] == 0 &&
    f.data[2] == 0xcc && f.data[3] == 0);
}

void boot(unsigned delayed = 0)
{
  now = 0;
  wheels.reset();
  telemetry = {};
  ack = {};
  debug_busy = lost = busy = fail_can = inject_old_enable = false;
  free_mailboxes = 3;
  fail_id = 0;
  release_between_checks = false;
  abort_count = 0;
  rx.clear();
  uart_tx_raw.clear();
  debug_tx_raw.clear();
  can_tx.clear();
  chassis_task_init();
  assert(can_tx.empty());
  assert(MOTOR_REAR == Motor1 && MOTOR_FRONT_RIGHT == Motor3 && MOTOR_FRONT_LEFT == Motor2);
  for (int i = 0; i < 3; ++i) {
    const auto & m = motor[i];
    assert(m.id == 1 + i && m.mst_id == 0x11 + i && m.ctrl.mode == mit_mode);
    assert(m.tmp.PMAX == 12.5f && m.tmp.VMAX == 40 && m.tmp.TMAX == 1);
  }
  // 冷启动仅作 100 Hz 的 0xcc 轮询，缺电、迟上电期间不得发配置帧。
  const auto first = 10U + delayed * 10U;
  while (now < first + 10U) {
    if (now == first) {allFeedback(DM_STATE_DISABLE);}
    if (delayed && now < first && now % 10 == 1) {
      rx = ChassisProtocol::encodeVelocity({17, ChassisMode::Enable, 0.3});
    }
    tick();
    if (now % 10) {assert(can_tx.empty());}
    else {
      assert(can_tx.size() == 3);
      for (int i = 0; i < 3; ++i) {checkPoll(i);}
    }
    if (now <= first) {assert(telemetry.motor_fault && !telemetry.stm32_enabled);}
  }
  assert(!telemetry.motor_fault && !telemetry.stm32_enabled && telemetry.imu_ready);
  assert(imu_reads == now && !abort_count);
  if (delayed) {assert(led_updates >= 2 && telemetry.battery_v > 24.0);}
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
    const auto & f = can_tx[i];
    assert(f.id == i + 1 && f.len == 8 && f.data[7] == code);
    for (int j = 0; j < 7; ++j) {assert(f.data[j] == 0xff);}
  }
}

// 独立解析总线字节，预期值一律按物理 CAN 1 后、2 左前、3 右前给出。
void checkMit(const Triple & speed, const Triple & torque = {})
{
  assert(can_tx.size() == 3);
  std::array<bool, 3> seen{};
  for (const auto & f : can_tx) {
    assert(f.id >= 1 && f.id <= 3 && f.len == 8);
    const unsigned i = f.id - 1;
    assert(!seen[i]);
    seen[i] = true;
    const auto * b = f.data;
    const auto pos = (b[0] << 8) | b[1];
    const auto vel = (b[2] << 4) | (b[3] >> 4);
    const auto kp = ((b[3] & 15) << 8) | b[4];
    const auto kd = (b[5] << 4) | (b[6] >> 4);
    const auto ff = ((b[6] & 15) << 8) | b[7];
    assert(pos == 32768 && kp == 0);
    assert(kd == std::lround((i == 2 ? 0.27 : 0.22) * 4095.0 / 5.0));
    assert(std::abs(vel * 80.0 / 4095 - 40.0 - speed[i]) < 0.0098);
    assert(std::abs(ff * 2.0 / 4095 - 1.0 - torque[i]) < 0.000245);
    assert(std::abs(motor[i].ctrl.vel_set - speed[i]) < 0.0002);
    assert(std::abs(motor[i].ctrl.tor_set - torque[i]) < 0.00001);
    assert(std::abs(motor[i].ctrl.tor_set) <= 0.05f);
  }
}

double friction(double target) {return 0.015 * target / (std::abs(target) + 0.5);}

// 一次 10 ms 周期，模拟三轮同时回报。每毫秒检查没有多发控制帧。
void advance(const Triple & rates = {}, int state = DM_STATE_ENABLE)
{
  for (int i = 1; i <= 10; ++i) {
    if (i == 1) {allFeedback(state, rates);}
    tick();
    if (i < 10) {assert(can_tx.empty());}
  }
}

void testWheelAxes()
{
  const auto check = [](Triple cmd, Triple target, Triple measured, Triple body) {
    boot();
    gyro = 400;  // 纯平移不受 IMU 角速度干预
    const auto seq = now;
    command(ChassisMode::Enable, cmd[0], cmd[1], 0);
    checkSpecial(0xfc);
    for (int t = 1; t <= 120; ++t) {
      if (t % 10 == 0) {
        for (int i = 0; i < 3; ++i) {
          feedback(i, DM_STATE_ENABLE, measured[i], measured[i] * t * 0.001);
        }
      }
      tick();
      if (t % 10) {assert(can_tx.empty()); continue;}
      checkMit(target, {0, friction(target[1]), friction(target[2])});
      assert(telemetry.stm32_enabled && !telemetry.motor_fault && telemetry.stamp_ms == now);
      assert(wheels && wheels->stamp_ms == now && wheels->command_seq == seq);
      assert(std::abs(telemetry.vx_mps - body[0]) <= .001);
      assert(std::abs(telemetry.vy_mps - body[1]) <= .001);
      assert(std::abs(telemetry.wz_rad_s - body[2]) <= .004);
      for (unsigned i = 0; i < 3; ++i) {
        const int id = std::array<int, 3>{0, 2, 1}[i];
        assert(std::abs(wheels->rate_rad_s[i] + measured[id]) < .0105);
        assert(std::abs(wheels->angle_rad[i] + measured[id] * t * .001) < .00089);
      }
    }
    command(ChassisMode::Disable);
    checkSpecial(0xfd);
    assert(abort_count == 1);
  };
  check({.35, 0, 0}, {0, .35 * front, -.35 * front}, {0, 8, -8}, {.323, 0, 0});
  check({0, .35, 0}, {10, -5, -5}, {8, -4, -4}, {0, .280, 0});
  check({.35, .35, 0}, {10, .35 * front - 5, -.35 * front - 5}, {8, 0, -8}, {.162, .280, 0});
}

void testTranslationFeedforward()
{
  boot();
  command(ChassisMode::Enable, .1);
  checkSpecial(0xfc);
  advance();
  const double f = friction(.1 * front);
  checkMit({0, .1 * front, -.1 * front}, {0, f, -f});  // 首拍只有摩擦
  // 目标阶跃不经二次低通。三轮分别按受限加速度分配惯性。
  const auto next = [](double vx, double vy) {
    rx = ChassisProtocol::encodeVelocity({22, ChassisMode::Enable, vx, vy});
    advance();
  };
  next(.2, 0);
  constexpr double xff = .035 * 1.8 * .75 / 1.7320508;
  const double f2 = friction(.2 * front);
  checkMit({0, .2 * front, -.2 * front}, {0, xff + f2, -xff - f2});
  next(.2, 0);
  checkMit({0, .2 * front, -.2 * front}, {0, f2, -f2});
  next(-.2, 0);
  checkMit({0, -.2 * front, .2 * front}, {0, -xff - f2, xff + f2});
  next(0, 0);
  checkMit({}, {0, xff, -xff});  // 使能减速保留一拍惯性，零速没有摩擦
  advance();
  checkMit({});
  next(0, .35);
  const double yff = .035 * 1.8 * .75 / 3;
  checkMit({10, -5, -5}, {2 * yff, -yff + friction(-5), -yff + friction(-5)});
  next(.3, .75);  // 合加速度沿 3:4 方向缩放
  const double left = .3 * front - .75 / .07, right = -.3 * front - .75 / .07;
  checkMit({.75 / .035, left, right}, {1.6 * yff, .6 * xff - .8 * yff + friction(left),
    -.6 * xff - .8 * yff + friction(right)});
  // 远超上限的两条直行指令应有同一饱和后目标，第二拍没有虚假的加速度。
  next(3.8, 0);
  next(2.5, 0);
  const double vmax = 1151.4 / 35;
  checkMit({0, vmax, -vmax}, {0, friction(vmax), -friction(vmax)});
  assert(telemetry.odom_x_m == 0.0 && telemetry.odom_y_m == 0.0);
  rx = ChassisProtocol::encodeVelocity({23, ChassisMode::EstopBrake});
  advance();
  checkMit({});
  assert(!telemetry.stm32_enabled);
  float radius[] = {35, 35, 35}, torque[3];
  for (float dt : {0.0f, -0.01f, 0.051f}) {
    ChassisMit_Inertia(1, 1, dt, radius, torque);
    for (float v : torque) {assert(v == 0);}
  }
  ChassisMit_Inertia(.002f, 0, .05f, radius, torque);
  assert(std::abs(torque[1] - .035 * 1.8 * .04 / std::sqrt(3.)) < 1e-8);
  assert(ChassisMit_Feedforward(.045f, .015f, 5) == .05f);
  assert(ChassisMit_Feedforward(-.045f, .015f, -5) == -.05f);
}

void testNoEncoderControlOrVelocityFilter()
{
  boot();
  command(ChassisMode::Enable, .06);
  const double speed = .06 * front;
  for (int t = 1; t <= 200; ++t) {
    // 速度与命令不符，位置反向、静止、跳码。输出必须仍为同一组基准和摩擦项。
    if (t % 10 == 0) {
      const double pos = t < 100 ? t * .0003 : 1.0;
      allFeedback(DM_STATE_ENABLE, {0, -.4, .4}, {0, -pos, pos});
    }
    tick();
    if (t % 10 == 0) {checkMit({0, speed, -speed}, {0, friction(speed), -friction(speed)});}
  }
  assert(telemetry.odom_x_m < 0 && telemetry.odom_x_m > -.01);
  command(ChassisMode::Disable);
  checkSpecial(0xfd);
  // 0x12 不得把 ±半码的速度压零，长期静置时仍反映少量真实位置变化。
  for (int t = 1; t <= 200; ++t) {
    if (t % 10 == 0) {allFeedback(DM_STATE_DISABLE);}
    tick();
  }
  assert(wheels && std::abs(wheels->rate_rad_s[0] + .010) < .0001);
  const auto before = wheels->angle_rad;
  for (int i = 0; i < 3; ++i) {feedback(i, DM_STATE_DISABLE, 0, .002);}
  for (int i = 0; i < 10; ++i) {tick();}
  for (int i = 0; i < 3; ++i) {
    assert(wheels->angle_rad[i] <= before[i] - .001 + 1e-9);
  }
}

void testSpinFeedback()
{
  const auto checkSpin = [](double wz) {
    const double v = -wz * arm_ratio;
    checkMit({v, v, v});
  };
  for (int dir : {1, -1}) {
    for (int measured : {0, 160, 183, 210, 750}) {
      boot();
      gyro = static_cast<float>(dir * measured);
      command(ChassisMode::Enable, 0, 0, dir * .16);
      checkSpecial(0xfc);
      const double limit = measured == 750 ? .064 : (measured == 210 ? .0225 : 0);
      for (int i = 0; i < 15; ++i) {
        advance();
        // 使能拍已计算一次反馈，随后每 10 个控制拍发一组三轮 MIT 帧。
        const double reduction = std::min(limit, .0016 * (1 + (i + 1) * 10));
        checkSpin(dir * (.16 - reduction));
      }
      gyro = 0;
      if (measured == 210) {
        advance();
        checkSpin(dir * (.16 - .0065));  // 10 ms 释放 0.016 rad/s
        advance();
        checkSpin(dir * .16);
      }
      // 即使旧方向仍有 40% 的削减量，换向后的第一批也应直接跟随新指令。
      rx = ChassisProtocol::encodeVelocity({52, ChassisMode::Enable, 0, 0, -dir * .16});
      advance();
      checkSpin(-dir * .16);
    }
  }
}

void testEnableEpochAndBrake()
{
  boot();
  inject_old_enable = true;  // 发使能前进中断的状态帧，不能用作此次确认
  command(ChassisMode::Enable, .12);
  checkSpecial(0xfc);
  feedback(0, DM_STATE_ENABLE, 0);
  feedback(1, DM_STATE_ENABLE, 0);
  for (int i = 0; i < 10; ++i) {tick();}
  assert(!telemetry.stm32_enabled && !telemetry.motor_fault);
  checkMit({});
  advance();
  checkMit({0, .12 * front, -.12 * front}, {0, friction(.12 * front), -friction(.12 * front)});
  rx = ChassisProtocol::encodeVelocity({65, ChassisMode::EstopBrake});
  advance();
  checkMit({});
  assert(!telemetry.stm32_enabled);
  rx = ChassisProtocol::encodeVelocity({66, ChassisMode::Enable, .1});
  advance();
  checkMit({});
  command(ChassisMode::Disable);
  checkSpecial(0xfd);
  allFeedback(DM_STATE_DISABLE);
  command(ChassisMode::Enable, -.1);
  checkSpecial(0xfc);
  advance({}, DM_STATE_DISABLE);
  checkMit({});
  advance();
  // 重启后两拍间不得引用上次运动的速度历史。
  checkMit({0, -.1 * front, .1 * front}, {0, -friction(.1 * front), friction(.1 * front)});
}

void testDisableConfirmation()
{
  boot();
  command(ChassisMode::Enable, .06);
  advance();
  command(ChassisMode::Disable);
  checkSpecial(0xfd);
  for (unsigned t = 1; t <= 120; ++t) {
    if (t % 10 == 1) {
      for (int m = 0; m < 3; ++m) {feedback(m, m == 1 ? DM_STATE_ENABLE : DM_STATE_DISABLE, 0);}
    }
    tick();
    if (t % 10 == 0) {
      assert(can_tx.size() == 3);
      checkPoll(0);
      checkPoll(2);
      if (t % 50 == 0) {assert(can_tx[1].id == 2 && can_tx[1].data[7] == 0xfd);}
      else {checkPoll(1);}
    } else {assert(can_tx.empty());}
    assert(!telemetry.motor_fault && abort_count == 1);
  }
  advance({0, -3, 0}, DM_STATE_DISABLE);
  assert(!telemetry.stm32_enabled && !telemetry.motor_fault && wheels);
  assert(wheels->rate_rad_s[2] > 2.9);
}

void testPartialDisableAndLateEnable()
{
  boot();
  command(ChassisMode::Enable, .06);
  advance();
  fail_id = 2;
  command(ChassisMode::Disable);
  checkSpecial(0xfd);
  assert(telemetry.motor_fault && abort_count == 1);
  fail_id = 0;
  for (int step = 1; step <= 6; ++step) {
    advance();
    assert(can_tx.size() == 3 && !telemetry.motor_fault && !telemetry.stm32_enabled);
    for (int i = 0; i < 3; ++i) {
      // CAN 2 第 10 ms 才提交成功，另两台按第 0 ms 的成功时间重发。
      if (i == 1 ? step == 1 || step == 6 : step == 5) {
        assert(can_tx[i].id == i + 1 && can_tx[i].data[7] == 0xfd);
      } else {checkPoll(i);}
    }
  }
  assert(abort_count == 1);

  boot();
  command(ChassisMode::Enable, .06);
  for (int t = 1; t <= 31; ++t) {
    allFeedback(DM_STATE_ENABLE);
    feedback(1, DM_STATE_DISABLE, 0);
    tick();
    if (t % 10 == 0) {checkMit({});}
  }
  checkSpecial(0xfd);
  assert(telemetry.motor_fault && !telemetry.stm32_enabled);
  advance();
  for (int i = 0; i < 3; ++i) {checkPoll(i);}
}

void testWatchdog()
{
  boot();
  command(ChassisMode::Enable, .4);
  for (int t = 1; t <= 260; ++t) {
    allFeedback(t <= 251 ? DM_STATE_ENABLE : DM_STATE_DISABLE);
    tick();
    if (t == 250) {assert(telemetry.stm32_enabled && !telemetry.watchdog_latched);}
    if (t == 251) {checkSpecial(0xfd);}
  }
  assert(telemetry.watchdog_latched && !telemetry.stm32_enabled);
  assert(telemetry.odom_x_m == 0 && telemetry.yaw_rad == 0);
  command(ChassisMode::Enable, .4);
  // 锁存状态下仍维持三轮 100 Hz 失能查询。
  assert(can_tx.size() == 3);
  for (int i = 0; i < 3; ++i) {checkPoll(i);}
  for (int i = 0; i < 3; ++i) {command(ChassisMode::Disable);}
  command(ChassisMode::Enable, .4);
  checkSpecial(0xfc);
}

void testMailboxes()
{
  boot();
  command(ChassisMode::Enable, .1);
  advance();
  free_mailboxes = 2;
  advance();
  assert(can_tx.empty() && !telemetry.motor_fault && !abort_count);
  free_mailboxes = 3;
  rx = ChassisProtocol::encodeVelocity({50, ChassisMode::Enable, .104});
  advance();
  // 20 ms 只变了 4 mm/s，惯性项须使用实际发送间隔。
  const double ff = friction(.104 * front) + .035 * 1.8 * .2 / std::sqrt(3.);
  checkMit({0, .104 * front, -.104 * front}, {0, ff, -ff});
  free_mailboxes = 0;
  advance();
  const auto start = now;
  for (int t = 1; t <= 250; ++t) {
    if (t % 10 == 1) {allFeedback(DM_STATE_ENABLE);}
    if (t % 50 == 0) {command(ChassisMode::Enable, .1);}
    else {tick();}
    assert(can_tx.empty());
    if (now - start < 250) {
      assert(!telemetry.motor_fault && abort_count == 0);
    }
  }
  assert(abort_count == 1 && telemetry.motor_fault && !telemetry.stm32_enabled);
  free_mailboxes = 3;
  tick();
  checkSpecial(0xfd);
  allFeedback(DM_STATE_DISABLE);
  for (int i = 0; i < 10; ++i) {tick();}
  assert(!telemetry.motor_fault && !telemetry.stm32_enabled);
  // 使能前与失能前同样需要三个空邮箱，不能只提交一部分。
  free_mailboxes = 1;
  command(ChassisMode::Enable, .1);
  assert(can_tx.empty());
  free_mailboxes = 3;
  tick();
  checkSpecial(0xfc);
  advance();
  free_mailboxes = 2;
  command(ChassisMode::Disable);
  assert(can_tx.empty() && abort_count == 2);
  free_mailboxes = 3;
  tick();
  checkSpecial(0xfd);
}

void testMailboxTimerRestartsOnSuccess()
{
  boot();
  command(ChassisMode::Enable, .1);
  advance();
  free_mailboxes = 2;
  advance();
  for (int t = 1; t <= 240; ++t) {
    if (t % 10 == 1) {allFeedback(DM_STATE_ENABLE);}
    if (t == 240) {release_between_checks = true;}
    if (t % 50 == 0) {command(ChassisMode::Enable, .1);}
    else {tick();}
    if (t < 240) {assert(can_tx.empty());}
  }
  checkMit({0, .1 * front, -.1 * front}, {0, friction(.1 * front), -friction(.1 * front)});
  free_mailboxes = 2;
  advance();
  assert(can_tx.empty() && !telemetry.motor_fault && !abort_count);
  free_mailboxes = 3;
  advance();
  assert(can_tx.size() == 3 && !telemetry.motor_fault && !abort_count);
}

void testFaults()
{
  boot(125);
  command(ChassisMode::Enable, .1);
  advance();
  for (int i = 0; i < 20; ++i) {
    feedback(0, DM_STATE_ENABLE, 0);
    feedback(1, DM_STATE_ENABLE, 0);
    tick();
    assert(!telemetry.motor_fault);
  }
  tick();  // 第三台超过 30 ms 没有反馈
  checkSpecial(0xfd);
  assert(telemetry.motor_fault && !telemetry.stm32_enabled);
  assert(telemetry.vx_mps == 0 && telemetry.wz_rad_s == 0);
  advance({}, DM_STATE_DISABLE);
  assert(!telemetry.motor_fault);
  command(ChassisMode::Enable, .2);
  checkSpecial(0xfc);
  fail_can = true;
  advance();
  assert(telemetry.motor_fault && !telemetry.stm32_enabled);
  fail_can = false;
  tick();
  checkSpecial(0xfd);
}

void testImuLoss()
{
  boot();
  command(ChassisMode::Enable, .2);
  gyro = 400;
  advance();
  const double v = .2 * front;
  checkMit({0, v, -v}, {0, friction(v), -friction(v)});
  imu_valid = false;
  tick();
  checkSpecial(0xfd);
  for (int i = 0; i < 12; ++i) {
    allFeedback(DM_STATE_DISABLE);
    command(ChassisMode::Enable, .2);
  }
  assert(!telemetry.imu_ready && !telemetry.stm32_enabled);
}

void testHeadingOutlierStop()
{
  boot();
  command(ChassisMode::Enable, 0, 0, .16);
  advance();
  assert(telemetry.stm32_enabled && telemetry.imu_ready);
  const auto before = telemetry.yaw_rad;
  imu_yaw += .2f;
  advance();  // 下一次 ESKF 航向观测
  checkSpecial(0xfd);
  assert(!telemetry.imu_ready && !telemetry.stm32_enabled);
  advance({}, DM_STATE_DISABLE);
  assert(telemetry.imu_ready && !telemetry.stm32_enabled && telemetry.yaw_rad == before);
  for (int i = 0; i < 3; ++i) {checkPoll(i);}
  command(ChassisMode::Enable, 0, 0, -.16);
  checkSpecial(0xfc);
}

void testHeadingFeedback()
{
  // VMAX = 40 时，紧邻 0.06 rad/s 的两档反馈为 0.04884 和 0.06838 rad/s。
  for (double speed : {0., .049, -.049, .068, -.068}) {
    boot();
    gyro = 4.0f;
    for (int i = 0; i < 300; ++i) {advance({0, speed, 0}, DM_STATE_DISABLE);}
    assert(telemetry.imu_ready && !telemetry.motor_fault);
    if (std::abs(speed) < .06) {
      assert(telemetry.gyro_z_rad_s == 0.0 && std::abs(telemetry.yaw_rad) < 0.005);
    } else {
      assert(std::abs(telemetry.gyro_z_rad_s - .004) < 1e-6);
    }
  }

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
  assert(telemetry.stamp_ms == 21);
}

// 离线模拟低速带载、零目标及失能后两次回包的反向位移。所有原始码按 CAN 1/2/3。
void testMotorDiagnostics(const char * capture)
{
  boot();
  gyro = 160.0f;
  command(ChassisMode::Enable, .06);
  checkSpecial(0xfc);
  uart_tx_raw.clear();
  debug_tx_raw.clear();
  std::array<int, 3> pos = {4, 32000, 51000};
  constexpr unsigned groups = 56;
  for (unsigned t = 1; t <= groups * 10; ++t) {
    const bool run = t <= 200, enabled = t <= 340;
    gyro = run ? 160.0f : 0.0f;
    if (t % 10 == 1) {
      rx = ChassisProtocol::encodeVelocity({static_cast<uint16_t>(1000 + t),
        enabled ? ChassisMode::Enable : ChassisMode::Disable, run ? .06 : 0.0, 0, 0});
    }
    const bool rebound = t == 360 || t == 370;
    std::array<std::array<uint8_t, 8>, 3> sent{};
    if (t % 10 == 0) {
      for (int i = 0; i < 3; ++i) {
        pos[i] += run ? -5 : (rebound ? 50 + i : 0);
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
      const auto ff = static_cast<int16_t>(set[12 + 2*i] | (set[13 + 2*i] << 8));
      assert(std::abs(ff * 1e-5 - motor[i].ctrl.tor_set) <= .0000051);
      if (!run) {assert(speed == 0);}
      if (t >= 220) {assert(ff == 0);}
    }
    const unsigned scale_id = (t / 10 + 1) % 3 + 1;  // 首次上线和使能拍已发送 ID 1、2
    assert(raw[7] == (0x80U | scale_id));
    const float limits[] = {12.5f, 40.0f, 1.f};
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
  assert(free_mailboxes == 3);
  Frame frame{id, len, {}};
  assert(len <= 8);
  std::memcpy(frame.data, data, len);
  can_tx.push_back(frame);
  return fail_can || id == fail_id ? 1 : 0;
}

extern "C" uint8_t bsp_can_batch_ready()
{
  const bool ready = free_mailboxes == 3;
  if (release_between_checks) {
    free_mailboxes = 3;
    release_between_checks = false;
  }
  return ready;
}
extern "C" void bsp_can_abort_pending() {++abort_count;}

extern "C" uint8_t canx_receive(hcan_t *, uint16_t *id, uint8_t *data)
{
  *id = can_rx.id;
  std::memcpy(data, can_rx.data, can_rx.len);
  return static_cast<uint8_t>(can_rx.len);
}

int main(int argc, char **argv)
{
  testWheelAxes();
  testTranslationFeedforward();
  testNoEncoderControlOrVelocityFilter();
  testSpinFeedback();
  testEnableEpochAndBrake();
  testDisableConfirmation();
  testPartialDisableAndLateEnable();
  testWatchdog();
  testMailboxes();
  testMailboxTimerRestartsOnSuccess();
  testFaults();
  testSerial();
  testImuLoss();
  testHeadingOutlierStop();
  testHeadingFeedback();
  testSessionMotorFaultAndCanPollFailure();
  testMotorDiagnostics(argc > 1 ? argv[1] : nullptr);
  std::puts("test_motor_loop PASSED (100 Hz MIT, feedforward, encoders, CAN, watchdog, v2)");
}
