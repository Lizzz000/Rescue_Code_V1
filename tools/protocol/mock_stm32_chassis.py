#!/usr/bin/env python3
"""虚拟 STM32 底盘。Linux 上提供 pty 从设备，Windows 上用 --self-test 做内存环回。"""
from __future__ import annotations

import argparse
import math
import struct
import sys
import time
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from serial_codec_cli import MAX_PAYLOAD, SOF, VERSION, UnsupportedFrameError, pack_frame, unpack_frame

WATCHDOG_S = 0.250
GRIPPER_TRAVEL_S = 0.250
# 与 STM32/Core/Control/chassis_calibration.h 的名义尺寸和轮序一致。
WHEEL_RADIUS_M = 0.035
CHASSIS_RADIUS_M = 0.115
COS_30 = math.sqrt(0.75)
STRESS_PROFILE = {
    'command_delay_s': 0.040,
    'velocity_time_constant_s': 0.050,
    'loaded_translation_gain': 0.90,
}


def _wrap_angle(rad: float) -> float:
    return math.remainder(rad, math.tau)


def _tick_ms(seconds: float) -> int:
    # 与固件使用同一毫秒时基，避免 25 个 10 ms 步长累加成 0.25000000000000006。
    return round(seconds * 1_000_000) // 1000


def _wheel_rates(vx: float, vy: float, wz: float) -> tuple[float, float, float]:
    """由模拟的实际车体速度计算后、右前、左前轮角速度，单位 rad/s。"""
    spin = CHASSIS_RADIUS_M * wz
    return ((-vy + spin) / WHEEL_RADIUS_M,
            (COS_30 * vx + 0.5 * vy + spin) / WHEEL_RADIUS_M,
            (-COS_30 * vx + 0.5 * vy + spin) / WHEEL_RADIUS_M)


class FramePump:
    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, data: bytes) -> list[dict]:
        self._buf.extend(data)
        frames: list[dict] = []
        while True:
            if not self._buf:
                break
            if self._buf[0] != SOF:
                del self._buf[0]
                continue
            if len(self._buf) < 4:
                break
            if self._buf[1] != VERSION or self._buf[3] > MAX_PAYLOAD:
                del self._buf[0]
                continue
            total = 6 + self._buf[3]
            if len(self._buf) < total:
                break
            raw = bytes(self._buf[:total])
            try:
                frames.append(unpack_frame(raw.hex()))
            except UnsupportedFrameError:
                # 与 C 板一致，CRC 正确的未知帧整帧消费，不能把载荷当成下一条指令。
                pass
            except ValueError:
                del self._buf[:1]
                continue
            del self._buf[:total]
        return frames


def _sat_i16(value: float) -> int:
    if not math.isfinite(value):
        return 0
    return max(-32768, min(32767, int(round(value))))


def _sat_i32(value: float) -> int:
    if not math.isfinite(value):
        return 0
    return max(-2147483648, min(2147483647, int(round(value))))


class MockChassis:
    """模拟底盘反馈和看门狗。任务仿真默认有夹爪，no_gripper 对齐当前 C 板。"""

    def __init__(self, chassis_stress=False, *, no_gripper=False) -> None:
        self.chassis_stress = chassis_stress
        self.no_gripper = no_gripper
        self.pending_velocity = deque()
        self.target = (0.0, 0.0, 0.0)
        self.pump = FramePump()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.enabled = False
        self.latched = False
        self.estop = False
        self.disable_streak = 0
        self.last_cmd_s: float | None = None
        self.last_cmd_seq = 0
        self.wheel_angles = [0.0, 0.0, 0.0]
        self.gripper_state = 0
        self.gripper_pos_deg = 0.0
        self.gripper_req_id = 0
        self.gripper_action = 0
        self.gripper_done_s: float | None = None
        self.last_gripper_command = None
        self.gripper_start_s = 0.0
        self.gripper_start_deg = 0.0
        self.now_s = 0.0

    def telemetry(self, now_ms: int) -> bytes:
        flags = 0x04  # 模拟陀螺仪已就绪，yaw 由下方积分得到。
        if self.enabled and not self.latched:
            flags |= 0x01
        if self.latched:
            flags |= 0x02
        payload = struct.pack(
            '<IiihhhhhHhBB',
            int(now_ms) & 0xFFFFFFFF,
            _sat_i32(self.x * 1000.0),
            _sat_i32(self.y * 1000.0),
            _sat_i16(self.yaw * 1000.0),
            _sat_i16(self.vx * 1000.0),
            _sat_i16(self.vy * 1000.0),
            _sat_i16(self.wz * 1000.0),
            _sat_i16(self.wz * 1000.0),
            12000,
            _sat_i16(self.gripper_pos_deg * 10.0),
            flags,
            self.gripper_state,
        )
        return pack_frame(0x10, payload)

    def reports(self, now_ms: int) -> bytes:
        """C 板每周期先发 0x12，再发相同时间戳的 0x10。"""
        # 固件轮角以有符号 32 位毫弧度输出，跨边界时回绕。
        angles = [(round(a * 1000) + 2**31) % 2**32 - 2**31 for a in self.wheel_angles]
        rates = [_sat_i32(v * 1000) for v in _wheel_rates(self.vx, self.vy, self.wz)]
        payload = struct.pack('<IH6i', int(now_ms) & 0xFFFFFFFF, self.last_cmd_seq, *angles, *rates)
        return pack_frame(0x12, payload) + self.telemetry(now_ms)

    def _ack(self, status: int, req_id: int | None = None) -> bytes:
        rid = self.gripper_req_id if req_id is None else req_id
        payload = struct.pack('<IBh', rid, status, _sat_i16(self.gripper_pos_deg * 10.0))
        return pack_frame(0x11, payload)

    def _stop(self) -> None:
        self.enabled = False
        self.pending_velocity.clear()
        self.target = (0.0, 0.0, 0.0)
        self.vx = self.vy = self.wz = 0.0

    def _apply_velocity(self, frame: dict) -> None:
        if frame['mode'] not in (0, 1, 2):
            return
        # 看门狗按有效帧到达时间计时，模拟的电机响应延迟不能续期。
        self.last_cmd_s = self.now_s
        self.last_cmd_seq = frame['seq']
        if frame['mode'] == 2:
            self.estop = True
        elif frame['mode'] == 0 and not self.latched:
            self.estop = False
        elif self.estop and frame['mode'] == 1:
            self.disable_streak = 0
            self._stop()
            return
        # 仅延迟使能速度。失能、急停和看门狗必须同步丢弃在途指令。
        if self.chassis_stress and not self.latched and int(frame['mode']) == 1:
            due = self.now_s + STRESS_PROFILE['command_delay_s']
            self.pending_velocity.append((due, frame))
            return
        if self.latched:
            if int(frame['mode']) == 0:
                self.disable_streak += 1
                if self.disable_streak >= 3:
                    self.latched = False
                    self.estop = False
                    self.disable_streak = 0
            else:
                self.disable_streak = 0
            self._stop()
            return
        self.disable_streak = 0
        if int(frame['mode']) == 1:
            self.enabled = True
            self.vx = float(frame['vx_mps'])
            self.vy = float(frame['vy_mps'])
            self.wz = float(frame['wz_rad_s'])
        else:
            self._stop()

    def _apply_gripper(self, frame: dict) -> bytes:
        if self.estop or self.latched:
            return self._ack(5, req_id=int(frame['req_id']))
        # 与 C99 核心一致，200 ms 内相同的重传只补回执。
        timeout_ms = int(frame['timeout_ms']) or 1500
        command = (frame['req_id'], frame['action'], frame['target_deg'], timeout_ms)
        if (command == self.last_gripper_command and
                _tick_ms(self.now_s) - _tick_ms(self.gripper_start_s) <= 200):
            return self._ack(self.gripper_state)
        action = int(frame['action'])
        if self.no_gripper or action > 3:
            if self.gripper_state == 1:
                return self._ack(5, req_id=int(frame['req_id']))
            self.last_gripper_command = command
            self.gripper_start_s = self.now_s
            self.gripper_req_id = int(frame['req_id'])
            self.gripper_action = action
            self.gripper_state = 5
            self.gripper_done_s = None
            return self._ack(5)
        self.last_gripper_command = command
        self.gripper_start_s = self.now_s
        self.gripper_start_deg = self.gripper_pos_deg
        self.gripper_req_id = int(frame['req_id'])
        self.gripper_action = action
        self.gripper_target_deg = float(frame['target_deg'])
        self.gripper_deadline_s = self.now_s + timeout_ms / 1000.0
        self.gripper_state = 1
        self.gripper_done_s = self.now_s + GRIPPER_TRAVEL_S
        return self._ack(1)

    def integrate(self, dt_s: float) -> None:
        if dt_s <= 0.0 or self.latched:
            return
        start = self.now_s - dt_s
        end = self.now_s
        if self.last_cmd_s is not None:
            end = min(end, self.last_cmd_s + WATCHDOG_S)
        if end <= start:
            return
        if self.chassis_stress:
            while self.pending_velocity and self.pending_velocity[0][0] <= end:
                due, frame = self.pending_velocity.popleft()
                self._integrate_response(max(0.0, due - start))
                start = max(start, due)
                self.enabled = True
                self.target = (frame['vx_mps'], frame['vy_mps'], frame['wz_rad_s'])
            self._integrate_response(end - start)
        else:
            self._integrate_pose(end - start, self.vx, self.vy, self.wz)

    def _integrate_response(self, dt_s: float) -> None:
        if not self.enabled or dt_s <= 0.0:
            return
        # 闭合堵转作为夹持代理。解析积分一阶速度响应，避免串口轮询周期改变模拟阻力。
        gain = STRESS_PROFILE['loaded_translation_gain'] if self.gripper_state == 3 else 1.0
        tau = STRESS_PROFILE['velocity_time_constant_s']
        alpha = -math.expm1(-dt_s / tau)
        tx, ty, tw = self.target
        tx *= gain
        ty *= gain
        dx = alpha * (tx - self.vx)
        dy = alpha * (ty - self.vy)
        dw = alpha * (tw - self.wz)
        self._integrate_pose(dt_s, tx - dx*tau/dt_s, ty - dy*tau/dt_s, tw - dw*tau/dt_s)
        self.vx += dx
        self.vy += dy
        self.wz += dw

    def _integrate_pose(self, dt_s: float, vx: float, vy: float, wz: float) -> None:
        # 与里程计共享同一时间段的平均速度，包含延迟、负载及超时截断。
        for i, rate in enumerate(_wheel_rates(vx, vy, wz)):
            self.wheel_angles[i] += rate * dt_s
        dpsi = wz * dt_s
        mid = self.yaw + 0.5 * dpsi
        cosine = math.cos(mid)
        sine = math.sin(mid)
        self.x += (cosine * vx - sine * vy) * dt_s
        self.y += (sine * vx + cosine * vy) * dt_s
        self.yaw = _wrap_angle(self.yaw + dpsi)

    def _check_watchdog(self) -> None:
        if (self.last_cmd_s is not None and
                _tick_ms(self.now_s) - _tick_ms(self.last_cmd_s) > _tick_ms(WATCHDOG_S)):
            self.latched = True
            self._stop()
            self.disable_streak = 0

    def poll(self) -> bytes:
        self._check_watchdog()
        if self.gripper_state == 1 and self.gripper_done_s is not None:
            deadline = getattr(self, 'gripper_deadline_s', self.gripper_done_s)
            if self.now_s >= deadline and deadline < self.gripper_done_s:
                self.gripper_state = 4  # TIMEOUT
                self.gripper_done_s = None
                return self._ack(self.gripper_state)
            if self.now_s >= self.gripper_done_s:
                # 闭合抓到物块时报 STALLED，张开到位报 REACHED。
                self.gripper_state = 3 if self.gripper_action == 2 else 2
                default_deg = -50.0 if self.gripper_action == 2 else 0.0
                self.gripper_pos_deg = getattr(self, 'gripper_target_deg', default_deg)
                self.gripper_done_s = None
                return self._ack(self.gripper_state)
        return b''

    def feed(self, data: bytes, now_s: float) -> bytes:
        self.now_s = now_s
        self._check_watchdog()
        reply = bytearray()
        for frame in self.pump.feed(data):
            if frame['type'] == 'velocity':
                self._apply_velocity(frame)
            elif frame['type'] == 'gripper':
                reply += self._apply_gripper(frame)
        reply += self.poll()
        return bytes(reply)

    def advance(self, dt_s: float) -> bytes:
        self.now_s += dt_s
        self.integrate(dt_s)
        return self.poll()


def _test_feedback_pairs() -> None:
    def command(seq, mode, vx=0, vy=0, wz=0):
        return pack_frame(0x01, struct.pack('<HBhhh', seq, mode, vx, vy, wz))

    def pair(chassis, stamp):
        data = chassis.reports(stamp)
        assert len(data) == 70
        pump = FramePump()
        wheels, body = pump.feed(data[:36]) + pump.feed(data[36:])
        assert wheels['type'] == 'wheels' and body['type'] == 'telemetry'
        assert wheels['stamp_ms'] == body['stamp_ms'] == (stamp & 0xFFFFFFFF)
        assert data[36:] == chassis.telemetry(stamp)
        return wheels, body

    mock = MockChassis(no_gripper=True)
    left = command(65535, 1, vy=70)
    # 未知消息的有效载荷即使含有完整指令，也不能被再次执行。
    mock.feed(pack_frame(0x7F, left), 0.0)
    assert not mock.enabled and mock.last_cmd_seq == 0
    mock.feed(left[:5], 0.0)
    mock.feed(left[5:], 0.0)
    mock.advance(0.1)
    wheels, body = pair(mock, 0xFFFFFFFF)
    assert wheels['command_seq'] == 65535 and body['vy_mps'] == 0.07
    assert wheels['rate_rad_s'] == [-2.0, 1.0, 1.0]
    assert wheels['angle_rad'] == [-0.2, 0.1, 0.1]
    mock.feed(command(0, 1, vx=70), mock.now_s)
    wheels, _ = pair(mock, 0x100000000)
    assert wheels['command_seq'] == 0 and wheels['rate_rad_s'] == [0.0, 1.732, -1.732]
    mock.feed(command(1, 1, wz=1000), mock.now_s)
    assert pair(mock, 1)[0]['rate_rad_s'] == [3.286] * 3
    mock.feed(command(2, 2) + command(3, 1, vx=70), mock.now_s)
    stopped, body = pair(mock, 2)
    assert stopped['command_seq'] == 3 and stopped['rate_rad_s'] == [0.0] * 3
    assert stopped['angle_rad'] == wheels['angle_rad'] and not (body['flags'] & 1)
    mock.feed(command(4, 0), mock.now_s)
    close = pack_frame(0x02, struct.pack('<IBhH', 9, 2, -500, 1500))
    reply = unpack_frame(mock.feed(close, mock.now_s).hex())
    assert reply['req_id'] == 9 and reply['status'] == 5 and reply['gripper_pos_deg'] == 0
    wheels, body = pair(mock, 3)
    assert wheels['command_seq'] == 4 and body['gripper_state'] == 5

    mock = MockChassis()
    mock.feed(left, 0.0)
    for _ in range(25):
        mock.advance(0.01)
    bad = bytearray(command(5, 1, vx=70))
    bad[-1] ^= 1
    mock.feed(bad + command(6, 3), mock.now_s)
    wheels, body = pair(mock, 250)
    assert wheels['command_seq'] == 65535 and body['flags'] == 5
    mock.advance(0.001)
    wheels, body = pair(mock, 251)
    assert body['flags'] == 6 and wheels['rate_rad_s'] == [0.0] * 3
    assert wheels['angle_rad'] == [-0.5, 0.25, 0.25]


def self_test() -> None:
    _test_feedback_pairs()
    chassis = MockChassis()
    velocity = pack_frame(0x01, struct.pack('<HBhhh', 1, 1, 0, 300, 0))
    chassis.feed(velocity, 0.0)
    for step in range(100):
        if step % 10 == 0:
            chassis.feed(velocity, chassis.now_s)
        chassis.advance(0.01)
    assert abs(chassis.y - 0.30) < 0.02, chassis.y
    assert abs(chassis.x) < 0.02

    chassis.advance(0.26)
    assert chassis.latched
    assert chassis.vy == 0.0

    disable = pack_frame(0x01, struct.pack('<HBhhh', 2, 0, 0, 0, 0))
    for seq in range(3):
        frame = pack_frame(0x01, struct.pack('<HBhhh', 10 + seq, 0, 0, 0, 0))
        chassis.feed(frame, chassis.now_s)
    assert not chassis.latched
    assert disable[0] == 0xA5

    for delayed in (False, True):
        probe = MockChassis(chassis_stress=delayed)
        probe.feed(velocity, 0.0)
        probe.advance(WATCHDOG_S)
        assert not probe.latched
        distance = probe.y
        probe.feed(velocity, WATCHDOG_S + 0.001)
        assert probe.latched and not probe.enabled and not probe.pending_velocity
        probe.feed(disable * 2, 0.26)
        assert probe.latched
        probe.feed(disable, 0.27)
        assert not probe.latched
        probe = MockChassis(chassis_stress=delayed)
        probe.feed(velocity, 0.0)
        probe.advance(1.0)
        assert probe.latched and math.isclose(probe.y, distance)

    close = pack_frame(0x02, struct.pack('<IBhH', 7, 2, -500, 1500))
    immediate = chassis.feed(close, chassis.now_s)
    parsed = unpack_frame(immediate.hex())
    assert parsed['type'] == 'gripper_ack'
    assert parsed['status'] == 1
    first_deadline = chassis.gripper_done_s
    chassis.advance(0.05)
    retry = chassis.feed(close, chassis.now_s)
    assert unpack_frame(retry.hex())['status'] == 1
    assert chassis.gripper_done_s == first_deadline
    terminal = b''
    for _ in range(30):
        terminal += chassis.advance(0.01)
    parsed = unpack_frame(terminal.hex())
    assert parsed['status'] == 3

    open_cmd = pack_frame(0x02, struct.pack('<IBhH', 8, 1, 0, 1500))
    assert chassis.latched and unpack_frame(chassis.feed(open_cmd, chassis.now_s).hex())['status'] == 5
    chassis.feed(disable * 3, chassis.now_s)
    chassis.feed(open_cmd, chassis.now_s)
    terminal = b''
    for _ in range(30):
        terminal += chassis.advance(0.01)
    assert unpack_frame(terminal.hex())['status'] == 2

    spin = pack_frame(0x01, struct.pack('<HBhhh', 50, 1, 0, 0, 3000))
    chassis.feed(disable * 3, chassis.now_s)
    for step in range(2500):
        if step % 10 == 0:
            chassis.feed(spin, chassis.now_s)
        chassis.advance(0.01)
    assert abs(chassis.yaw) <= math.pi + 1e-6, chassis.yaw
    tlm = chassis.telemetry(int(chassis.now_s * 1000.0))
    assert unpack_frame(tlm.hex())['flags'] & 0x04
    assert abs(unpack_frame(tlm.hex())['yaw_rad']) <= math.pi + 1e-3

    stress = MockChassis(chassis_stress=True)
    stress.feed(velocity, 0.0)
    stress.advance(0.04)
    assert stress.vy == 0.0 and stress.y == 0.0
    delayed, _ = FramePump().feed(stress.reports(40))
    assert delayed['command_seq'] == 1 and delayed['rate_rad_s'] == [0.0] * 3
    stress.advance(0.05)
    assert math.isclose(stress.vy, 0.3 * (1 - math.exp(-1)))
    stress.feed(close, stress.now_s)
    for step in range(70):
        stress.feed(velocity, stress.now_s)
        stress.advance(0.01)
    assert stress.gripper_state == 3 and abs(stress.vy - 0.27) < 1e-4
    loaded, _ = FramePump().feed(stress.reports(_tick_ms(stress.now_s)))
    assert math.isclose(loaded['rate_rad_s'][0] * WHEEL_RADIUS_M, -stress.vy, abs_tol=0.0001)
    assert math.isclose(loaded['angle_rad'][0] * WHEEL_RADIUS_M, -stress.y, abs_tol=0.0001)
    estop = pack_frame(0x01, struct.pack('<HBhhh', 3, 2, 0, 0, 0))
    for stop in (disable, estop):
        stress.feed(spin + stop, stress.now_s)
        assert not stress.enabled and stress.vy == 0.0
        stress.advance(0.10)
        assert not stress.enabled and stress.wz == 0.0
    stress.feed(estop + velocity, stress.now_s)
    assert stress.estop and not stress.enabled and not stress.pending_velocity
    assert unpack_frame(stress.feed(open_cmd, stress.now_s).hex())['status'] == 5
    stress.feed(disable, stress.now_s)
    assert not stress.estop
    stress.feed(velocity, stress.now_s)
    for _ in range(32):
        stress.advance(0.01)
    assert stress.latched and stress.vy == 0.0 and not stress.pending_velocity

    print('mock_stm32_chassis self-test PASSED')


def serve_pty(gazebo_imu=False, chassis_stress=False, *, no_gripper=False) -> int:
    try:
        import os
        import pty
        import select
    except ImportError:
        print('pty is only available on Linux/Jetson. On Windows run: python tools/protocol/mock_stm32_chassis.py --self-test',
              file=sys.stderr)
        return 1
    master, slave = pty.openpty()
    try:
        import tty
        tty.setraw(master)
        tty.setraw(slave)
    except Exception:
        pass
    print(os.ttyname(slave), flush=True)
    chassis = MockChassis(chassis_stress, no_gripper=no_gripper)
    imu_start = None
    imu_yaw = None
    if gazebo_imu:
        from gz.msgs10.imu_pb2 import IMU
        from gz.transport13 import Node

        def receive_imu(msg):
            nonlocal imu_start, imu_yaw
            q = msg.orientation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            if imu_start is None:
                imu_start = yaw
            imu_yaw = _wrap_angle(yaw - imu_start)

        transport = Node()
        transport.subscribe(IMU, '/rescue/imu', receive_imu)
    last = time.monotonic()
    chassis.now_s = last
    next_telem = last
    def _safe_write(fd: int, data: bytes) -> bool:
        try:
            os.write(fd, data)
            return True
        except (BlockingIOError, OSError):
            return False

    try:
        while True:
            now = time.monotonic()
            timeout = max(0.0, min(0.01, next_telem - now))
            ready, _, _ = select.select([master], [], [], timeout)
            mono = time.monotonic()
            chassis.now_s = mono
            # 先用上次指令积分已经过去的时间，再处理本次串口输入。
            chassis.integrate(min(0.05, max(0.0, mono - last)))
            if ready:
                try:
                    raw = os.read(master, 256)
                except OSError:
                    break
                reply = chassis.feed(raw, mono)
                if reply:
                    _safe_write(master, reply)
            if imu_yaw is not None:
                chassis.yaw = imu_yaw
            if gazebo_imu and chassis.gripper_state == 1:
                fraction = min(1.0, (mono - chassis.gripper_start_s) / GRIPPER_TRAVEL_S)
                target = -50.0 if chassis.gripper_action == 2 else 0.0
                chassis.gripper_pos_deg = chassis.gripper_start_deg + fraction * (target - chassis.gripper_start_deg)
            last = mono
            reply = chassis.poll()
            if reply:
                _safe_write(master, reply)
            if mono >= next_telem:
                if not gazebo_imu or imu_yaw is not None:
                    _safe_write(master, chassis.reports(_tick_ms(mono)))
                next_telem += 0.01
                if next_telem <= mono:
                    next_telem = mono + 0.01
    except KeyboardInterrupt:
        pass
    finally:
        os.close(master)
        os.close(slave)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description='Virtual Rescue_omni chassis on a pseudo serial port')
    parser.add_argument('--chassis-stress', action='store_true', help='Simulate command delay, drive lag and load')
    parser.add_argument('--gazebo-imu', action='store_true')
    parser.add_argument('--no-gripper', action='store_true',
                        help='Match the C board without a gripper by returning REJECTED to every 0x02 request')
    parser.add_argument('--self-test', action='store_true', help='Memory loopback, no pty')
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return 0
    return serve_pty(args.gazebo_imu, args.chassis_stress, no_gripper=args.no_gripper)


if __name__ == '__main__':
    raise SystemExit(main())
