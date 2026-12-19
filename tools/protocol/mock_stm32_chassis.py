#!/usr/bin/env python3
"""虚拟 STM32 底盘。Linux 上提供 pty 从设备，Windows 上用 --self-test 做内存环回。"""
from __future__ import annotations

import argparse
import math
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from serial_codec_cli import pack_frame, unpack_frame

RADIUS_M = 0.160
WATCHDOG_S = 0.250
GRIPPER_TRAVEL_S = 0.250


def _wrap_angle(rad: float) -> float:
    return math.remainder(rad, math.tau)


class FramePump:
    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, data: bytes) -> list[dict]:
        self._buf.extend(data)
        frames: list[dict] = []
        while True:
            if not self._buf:
                break
            if self._buf[0] != 0xA5:
                del self._buf[0]
                continue
            if len(self._buf) < 4:
                break
            if self._buf[1] != 0x02 or self._buf[3] > 32:
                del self._buf[0]
                continue
            total = 6 + self._buf[3]
            if len(self._buf) < total:
                break
            raw = bytes(self._buf[:total])
            try:
                frames.append(unpack_frame(raw.hex()))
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
    """按 0x01 积分里程计，并模拟看门狗和夹爪两段回执。"""

    def __init__(self) -> None:
        self.pump = FramePump()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.enabled = False
        self.latched = False
        self.disable_streak = 0
        self.last_cmd_s: float | None = None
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

    def _ack(self, status: int, req_id: int | None = None) -> bytes:
        rid = self.gripper_req_id if req_id is None else req_id
        payload = struct.pack('<IBh', rid, status, _sat_i16(self.gripper_pos_deg * 10.0))
        return pack_frame(0x11, payload)

    def _apply_velocity(self, frame: dict) -> None:
        self.last_cmd_s = self.now_s
        if self.latched:
            if int(frame['mode']) == 0:
                self.disable_streak += 1
                if self.disable_streak >= 3:
                    self.latched = False
                    self.disable_streak = 0
            else:
                self.disable_streak = 0
            self.vx = 0.0
            self.vy = 0.0
            self.wz = 0.0
            self.enabled = False
            return
        self.disable_streak = 0
        if int(frame['mode']) == 1:
            self.enabled = True
            self.vx = float(frame['vx_mps'])
            self.vy = float(frame['vy_mps'])
            self.wz = float(frame['wz_rad_s'])
        else:
            self.enabled = False
            self.vx = 0.0
            self.vy = 0.0
            self.wz = 0.0

    def _apply_gripper(self, frame: dict) -> bytes:
        # 与 C99 核心一致，200 ms 内相同的重传只补回执。
        timeout_ms = int(frame['timeout_ms']) or 1500
        command = (frame['req_id'], frame['action'], frame['target_deg'], timeout_ms)
        if command == self.last_gripper_command and self.now_s - self.gripper_start_s <= 0.20:
            return self._ack(self.gripper_state)
        action = int(frame['action'])
        if action > 3:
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
        dpsi = self.wz * dt_s
        mid = self.yaw + 0.5 * dpsi
        cosine = math.cos(mid)
        sine = math.sin(mid)
        self.x += (cosine * self.vx - sine * self.vy) * dt_s
        self.y += (sine * self.vx + cosine * self.vy) * dt_s
        self.yaw = _wrap_angle(self.yaw + dpsi)

    def poll(self) -> bytes:
        if self.last_cmd_s is not None and (self.now_s - self.last_cmd_s) > WATCHDOG_S:
            self.latched = True
            self.enabled = False
            self.vx = 0.0
            self.vy = 0.0
            self.wz = 0.0
            self.disable_streak = 0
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


def self_test() -> None:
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
    chassis.feed(open_cmd, chassis.now_s)
    terminal = b''
    for _ in range(30):
        terminal += chassis.advance(0.01)
    assert unpack_frame(terminal.hex())['status'] == 2

    spin = pack_frame(0x01, struct.pack('<HBhhh', 50, 1, 0, 0, 3000))
    for step in range(2500):
        if step % 10 == 0:
            chassis.feed(spin, chassis.now_s)
        chassis.advance(0.01)
    assert abs(chassis.yaw) <= math.pi + 1e-6, chassis.yaw
    tlm = chassis.telemetry(int(chassis.now_s * 1000.0))
    assert unpack_frame(tlm.hex())['flags'] & 0x04
    assert abs(unpack_frame(tlm.hex())['yaw_rad']) <= math.pi + 1e-3

    print('mock_stm32_chassis self-test PASSED')


def serve_pty(gazebo_imu=False) -> int:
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
    chassis = MockChassis()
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
            if ready:
                try:
                    raw = os.read(master, 256)
                except OSError:
                    break
                reply = chassis.feed(raw, mono)
                if reply:
                    _safe_write(master, reply)
            chassis.integrate(min(0.05, max(0.0, mono - last)))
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
                    _safe_write(master, chassis.telemetry(int(mono * 1000.0)))
                next_telem = mono + 0.01
    finally:
        os.close(master)
        os.close(slave)


def main() -> int:
    parser = argparse.ArgumentParser(description='Virtual Rescue_omni chassis on a pseudo serial port')
    parser.add_argument('--gazebo-imu', action='store_true')
    parser.add_argument('--self-test', action='store_true', help='Memory loopback, no pty')
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return 0
    return serve_pty(args.gazebo_imu)


if __name__ == '__main__':
    raise SystemExit(main())
