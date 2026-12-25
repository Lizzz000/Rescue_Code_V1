"""三自由度全向底盘遥控租约状态机（防持续发零帧与断连失控）。"""
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import math
import threading


class DriveMode(IntEnum):
    DISABLED = 0
    TELEOP_ONLY = 1
    AUTO = 2
    ESTOP = 3


@dataclass(frozen=True)
class VelocityCommand:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


# 遥控指令状态：维护租约有效期与松开后的短时零速制动突发。
class TeleopState:
    def __init__(
        self,
        max_linear: float = 0.80,
        max_wz: float = 3.50,
        lease_s: float = 0.25,
        stop_burst_s: float = 0.20,
    ) -> None:
        self._lock = threading.Lock()
        self._max_linear = max_linear
        self._max_wz = max_wz
        if not math.isfinite(lease_s) or lease_s <= 0:
            raise ValueError('teleop lease must be finite and positive')
        self._lease_s = lease_s
        self._stop_burst_s = stop_burst_s
        self._cmd = VelocityCommand()
        self._lease_until = 0.0
        self._stop_burst_until = 0.0

    def set_command(self, vx: float, vy: float, wz: float, now: float) -> VelocityCommand:
        vx_c = float(vx) if math.isfinite(vx) else 0.0
        vy_c = float(vy) if math.isfinite(vy) else 0.0
        speed = math.hypot(vx_c, vy_c)
        if speed > self._max_linear and speed > 1e-9:
            scale = self._max_linear / speed
            vx_c *= scale
            vy_c *= scale
        wz_c = max(-self._max_wz, min(self._max_wz, float(wz))) if math.isfinite(wz) else 0.0
        with self._lock:
            self._cmd = VelocityCommand(vx_c, vy_c, wz_c)
            self._lease_until = now + self._lease_s
            self._stop_burst_until = 0.0
            return self._cmd

    def release(self, now: float) -> None:
        with self._lock:
            had_lease = self._lease_until > 0.0
            self._cmd = VelocityCommand()
            self._lease_until = 0.0
            if had_lease:
                self._stop_burst_until = now + self._stop_burst_s

    def sample_to_publish(self, now: float) -> VelocityCommand | None:
        with self._lock:
            if now <= self._lease_until:
                return self._cmd
            if self._lease_until > 0.0:
                self._lease_until = 0.0
                self._cmd = VelocityCommand()
                self._stop_burst_until = now + self._stop_burst_s
                return self._cmd
            if now <= self._stop_burst_until:
                return VelocityCommand()
            return None
