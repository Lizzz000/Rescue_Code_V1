#!/usr/bin/env python3
"""Gazebo Sim 车体运动后端。

每个实例使用独立 GZ_PARTITION 拉起 gz sim，发布车体系 Twist 并从
SceneBroadcaster 的 dynamic_pose/info 读取 rescue 的世界位姿。
"""
from __future__ import annotations

import math
import os
import signal
import subprocess
import threading
import time
import uuid
from pathlib import Path

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.double_pb2 import Double
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node, NodeOptions
from gazebo_robot import WHEEL_ANGLES_RAD, WHEEL_NAMES

WORLD_NAME = 'rescue_field'
MODEL_NAME = 'rescue'
POSE_TOPIC = f'/world/{WORLD_NAME}/dynamic_pose/info'
CMD_TOPIC = f'/model/{MODEL_NAME}/cmd_vel'
STARTUP_TIMEOUT_S = 30.0


def _stop_process(proc: subprocess.Popen) -> None:
    """结束 gz sim 进程组，先 SIGTERM，超时后再 SIGKILL。"""
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait()


class GazeboBackend:
    """隔离分区里的 Gazebo 仿真及车体速度/位姿通道。"""

    def __init__(self, sdf_path: Path, log_dir: Path, gui: bool = False, wheel_geometry=None, partition=None):
        self._sdf_path = sdf_path
        self.partition = partition or f'rescue_gz_{os.getpid()}_{uuid.uuid4().hex[:8]}'
        self._lock = threading.Lock()
        self._pose: tuple[float, float, float] | None = None
        self.sim_time_s = 0.0
        self.blocks = {}
        self.wheel_geometry = wheel_geometry
        self._pose_ready = threading.Event()
        self._closed = False
        self._proc: subprocess.Popen | None = None
        self.node: Node | None = None
        self.commands = {}
        self._log_file = None

        log_dir.mkdir(parents=True, exist_ok=True)
        self._log_path = log_dir / 'gz_sim.log'
        self._log_file = open(self._log_path, 'w', encoding='utf-8')
        try:
            options = NodeOptions()
            options.partition = self.partition
            self.node = Node(options)
            if not self.node.subscribe(Pose_V, POSE_TOPIC, self._on_pose):
                raise RuntimeError(f'无法订阅 {POSE_TOPIC}')
            if wheel_geometry:
                wheel_topics = [f'wheel/{name}' for name in WHEEL_NAMES]
                self.commands = {
                    '/rescue/' + key: self.node.advertise('/rescue/' + key, Double)
                    for key in (*wheel_topics, 'jaw/left', 'jaw/right')
                }
            else:
                self.commands = {CMD_TOPIC: self.node.advertise(CMD_TOPIC, Twist)}

            command = ['gz', 'sim', '-r']
            if not gui:
                command.append('-s')
            command.append(str(sdf_path))
            env = os.environ.copy()
            env['GZ_PARTITION'] = self.partition
            self._log_file.write(f'$ {" ".join(command)}\n')
            self._log_file.write(f'GZ_PARTITION={self.partition}\n')
            self._log_file.flush()
            # 先建好订阅和发布再启动仿真，避免漏掉首帧或插件初始订阅。
            self._proc = subprocess.Popen(
                command,
                env=env,
                stdout=self._log_file,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            self._wait_ready()
        except BaseException:
            self.close()
            raise

    def _on_pose(self, msg: Pose_V) -> None:
        # 回调在 gz-transport 线程执行，只复制数值，不让 msg 或其子消息逃出回调。
        blocks_snapshot = None
        if self.wheel_geometry:
            blocks_snapshot = {
                p.name: (p.position.x, p.position.y, p.position.z)
                for p in msg.pose if p.name.startswith('cargo_')
            }
        for pose in msg.pose:
            if pose.name != MODEL_NAME:
                continue
            x = float(pose.position.x)
            y = float(pose.position.y)
            q = pose.orientation
            qx = float(q.x)
            qy = float(q.y)
            qz = float(q.z)
            qw = float(q.w)
            yaw = math.atan2(
                2.0 * (qw * qz + qx * qy),
                1.0 - 2.0 * (qy * qy + qz * qz),
            )
            with self._lock:
                if blocks_snapshot:
                    self.blocks.update(blocks_snapshot)
                self._pose = (x, y, yaw)
                self.sim_time_s = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            self._pose_ready.set()
            return
        if blocks_snapshot:
            with self._lock:
                self.blocks.update(blocks_snapshot)

    def snapshot_state(self) -> tuple[float, dict]:
        with self._lock:
            return self.sim_time_s, dict(self.blocks)

    def _wait_ready(self) -> None:
        proc = self._proc
        assert proc is not None
        deadline = time.monotonic() + STARTUP_TIMEOUT_S
        while True:
            if proc.poll() is not None:
                raise RuntimeError(
                    f'gz sim 在就绪前退出（退出码 {proc.returncode}）：'
                    f'{self._sdf_path}；partition={self.partition}；'
                    f'日志 {self._log_path}'
                )
            pose_ready = self._pose_ready.is_set()
            pending = [name for name, pub in self.commands.items() if not pub.has_connections()]
            if pose_ready and not pending:
                return
            if time.monotonic() >= deadline:
                missing = []
                if not pose_ready:
                    missing.append(f'未收到 {POSE_TOPIC} 中 name={MODEL_NAME} 的位姿')
                if pending:
                    missing.append(f'{pending} 尚无订阅者')
                raise TimeoutError(
                    f'Gazebo 启动超时（{STARTUP_TIMEOUT_S:.1f}s，'
                    f'partition={self.partition}）：'
                    + '；'.join(missing)
                    + f'；日志 {self._log_path}'
                )
            time.sleep(0.05)

    def step(self, vx: float, vy: float, wz: float, gripper_deg=0.0) -> tuple[float, float, float]:
        """发布车体系速度，返回最新 Gazebo 世界位姿 (x, y, yaw)。"""
        if self._proc is None or self._proc.poll() is not None:
            raise RuntimeError(f'Gazebo 已退出，详见 {self._log_path}')
        # 位移由 Gazebo 计算，本方法只下发本拍速度并回读缓存位姿。
        if self.wheel_geometry:
            radius, wheel = self.wheel_geometry
            for name, theta in zip(WHEEL_NAMES, WHEEL_ANGLES_RAD):
                speed = (-math.sin(theta)*vx + math.cos(theta)*vy + radius*wz) / wheel
                self.commands['/rescue/wheel/' + name].publish(Double(data=speed))
            jaw = Double(data=max(0.0, min(0.05, -gripper_deg * 0.001)))
            for side in ('left', 'right'):
                self.commands['/rescue/jaw/' + side].publish(jaw)
        elif not self.commands[CMD_TOPIC].publish(self._twist(vx, vy, wz)):
            raise RuntimeError(f'发布 {CMD_TOPIC} 失败')
        with self._lock:
            pose = self._pose
        if pose is None:
            raise RuntimeError('尚未收到 Gazebo 位姿')
        return pose

    @staticmethod
    def _twist(vx, vy, wz):
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = vx, vy, wz
        return twist

    def close(self) -> None:
        """清理本次 gz sim 进程；可重复调用。"""
        if self._closed:
            return
        self._closed = True
        self.commands.clear()
        if self._proc is not None:
            _stop_process(self._proc)
            self._proc = None
        if self.node is not None:
            self.node.unsubscribe(POSE_TOPIC)
            self.node = None
        if self._log_file is not None:
            self._log_file.close()
            self._log_file = None
