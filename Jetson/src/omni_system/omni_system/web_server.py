"""omni_system 轻量 HTTP 控制台服务端（支持三自由度遥控与 JPEG 预览流）。"""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import queue
import threading
import time
from typing import Any
from urllib.parse import urlsplit

from omni_system.teleop_state import DriveMode

MAX_POST_BYTES = 65536
CHASSIS_TIMEOUT_S = 0.250
PREVIEW_LEASE_S = 2.0
PREVIEW_MAX_AGE_S = 1.0


def _json_safe(value: Any) -> Any:
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    return value


def _optional_number(data: dict, key: str, default: float) -> float:
    if key not in data:
        return default
    value = data[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f'{key} must be a number')
    num = float(value)
    if not math.isfinite(num):
        raise ValueError(f'{key} must be finite')
    return num


def _required_int(data: dict, key: str, min_val: int, max_val: int) -> int:
    if key not in data:
        raise ValueError(f'{key} is required')
    value = data[key]
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f'{key} must be an integer')
    if value < min_val or value > max_val:
        raise ValueError(f'{key} must be in [{min_val}, {max_val}]')
    return value


class _DaemonThreadingHTTPServer(ThreadingHTTPServer):
    daemon_threads = True


# Web 控制台服务器：管理静态页面、遥测快照、预览图与控制动作队列。
class ConsoleWebServer:
    def __init__(
        self,
        teleop_state,
        web_root: Path,
        host: str = '127.0.0.1',
        port: int = 8092,
        gripper_open_deg: float = 0.0,
        gripper_close_deg: float = -50.0,
        teleop_profile: bool = False,
    ) -> None:
        self.teleop_state = teleop_state
        self._teleop_profile = teleop_profile
        self.web_root = Path(web_root)
        self._preview_lock = threading.Lock()
        self._telemetry_lock = threading.Lock()
        self._chassis_deadline = 0.0
        self._field_deadline = 0.0
        self._manual_session = 0
        self._mode_request = 0
        self._mode_accepted = 0
        self._actions: queue.SimpleQueue[tuple[str, Any]] = queue.SimpleQueue()
        self._latest_jpeg: bytes = b''
        self._preview_requested_at = float('-inf')
        self._preview_received_at = float('-inf')
        self.telemetry: dict = {
            'link_online': False,
            'imu_ready': False,
            'stm32_enabled': False,
            'wheels_valid': False,
            'command_seq': None,
            'battery_v': 0.0,
            'gripper_pos_deg': 0.0,
            'gripper_open_deg': float(gripper_open_deg),
            'gripper_close_deg': float(gripper_close_deg),
            'watchdog_latched': False,
            'motor_fault': False,
            'drive_mode': int(DriveMode.DISABLED),
            'drive_mode_ready': False,
            'manual_enabled': False,
            'pending_mode': None,
            'active_source': 0,
            'vision_task': 'seg',
            'mission_state': 'IDLE',
            'delivered': 0,
            'last_action_error': '',
            'lifecycle': {'all_active': False, 'nodes': [], 'last_event': ''},
            'odom': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
        }
        self._server = _DaemonThreadingHTTPServer((host, port), self._make_handler())
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)

    @property
    def port(self) -> int:
        return int(self._server.server_address[1])

    def preview_requested(self) -> bool:
        with self._preview_lock:
            now = time.monotonic()
            if now - self._preview_requested_at < PREVIEW_LEASE_S:
                return True
            self._latest_jpeg = b''
            return False

    def update_preview_jpeg(self, data: bytes) -> None:
        with self._preview_lock:
            now = time.monotonic()
            if now - self._preview_requested_at < PREVIEW_LEASE_S:
                self._latest_jpeg = data
                self._preview_received_at = now

    def request_preview(self) -> bytes:
        with self._preview_lock:
            now = time.monotonic()
            # 重新打开页面时，等待新的相机帧。
            if now - self._preview_requested_at >= PREVIEW_LEASE_S:
                self._latest_jpeg = b''
            self._preview_requested_at = now
            return self._fresh_preview(now)

    def _fresh_preview(self, now: float) -> bytes:
        # 调用方持有 _preview_lock。
        if now - self._preview_received_at >= PREVIEW_MAX_AGE_S:
            self._latest_jpeg = b''
        return self._latest_jpeg

    _NESTED_DICTS = ('odom', 'lifecycle', 'arena_pose', 'field')

    def _revoke_manual(self, now: float) -> None:
        # 调用方持有遥测锁。重连后也不能再执行上次接管期间排队的夹爪动作。
        self._manual_session += 1
        self.telemetry['manual_enabled'] = False
        self.teleop_state.release(now)

    def _expire_chassis(self, now: float) -> None:
        if self.telemetry['link_online'] and now >= self._chassis_deadline:
            self.telemetry.update(link_online=False, drive_mode_ready=False, imu_ready=False, stm32_enabled=False,
                                  wheels_valid=False, command_seq=None)
            self._revoke_manual(now)

    def _queue_mode(self, mode: int, *, clear_estop: bool = False) -> None:
        # 请求先撤销租约。成功后等待新遥测确认，失败时按当前底盘状态重新判断。
        with self._telemetry_lock:
            self._revoke_manual(time.monotonic())
            self._mode_request += 1
            self.telemetry['pending_mode'] = int(mode)
            if clear_estop:
                self._actions.put(('clear_estop', self._mode_request))
            else:
                self._actions.put(('drive_mode', (mode, self._mode_request)))

    def mode_accepted(self, request_id: int) -> bool:
        with self._telemetry_lock:
            # 迟到的旧应答不能解除新请求的闭锁。
            if request_id != self._mode_request or self.telemetry['pending_mode'] is None:
                return False
            self._mode_accepted = request_id
            return True

    def mode_rejected(self, request_id: int) -> bool:
        with self._telemetry_lock:
            if (request_id != self._mode_request or self.telemetry['pending_mode'] is None
                    or request_id == self._mode_accepted):
                return False
            now = time.monotonic()
            self._expire_chassis(now)
            self.telemetry['pending_mode'] = None
            self._refresh_manual(now)
            return True

    def _refresh_manual(self, now: float) -> None:
        # 调用方持有遥测锁。纯遥控档没有任务节点，自动搬运时必须先确认接管。
        mode = self.telemetry['drive_mode']
        enabled = (
            self.telemetry['link_online'] and self.telemetry['imu_ready']
            and not self.telemetry['motor_fault'] and not self.telemetry['watchdog_latched']
            and self.telemetry['pending_mode'] is None
            and (mode == DriveMode.TELEOP_ONLY or (self._teleop_profile and mode == DriveMode.AUTO)))
        if not enabled and self.telemetry['manual_enabled']:
            self._revoke_manual(now)
        self.telemetry['manual_enabled'] = enabled

    def update_telemetry(self, patch: dict) -> None:
        with self._telemetry_lock:
            now = time.monotonic()
            self._expire_chassis(now)
            if 'link_online' in patch:
                self._chassis_deadline = now + CHASSIS_TIMEOUT_S
            for key, value in patch.items():
                if key == 'field':
                    if value and self.telemetry['vision_task'] != 'field':
                        continue
                    self._field_deadline = now + 0.3
                if key in self._NESTED_DICTS and isinstance(value, dict):
                    self.telemetry[key] = dict(value)
                elif key == 'recent_steps' and isinstance(value, (list, tuple)):
                    self.telemetry[key] = list(value)
                else:
                    self.telemetry[key] = value
            if ('drive_mode' in patch and patch.get('link_online')
                    and self._mode_accepted == self._mode_request
                    and patch['drive_mode'] == self.telemetry['pending_mode']):
                self.telemetry['pending_mode'] = None
            if any(k in patch for k in ('drive_mode', 'link_online', 'imu_ready',
                                         'motor_fault', 'watchdog_latched')):
                self._refresh_manual(now)

    def manual_enabled(self) -> bool:
        with self._telemetry_lock:
            self._expire_chassis(time.monotonic())
            return self.telemetry['manual_enabled']

    def snapshot_telemetry(self) -> dict:
        with self._telemetry_lock:
            now = time.monotonic()
            self._expire_chassis(now)
            snap = dict(self.telemetry)
            for nested in self._NESTED_DICTS:
                if isinstance(snap.get(nested), dict):
                    snap[nested] = dict(snap[nested])
            if isinstance(snap.get('recent_steps'), list):
                snap['recent_steps'] = list(snap['recent_steps'])
            if now >= self._field_deadline:
                snap['field'] = None
        with self._preview_lock:
            snap['has_preview'] = bool(self._fresh_preview(time.monotonic()))
        return snap

    def poll_actions(self) -> list[tuple[str, Any]]:
        items: list[tuple[str, Any]] = []
        while True:
            try:
                item = self._actions.get_nowait()
            except queue.Empty:
                return items
            # 请求入队后，底盘可能已切回自动或急停。
            if item[0] == 'gripper':
                session, command = item[1]
                with self._telemetry_lock:
                    self._expire_chassis(time.monotonic())
                    if not self.telemetry['manual_enabled'] or session != self._manual_session:
                        continue
                item = ('gripper', command)
            items.append(item)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._server.shutdown()
        self._server.server_close()
        self._thread.join(timeout=2.0)

    def _make_handler(self):
        parent = self

        class Handler(BaseHTTPRequestHandler):
            timeout = 5.0

            def log_message(self, format, *args):  # noqa: A002
                return

            def _send_json(self, code: int, payload: dict) -> None:
                body = json.dumps(_json_safe(payload), allow_nan=False).encode('utf-8')
                self.send_response(code)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _read_json(self) -> dict:
                raw_len = self.headers.get('Content-Length', '0')
                n = int(raw_len)
                if n < 0 or n > MAX_POST_BYTES:
                    raise ValueError(f'Content-Length must be in [0, {MAX_POST_BYTES}]')
                raw = self.rfile.read(n) if n > 0 else b'{}'
                parsed = json.loads(raw.decode('utf-8'))
                if not isinstance(parsed, dict):
                    raise TypeError('JSON body must be an object')
                return parsed

            def _request_path(self) -> str:
                return urlsplit(self.path).path

            def do_GET(self) -> None:
                path = self._request_path()
                if path == '/' or path == '/index.html':
                    html = (parent.web_root / 'index.html').read_bytes()
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(html)))
                    self.end_headers()
                    self.wfile.write(html)
                elif path == '/api/status':
                    self._send_json(200, parent.snapshot_telemetry())
                elif path == '/api/preview.jpg':
                    jpg = parent.request_preview()
                    if not jpg:
                        self.send_response(204)
                        self.send_header('Cache-Control', 'no-store')
                        self.end_headers()
                        return
                    self.send_response(200)
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Content-Length', str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)
                else:
                    self._send_json(404, {'error': 'not found'})

            def do_POST(self) -> None:
                path = self._request_path()
                try:
                    data = self._read_json()
                except Exception as exc:
                    self._send_json(400, {'error': str(exc)})
                    return

                now = time.monotonic()
                try:
                    if path == '/api/teleop':
                        vx = _optional_number(data, 'vx', 0.0)
                        vy = _optional_number(data, 'vy', 0.0)
                        wz = _optional_number(data, 'wz', 0.0)
                        with parent._telemetry_lock:
                            parent._expire_chassis(time.monotonic())
                            if not parent.telemetry['manual_enabled']:
                                raise PermissionError('请确认底盘在线、IMU 就绪、无故障并完成手动接管')
                            cmd = parent.teleop_state.set_command(vx, vy, wz, now)
                        self._send_json(200, {'ok': True, 'vx': cmd.vx, 'vy': cmd.vy, 'wz': cmd.wz})
                    elif path == '/api/release':
                        parent.teleop_state.release(now)
                        self._send_json(200, {'ok': True})
                    elif path == '/api/drive_mode':
                        mode = _required_int(data, 'mode', 0, 3)
                        parent._queue_mode(mode)
                        self._send_json(200, {'ok': True})
                    elif path == '/api/clear_estop':
                        parent._queue_mode(DriveMode.DISABLED, clear_estop=True)
                        self._send_json(200, {'ok': True})
                    elif path == '/api/gripper':
                        action = _required_int(data, 'action', 0, 3)
                        target_deg = _optional_number(data, 'target_deg', 0.0)
                        with parent._telemetry_lock:
                            parent._expire_chassis(time.monotonic())
                            if not parent.telemetry['manual_enabled']:
                                raise PermissionError('请确认底盘在线、IMU 就绪、无故障并完成手动接管')
                            parent._actions.put(('gripper', (parent._manual_session, (action, target_deg))))
                        self._send_json(200, {'ok': True})
                    elif path == '/api/clear_watchdog':
                        parent._actions.put(('clear_watchdog', None))
                        self._send_json(200, {'ok': True})
                    elif path == '/api/mission':
                        cmd = _required_int(data, 'command', 1, 4)
                        parent._actions.put(('mission', cmd))
                        self._send_json(200, {'ok': True})
                    elif path == '/api/lifecycle':
                        cmd = _required_int(data, 'command', 1, 3)
                        raw_target = data.get('target_node')
                        target = '' if raw_target is None else str(raw_target).strip()
                        parent._actions.put(('lifecycle', (cmd, target)))
                        self._send_json(200, {'ok': True})
                    else:
                        self._send_json(404, {'error': 'not found'})
                except PermissionError as exc:
                    self._send_json(409, {'error': str(exc)})
                except (TypeError, ValueError, OverflowError) as exc:
                    self._send_json(400, {'error': str(exc)})

        return Handler
