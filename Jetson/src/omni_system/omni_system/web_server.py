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

MAX_POST_BYTES = 65536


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


def _optional_int(data: dict, key: str, default: int, min_val: int, max_val: int) -> int:
    if key not in data:
        return default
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
    ) -> None:
        self.teleop_state = teleop_state
        self.web_root = Path(web_root)
        self._preview_lock = threading.Lock()
        self._telemetry_lock = threading.Lock()
        self._actions: queue.SimpleQueue[tuple[str, Any]] = queue.SimpleQueue()
        self._latest_jpeg: bytes = b''
        self.telemetry: dict = {
            'link_online': False,
            'battery_v': 0.0,
            'gripper_pos_deg': 0.0,
            'gripper_open_deg': float(gripper_open_deg),
            'gripper_close_deg': float(gripper_close_deg),
            'watchdog_latched': False,
            'motor_fault': False,
            'drive_mode': 2,
            'active_source': 0,
            'vision_task': 'seg',
            'mission_state': 'IDLE',
            'delivered': 0,
            'has_preview': False,
            'last_action_error': '',
            'lifecycle': {'all_active': False, 'nodes': [], 'last_event': ''},
            'odom': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
        }
        self._server = _DaemonThreadingHTTPServer((host, port), self._make_handler())
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)

    @property
    def port(self) -> int:
        return int(self._server.server_address[1])

    def update_preview_jpeg(self, data: bytes) -> None:
        with self._preview_lock:
            self._latest_jpeg = data
        if data:
            self.update_telemetry({'has_preview': True})

    _NESTED_DICTS = ('odom', 'lifecycle', 'arena_pose', 'field')

    def update_telemetry(self, patch: dict) -> None:
        with self._telemetry_lock:
            for key, value in patch.items():
                if key in self._NESTED_DICTS and isinstance(value, dict):
                    self.telemetry[key] = dict(value)
                elif key == 'recent_steps' and isinstance(value, (list, tuple)):
                    self.telemetry[key] = list(value)
                else:
                    self.telemetry[key] = value

    def snapshot_telemetry(self) -> dict:
        with self._telemetry_lock:
            snap = dict(self.telemetry)
            for nested in self._NESTED_DICTS:
                if isinstance(snap.get(nested), dict):
                    snap[nested] = dict(snap[nested])
            if isinstance(snap.get('recent_steps'), list):
                snap['recent_steps'] = list(snap['recent_steps'])
            return snap

    def poll_actions(self) -> list[tuple[str, Any]]:
        items: list[tuple[str, Any]] = []
        while True:
            try:
                items.append(self._actions.get_nowait())
            except queue.Empty:
                return items

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._server.shutdown()
        self._server.server_close()

    def _make_handler(self):
        parent = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):  # noqa: A002
                return

            def _send_json(self, code: int, payload: dict) -> None:
                body = json.dumps(payload).encode('utf-8')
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
                    with parent._preview_lock:
                        jpg = parent._latest_jpeg
                    if not jpg:
                        self.send_response(204)
                        self.end_headers()
                        return
                    self.send_response(200)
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
                        cmd = parent.teleop_state.set_command(
                            _optional_number(data, 'vx', 0.0),
                            _optional_number(data, 'vy', 0.0),
                            _optional_number(data, 'wz', 0.0),
                            now,
                        )
                        self._send_json(200, {'ok': True, 'vx': cmd.vx, 'vy': cmd.vy, 'wz': cmd.wz})
                    elif path == '/api/release':
                        parent.teleop_state.release(now)
                        self._send_json(200, {'ok': True})
                    elif path == '/api/drive_mode':
                        mode = _optional_int(data, 'mode', 2, 0, 3)
                        parent._actions.put(('drive_mode', mode))
                        self._send_json(200, {'ok': True})
                    elif path == '/api/gripper':
                        action = _optional_int(data, 'action', 1, 0, 3)
                        target_deg = _optional_number(data, 'target_deg', 0.0)
                        parent._actions.put(('gripper', (action, target_deg)))
                        self._send_json(200, {'ok': True})
                    elif path == '/api/clear_watchdog':
                        parent._actions.put(('clear_watchdog', None))
                        self._send_json(200, {'ok': True})
                    elif path == '/api/mission':
                        cmd = _optional_int(data, 'command', 1, 1, 4)
                        parent._actions.put(('mission', cmd))
                        self._send_json(200, {'ok': True})
                    elif path == '/api/lifecycle':
                        cmd = _optional_int(data, 'command', 1, 1, 3)
                        target = str(data.get('target_node', '')).strip()
                        parent._actions.put(('lifecycle', (cmd, target)))
                        self._send_json(200, {'ok': True})
                    else:
                        self._send_json(404, {'error': 'not found'})
                except (TypeError, ValueError) as exc:
                    self._send_json(400, {'error': str(exc)})

        return Handler
