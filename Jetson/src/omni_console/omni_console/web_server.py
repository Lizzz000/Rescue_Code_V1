"""Lightweight HTTP console server with 3-DOF teleop & MJPEG preview for omni_console."""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import queue
import threading
import time
from typing import Any
from urllib.parse import urlsplit


def _optional_number(data: dict, key: str, default: float) -> float:
    if key not in data:
        return default
    value = data[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f'{key} must be a number')
    return float(value)


def _optional_int(data: dict, key: str, default: int) -> int:
    if key not in data:
        return default
    value = data[key]
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f'{key} must be an integer')
    return value


class ConsoleWebServer:
    def __init__(
        self,
        teleop_state,
        web_root: Path,
        host: str = '127.0.0.1',
        port: int = 8092,
        on_drive_mode=None,
        on_gripper=None,
        on_clear_watchdog=None,
        on_mission_control=None,
    ) -> None:
        self.teleop_state = teleop_state
        self.web_root = Path(web_root)
        # 旧调用点仍可传入回调。HTTP 线程只入队，由 ROS 主线程 poll_actions 后再执行。
        self.on_drive_mode = on_drive_mode
        self.on_gripper = on_gripper
        self.on_clear_watchdog = on_clear_watchdog
        self.on_mission_control = on_mission_control
        self._preview_lock = threading.Lock()
        self._telemetry_lock = threading.Lock()
        self._actions: queue.SimpleQueue[tuple[str, Any]] = queue.SimpleQueue()
        self._latest_jpeg: bytes = b''
        self.telemetry: dict = {
            'link_online': False,
            'battery_v': 0.0,
            'gripper_pos_deg': 0.0,
            'watchdog_latched': False,
            'motor_fault': False,
            'drive_mode': 2,
            'active_source': 0,
            'vision_task': 'seg',
            'mission_state': 'IDLE',
            'delivered': 0,
            'odom': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
        }
        self._server = ThreadingHTTPServer((host, port), self._make_handler())
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)

    @property
    def port(self) -> int:
        return int(self._server.server_address[1])

    def update_preview_jpeg(self, data: bytes) -> None:
        with self._preview_lock:
            self._latest_jpeg = data

    def update_telemetry(self, patch: dict) -> None:
        with self._telemetry_lock:
            for key, value in patch.items():
                if key == 'odom' and isinstance(value, dict):
                    self.telemetry['odom'] = dict(value)
                else:
                    self.telemetry[key] = value

    def snapshot_telemetry(self) -> dict:
        with self._telemetry_lock:
            snap = dict(self.telemetry)
            odom = snap.get('odom')
            if isinstance(odom, dict):
                snap['odom'] = dict(odom)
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
                n = int(self.headers.get('Content-Length', '0'))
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
                        parent._actions.put(('drive_mode', _optional_int(data, 'mode', 2)))
                        self._send_json(200, {'ok': True})
                    elif path == '/api/gripper':
                        parent._actions.put((
                            'gripper',
                            (
                                _optional_int(data, 'action', 1),
                                _optional_number(data, 'target_deg', 0.0),
                            ),
                        ))
                        self._send_json(200, {'ok': True})
                    elif path == '/api/clear_watchdog':
                        parent._actions.put(('clear_watchdog', None))
                        self._send_json(200, {'ok': True})
                    elif path == '/api/mission':
                        parent._actions.put(('mission', _optional_int(data, 'command', 1)))
                        self._send_json(200, {'ok': True})
                    else:
                        self._send_json(404, {'error': 'not found'})
                except (TypeError, ValueError) as exc:
                    self._send_json(400, {'error': str(exc)})

        return Handler
