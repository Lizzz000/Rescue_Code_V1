"""Lightweight HTTP console server with 3-DOF teleop & MJPEG preview for omni_console."""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time
from typing import Callable


class ConsoleWebServer:
    def __init__(
        self,
        teleop_state,
        web_root: Path,
        host: str = '127.0.0.1',
        port: int = 8092,
        on_drive_mode: Callable[[int], None] | None = None,
        on_gripper: Callable[[int, float], None] | None = None,
        on_clear_watchdog: Callable[[], None] | None = None,
        on_mission_control: Callable[[int], None] | None = None,
    ) -> None:
        self.teleop_state = teleop_state
        self.web_root = Path(web_root)
        self.on_drive_mode = on_drive_mode
        self.on_gripper = on_gripper
        self.on_clear_watchdog = on_clear_watchdog
        self.on_mission_control = on_mission_control
        self._preview_lock = threading.Lock()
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
                return json.loads(raw.decode('utf-8'))

            def do_GET(self) -> None:
                if self.path == '/' or self.path == '/index.html':
                    html = (parent.web_root / 'index.html').read_bytes()
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(html)))
                    self.end_headers()
                    self.wfile.write(html)
                elif self.path == '/api/status':
                    self._send_json(200, parent.telemetry)
                elif self.path == '/api/preview.jpg':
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
                try:
                    data = self._read_json()
                except Exception as exc:
                    self._send_json(400, {'error': str(exc)})
                    return

                now = time.monotonic()
                if self.path == '/api/teleop':
                    cmd = parent.teleop_state.set_command(
                        float(data.get('vx', 0.0)),
                        float(data.get('vy', 0.0)),
                        float(data.get('wz', 0.0)),
                        now,
                    )
                    self._send_json(200, {'ok': True, 'vx': cmd.vx, 'vy': cmd.vy, 'wz': cmd.wz})
                elif self.path == '/api/release':
                    parent.teleop_state.release(now)
                    self._send_json(200, {'ok': True})
                elif self.path == '/api/drive_mode':
                    if parent.on_drive_mode:
                        parent.on_drive_mode(int(data.get('mode', 2)))
                    self._send_json(200, {'ok': True})
                elif self.path == '/api/gripper':
                    if parent.on_gripper:
                        parent.on_gripper(int(data.get('action', 1)), float(data.get('target_deg', 0.0)))
                    self._send_json(200, {'ok': True})
                elif self.path == '/api/clear_watchdog':
                    if parent.on_clear_watchdog:
                        parent.on_clear_watchdog()
                    self._send_json(200, {'ok': True})
                elif self.path == '/api/mission':
                    if parent.on_mission_control:
                        parent.on_mission_control(int(data.get('command', 1)))
                    self._send_json(200, {'ok': True})
                else:
                    self._send_json(404, {'error': 'not found'})

        return Handler
