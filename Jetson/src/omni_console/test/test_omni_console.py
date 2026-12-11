import json
import math
import sys
import urllib.error
import urllib.request
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from omni_console.teleop_state import TeleopState
from omni_console.web_server import ConsoleWebServer


def test_3dof_non_spam_lease() -> None:
    st = TeleopState(max_linear=0.5, max_wz=2.0, lease_s=0.3, stop_burst_s=0.2)
    assert st.sample_to_publish(1.0) is None

    cmd = st.set_command(0.6, 0.8, -5.0, 1.0)
    assert math.isclose(math.hypot(cmd.vx, cmd.vy), 0.5, rel_tol=1e-6)
    assert math.isclose(cmd.vx, 0.3, rel_tol=1e-6)
    assert math.isclose(cmd.vy, 0.4, rel_tol=1e-6)
    assert cmd.wz == -2.0

    # Lease expires -> stop burst then silence
    stop = st.sample_to_publish(1.35)
    assert stop is not None and stop.vx == 0.0 and stop.vy == 0.0 and stop.wz == 0.0
    assert st.sample_to_publish(1.60) is None


# 空代理表，避免系统 HTTP_PROXY 把 127.0.0.1 请求送出去。
_LOCAL = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def _get(url: str) -> tuple[int, bytes]:
    with _LOCAL.open(url) as response:
        return response.status, response.read()


def test_web_routes_and_rejected_types() -> None:
    web_root = Path(__file__).resolve().parents[1] / 'web'
    jpeg = b'\xff\xd8\xff\xd9test-jpeg'
    server = ConsoleWebServer(TeleopState(), web_root=web_root, host='127.0.0.1', port=0)
    server.start()
    try:
        base = f'http://127.0.0.1:{server.port}'
        status, page = _get(base + '/')
        assert status == 200
        assert b'GC Rescue' in page

        status, body = _get(base + '/api/status')
        assert status == 200
        payload = json.loads(body.decode('utf-8'))
        assert 'link_online' in payload

        server.update_preview_jpeg(jpeg)
        status, preview = _get(base + '/api/preview.jpg?t=1700000000')
        assert status == 200
        assert preview == jpeg

        request = urllib.request.Request(
            base + '/api/teleop',
            data=b'{"vx": "fast", "vy": 0, "wz": 0}',
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        try:
            _LOCAL.open(request)
            raise AssertionError('string vx must be rejected')
        except urllib.error.HTTPError as exc:
            assert exc.code == 400
    finally:
        server.stop()


if __name__ == '__main__':
    test_3dof_non_spam_lease()
    test_web_routes_and_rejected_types()
    print('test_omni_console PASSED')
