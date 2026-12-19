import json
import math
import sys
import threading
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from omni_system.lifecycle_manager import (
    LifecycleCoordinator,
    LifecycleManagerNode,
    STATE_ACTIVE,
    STATE_INACTIVE,
    STATE_UNCONFIGURED,
    TRANSITION_ACTIVATE,
    TRANSITION_CLEANUP,
    TRANSITION_CONFIGURE,
    TRANSITION_DEACTIVATE,
)
from omni_system.teleop_state import TeleopState
from omni_system.web_server import ConsoleWebServer


def _post_json(url: str, payload: dict) -> tuple[int, dict]:
    body = json.dumps(payload).encode('utf-8')
    req = Request(url, data=body, headers={'Content-Type': 'application/json'}, method='POST')
    try:
        with urlopen(req, timeout=2.0) as resp:
            return resp.status, json.loads(resp.read().decode('utf-8'))
    except HTTPError as exc:
        return exc.code, json.loads(exc.read().decode('utf-8'))


def test_teleop_state_lease_and_clamp() -> None:
    teleop = TeleopState(max_linear=0.80, max_wz=3.50, lease_s=0.30, stop_burst_s=0.20)
    cmd = teleop.set_command(1.2, 1.2, 5.0, 10.0)
    assert math.isclose(math.hypot(cmd.vx, cmd.vy), 0.80, rel_tol=1e-6)
    assert math.isclose(cmd.wz, 3.50, rel_tol=1e-6)
    assert teleop.sample_to_publish(10.1) == cmd
    expired = teleop.sample_to_publish(10.4)
    assert expired is not None and (expired.vx, expired.vy, expired.wz) == (0.0, 0.0, 0.0)
    assert teleop.sample_to_publish(10.5) is not None
    assert teleop.sample_to_publish(10.7) is None


def test_web_server_validation_and_actions() -> None:
    teleop = TeleopState()
    srv = ConsoleWebServer(teleop, ROOT / 'web', port=0, gripper_open_deg=5.0, gripper_close_deg=-45.0)
    srv.start()
    try:
        base = f'http://127.0.0.1:{srv.port}'
        with urlopen(f'{base}/api/status', timeout=2.0) as resp:
            status = json.loads(resp.read().decode('utf-8'))
            assert status['gripper_open_deg'] == 5.0
            assert status['gripper_close_deg'] == -45.0

        with urlopen(f'{base}/api/preview.jpg', timeout=2.0) as resp:
            assert resp.status == 204
        srv.update_preview_jpeg(b'\xff\xd8\xff\xd9')
        with urlopen(f'{base}/api/preview.jpg', timeout=2.0) as resp:
            assert resp.status == 200
            assert resp.read() == b'\xff\xd8\xff\xd9'

        code, body = _post_json(f'{base}/api/drive_mode', {'mode': 2})
        assert code == 200 and body['ok'] is True
        code, body = _post_json(f'{base}/api/lifecycle', {'command': 1, 'target_node': 'mission_node'})
        assert code == 200 and body['ok'] is True
        actions = srv.poll_actions()
        assert ('drive_mode', 2) in actions
        assert ('lifecycle', (1, 'mission_node')) in actions

        # Out-of-range integers & non-finite floats must be rejected with HTTP 400
        for endpoint, bad_payload in (
            ('/api/drive_mode', {'mode': -1}),
            ('/api/drive_mode', {'mode': 999}),
            ('/api/gripper', {'action': 9}),
            ('/api/mission', {'command': 0}),
            ('/api/lifecycle', {'command': 7}),
        ):
            code, _ = _post_json(f'{base}{endpoint}', bad_payload)
            assert code == 400, f'Expected 400 for {endpoint} {bad_payload}, got {code}'

        # NaN raw JSON rejection
        req = Request(
            f'{base}/api/gripper',
            data=b'{"action": 1, "target_deg": NaN}',
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        try:
            urlopen(req, timeout=2.0)
            raise AssertionError('NaN target_deg must return 400')
        except HTTPError as exc:
            assert exc.code == 400
    finally:
        srv.stop()


def test_lifecycle_coordinator() -> None:
    nodes = ['chassis_node', 'detect_node', 'target_tracker_node', 'mission_node']
    coord = LifecycleCoordinator(nodes)
    log: list[tuple[str, int]] = []

    def ok_trans(name: str, trans: int) -> bool:
        log.append((name, trans))
        return True

    ok, _ = coord.bring_up(ok_trans)
    assert ok and coord.all_active()
    assert log == [
        ('chassis_node', TRANSITION_CONFIGURE),
        ('chassis_node', TRANSITION_ACTIVATE),
        ('detect_node', TRANSITION_CONFIGURE),
        ('detect_node', TRANSITION_ACTIVATE),
        ('target_tracker_node', TRANSITION_CONFIGURE),
        ('target_tracker_node', TRANSITION_ACTIVATE),
        ('mission_node', TRANSITION_CONFIGURE),
        ('mission_node', TRANSITION_ACTIVATE),
    ]

    log.clear()
    ok, _ = coord.bring_down(ok_trans, cleanup=True)
    assert ok and not coord.all_active()
    assert all(s == STATE_UNCONFIGURED for s in coord.states.values())
    assert log[0] == ('mission_node', TRANSITION_DEACTIVATE)
    assert log[1] == ('mission_node', TRANSITION_CLEANUP)
    assert log[-2] == ('chassis_node', TRANSITION_DEACTIVATE)
    assert log[-1] == ('chassis_node', TRANSITION_CLEANUP)

    # Partial failure stops bring_up cleanly
    def fail_detect(name: str, trans: int) -> bool:
        return not (name == 'detect_node' and trans == TRANSITION_ACTIVATE)

    ok, msg = coord.bring_up(fail_detect)
    assert not ok and 'detect_node' in msg
    assert coord.states['chassis_node'] == STATE_ACTIVE
    assert coord.states['detect_node'] == STATE_INACTIVE
    assert coord.states['mission_node'] == STATE_UNCONFIGURED


    # Non-blocking poll tick must return immediately when lifecycle lock is held
    fake_node = object.__new__(LifecycleManagerNode)
    fake_node._lock = threading.Lock()
    published = []
    fake_node._publish_summary = lambda: published.append(True)
    with fake_node._lock:
        fake_node._on_poll_tick()
    assert not published
    fake_node._on_poll_tick()
    assert published == [True]


if __name__ == '__main__':
    test_teleop_state_lease_and_clamp()
    test_web_server_validation_and_actions()
    test_lifecycle_coordinator()
    print('test_console_and_lifecycle PASSED')
