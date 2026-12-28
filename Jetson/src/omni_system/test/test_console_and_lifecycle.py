import json
import math
import sys
import threading
import time
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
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
from omni_system.console_node import OmniConsoleNode
from omni_system.teleop_state import DriveMode, TeleopState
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


def test_drive_mode_lease_release() -> None:
    node = object.__new__(OmniConsoleNode)
    node.teleop = TeleopState(lease_s=0.08)
    node.web = SimpleNamespace(update_telemetry=lambda _: None)
    errors = []
    node._report_action_error = errors.append
    pending = []
    future = SimpleNamespace(add_done_callback=pending.append)
    node.mode_client = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda _: future)
    with patch('omni_system.console_node.SetDriveMode', SimpleNamespace(Request=SimpleNamespace)):
        for mode, accepted in ((DriveMode.AUTO, False), (DriveMode.TELEOP_ONLY, True),
                               (DriveMode.AUTO, True), (DriveMode.DISABLED, True)):
            now = time.monotonic()
            cmd = node.teleop.set_command(0.4, 0, 0, now)
            node._call_drive_mode(mode)
            assert node.teleop.sample_to_publish(now) == cmd
            pending.pop()(SimpleNamespace(result=lambda: SimpleNamespace(accepted=accepted)))
            released = accepted and mode != DriveMode.TELEOP_ONLY
            assert node.teleop.sample_to_publish(now).vx == (0.0 if released else cmd.vx)
    assert len(errors) == 1
    node.teleop.set_command(0.4, 0, 0, 1.0)
    assert node.teleop.sample_to_publish(1.09).vx == 0


def test_failed_mode_requests_restore_only_fresh_manual_control() -> None:
    node = object.__new__(OmniConsoleNode)
    node.teleop = TeleopState()
    node._preview_qos = None
    node.cmd_pub = Mock()
    node.get_logger = Mock()
    client = node.mode_client = node.clear_estop_client = Mock()
    with patch('omni_system.web_server._DaemonThreadingHTTPServer'):
        web = node.web = ConsoleWebServer(node.teleop, ROOT / 'web')

    def submit(clear: bool, failure: str = ''):
        client.service_is_ready.return_value = failure != 'unavailable'
        client.call_async.side_effect = RuntimeError('send failed') if failure == 'send' else None
        future = client.call_async.return_value = Future()
        web._queue_mode(DriveMode.DISABLED if clear else DriveMode.AUTO, clear_estop=clear)
        assert not web.manual_enabled()
        node._on_tick()
        return future

    service = SimpleNamespace(Request=SimpleNamespace)
    with patch('time.monotonic', return_value=10.0), patch.multiple(
            'omni_system.console_node', SetDriveMode=service, Trigger=service, Twist=Mock()):
        web.update_telemetry({'link_online': True, 'imu_ready': True, 'drive_mode': DriveMode.TELEOP_ONLY})
        for clear in (True, False):
            for failure in ('unavailable', 'send', 'failed', 'empty', 'rejected'):
                assert web.manual_enabled()
                node.teleop.set_command(0.3, 0.1, 0.2, 10.0)
                web.update_telemetry({'last_action_error': ''})
                future = submit(clear, failure)
                if failure == 'failed':
                    future.set_exception(RuntimeError('response failed'))
                elif failure == 'empty':
                    future.set_result(None)
                elif failure == 'rejected':
                    future.set_result(SimpleNamespace(success=False) if clear else SimpleNamespace(accepted=False))
                status = web.snapshot_telemetry()
                assert failure in status['last_action_error']
                assert status['pending_mode'] is None and status['manual_enabled']
                stopped = node.teleop.sample_to_publish(10.0)
                assert (stopped.vx, stopped.vy, stopped.wz) == (0.0, 0.0, 0.0)
                assert node.teleop.sample_to_publish(10.21) is None

        old_mode = submit(False)
        old_clear = submit(True)
        latest = submit(False)
        old_clear.set_result(SimpleNamespace(success=False))
        assert web.snapshot_telemetry()['pending_mode'] == DriveMode.AUTO
        assert not web.manual_enabled()
        latest.set_result(SimpleNamespace(accepted=False, message='latest'))
        assert web.manual_enabled()
        fresh = node.teleop.set_command(0.2, 0, 0, 10.0)
        old_mode.set_result(SimpleNamespace(accepted=True))
        assert node.teleop.sample_to_publish(10.0) == fresh
        assert 'latest' in web.snapshot_telemetry()['last_action_error']


def test_rejected_mode_respects_chassis_gates() -> None:
    with patch('omni_system.web_server._DaemonThreadingHTTPServer'):
        web = ConsoleWebServer(TeleopState(), ROOT / 'web')
    healthy = {'link_online': True, 'imu_ready': True, 'drive_mode': DriveMode.TELEOP_ONLY,
               'motor_fault': False, 'watchdog_latched': False}
    with patch('time.monotonic', return_value=10.0) as clock:
        for blocked in ({'drive_mode': DriveMode.ESTOP}, {'drive_mode': DriveMode.AUTO},
                        {'drive_mode': DriveMode.DISABLED}, {'link_online': False},
                        {'imu_ready': False}, {'motor_fault': True}, {'watchdog_latched': True}, {}):
            web.update_telemetry(healthy)
            assert web.manual_enabled()
            web._queue_mode(DriveMode.DISABLED, clear_estop=True)
            _, request = web.poll_actions()[0]
            if blocked:
                web.update_telemetry(blocked)
            else:
                clock.return_value += 0.250  # 回包到达时遥测刚好过期
            web.mode_rejected(request)
            status = web.snapshot_telemetry()
            assert status['pending_mode'] is None and not status['manual_enabled']
            if not blocked:
                assert not status['link_online']


def test_web_server_validation_and_actions() -> None:
    teleop = TeleopState(lease_s=10.0, stop_burst_s=10.0)
    srv = ConsoleWebServer(teleop, ROOT / 'web', port=0, gripper_open_deg=5.0, gripper_close_deg=-45.0)
    srv.start()
    try:
        base = f'http://127.0.0.1:{srv.port}'
        srv.update_telemetry({'battery_v': float('nan'), 'odom': {'x': float('inf')},
                              'steps': [1, {'y': -float('inf')}]})
        with urlopen(f'{base}/api/status', timeout=2.0) as resp:
            status = json.loads(resp.read().decode('utf-8'))
            assert status['battery_v'] is None and status['odom']['x'] is None
            assert status['steps'] == [1, {'y': None}]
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
        assert ('drive_mode', (2, 1)) in actions
        srv.mode_accepted(1)
        srv.update_telemetry({'link_online': True, 'imu_ready': True, 'drive_mode': DriveMode.AUTO})
        assert ('lifecycle', (1, 'mission_node')) in actions
        code, _ = _post_json(f'{base}/api/lifecycle', {'command': 1, 'target_node': None})
        assert code == 200 and srv.poll_actions() == [('lifecycle', (1, ''))]

        # Out-of-range integers & non-finite floats must be rejected with HTTP 400
        for endpoint, bad_payload in (
            ('/api/drive_mode', {}),
            ('/api/mission', {}),
            ('/api/gripper', {}),
            ('/api/lifecycle', {}),
            ('/api/drive_mode', {'mode': -1}),
            ('/api/drive_mode', {'mode': 999}),
            ('/api/gripper', {'action': 9}),
            ('/api/teleop', {'vx': 10**400}),
            ('/api/mission', {'command': 0}),
            ('/api/lifecycle', {'command': 7}),
        ):
            code, _ = _post_json(f'{base}{endpoint}', bad_payload)
            assert code == 400, f'Expected 400 for {endpoint} {bad_payload}, got {code}'
        assert srv.poll_actions() == []

        # 急停及解除请求都立即清除已有遥控租约，并排入不同的 ROS 动作。
        for endpoint, payload, action, target, request in (
            ('/api/drive_mode', {'mode': 2}, ('drive_mode', (2, 2)), 2, 2),
            ('/api/drive_mode', {'mode': 3}, ('drive_mode', (3, 3)), 3, 3),
            ('/api/clear_estop', {}, ('clear_estop', 4), 0, 4),
        ):
            srv.update_telemetry({'link_online': True, 'drive_mode': int(DriveMode.TELEOP_ONLY)})
            assert srv.manual_enabled()
            teleop.set_command(0.4, 0.0, 0.0, time.monotonic())
            assert teleop.sample_to_publish(time.monotonic()).vx == 0.4
            code, body = _post_json(f'{base}{endpoint}', payload)
            assert code == 200 and body['ok'] is True
            assert srv.poll_actions() == [action]
            assert not srv.manual_enabled()
            stopped = teleop.sample_to_publish(time.monotonic())
            assert stopped is not None and (stopped.vx, stopped.vy, stopped.wz) == (0.0, 0.0, 0.0)
            srv.mode_accepted(request)
            srv.update_telemetry({'link_online': True, 'drive_mode': target})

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


def test_manual_control_requires_takeover() -> None:
    for teleop_profile in (False, True):
        teleop = TeleopState()
        srv = ConsoleWebServer(teleop, ROOT / 'web', port=0, teleop_profile=teleop_profile)
        srv.start()
        try:
            base = f'http://127.0.0.1:{srv.port}/api'
            assert _post_json(f'{base}/teleop', {'vx': 0.4})[0] == 409
            srv.update_telemetry({'link_online': True, 'imu_ready': True, 'drive_mode': DriveMode.AUTO})
            expected = 200 if teleop_profile else 409
            assert _post_json(f'{base}/teleop', {'vx': 0.4})[0] == expected
            assert _post_json(f'{base}/gripper', {'action': 1})[0] == expected
            if teleop_profile:
                assert srv.poll_actions() == [('gripper', (1, 0.0))]
            else:
                assert teleop.sample_to_publish(time.monotonic()) is None
                assert not srv.poll_actions()

            srv.update_telemetry({'drive_mode': DriveMode.TELEOP_ONLY})
            assert srv.snapshot_telemetry()['manual_enabled']
            assert _post_json(f'{base}/teleop', {'vx': 0.4})[0] == 200
            assert teleop.sample_to_publish(time.monotonic()).vx == 0.4
            assert _post_json(f'{base}/gripper', {'action': 2})[0] == 200
            srv.update_telemetry({'drive_mode': DriveMode.DISABLED})
            assert not srv.poll_actions(), 'delayed gripper action survived takeover loss'
            assert teleop.sample_to_publish(time.monotonic()).vx == 0.0
            assert _post_json(f'{base}/teleop', {'vx': 0.4})[0] == 409
            assert _post_json(f'{base}/release', {})[0] == 200
            assert _post_json(f'{base}/mission', {'command': 2})[0] == 200
            assert _post_json(f'{base}/drive_mode', {'mode': 3})[0] == 200
            assert srv.poll_actions() == [('mission', 2), ('drive_mode', (3, 1))]
        finally:
            srv.stop()


def test_chassis_silence_revokes_manual_control() -> None:
    teleop = TeleopState(lease_s=1.0)
    srv = ConsoleWebServer(teleop, ROOT / 'web', port=0)
    srv.start()
    try:
        base = f'http://127.0.0.1:{srv.port}/api'
        online = {'link_online': True, 'imu_ready': True, 'drive_mode': DriveMode.TELEOP_ONLY}
        with patch('omni_system.web_server.time') as clock:
            clock.monotonic.return_value = 10.0
            srv.update_telemetry(online)
            assert _post_json(f'{base}/teleop', {'vx': 0.4})[0] == 200
            assert _post_json(f'{base}/gripper', {'action': 1})[0] == 200
            clock.monotonic.return_value = 10.24
            srv.update_telemetry({'mission_state': 'IDLE'})
            assert srv.manual_enabled()
            clock.monotonic.return_value = 10.25
            assert _post_json(f'{base}/teleop', {'vx': 0.4})[0] == 409
            assert _post_json(f'{base}/gripper', {'action': 2})[0] == 409
            assert not srv.snapshot_telemetry()['link_online']
            assert teleop.sample_to_publish(10.25).vx == 0.0
            srv.update_telemetry(online)
            assert srv.manual_enabled() and not srv.poll_actions()
            assert _post_json(f'{base}/teleop', {'vx': 0.2})[0] == 200
            clock.monotonic.return_value = 10.60
            # 遥测线程先恢复，期间没有 HTTP 轮询，也必须丢弃旧租约。
            srv.update_telemetry(online)
            assert teleop.sample_to_publish(10.60).vx == 0.0
            srv.update_telemetry({'vision_task': 'field', 'field': {'committed': True}})
            assert srv.snapshot_telemetry()['field']['committed']
            clock.monotonic.return_value = 10.91
            assert srv.snapshot_telemetry()['field'] is None
            srv.update_telemetry({'vision_task': 'seg'})
            srv.update_telemetry({'field': {'committed': True}})
            assert srv.snapshot_telemetry()['field'] is None
    finally:
        srv.stop()


def test_http_chassis_bridge() -> None:
    """使用真实 HTTP 和 ROS 回调，替代 DDS 发布器和服务客户端。"""
    node = object.__new__(OmniConsoleNode)
    node.teleop = TeleopState()
    node.web = ConsoleWebServer(node.teleop, ROOT / 'web', port=0)
    node._preview_qos = None
    node._last_drive_mode = None
    sent, pending, published, errors = [], [], [], []
    node._report_action_error = errors.append
    node.cmd_pub = SimpleNamespace(publish=published.append)

    def service(req):
        sent.append(getattr(req, 'mode', 'clear'))
        return SimpleNamespace(add_done_callback=pending.append)

    node.mode_client = node.clear_estop_client = SimpleNamespace(
        service_is_ready=lambda: True, call_async=service)
    msg = SimpleNamespace(
        drive_mode=0, link_online=True, stm32_stamp_ms=1230, imu_ready=True,
        stm32_enabled=False, wheels_valid=True, command_seq=65535, operator_override=True,
        vx_mps=0.123, vy_mps=-0.234, wz_rad_s=0.5, gyro_z_rad_s=-0.66,
        baudrate=921600, rx_frames=120, tx_frames=60, crc_errors=0, last_error='',
        battery_v=24.5, gripper_pos_deg=0.0, gripper_state=0, last_gripper_req_id=0,
        last_gripper_ack_status=0, watchdog_latched=False, motor_fault=False,
        active_source=0, odom_x_m=0.4, odom_y_m=0.5, yaw_rad=0.6)
    base = f'http://127.0.0.1:{node.web.port}/api'

    def mode(value):
        assert _post_json(base + '/drive_mode', {'mode': value})[0] == 200
        node._on_tick()
        assert sent[-1] == value

    def ack(ok=True):
        pending.pop(0)(SimpleNamespace(result=lambda: SimpleNamespace(accepted=ok)))

    def telemetry(**changes):
        vars(msg).update(changes)
        node._on_telemetry(msg)
        with urlopen(base + '/status', timeout=2.0) as resp:
            return json.load(resp)

    def teleop(expected):
        assert _post_json(base + '/teleop', {'vx': 0.2, 'vy': -0.1, 'wz': 0.3})[0] == expected

    node.web.start()
    try:
        request = SimpleNamespace(Request=SimpleNamespace)
        with patch.multiple('omni_system.console_node', SetDriveMode=request, Trigger=request,
                            Twist=lambda: SimpleNamespace(linear=SimpleNamespace(), angular=SimpleNamespace())):
            with patch.object(node.mode_client, 'service_is_ready', return_value=False):
                assert not telemetry()['drive_mode_ready']
            status = telemetry()
            assert status['drive_mode_ready']
            for key in ('stm32_enabled', 'wheels_valid', 'command_seq', 'operator_override',
                        'stm32_stamp_ms', 'baudrate', 'rx_frames', 'tx_frames', 'crc_errors',
                        'vx_mps', 'vy_mps', 'wz_rad_s', 'gyro_z_rad_s'):
                assert status[key] == getattr(msg, key)
            teleop(409)
            mode(1)
            assert not telemetry(drive_mode=1)['manual_enabled']  # 遥测先于服务返回
            ack()
            assert not telemetry(drive_mode=0)['manual_enabled']  # 旧遥测
            assert telemetry(drive_mode=1)['manual_enabled']
            teleop(200)
            node._on_tick()
            v = published[-1]
            assert (v.linear.x, v.linear.y, v.angular.z) == (0.2, -0.1, 0.3)
            assert _post_json(base + '/release', {})[0] == 200
            node._on_tick()
            v = published[-1]
            assert (v.linear.x, v.linear.y, v.angular.z) == (0, 0, 0)
            for key, blocked in [('motor_fault', True), ('watchdog_latched', True), ('imu_ready', False)]:
                teleop(200)
                assert _post_json(base + '/gripper', {'action': 1})[0] == 200
                assert not telemetry(**{key: blocked})['manual_enabled']
                teleop(409)
                assert _post_json(base + '/gripper', {'action': 1})[0] == 409
                assert telemetry(**{key: not blocked})['manual_enabled']
                assert not node.web.poll_actions()
                resumed = node.teleop.sample_to_publish(time.monotonic())
                assert resumed is None or resumed.vx == 0
            mode(2)
            mode(3)
            ack()  # 迟到的自动应答不能解除急停的闭锁
            assert not telemetry(drive_mode=1)['manual_enabled']
            teleop(409)
            ack()
            assert telemetry(drive_mode=3)['pending_mode'] is None
            teleop(409)
            assert _post_json(base + '/clear_estop', {})[0] == 200
            node._on_tick()
            assert sent[-1] == 'clear'
            ack()
            assert not telemetry(drive_mode=0)['manual_enabled']
            mode(1)
            ack(False)
            assert errors and node.web.snapshot_telemetry()['pending_mode'] is None
            teleop(409)  # 申请手动失败，底盘仍为禁用
            assert telemetry(drive_mode=1)['manual_enabled']
            teleop(200)
            mode(0)
            ack()
            assert telemetry(drive_mode=0, wheels_valid=False)['command_seq'] is None
            assert not telemetry(link_online=False, stm32_enabled=True)['stm32_enabled']
    finally:
        node.web.stop()


def test_preview_subscription_demand() -> None:
    srv = ConsoleWebServer(TeleopState(), ROOT / 'web', port=0)
    srv.start()
    try:
        node = object.__new__(OmniConsoleNode)
        node.web = srv
        node._preview_sub = None
        node._preview_qos = object()
        created = []
        destroyed = []

        def subscribe(msg_type, topic, callback, qos):
            assert topic == '/detect_node/preview'
            assert callback == node._on_preview
            assert qos is node._preview_qos
            subscription = object()
            created.append(subscription)
            return subscription

        node.create_subscription = subscribe
        node.destroy_subscription = destroyed.append
        base = f'http://127.0.0.1:{srv.port}'
        now = [10.0]
        jpeg = b'\xff\xd8\xff\xd9'
        with patch('omni_system.web_server.time', SimpleNamespace(monotonic=lambda: now[0])):
            # 状态轮询本身不需要图像；无人访问时也不缓存晚到的预览帧。
            srv.update_preview_jpeg(jpeg)
            with urlopen(f'{base}/api/status', timeout=2.0) as resp:
                assert not json.loads(resp.read())['has_preview']
            node._update_preview_subscription()
            assert not created

            with urlopen(f'{base}/api/preview.jpg', timeout=2.0) as resp:
                assert resp.status == 204 and resp.headers['Cache-Control'] == 'no-store'
            node._update_preview_subscription()
            node._update_preview_subscription()
            assert len(created) == 1
            node._on_preview(SimpleNamespace(data=jpeg))
            with urlopen(f'{base}/api/preview.jpg', timeout=2.0) as resp:
                assert resp.status == 200 and resp.read() == jpeg
                assert resp.headers['Cache-Control'] == 'no-store'
            assert srv.snapshot_telemetry()['has_preview']

            # 相机停止发图时，活跃页面仍可续租，但旧 JPEG 必须过期。
            now[0] = 11.1
            with urlopen(f'{base}/api/preview.jpg', timeout=2.0) as resp:
                assert resp.status == 204
            node._update_preview_subscription()
            assert len(created) == 1 and not destroyed
            assert not srv.snapshot_telemetry()['has_preview']
            node._on_preview(SimpleNamespace(data=jpeg))

            # 页面恢复访问恰好发生在租约过期后、ROS 下一拍前。
            now[0] = 13.2
            with urlopen(f'{base}/api/preview.jpg', timeout=2.0) as resp:
                assert resp.status == 204
            node._update_preview_subscription()
            assert len(created) == 1 and not destroyed

            # 关闭页面后订阅只销毁一次，恢复请求后重新建立。
            now[0] = 15.3
            node._update_preview_subscription()
            node._update_preview_subscription()
            assert destroyed == [created[0]]
            srv.update_preview_jpeg(jpeg)
            with urlopen(f'{base}/api/preview.jpg', timeout=2.0) as resp:
                assert resp.status == 204
            node._update_preview_subscription()
            assert len(created) == 2
            node._on_preview(SimpleNamespace(data=jpeg))
            with urlopen(f'{base}/api/preview.jpg', timeout=2.0) as resp:
                assert resp.status == 200 and resp.read() == jpeg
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
    assert coord.states['chassis_node'] == STATE_UNCONFIGURED
    assert coord.states['detect_node'] == STATE_UNCONFIGURED
    assert coord.states['mission_node'] == STATE_UNCONFIGURED


    # Non-blocking poll tick must return immediately when lifecycle lock is held
    fake_node = object.__new__(LifecycleManagerNode)
    fake_node._lock = threading.Lock()
    fake_node._stopping = threading.Event()
    fake_node.coordinator = coord
    fake_node._call_get_state = lambda name, timeout_limit_s: STATE_ACTIVE if name == 'chassis_node' else STATE_INACTIVE
    published = []
    fake_node._publish_summary = lambda: published.append(True)
    with fake_node._lock:
        fake_node._on_poll_tick()
    assert not published
    fake_node._on_poll_tick()
    assert published == [True]
    assert coord.states['chassis_node'] == STATE_ACTIVE
    assert coord.states['detect_node'] == STATE_INACTIVE

    # 组件进程仍在，但原来激活的组件已失去生命周期服务。
    fake_node._lost_node = threading.Event()
    fake_node.get_logger = Mock()
    fake_node._call_get_state = lambda name, timeout_limit_s: 0
    fake_node._on_poll_tick()
    assert fake_node._lost_node.is_set()
    fake_node.get_logger().error.assert_called_once_with('Active lifecycle node lost: chassis_node')


def test_lifecycle_control_runtime_error() -> None:
    node = object.__new__(LifecycleManagerNode)
    node._lock = threading.Lock()
    node._stopping = threading.Event()
    node._publish_summary = lambda: None

    def fail(*args, **kwargs):
        raise RuntimeError('service closed')

    node.coordinator = SimpleNamespace(bring_up=fail)
    service = SimpleNamespace(Request=SimpleNamespace(CMD_ACTIVATE=1))
    with patch('omni_system.lifecycle_manager.LifecycleControl', service):
        result = node._on_control(SimpleNamespace(target_node='', command=1), SimpleNamespace())
    assert not result.accepted and result.message == 'service closed'
    # 不能阻塞执行器线程等锁，否则服务回调和心跳都可能饿死。
    with node._lock:
        result = node._on_control(SimpleNamespace(target_node='', command=1), SimpleNamespace())
        assert not result.accepted and 'busy' in result.message
        node._boot_done = False
        node._on_boot_tick()
        assert not node._boot_done
    node._boot_timer = Mock()
    node.coordinator = SimpleNamespace(bring_down=lambda *a, **kw: (True, 'deactivated'))
    with patch('omni_system.lifecycle_manager.LifecycleControl', SimpleNamespace(
            Request=SimpleNamespace(CMD_ACTIVATE=1, CMD_DEACTIVATE=2))):
        result = node._on_control(SimpleNamespace(target_node='', command=2), SimpleNamespace())
        assert result.accepted and node._boot_done
        node._boot_timer.cancel.assert_called_once()


def test_lifecycle_transition_budgets() -> None:
    fake = object.__new__(LifecycleManagerNode)
    fake._timeout_s = 4.0
    fake._configure_timeout_s = 45.0
    fake._change_clients = {'detect_node': SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _: SimpleNamespace(result=lambda: SimpleNamespace(success=True)))}
    waits = []
    fake._stopping = threading.Event()
    def await_result(client, future, seconds, pump):
        waits.append((seconds, pump))
        return future.result()
    fake._await_future = await_result
    service = SimpleNamespace(Request=lambda: SimpleNamespace(transition=SimpleNamespace()))
    with patch('omni_system.lifecycle_manager.ChangeState', service):
        assert fake._call_change_state('detect_node', TRANSITION_CONFIGURE)
        assert fake._call_change_state('detect_node', TRANSITION_ACTIVATE)
        assert fake._call_change_state('detect_node', TRANSITION_DEACTIVATE, pump=True)
    assert waits == [(45.0, False), (4.0, False), (1.5, True)]
    discovery = []
    fake._wait_service_interruptible = lambda client, seconds, pump: discovery.append(seconds) or False
    coordinator = LifecycleCoordinator(['detect_node'])
    ok, _ = coordinator.bring_down(
        lambda name, transition: fake._call_change_state(name, transition, pump=True),
        lambda name: 0)
    assert not ok and discovery == [0.2]


def test_lifecycle_rollback_and_timeout() -> None:
    coord = LifecycleCoordinator(['chassis', 'detect'])
    calls = []
    def transition(name, action):
        calls.append((name, action))
        return name != 'detect'
    ok, _ = coord.bring_up(transition)
    assert not ok and calls[-2:] == [('chassis', TRANSITION_DEACTIVATE), ('chassis', TRANSITION_CLEANUP)]
    calls.clear()
    coord.bring_down(transition, lambda _: 0, target_node='detect')
    assert calls == [('detect', TRANSITION_DEACTIVATE), ('detect', TRANSITION_CLEANUP)]
    node = object.__new__(LifecycleManagerNode)
    node._stopping = threading.Event()
    node._stopping.set()
    client = Mock()
    future = Mock()
    future.done.return_value = False
    assert node._await_future(client, future, 5.0, False) is None
    client.remove_pending_request.assert_called_once_with(future)


def test_lifecycle_partial_failure() -> None:
    coord = LifecycleCoordinator(['chassis_node', 'detect_node', 'mission_node'])
    for invalid in (0, 4, 13):
        coord.set_state('chassis_node', STATE_ACTIVE)
        ok, msg = coord.bring_up(lambda *_: True, lambda _: invalid)
        assert not ok and 'chassis_node' in msg and not coord.all_active()
        assert coord.states['chassis_node'] == invalid

    calls = []

    def transition(name, action):
        calls.append((name, action))
        return (name, action) not in (
            ('mission_node', TRANSITION_DEACTIVATE), ('detect_node', TRANSITION_CLEANUP))

    ok, msg = coord.bring_down(transition, lambda _: STATE_ACTIVE)
    assert not ok and 'mission_node' in msg and 'detect_node' in msg
    assert ('mission_node', TRANSITION_CLEANUP) not in calls
    assert calls[-2:] == [('chassis_node', TRANSITION_DEACTIVATE),
                          ('chassis_node', TRANSITION_CLEANUP)]
    assert coord.states['chassis_node'] == STATE_UNCONFIGURED


if __name__ == '__main__':
    test_lifecycle_control_runtime_error()
    test_lifecycle_transition_budgets()
    test_lifecycle_rollback_and_timeout()
    test_lifecycle_partial_failure()
    test_teleop_state_lease_and_clamp()
    test_drive_mode_lease_release()
    test_failed_mode_requests_restore_only_fresh_manual_control()
    test_rejected_mode_respects_chassis_gates()
    test_web_server_validation_and_actions()
    test_manual_control_requires_takeover()
    test_chassis_silence_revokes_manual_control()
    test_http_chassis_bridge()
    test_preview_subscription_demand()
    test_lifecycle_coordinator()
    print('test_console_and_lifecycle PASSED')
