"""用虚拟串口和真实 Jazzy 节点验证人工急停、自动请求和恢复顺序。"""
from contextlib import ExitStack
import os
from pathlib import Path
import selectors
import subprocess
import sys
import tempfile
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from omni_interfaces.msg import ChassisTelemetry, MissionStatus
from omni_interfaces.srv import MissionControl, SetDriveMode
from std_srvs.srv import Trigger

ROOT = Path(__file__).resolve().parents[2]
SYSTEM = ROOT / 'Jetson/src/omni_system'
sys.path.insert(0, str(SYSTEM))
from omni_system.config_loader import compile_node_params, load_and_validate


def stop(process):
    process.terminate()
    try:
        process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=3)


def main():
    if not __debug__:
        raise RuntimeError('run without -O to enable regression assertions')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    prefix = f'/estop_test_{os.getpid()}'
    # 所有执行器和任务入口都使用测试专属名称，避免命中同域的其他节点。
    names = [
        '/chassis/set_drive_mode', '/chassis/request_mission_mode', '/chassis/clear_estop',
        '/chassis/clear_watchdog', '/chassis/gripper_command', '/chassis/telemetry',
        '/mission/control', '/mission/status', '/cmd_vel/autonomy', '/cmd_vel/teleop',
        '/odom', '/tf', '/imu/chassis', '/joint_states',
    ]
    remaps = ['-r', f'__ns:={prefix}']
    for name in names:
        remaps.extend(['-r', f'{name}:={prefix}{name}'])
    params = compile_node_params(load_and_validate(SYSTEM / 'config/robot.yaml'))
    params['mission_node']['auto_start'] = True
    params['mission_node']['vision_service'] = prefix + '/vision_task'
    binaries = Path(get_package_prefix('omni_control')) / 'lib/omni_control'
    with ExitStack() as stack:
        tmp = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        mock = subprocess.Popen(
            [sys.executable, str(ROOT / 'tools/protocol/mock_stm32_chassis.py')],
            stdout=subprocess.PIPE, text=True)
        stack.callback(stop, mock)
        with selectors.DefaultSelector() as ready:
            ready.register(mock.stdout, selectors.EVENT_READ)
            assert ready.select(5), 'mock serial startup timed out'
        device = mock.stdout.readline().strip()
        if not device.startswith('/dev/pts/'):
            raise RuntimeError('mock did not return a pseudo-terminal')
        params['chassis_node']['serial_device'] = device
        rclpy.init(args=[])
        stack.callback(rclpy.shutdown)
        node = rclpy.create_node('estop_probe', namespace=prefix)
        stack.callback(node.destroy_node)
        telemetry, status = [], []
        teleop = node.create_publisher(Twist, prefix + '/cmd_vel/teleop', 1)
        node.create_subscription(ChassisTelemetry, prefix + '/chassis/telemetry', telemetry.append, 20)
        node.create_subscription(MissionStatus, prefix + '/mission/status', status.append, 10)
        for name in ('chassis_node', 'mission_node'):
            path = tmp / f'{name}.yaml'
            path.write_text(yaml.safe_dump({'/**': {'ros__parameters': params[name]}}), encoding='utf8')
            child = subprocess.Popen([str(binaries / name), '--ros-args', '--params-file', str(path), *remaps])
            stack.callback(stop, child)

        def wait_for(predicate, timeout=5):
            deadline = time.monotonic() + timeout
            while not predicate():
                if time.monotonic() >= deadline:
                    raise TimeoutError(f'no expected feedback at line {sys._getframe(1).f_lineno}')
                rclpy.spin_once(node, timeout_sec=0.03)

        def call(name, service, **kwargs):
            client = node.create_client(service, prefix + name)
            try:
                assert client.wait_for_service(timeout_sec=3), name
                future = client.call_async(service.Request(**kwargs))
                wait_for(future.done)
                return future.result()
            finally:
                node.destroy_client(client)

        def transition(name, transition_id):
            answer = call(f'/{name}/change_state', ChangeState, transition=Transition(id=transition_id))
            assert answer.success, (name, transition_id)

        wait_for(lambda: telemetry and telemetry[-1].link_online and status and status[-1].state != 0)
        assert call('/chassis/set_drive_mode', SetDriveMode, mode=3).accepted
        wait_for(lambda: telemetry[-1].drive_mode == 3 and status[-1].detail == 'operator_override')
        for desired in (0, 2):
            assert not call('/chassis/request_mission_mode', SetDriveMode, mode=desired).accepted
        assert not call('/chassis/set_drive_mode', SetDriveMode, mode=2).accepted
        assert not call('/chassis/clear_watchdog', Trigger).success
        start = len(telemetry)
        until = time.monotonic() + 0.7
        wait_for(lambda: time.monotonic() >= until)
        assert len(telemetry) > start and all(t.drive_mode == 3 for t in telemetry[start:])
        # 同一节点重新配置后，原会话的人工急停仍须生效。
        for action in (Transition.TRANSITION_DEACTIVATE, Transition.TRANSITION_CLEANUP,
                       Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            transition('chassis_node', action)
        telemetry.clear()
        wait_for(lambda: telemetry and telemetry[-1].link_online)
        assert telemetry[-1].drive_mode == 3 and telemetry[-1].operator_override
        assert call('/chassis/clear_estop', Trigger).success
        wait_for(lambda: telemetry[-1].drive_mode == 0 and telemetry[-1].operator_override)
        assert not call('/mission/control', MissionControl, command=1).accepted
        assert not call('/chassis/request_mission_mode', SetDriveMode, mode=2).accepted
        assert call('/chassis/set_drive_mode', SetDriveMode, mode=2).accepted
        wait_for(lambda: not telemetry[-1].operator_override and status[-1].detail != 'operator_override')
        assert status[-1].state == MissionStatus.STATE_IDLE
        assert call('/mission/control', MissionControl, command=1).accepted
        wait_for(lambda: status[-1].state != MissionStatus.STATE_IDLE)
        # 外部遥控也可能在 AUTO 抢占速度。即使租约失效，自动流程仍需 START 才能继续。
        wait_for(lambda: teleop.get_subscription_count() > 0)
        manual = Twist()
        manual.linear.y = 0.12
        teleop.publish(manual)
        wait_for(lambda: telemetry[-1].active_source == ChassisTelemetry.SOURCE_TELEOP)
        wait_for(lambda: status[-1].detail == 'operator_override')
        assert status[-1].state == MissionStatus.STATE_IDLE
        assert not call('/mission/control', MissionControl, command=1).accepted
        wait_for(lambda: telemetry[-1].active_source != ChassisTelemetry.SOURCE_TELEOP
                 and status[-1].detail != 'operator_override')
        assert status[-1].state == MissionStatus.STATE_IDLE
        assert call('/mission/control', MissionControl, command=1).accepted
        wait_for(lambda: status[-1].state != MissionStatus.STATE_IDLE)
        for name in ('mission_node', 'chassis_node'):
            transition(name, Transition.TRANSITION_DEACTIVATE)
            if name == 'mission_node':
                inactive = call('/mission/control', MissionControl, command=1)
                assert not inactive.accepted and inactive.message == 'mission node inactive'
            transition(name, Transition.TRANSITION_CLEANUP)
        print('ROS estop integration PASSED')


if __name__ == '__main__':
    main()
