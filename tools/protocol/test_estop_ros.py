"""用虚拟串口和真实 Jazzy 节点验证急停及恢复，--no-gripper 复现无夹爪板卡。"""
import argparse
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--no-gripper', action='store_true')
    opts = parser.parse_args()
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
        mock_cmd = [sys.executable, str(ROOT / 'tools/protocol/mock_stm32_chassis.py')]
        if opts.no_gripper:
            mock_cmd.append('--no-gripper')
        mock = subprocess.Popen(
            mock_cmd,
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

        def wait_for(predicate, timeout=5):
            deadline = time.monotonic() + timeout
            while not predicate():
                if time.monotonic() >= deadline:
                    raise TimeoutError(f'no expected feedback at line {sys._getframe(1).f_lineno}')
                rclpy.spin_once(node, timeout_sec=0.03)

        for name in ('chassis_node', 'mission_node'):
            path = tmp / f'{name}.yaml'
            path.write_text(yaml.safe_dump({'/**': {'ros__parameters': params[name]}}), encoding='utf8')
            child = subprocess.Popen([str(binaries / name), '--ros-args', '--params-file', str(path), *remaps])
            stack.callback(stop, child)
            if opts.no_gripper and name == 'chassis_node':
                # 先确认探针已收到遥测，避免 DDS 发现期间错过自动启动后的首个拒绝回执。
                wait_for(lambda: telemetry and telemetry[-1].link_online and telemetry[-1].wheels_valid)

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

        def moving():
            return (telemetry and telemetry[-1].link_online and telemetry[-1].wheels_valid
                    and telemetry[-1].drive_mode == ChassisTelemetry.MODE_AUTO
                    and telemetry[-1].stm32_enabled
                    and telemetry[-1].active_source == ChassisTelemetry.SOURCE_AUTONOMY
                    and status and status[-1].state == MissionStatus.STATE_TRANSIT_TO_PILE)

        if opts.no_gripper:
            wait_for(lambda: status and status[-1].state == MissionStatus.STATE_FAULT_RECOVERY
                     and status[-1].detail == 'startup_gripper_failed')
            # 观察超过正常自动恢复时间，确认不会反复尝试夹爪和使能底盘。
            now = time.monotonic()
            wait_for(lambda: time.monotonic() - now >= 1.2)
            assert telemetry and not any(t.stm32_enabled for t in telemetry)
            assert telemetry[-1].drive_mode == ChassisTelemetry.MODE_DISABLED
            rejected = {t.last_gripper_req_id for t in telemetry if
                        t.last_gripper_ack_status == ChassisTelemetry.GRIPPER_REJECTED}
            assert len(rejected) == 2, rejected
            assert status[-1].state == MissionStatus.STATE_FAULT_RECOVERY
            assert status[-1].detail == 'startup_gripper_failed'
            assert not call('/mission/control', MissionControl, command=MissionControl.Request.CMD_START).accepted
            print('ROS no-gripper PASSED: two rejections, no wheel enable')
            return

        wait_for(moving)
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
        # 模式只反映上位机请求，轮帧序号持续更新才能确认急停命令到达了虚拟 C 板。
        braked = [t for t in telemetry[start:] if t.wheels_valid and not t.stm32_enabled]
        assert len({t.command_seq for t in braked}) >= 2, 'no new paired wheel feedback during ESTOP'
        assert braked[-1].vx_mps == braked[-1].vy_mps == braked[-1].wz_rad_s == 0.0
        # 同一节点重新配置后，原会话的人工急停仍须生效。
        for action in (Transition.TRANSITION_DEACTIVATE, Transition.TRANSITION_CLEANUP,
                       Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            transition('chassis_node', action)
        telemetry.clear()
        wait_for(lambda: telemetry and telemetry[-1].link_online and telemetry[-1].wheels_valid)
        assert telemetry[-1].drive_mode == 3 and telemetry[-1].operator_override
        assert call('/chassis/clear_estop', Trigger).success
        wait_for(lambda: telemetry[-1].drive_mode == 0 and telemetry[-1].operator_override)
        assert not call('/mission/control', MissionControl, command=1).accepted
        assert not call('/chassis/request_mission_mode', SetDriveMode, mode=2).accepted
        assert call('/chassis/set_drive_mode', SetDriveMode, mode=2).accepted
        wait_for(lambda: not telemetry[-1].operator_override and status[-1].detail != 'operator_override')
        assert status[-1].state == MissionStatus.STATE_IDLE
        assert call('/mission/control', MissionControl, command=1).accepted
        wait_for(moving)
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
        wait_for(moving)
        assert call('/mission/control', MissionControl, command=MissionControl.Request.CMD_RESET).accepted
        wait_for(lambda: status[-1].state == MissionStatus.STATE_IDLE and
                 telemetry[-1].drive_mode == ChassisTelemetry.MODE_DISABLED and not telemetry[-1].stm32_enabled)
        for name in ('mission_node', 'chassis_node'):
            transition(name, Transition.TRANSITION_DEACTIVATE)
            if name == 'mission_node':
                inactive = call('/mission/control', MissionControl, command=1)
                assert not inactive.accepted and inactive.message == 'mission node inactive'
            transition(name, Transition.TRANSITION_CLEANUP)
        print('ROS estop integration PASSED')


if __name__ == '__main__':
    main()
