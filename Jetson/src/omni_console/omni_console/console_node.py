#!/usr/bin/env python3
"""ROS 2 operator console node for 3-wheel omnidirectional chassis."""
from __future__ import annotations

from collections import deque
from pathlib import Path
import time

from omni_console.teleop_state import TeleopState
from omni_console.web_server import ConsoleWebServer


def _resolve_web_root() -> Path:
    """安装后的 share/web 优先，源码树回退到包目录旁的 web。"""
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = Path(get_package_share_directory('omni_console')) / 'web'
        if installed.is_dir():
            return installed
    except Exception:
        pass
    return Path(__file__).resolve().parent.parent / 'web'

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import CompressedImage
    from omni_interfaces.msg import ChassisTelemetry, FieldObservation, MissionStatus, VisionTaskState
    from omni_interfaces.srv import GripperCommand, MissionControl, SetDriveMode
    from std_srvs.srv import Trigger
except ImportError:
    Node = object
    Twist = CompressedImage = ChassisTelemetry = MissionStatus = VisionTaskState = None
    GripperCommand = MissionControl = SetDriveMode = Trigger = None
    rclpy = QoSProfile = ReliabilityPolicy = DurabilityPolicy = None


class OmniConsoleNode(Node):
    def __init__(self) -> None:
        super().__init__('omni_console_node')
        host = str(self.declare_parameter('web_host', '127.0.0.1').value)
        port = int(self.declare_parameter('web_port', 8092).value)

        self.teleop = TeleopState()
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel/teleop', 10)
        self.mode_client = self.create_client(SetDriveMode, '/chassis/set_drive_mode')
        self.gripper_client = self.create_client(GripperCommand, '/chassis/gripper_command')
        self.clear_wd_client = self.create_client(Trigger, '/chassis/clear_watchdog')
        self.mission_client = self.create_client(MissionControl, '/mission/control')

        self.web = ConsoleWebServer(
            self.teleop,
            web_root=_resolve_web_root(),
            host=host,
            port=port,
        )

        self.web.update_telemetry({'safe_zone': self.declare_parameter('safe_zone', '').value})
        self.recent_steps = deque(maxlen=6)
        self.create_subscription(ChassisTelemetry, '/chassis/telemetry', self._on_telemetry, 10)
        mission_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(MissionStatus, '/mission/status', self._on_mission, mission_qos)
        if CompressedImage is not None and QoSProfile is not None:
            preview_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.create_subscription(
                CompressedImage, '/detect_node/preview', self._on_preview, preview_qos)
            self.create_subscription(
                FieldObservation, '/detect_node/field/results', self._on_field, preview_qos)
        if VisionTaskState is not None and QoSProfile is not None:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(VisionTaskState, '/detect_node/active_task', self._on_task, qos)

        self.web.start()
        self.create_timer(0.05, self._on_tick)

    def _on_telemetry(self, msg) -> None:
        self.web.update_telemetry({
            'link_online': bool(msg.link_online),
            'imu_ready': bool(msg.imu_ready),
            'last_error': str(msg.last_error),
            'crc_errors': int(msg.crc_errors),
            'battery_v': round(float(msg.battery_v), 2),
            'gripper_pos_deg': round(float(msg.gripper_pos_deg), 1),
            'watchdog_latched': bool(msg.watchdog_latched),
            'motor_fault': bool(msg.motor_fault),
            'drive_mode': int(msg.drive_mode),
            'active_source': int(msg.active_source),
            'odom': {'x': round(msg.odom_x_m, 3), 'y': round(msg.odom_y_m, 3), 'yaw': round(msg.yaw_rad, 3)},
        })

    def _on_mission(self, msg) -> None:
        # 轮询间隔内可能已经跨过夹取判定或校准结果，保留最近几次变化。
        step = f'{msg.state_name}  {msg.detail}'.rstrip()
        if not self.recent_steps or self.recent_steps[0][1] != step:
            self.recent_steps.appendleft((time.strftime('%H:%M:%S'), step))
        self.web.update_telemetry({
            'recent_steps': list(self.recent_steps),
            'drop_side': int(msg.drop_side),
            'locked_cargo_class': str(msg.locked_cargo_class),
            'mission_state': str(msg.state_name),
            'mission_detail': str(msg.detail),
            'departure_zone': str(msg.departure_zone),
            'holding_cargo': bool(msg.holding_cargo),
            'delivered_supply': int(msg.delivered_supply_count),
            'delivered': int(msg.delivered_total_count),
            'left_half_visits': int(msg.left_half_visits),
            'right_half_visits': int(msg.right_half_visits),
            'arena_pose': {
                'x': round(float(msg.arena_x_m), 3),
                'y': round(float(msg.arena_y_m), 3),
                'yaw': round(float(msg.arena_yaw_rad), 3),
            },
        })

    def _on_task(self, msg) -> None:
        status = {'vision_task': str(msg.task)}
        if msg.task != 'field':
            status['field'] = None
        self.web.update_telemetry(status)

    def _on_field(self, msg) -> None:
        self.web.update_telemetry({'field': {
            'quality': msg.quality,
            'reason': msg.reason or msg.hold_reason,
            'committed': msg.valid and msg.committed,
            'whole': msg.whole_center.valid,
            'left': msg.left_center.valid,
            'right': msg.right_center.valid,
            'measured_edges': msg.measured_edges,
        }})

    def _on_preview(self, msg) -> None:
        self.web.update_preview_jpeg(bytes(msg.data))

    def _call_drive_mode(self, mode: int) -> None:
        if SetDriveMode is None or not self.mode_client.service_is_ready():
            return
        req = SetDriveMode.Request()
        req.mode = int(mode)
        self.mode_client.call_async(req)

    def _call_gripper(self, action: int, target_deg: float) -> None:
        if GripperCommand is None or not self.gripper_client.service_is_ready():
            return
        req = GripperCommand.Request()
        req.action = int(action)
        req.target_deg = float(target_deg)
        req.timeout_ms = 1500
        self.gripper_client.call_async(req)

    def _call_clear_wd(self) -> None:
        if Trigger is None or not self.clear_wd_client.service_is_ready():
            return
        self.clear_wd_client.call_async(Trigger.Request())

    def _call_mission(self, command: int) -> None:
        if MissionControl is None or not self.mission_client.service_is_ready():
            return
        req = MissionControl.Request()
        req.command = int(command)
        self.mission_client.call_async(req)

    def _on_tick(self) -> None:
        for kind, payload in self.web.poll_actions():
            if kind == 'drive_mode':
                self._call_drive_mode(payload)
            elif kind == 'gripper':
                action, target_deg = payload
                self._call_gripper(action, target_deg)
            elif kind == 'clear_watchdog':
                self._call_clear_wd()
            elif kind == 'mission':
                self._call_mission(payload)
        cmd = self.teleop.sample_to_publish(time.monotonic())
        if cmd is None:
            return
        msg = Twist()
        msg.linear.x = cmd.vx
        msg.linear.y = cmd.vy
        msg.angular.z = cmd.wz
        self.cmd_pub.publish(msg)

    def destroy_node(self) -> bool:
        self.web.stop()
        return super().destroy_node()


def main(args=None) -> None:
    if rclpy is None:
        raise RuntimeError('rclpy is required to run console_node')
    rclpy.init(args=args)
    node = OmniConsoleNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
