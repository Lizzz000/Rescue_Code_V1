#!/usr/bin/env python3
"""ROS 2 operator console node for 3-wheel omnidirectional chassis."""
from __future__ import annotations

from pathlib import Path
import time

from omni_console.teleop_state import TeleopState
from omni_console.web_server import ConsoleWebServer

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import CompressedImage
    from omni_interfaces.msg import ChassisTelemetry, MissionStatus, VisionTaskState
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

        web_root = Path(__file__).resolve().parent.parent / 'web'
        self.web = ConsoleWebServer(
            self.teleop,
            web_root=web_root,
            host=host,
            port=port,
            on_drive_mode=self._call_drive_mode,
            on_gripper=self._call_gripper,
            on_clear_watchdog=self._call_clear_wd,
            on_mission_control=self._call_mission,
        )

        self.create_subscription(ChassisTelemetry, '/chassis/telemetry', self._on_telemetry, 10)
        self.create_subscription(MissionStatus, '/mission/status', self._on_mission, 10)
        if CompressedImage is not None:
            self.create_subscription(CompressedImage, '/detect_node/preview', self._on_preview, 1)
        if VisionTaskState is not None and QoSProfile is not None:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(VisionTaskState, '/detect_node/active_task', self._on_task, qos)

        self.web.start()
        self.create_timer(0.05, self._on_tick)

    def _on_telemetry(self, msg) -> None:
        self.web.telemetry.update({
            'link_online': bool(msg.link_online),
            'battery_v': round(float(msg.battery_v), 2),
            'gripper_pos_deg': round(float(msg.gripper_pos_deg), 1),
            'watchdog_latched': bool(msg.watchdog_latched),
            'motor_fault': bool(msg.motor_fault),
            'drive_mode': int(msg.drive_mode),
            'active_source': int(msg.active_source),
            'odom': {'x': round(msg.odom_x_m, 3), 'y': round(msg.odom_y_m, 3), 'yaw': round(msg.yaw_rad, 3)},
        })

    def _on_mission(self, msg) -> None:
        self.web.telemetry.update({
            'mission_state': str(msg.state_name),
            'delivered': int(msg.delivered_total_count),
        })

    def _on_task(self, msg) -> None:
        self.web.telemetry['vision_task'] = str(msg.task)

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
