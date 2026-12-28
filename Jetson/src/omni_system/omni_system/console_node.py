#!/usr/bin/env python3
"""ROS 2 operator console node for 3-wheel omnidirectional chassis."""
from __future__ import annotations

from collections import deque
from pathlib import Path
import signal
import time

from omni_system.teleop_state import DriveMode, TeleopState
from omni_system.web_server import ConsoleWebServer


def _resolve_web_root() -> Path:
    """安装后的 share/web 优先，源码树回退到包目录旁的 web。"""
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = Path(get_package_share_directory('omni_system')) / 'web'
        if installed.is_dir():
            return installed
    except Exception:
        pass
    return Path(__file__).resolve().parent.parent / 'web'


try:
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import CompressedImage
    from omni_interfaces.msg import (
        ChassisTelemetry,
        FieldObservation,
        LifecycleSummary,
        MissionStatus,
        VisionTaskState,
    )
    from omni_interfaces.srv import (
        GripperCommand,
        LifecycleControl,
        MissionControl,
        SetDriveMode,
    )
    from std_srvs.srv import Trigger
except ImportError:
    Node = object
    Twist = CompressedImage = ChassisTelemetry = FieldObservation = None
    LifecycleSummary = MissionStatus = VisionTaskState = None
    GripperCommand = LifecycleControl = MissionControl = SetDriveMode = Trigger = None
    rclpy = QoSProfile = ReliabilityPolicy = DurabilityPolicy = None


class OmniConsoleNode(Node):
    def __init__(self) -> None:
        super().__init__('system_console_node')
        host = str(self.declare_parameter('web_host', '127.0.0.1').value)
        port = int(self.declare_parameter('web_port', 8092).value)
        open_deg = float(self.declare_parameter('gripper_open_deg', 0.0).value)
        close_deg = float(self.declare_parameter('gripper_close_deg', -50.0).value)
        self._gripper_timeout_ms = int(self.declare_parameter('gripper_cmd_timeout_ms', 1500).value)
        max_linear = float(self.declare_parameter('max_linear_mps', 0.80).value)
        max_wz = float(self.declare_parameter('max_wz_rad_s', 3.50).value)

        timeout_ms = int(self.declare_parameter('teleop_timeout_ms', 250).value)
        self.teleop = TeleopState(max_linear=max_linear, max_wz=max_wz, lease_s=timeout_ms / 1000.0)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel/teleop', 10)
        self.mode_client = self.create_client(SetDriveMode, '/chassis/set_drive_mode')
        self.gripper_client = self.create_client(GripperCommand, '/chassis/gripper_command')
        self.clear_wd_client = self.create_client(Trigger, '/chassis/clear_watchdog')
        self.clear_estop_client = self.create_client(Trigger, '/chassis/clear_estop')
        self.mission_client = self.create_client(MissionControl, '/mission/control')
        self.lifecycle_client = (
            self.create_client(LifecycleControl, '/system/lifecycle_command')
            if LifecycleControl is not None else None
        )

        self.web = ConsoleWebServer(
            self.teleop,
            web_root=_resolve_web_root(),
            host=host,
            port=port,
            gripper_open_deg=open_deg,
            gripper_close_deg=close_deg,
            teleop_profile=self.declare_parameter('teleop_profile', False).value,
        )

        self.web.update_telemetry({
            'departure_zone': str(self.declare_parameter('departure_zone', '').value),
            'safe_zone': str(self.declare_parameter('safe_zone', '').value),
        })
        self._last_drive_mode = None
        self.recent_steps = deque(maxlen=6)
        self.create_subscription(ChassisTelemetry, '/chassis/telemetry', self._on_telemetry, 10)
        transient_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(MissionStatus, '/mission/status', self._on_mission, transient_qos)
        if LifecycleSummary is not None:
            self.create_subscription(
                LifecycleSummary, '/system/lifecycle_status', self._on_lifecycle, transient_qos)
        self._preview_sub = None
        self._preview_qos = None
        if CompressedImage is not None and QoSProfile is not None:
            self._preview_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.create_subscription(
                FieldObservation, '/detect_node/field/results', self._on_field, self._preview_qos)
        if VisionTaskState is not None and QoSProfile is not None:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(VisionTaskState, '/detect_node/active_task', self._on_task, qos)

        self.web.start()
        self.create_timer(0.05, self._on_tick)

    def _report_action_error(self, message: str) -> None:
        self.get_logger().warn(message)
        self.web.update_telemetry({'last_action_error': message})

    def _action_failed(self, message: str, mode_request: int | None) -> None:
        if mode_request is not None and not self.web.mode_rejected(mode_request):
            return
        self._report_action_error(message)

    def _attach_result_logger(self, future, label: str, *, release_teleop: bool = False,
                              mode_request: int | None = None) -> None:
        def _done(fut) -> None:
            try:
                res = fut.result()
            except Exception as exc:
                self._action_failed(f'{label} failed: {exc}', mode_request)
                return
            if res is None:
                self._action_failed(f'{label}: empty response', mode_request)
                return
            ok = getattr(res, 'accepted', getattr(res, 'success', mode_request is None))
            if not ok:
                detail = getattr(res, 'message', 'rejected')
                self._action_failed(f'{label} rejected: {detail}', mode_request)
            else:
                if mode_request is not None and not self.web.mode_accepted(mode_request):
                    return
                if release_teleop:
                    self.teleop.release(time.monotonic())
                self.web.update_telemetry({'last_action_error': ''})
        future.add_done_callback(_done)

    def _on_telemetry(self, msg) -> None:
        if msg.drive_mode == DriveMode.ESTOP or (
            self._last_drive_mode is not None and self._last_drive_mode != msg.drive_mode
            and msg.drive_mode in (DriveMode.AUTO, DriveMode.DISABLED)
        ):
            self.teleop.release(time.monotonic())
        self._last_drive_mode = msg.drive_mode
        online = bool(msg.link_online)
        wheels = online and bool(msg.wheels_valid)
        self.web.update_telemetry({
            'link_online': online,
            # DDS 可能先发现遥测话题，稍后才发现切换模式的服务。
            'drive_mode_ready': online and self.mode_client.service_is_ready(),
            'stm32_stamp_ms': int(msg.stm32_stamp_ms),
            'imu_ready': online and bool(msg.imu_ready),
            'stm32_enabled': online and bool(msg.stm32_enabled),
            'wheels_valid': wheels,
            'command_seq': int(msg.command_seq) if wheels else None,
            'operator_override': bool(msg.operator_override),
            'vx_mps': float(msg.vx_mps),
            'vy_mps': float(msg.vy_mps),
            'wz_rad_s': float(msg.wz_rad_s),
            'gyro_z_rad_s': float(msg.gyro_z_rad_s),
            'baudrate': int(msg.baudrate),
            'rx_frames': int(msg.rx_frames),
            'tx_frames': int(msg.tx_frames),
            'last_error': str(msg.last_error),
            'crc_errors': int(msg.crc_errors),
            'battery_v': round(float(msg.battery_v), 2),
            'gripper_pos_deg': round(float(msg.gripper_pos_deg), 1),
            'gripper_state': int(msg.gripper_state),
            'last_gripper_req_id': int(msg.last_gripper_req_id),
            'last_gripper_ack_status': int(msg.last_gripper_ack_status),
            'watchdog_latched': bool(msg.watchdog_latched),
            'motor_fault': bool(msg.motor_fault),
            'drive_mode': int(msg.drive_mode),
            'active_source': int(msg.active_source),
            'odom': {'x': round(msg.odom_x_m, 3), 'y': round(msg.odom_y_m, 3), 'yaw': round(msg.yaw_rad, 3)},
        })

    def _on_lifecycle(self, msg) -> None:
        nodes = [
            {'name': name, 'state': label}
            for name, label in zip(msg.node_names, msg.state_labels)
        ]
        self.web.update_telemetry({
            'lifecycle': {
                'all_active': bool(msg.all_active),
                'nodes': nodes,
                'last_event': str(msg.last_event),
            },
        })

    def _on_mission(self, msg) -> None:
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

    def _update_preview_subscription(self) -> None:
        # HTTP 线程只续租，ROS 执行线程负责增删订阅。
        if self._preview_qos is None:
            return
        if self.web.preview_requested():
            if self._preview_sub is None:
                self._preview_sub = self.create_subscription(
                    CompressedImage, '/detect_node/preview', self._on_preview, self._preview_qos)
        elif self._preview_sub is not None:
            self.destroy_subscription(self._preview_sub)
            self._preview_sub = None

    def _call_drive_mode(self, mode: int, request_id: int | None = None) -> None:
        if mode == DriveMode.ESTOP:
            self.teleop.release(time.monotonic())
        if SetDriveMode is None or not self.mode_client.service_is_ready():
            self._action_failed('drive_mode service unavailable', request_id)
            return
        req = SetDriveMode.Request()
        req.mode = int(mode)
        self._attach_result_logger(
            self.mode_client.call_async(req), 'drive_mode',
            mode_request=request_id,
            release_teleop=mode in (DriveMode.AUTO, DriveMode.DISABLED, DriveMode.ESTOP))

    def _call_gripper(self, action: int, target_deg: float) -> None:
        if GripperCommand is None or not self.gripper_client.service_is_ready():
            self._report_action_error('gripper service unavailable')
            return
        req = GripperCommand.Request()
        req.action = int(action)
        req.target_deg = float(target_deg)
        req.timeout_ms = self._gripper_timeout_ms
        self._attach_result_logger(self.gripper_client.call_async(req), 'gripper')

    def _call_clear_wd(self) -> None:
        if Trigger is None or not self.clear_wd_client.service_is_ready():
            self._report_action_error('clear_watchdog service unavailable')
            return
        self._attach_result_logger(
            self.clear_wd_client.call_async(Trigger.Request()), 'clear_watchdog')

    def _call_clear_estop(self, request_id: int) -> None:
        self.teleop.release(time.monotonic())
        if Trigger is None or not self.clear_estop_client.service_is_ready():
            self._action_failed('clear_estop service unavailable', request_id)
            return
        self._attach_result_logger(
            self.clear_estop_client.call_async(Trigger.Request()), 'clear_estop', mode_request=request_id)

    def _call_mission(self, command: int) -> None:
        if MissionControl is None or not self.mission_client.service_is_ready():
            self._report_action_error('mission service unavailable')
            return
        req = MissionControl.Request()
        req.command = int(command)
        self._attach_result_logger(self.mission_client.call_async(req), 'mission')

    def _call_lifecycle(self, command: int, target_node: str) -> None:
        if LifecycleControl is None or self.lifecycle_client is None or not self.lifecycle_client.service_is_ready():
            self._report_action_error('lifecycle service unavailable')
            return
        req = LifecycleControl.Request()
        req.command = int(command)
        req.target_node = str(target_node)
        self._attach_result_logger(self.lifecycle_client.call_async(req), 'lifecycle')

    def _on_tick(self) -> None:
        for kind, payload in self.web.poll_actions():
            mode_request = None
            try:
                if kind == 'drive_mode':
                    mode, mode_request = payload
                    self._call_drive_mode(mode, mode_request)
                elif kind == 'gripper':
                    action, target_deg = payload
                    self._call_gripper(action, target_deg)
                elif kind == 'clear_watchdog':
                    self._call_clear_wd()
                elif kind == 'clear_estop':
                    mode_request = payload
                    self._call_clear_estop(mode_request)
                elif kind == 'mission':
                    self._call_mission(payload)
                elif kind == 'lifecycle':
                    cmd, target = payload
                    self._call_lifecycle(cmd, target)
            except Exception as exc:
                self._action_failed(f'action {kind} error: {exc}', mode_request)
        self._update_preview_subscription()
        if not self.web.manual_enabled():
            return
        cmd = self.teleop.sample_to_publish(time.monotonic())
        if cmd is None:
            return
        msg = Twist()
        msg.linear.x = cmd.vx
        msg.linear.y = cmd.vy
        msg.angular.z = cmd.wz
        self.cmd_pub.publish(msg)

    def destroy_node(self) -> None:
        self.web.stop()
        super().destroy_node()


def main(args=None) -> None:
    if hasattr(signal, 'sigpending') and signal.SIGINT in signal.sigpending():
        return
    # 终端和 launch 可能先后发送 SIGINT。清理 HTTP 线程时仍只记录退出请求。
    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    previous_int = signal.signal(signal.SIGINT, request_stop)
    previous_term = signal.signal(signal.SIGTERM, request_stop)
    try:
        node = OmniConsoleNode()
        try:
            while rclpy.ok() and not stopping:
                if hasattr(signal, 'sigpending') and signal.SIGINT in signal.sigpending():
                    break
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        signal.signal(signal.SIGINT, previous_int)
        signal.signal(signal.SIGTERM, previous_term)


if __name__ == '__main__':
    main()
