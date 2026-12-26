#!/usr/bin/env python3
"""在独立的 calibration 档案下运行短动作，并导出 STM32 编译用标定头。"""

import argparse
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
import yaml

from geometry import GroundCamera, header, measure, samples, solve, verify


WHEELS = ['wheel_rear_joint', 'wheel_front_right_joint', 'wheel_front_left_joint']
STOP = (0., 0., 0.)
FIT = [(v, 0., 0.) for v in (.14, -.14)] + [(0., v, 0.) for v in (.14, -.14)]
FIT += [(0., 0., w) for w in (.48, -.48)]
CHECK = [(.09, .09, .32), (-.09, -.09, -.32)]


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class Recorder:
    def __init__(self, node, camera):
        from geometry_msgs.msg import Twist
        from omni_interfaces.msg import ChassisTelemetry
        from omni_interfaces.srv import SetDriveMode
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Image, JointState

        self.node = node
        self.camera = camera
        self.twist = Twist
        self.service = SetDriveMode
        self.mode = ChassisTelemetry
        self.client = node.create_client(SetDriveMode, '/chassis/set_drive_mode')
        self.command = node.create_publisher(Twist, '/cmd_vel/teleop', 1)
        self.state = None
        self.gyro = []
        self.wheels = []
        self.frames = []
        self.start_time = 0.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Image, '/detect_node/image_raw', self.image, qos)
        node.create_subscription(JointState, '/joint_states', self.joints, 20)
        node.create_subscription(ChassisTelemetry, '/chassis/telemetry', self.telemetry, 20)

    def image(self, msg):
        t = stamp(msg)
        if t < self.start_time or (self.frames and 0 <= t - self.frames[-1][0] < .025):
            return
        if msg.encoding != 'bgr8' or (msg.width, msg.height) != self.camera.size:
            raise ValueError('图像格式或分辨率与相机参数不匹配')
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        bgr = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        small = cv2.resize(bgr, (msg.width // 2, msg.height // 2), interpolation=cv2.INTER_AREA)
        self.frames.append((t, cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)))

    def joints(self, msg):
        if stamp(msg) < self.start_time:
            return
        if list(msg.name) != WHEELS or len(msg.position) != 3 or len(msg.velocity) != 3:
            raise ValueError('轮角反馈的轮序或维数错误')
        self.wheels.append((stamp(msg), *msg.position, *msg.velocity))

    def telemetry(self, msg):
        if stamp(msg) < self.start_time:
            return
        # 驱动也会在模式切换时发布旧快照，不能重复积分。
        if msg.link_online and msg.imu_ready and (
                self.state is None or self.state.stm32_stamp_ms != msg.stm32_stamp_ms):
            self.gyro.append((stamp(msg), msg.gyro_z_rad_s))
        self.state = msg

    def switch(self, mode):
        import rclpy

        future = self.client.call_async(self.service.Request(mode=mode))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.)
        if not future.done():
            self.client.remove_pending_request(future)
            future.cancel()
            raise RuntimeError('底盘模式切换超时，请确认底盘已禁用')
        result = future.result()
        if result is None or not result.accepted or result.active_mode != mode:
            raise RuntimeError('底盘模式切换失败，请确认底盘已禁用')

    def publish(self, velocity):
        msg = self.twist()
        msg.linear.x, msg.linear.y, msg.angular.z = velocity
        self.command.publish(msg)

    def check(self, mode):
        st = self.state
        if (not st or st.drive_mode != mode or not st.link_online or not st.imu_ready or not st.wheels_valid
                or st.motor_fault or st.watchdog_latched):
            raise RuntimeError('请检查底盘模式、通信、电机状态和 IMU 就绪标志')
        now = self.node.get_clock().now().nanoseconds * 1e-9
        for stream in (self.gyro, self.wheels, self.frames):
            if not stream or not -.01 <= now - stream[-1][0] <= .15:
                raise RuntimeError('图像、陀螺或轮角缺失或时间不一致')
        if self.node.count_publishers('/cmd_vel/teleop') != 1:
            raise RuntimeError('标定必须独占遥控话题')

    def collect(self, duration, command=None):
        import rclpy

        end = monotonic() + duration
        next_send = monotonic()
        while monotonic() < end:
            if command is not None and monotonic() >= next_send:
                self.check(self.mode.MODE_TELEOP_ONLY)
                self.publish(command)
                next_send = monotonic() + .02
            rclpy.spin_once(self.node, timeout_sec=.01)

    def reset_samples(self):
        # 只采集本次动作开始后的消息，排除上一轮残留的 ROS 数据。
        self.start_time = self.node.get_clock().now().nanoseconds * 1e-9
        self.frames.clear()
        self.gyro.clear()
        self.wheels.clear()

    def run(self, velocity, bias):
        self.reset_samples()
        self.collect(.35)
        self.check(self.mode.MODE_TELEOP_ONLY)
        if np.max(np.abs(self.wheels[-1][4:])) > .15:
            raise ValueError('动作前轮子尚未停稳')
        self.camera.corners(self.frames[-1][1])
        self.collect(.95, velocity)
        self.collect(.55, STOP)
        # 只在静止区间裁去异步订阅的头尾，保留整个动作和减速段。
        first = max(self.gyro[0][0], self.wheels[0][0])
        last = min(self.gyro[-1][0], self.wheels[-1][0])
        frames = [(t, image) for t, image in self.frames if first <= t <= last]
        body, angles = measure(self.camera, frames, self.gyro, self.wheels, bias)
        # 防止无动作或动作反向时，复测的零位移碰巧通过残差检查。
        if np.any(body * np.sign(velocity) < np.abs(velocity) * [450., 450., .45]):
            raise ValueError('实际位移或转角不足，请检查驱动、轮序和相机方向')
        print(f'指令 {velocity}，实测车体 mm/mm/rad {body}，轮角 rad {angles}')
        return body, angles

    def calibrate(self):
        if not self.client.wait_for_service(timeout_sec=5.):
            raise RuntimeError('未找到底盘服务，请使用 profile:=calibration')
        if self.node.count_publishers('/cmd_vel/autonomy'):
            raise RuntimeError('请先关闭自动任务')
        self.switch(self.mode.MODE_DISABLED)
        self.reset_samples()
        self.collect(1.5)
        self.check(self.mode.MODE_DISABLED)
        self.camera.corners(self.frames[-1][1])
        rates = samples(self.gyro, 2)[:, 1]
        joints = samples(self.wheels, 7)
        if (np.abs(joints[:, 4:]).max() > .15 or rates.std() > .015
                or abs(rates.mean()) > .08 or self.gyro[-1][0] - self.gyro[0][0] < .8):
            raise ValueError('静止采样不足或陀螺零偏异常')
        bias = rates.mean()
        try:
            self.switch(self.mode.MODE_TELEOP_ONLY)
            geometry = solve([self.run(v, bias) for v in FIT])
            errors = verify(geometry, [self.run(v, bias) for v in CHECK])
            print('独立复测最大绝对误差 mm/mm/rad', errors)
            return geometry
        finally:
            self.publish(STOP)
            try:
                self.switch(self.mode.MODE_DISABLED)
            except Exception as error:
                self.node.get_logger().warning(f'标定结束时禁用底盘失败 {error}')


def main():
    default = Path(__file__).resolve().parents[2] / 'src/omni_system/config/robot.yaml'
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=default)
    parser.add_argument('--output', type=Path, default=Path('chassis_calibration.h'))
    args = parser.parse_args()
    camera = GroundCamera(yaml.safe_load(args.config.read_text(encoding='utf-8')))
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    # Ctrl-C 先执行停车和禁用，再关闭 ROS 上下文。
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('chassis_calibration')
    try:
        geometry = Recorder(node, camera).calibrate()
        args.output.write_text(header(geometry), encoding='utf-8')
        print('已导出', args.output, geometry, sep='\n')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
