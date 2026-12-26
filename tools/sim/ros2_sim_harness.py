#!/usr/bin/env python3
"""2027 场地闭环仿真。

--self-test 依赖 PyYAML，在 Windows 上也不导入 rclpy。
--ros2-closed-loop 在 Linux/WSL2 上拉起 mock_stm32 pty、三个 C++ 节点和本进程里的 ArenaSimNode。
--gazebo 用 Gazebo Sim 的平面运动和位姿反馈运行同一闭环，--gui 同时显示场地。
"""
from __future__ import annotations

import argparse
import csv
import errno
import json
import math
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
JETSON_ROOT = REPO_ROOT / 'Jetson'
TOOLS_ROOT = REPO_ROOT / 'tools'
SYSTEM_ROOT = JETSON_ROOT / 'src' / 'omni_system'
ROBOT_YAML = SYSTEM_ROOT / 'config' / 'robot.yaml'
SCHEMA_JSON = SYSTEM_ROOT / 'config' / 'schema.json'

# 无参 CameraProjector 的独立自检基准；ROS 闭环由 mission_params 另建同一个相机。
IMAGE_WIDTH = 1920
IMAGE_HEIGHT = 1080
CARGO_TARGET = (0.50, 0.80)
WHOLE_TARGET = (0.5077, 0.3250)
HALF_TARGET = (0.50, 0.34)

# 同一台模拟相机覆盖夹爪和远处的安全区。整区和半区共面，停靠时取两个标定目标的中点。
FX = 780.0
FY = 780.0
CX = IMAGE_WIDTH * (WHOLE_TARGET[0] + HALF_TARGET[0]) / 2
CY = 540.0
CAM_X = 0.05
CAM_Y = 0.0
CAM_Z = 0.25
CAM_PITCH = math.atan2(CAM_Z, 0.52 - CAM_X) + math.atan2(
    CY - IMAGE_HEIGHT * (WHOLE_TARGET[1] + HALF_TARGET[1]) / 2, FY)
ZONE_NEAR = 1.17
ZONE_FAR = 1.47
ZONE_HALF_WIDTH = 0.30

ARENA_HALF_M = 1.50
POSE_CLAMP_M = 1.40
BLOCK_CLAMP_M = 1.45
ROBOT_RADIUS_M = 0.160
BLOCK_RADIUS_M = 0.028
SLIP_CAP_M = 0.03
SLIP_RATE_MPS = 0.06
STATIONARY_SPEED_MPS = 0.02
STATIONARY_WZ = 0.05
STATIONARY_LIMIT_S = 15.0
DEFAULT_MAX_TARGETS_PER_TRIP = 3
GRIPPER_CLOSED_DEG = -25.0
CORRAL_X = (0.08, 0.20)
CORRAL_Y = 0.035

CLASS_GREEN = '0'
CLASS_BLUE = '1'
CLASS_BLACK = '2'
CLASS_ORANGE = '3'
INITIAL_CLASS_COUNTS = {
    CLASS_GREEN: 8,
    CLASS_BLUE: 4,
    CLASS_BLACK: 4,
    CLASS_ORANGE: 4,
}

ZONE1_START = (-1.35, 1.35, math.radians(-45.0))
ZONE1_SAFE = (-0.80, 0.0, math.pi)
ZONE1_LEFT_LATERAL = 0.155
ZONE1_RIGHT_LATERAL = -0.155

TRAJECTORY_COLUMNS = (
    'elapsed_s', 'state', 'detail', 'x_m', 'y_m', 'yaw_rad',
    'vx_mps', 'vy_mps', 'wz_rad_s', 'arena_x_m', 'arena_y_m', 'arena_yaw_rad',
    'gripper_deg', 'held_count', 'deliveries', 'imu_ready', 'raw_yaw_rad', 'gyro_z_rad_s',
)

# 安装布局来自各包 CMakeLists。target_tracker_node 合并了跟踪与选块，由 perception_node --role tracker 启动。
NODE_LAYOUT = (
    ('chassis_node', 'omni_control', 'chassis_node', ()),
    ('target_tracker_node', 'omni_perception', 'perception_node', ('--role', 'tracker')),
    ('mission_node', 'omni_control', 'mission_node', ()),
)


def wrap_angle(rad: float) -> float:
    return math.remainder(rad, math.tau)


def clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value


def integrate_twist(x: float, y: float, yaw: float, vx: float, vy: float, wz: float, dt: float):
    """与 mock_stm32_chassis.MockChassis.integrate 相同的中点积分。vx/vy 是车体速度。"""
    dpsi = wz * dt
    mid = yaw + 0.5 * dpsi
    cosine = math.cos(mid)
    sine = math.sin(mid)
    x += (cosine * vx - sine * vy) * dt
    y += (sine * vx + cosine * vy) * dt
    return x, y, wrap_angle(yaw + dpsi)


def half_pose(safe_pose, lateral_m: float):
    """与 OmniMissionStateMachine::halfGoal 相同的半区停靠位。"""
    x_m, y_m, yaw = safe_pose
    return (
        x_m - lateral_m * math.sin(yaw),
        y_m + lateral_m * math.cos(yaw),
        yaw,
    )


class OdometryCalibrator:
    """OdometryCalibrator 的平移/航向刚体变换。只存 Δx、Δy、Δψ。"""

    def __init__(self) -> None:
        self.dx = 0.0
        self.dy = 0.0
        self.dpsi = 0.0
        self.anchored = False

    @staticmethod
    def _wrap(rad: float) -> float:
        pi = math.pi
        while rad > pi:
            rad -= 2.0 * pi
        while rad < -pi:
            rad += 2.0 * pi
        return rad

    def anchor_full_pose(self, raw, known) -> None:
        self.dpsi = self._wrap(known[2] - raw[2])
        cosine = math.cos(self.dpsi)
        sine = math.sin(self.dpsi)
        rotated_x = cosine * raw[0] - sine * raw[1]
        rotated_y = sine * raw[0] + cosine * raw[1]
        self.dx = known[0] - rotated_x
        self.dy = known[1] - rotated_y
        self.anchored = True

    def recalibrate_position(self, raw, known_x: float, known_y: float) -> None:
        cosine = math.cos(self.dpsi)
        sine = math.sin(self.dpsi)
        self.dx = known_x - (cosine * raw[0] - sine * raw[1])
        self.dy = known_y - (sine * raw[0] + cosine * raw[1])
        self.anchored = True

    def to_arena(self, raw):
        cosine = math.cos(self.dpsi)
        sine = math.sin(self.dpsi)
        return (
            cosine * raw[0] - sine * raw[1] + self.dx,
            sine * raw[0] + cosine * raw[1] + self.dy,
            self._wrap(raw[2] + self.dpsi),
        )


class CameraProjector:
    """车体坐标到图像。默认参数是独立自检基准；闭环相机由 mission_params 构造。"""

    def __init__(
        self,
        image_width: int = IMAGE_WIDTH,
        image_height: int = IMAGE_HEIGHT,
        fx: float = FX,
        fy: float = FY,
        cx: float = CX,
        cy: float = CY,
        cam_x: float = CAM_X,
        cam_y: float = CAM_Y,
        cam_z: float = CAM_Z,
        pitch: float = CAM_PITCH,
        cargo_height: float = 0.03,
    ) -> None:
        self.image_width = float(image_width)
        self.image_height = float(image_height)
        self.fx = float(fx)
        self.fy = float(fy)
        self.cx = float(cx)
        self.cy = float(cy)
        self.cam_x = float(cam_x)
        self.cam_y = float(cam_y)
        self.cam_z = float(cam_z)
        self.cargo_height = float(cargo_height)
        self.sine = math.sin(pitch)
        self.cosine = math.cos(pitch)

    def cargo_body_point(self):
        # 块心所在平面由 camera.cargo_center_height_m 给出，反投影到货物目标像素。
        return self.inverse_ground(CARGO_TARGET[0], CARGO_TARGET[1], self.cargo_height)

    def inverse_ground(self, norm_x: float, norm_y: float, z_plane: float):
        x_opt = (norm_x * self.image_width - self.cx) / self.fx
        y_opt = (norm_y * self.image_height - self.cy) / self.fy
        direction_x = y_opt * (-self.sine) + self.cosine
        direction_y = -x_opt
        direction_z = y_opt * (-self.cosine) - self.sine
        if abs(direction_z) < 1e-9:
            return None
        travel = (z_plane - self.cam_z) / direction_z
        if travel <= 0.0:
            return None
        return (
            self.cam_x + travel * direction_x,
            self.cam_y + travel * direction_y,
            z_plane,
        )

    def project_robot(self, x_m: float, y_m: float, z_m: float):
        point_x = x_m - self.cam_x
        point_y = y_m - self.cam_y
        point_z = z_m - self.cam_z
        optical_x = -point_y
        optical_y = -self.sine * point_x - self.cosine * point_z
        optical_z = self.cosine * point_x - self.sine * point_z
        if optical_z <= 1e-4:
            return None
        pixel_u = self.fx * optical_x / optical_z + self.cx
        pixel_v = self.fy * optical_y / optical_z + self.cy
        return (
            pixel_u / self.image_width,
            pixel_v / self.image_height,
            pixel_u,
            pixel_v,
            optical_z,
        )

    def project_world(self, point, pose):
        robot = world_to_robot(point, pose)
        return self.project_robot(robot[0], robot[1], robot[2])

    def cargo_box(self, point, pose):
        image = self.project_world(point, pose)
        if image is None:
            return None
        _, _, u, v, depth = image
        size = max(8.0, self.fx * 0.05 / depth)
        radius = size / 2
        if (u + radius <= 0 or u - radius >= self.image_width or
                v + radius <= 0 or v - radius >= self.image_height):
            return None
        return u, v, size


def camera_from_mission_params(params) -> CameraProjector:
    """用 mission_node 实收参数构造闭环仿真相机。"""
    return CameraProjector(
        image_width=params['image_width'],
        image_height=params['image_height'],
        fx=params['camera_fx_px'],
        fy=params['camera_fy_px'],
        cx=params['camera_cx_px'],
        cy=params['camera_cy_px'],
        cam_x=params['camera_x_m'],
        cam_y=params['camera_y_m'],
        cam_z=params['camera_z_m'],
        pitch=params['camera_pitch_rad'],
        cargo_height=params['cargo_center_height_m'],
    )


def world_to_robot(point, pose):
    dx = point[0] - pose[0]
    dy = point[1] - pose[1]
    cosine = math.cos(pose[2])
    sine = math.sin(pose[2])
    return (
        cosine * dx + sine * dy,
        -sine * dx + cosine * dy,
        point[2],
    )


def robot_to_world(point, pose):
    cosine = math.cos(pose[2])
    sine = math.sin(pose[2])
    return (
        pose[0] + cosine * point[0] - sine * point[1],
        pose[1] + sine * point[0] + cosine * point[1],
        point[2],
    )


def projective_center(points):
    """四边形对角线交点，与 field_geometry::projectiveCenter 相同。"""
    if len(points) != 4:
        return None
    ax = points[2][0] - points[0][0]
    ay = points[2][1] - points[0][1]
    bx = points[3][0] - points[1][0]
    by = points[3][1] - points[1][1]
    denominator = ax * by - ay * bx
    scale = math.hypot(ax, ay) * math.hypot(bx, by)
    if not math.isfinite(scale) or scale == 0.0 or abs(denominator) <= scale * 1e-9:
        return None
    dx = points[1][0] - points[0][0]
    dy = points[1][1] - points[0][1]
    t_param = (dx * by - dy * bx) / denominator
    u_param = (dx * ay - dy * ax) / denominator
    if not all(math.isfinite(value) for value in (t_param, u_param)):
        return None
    if t_param < 0.0 or t_param > 1.0 or u_param < 0.0 or u_param > 1.0:
        return None
    return (points[0][0] + t_param * ax, points[0][1] + t_param * ay)


def convex_quad(points) -> bool:
    if len(points) != 4:
        return False
    quad = []
    for point in points:
        x_m = float(point[0])
        y_m = float(point[1])
        if not math.isfinite(x_m) or not math.isfinite(y_m):
            return False
        quad.append((x_m, y_m))
    diagonal = 0.0
    for i in range(4):
        for j in range(i + 1, 4):
            diagonal = max(diagonal, math.hypot(quad[i][0] - quad[j][0], quad[i][1] - quad[j][1]))
    if not math.isfinite(diagonal) or diagonal <= 0.0:
        return False
    normalized = [((point[0] - quad[0][0]) / diagonal, (point[1] - quad[0][1]) / diagonal) for point in quad]
    sign = 0
    double_area = 0.0
    for i in range(4):
        a_pt = normalized[i]
        b_pt = normalized[(i + 1) % 4]
        c_pt = normalized[(i + 2) % 4]
        edge_x = b_pt[0] - a_pt[0]
        edge_y = b_pt[1] - a_pt[1]
        next_x = c_pt[0] - b_pt[0]
        next_y = c_pt[1] - b_pt[1]
        if math.hypot(edge_x, edge_y) <= 1e-9:
            return False
        cross = edge_x * next_y - edge_y * next_x
        if abs(cross) <= 1e-12:
            return False
        turn = 1 if cross > 0.0 else -1
        if sign != 0 and turn != sign:
            return False
        sign = turn
        double_area += a_pt[0] * b_pt[1] - b_pt[0] * a_pt[1]
    return abs(double_area) * 0.5 > 1e-12


def observation_valid(corners, left_region, right_region, split_line) -> bool:
    """field_geometry::validObservation 的接收条件。角点允许落在画面外。"""

    def plane_quad(points) -> bool:
        if not points:
            return True
        if len(points) != 4 or not convex_quad(points):
            return False
        return all(len(point) < 3 or point[2] == 0.0 for point in points)

    if not plane_quad(corners) or not plane_quad(left_region) or not plane_quad(right_region):
        return False
    have_left = len(left_region) == 4
    have_right = len(right_region) == 4
    if not have_left and not have_right:
        return len(corners) == 4 and len(split_line) == 0
    if len(split_line) != 2:
        return False
    top, bottom = split_line
    if top[0] == bottom[0] and top[1] == bottom[1]:
        return False
    dx = bottom[0] - top[0]
    dy = bottom[1] - top[1]

    def side_of(point) -> float:
        return dx * (point[1] - top[1]) - dy * (point[0] - top[0])

    def same(a_pt, b_pt) -> bool:
        return a_pt[0] == b_pt[0] and a_pt[1] == b_pt[1]

    if have_left:
        if not (same(top, left_region[1]) and same(bottom, left_region[2]) and side_of(left_region[0]) > 0.0):
            return False
    if have_right:
        if not (same(top, right_region[0]) and same(bottom, right_region[3]) and side_of(right_region[1]) < 0.0):
            return False
    return True


class FieldLandmark:
    """安全区内沿固定在场地上。左右区域共用同一条中线，远边在正对时水平。"""

    def __init__(self, own_negative_x: bool, camera: CameraProjector | None = None) -> None:
        self.camera = camera if camera is not None else CameraProjector()
        sign = -1 if own_negative_x else 1
        far = sign * ZONE_FAR
        near = sign * ZONE_NEAR
        left = sign * ZONE_HALF_WIDTH
        self.whole = (
            (far, left, 0.0), (far, -left, 0.0),
            (near, -left, 0.0), (near, left, 0.0),
        )
        self.left = (self.whole[0], (far, 0.0, 0.0), (near, 0.0, 0.0), self.whole[3])
        self.right = (self.left[1], self.whole[1], self.whole[2], self.left[2])

    def project_corners(self, corners, pose):
        projected = []
        for corner in corners:
            image = self.camera.project_world(corner, pose)
            if image is None:
                return []
            projected.append((image[0], image[1], 0.0))
        # 允许部分角点出画，中心不可见的区域不提供伺服信号。
        center = projective_center(projected)
        if center is None or not (0 <= center[0] <= 1 and 0 <= center[1] <= 1):
            return []
        return projected


def in_supply_zone(x_m: float, y_m: float, negative_x: bool) -> bool:
    # 紫色安全区内侧地面：|x| 从 1.17 m 到 1.47 m。
    depth = -x_m if negative_x else x_m
    return abs(y_m) <= ZONE_HALF_WIDTH and ZONE_NEAR <= depth <= ZONE_FAR


def in_any_supply_zone(x_m: float, y_m: float) -> bool:
    return in_supply_zone(x_m, y_m, True) or in_supply_zone(x_m, y_m, False)


def in_opponent_safe(x_m: float, y_m: float, own_negative_x: bool) -> bool:
    # 与 clampArenaGoal 相同：对方中段 x 超过 0.85 m 且 |y| < 0.50 m。
    if abs(y_m) >= 0.50:
        return False
    if own_negative_x:
        return x_m > 0.85
    return x_m < -0.85


def out_of_arena(x_m: float, y_m: float) -> bool:
    return abs(x_m) > ARENA_HALF_M or abs(y_m) > ARENA_HALF_M


class Referee:
    """独立裁判。组合规则看整爪，计件只看正确落点。"""

    def __init__(
        self,
        own_negative_x: bool,
        max_targets_per_trip: int = DEFAULT_MAX_TARGETS_PER_TRIP,
        first_trip_single_green: bool = True,
    ) -> None:
        self.own_negative_x = own_negative_x
        self.max_targets_per_trip = max_targets_per_trip
        self.first_trip_single_green = first_trip_single_green
        self.violations = []
        self.deliveries = 0
        self.supply_deliveries = 0
        self.mission_deliveries = 0
        self.saw_realign = False
        self.saw_repeat = False
        self.skipped_align = False
        self._previous_state = None
        self.trip_subsequent = False
        self.started = False
        self.max_stationary_s = 0.0
        self._stationary_s = 0.0
        self._seen = set()

    def observe_mission(
        self, deliveries: int, detail: str, left_half_visits: int = 0, right_half_visits: int = 0
    ) -> None:
        self.mission_deliveries = deliveries
        # 半区和整框均须实际完成视觉校准，超时不算。
        if detail == 'odom_realigned':
            self.saw_realign = True
        if max(left_half_visits, right_half_visits) >= 2:
            self.saw_repeat = True

    def observe_mission_state(self, state: str, context: dict | None = None) -> None:
        if state == 'VISUAL_RELEASE_RETREAT' and self._previous_state not in (
                'ALIGN_SAFE_HALF_ZONE', 'VISUAL_RELEASE_RETREAT'):
            self.skipped_align = True
            self.violate('ALIGN_SKIPPED', 'release phase entered without half alignment', context)
        self._previous_state = state
        if state in ('MISSION_COMPLETE', 'FAULT_RECOVERY') or (self.started and state == 'IDLE'):
            self.violate('MISSION_STOP', f'autonomous mission entered {state}', context)
        elif state and state != 'IDLE':
            self.started = True

    def passed(self, minimum: int) -> bool:
        return (
            self.deliveries >= minimum
            and self.mission_deliveries == self.deliveries
            and self.saw_realign
            and self.saw_repeat
            and not self.skipped_align
            and not self.violations
        )

    def violate(self, rule: str, message: str, context: dict | None = None) -> None:
        key = (rule, message)
        if key in self._seen:
            return
        self._seen.add(key)
        item = {'rule': rule, 'message': message}
        if not self.violations and context:
            item.update(context)
        self.violations.append(item)

    def correct_half(self, class_id: str, y_m: float) -> bool:
        # 从车头正对己方安全区看，红方左侧为 -Y，蓝方左侧为 +Y。
        lateral = -y_m if self.own_negative_x else y_m
        if class_id in (CLASS_GREEN, CLASS_BLACK):
            return lateral > 0
        if class_id == CLASS_ORANGE:
            return lateral < 0
        return False

    def observe_release(
        self, held, correct_landings, kind: str = 'delivery', context: dict | None = None
    ) -> None:
        """held 是整爪释放的类别；correct_landings 是落点和半区都正确的子集。"""
        if not held or kind != 'delivery':
            return
        greens = held.count(CLASS_GREEN)
        blues = held.count(CLASS_BLUE)
        blacks = held.count(CLASS_BLACK)
        oranges = held.count(CLASS_ORANGE)
        total = len(held)
        supply = greens + blacks
        if blues:
            self.violate('BLUE_SAFE', 'blue block left the gripper during delivery', context)
        if not self.trip_subsequent:
            # Rule 10：首趟只能放绿；开关打开时只能是一块绿。
            if self.first_trip_single_green:
                valid_first = greens == 1 and blacks == 0 and oranges == 0 and total == 1
                message = 'trip 1 must deliver a single green to the supply zone'
            else:
                valid_first = greens >= 1 and blacks == 0 and oranges == 0
                message = 'trip 1 must deliver green only'
            if not valid_first:
                self.violate('R10', message, context)
            self.trip_subsequent = True
        elif oranges:
            # Rule 12：橙色必须单独一件。
            if oranges != 1 or total != 1:
                self.violate('R12', 'orange must be delivered alone', context)
        if oranges == 0 and self.max_targets_per_trip > 0 and supply > self.max_targets_per_trip:
            # Rule 11：绿加黑单趟不超过配置上限。
            self.violate(
                'R11', f'per-trip supply count must be <= {self.max_targets_per_trip}', context)

        counted = [item for item in correct_landings
                   if item in (CLASS_GREEN, CLASS_BLACK, CLASS_ORANGE)]
        self.deliveries += len(counted)
        self.supply_deliveries += sum(
            1 for item in counted if item in (CLASS_GREEN, CLASS_BLACK))

    def observe_blocks(self, blocks, context: dict | None = None) -> None:
        for block in blocks:
            if block.class_id != CLASS_BLUE:
                continue
            if out_of_arena(block.x, block.y):
                self.violate('BLUE_OUT', 'blue block left the arena', context)
            elif in_any_supply_zone(block.x, block.y):
                self.violate('BLUE_SAFE', 'blue block entered a safe zone', context)

    def observe_robot(
        self, x_m: float, y_m: float, vx: float, vy: float, wz: float, dt: float,
        context: dict | None = None,
    ) -> None:
        if in_opponent_safe(x_m, y_m, self.own_negative_x):
            self.violate('OPPONENT_SAFE', 'robot entered the opponent safe zone', context)
        moving = math.hypot(vx, vy) >= STATIONARY_SPEED_MPS or abs(wz) >= STATIONARY_WZ
        if moving or dt <= 0.0:
            self._stationary_s = 0.0
            return
        self._stationary_s += dt
        if self._stationary_s > self.max_stationary_s:
            self.max_stationary_s = self._stationary_s
        if self._stationary_s >= STATIONARY_LIMIT_S:
            self.violate('STATIONARY', 'stationary time reached 15 s', context)


class Block:
    def __init__(self, x_m: float, y_m: float, class_id: str) -> None:
        self.x = x_m
        self.y = y_m
        self.class_id = class_id


def initial_blocks():
    classes = (
        [CLASS_GREEN] * INITIAL_CLASS_COUNTS[CLASS_GREEN]
        + [CLASS_BLUE] * INITIAL_CLASS_COUNTS[CLASS_BLUE]
        + [CLASS_BLACK] * INITIAL_CLASS_COUNTS[CLASS_BLACK]
        + [CLASS_ORANGE] * INITIAL_CLASS_COUNTS[CLASS_ORANGE]
    )
    blocks = []
    spacing = 0.09
    for index, class_id in enumerate(classes):
        col = index % 5
        row = index // 5
        blocks.append(Block((col - 2) * spacing, (row - 1.5) * spacing, class_id))
    return blocks


class ArenaWorld:
    """场地真值来自 Gazebo 或本地积分。mock 的原始里程计始终从 (0, 0, 0) 另算。"""

    def __init__(self, start_pose, own_negative_x: bool, limits=None, *, continuous_feed=False) -> None:
        self.gazebo = None
        self.true_x = start_pose[0]
        self.true_y = start_pose[1]
        self.true_yaw = start_pose[2]
        self.continuous_feed = continuous_feed
        self.blocks = [Block(0.0, 0.0, CLASS_GREEN)] if continuous_feed else initial_blocks()
        self.gripped_names = []
        self.held = []
        self.gripper_deg = 0.0
        self._gripper_closed = False
        self.state_name = 'IDLE'
        self.detail = ''
        self._slip_episode = None
        self._slip_used = 0.0
        self._slip_direction = (1.0, 0.0)
        self._release_kind = 'delivery'
        limits = limits or {}
        self.parallel_tol_rad = limits.get('zone_parallel_tol_rad', math.radians(2.0))
        self.referee = Referee(
            own_negative_x,
            limits.get('max_targets_per_trip', DEFAULT_MAX_TARGETS_PER_TRIP),
            bool(limits.get('first_trip_single_green', True)),
        )
        self.releases = []
        self.own_negative_x = own_negative_x
        # 机械夹位是物理真值，不随视觉相机配置变化。
        cargo = CameraProjector().cargo_body_point()
        self.held_body_x = cargo[0]
        self.last_stamp_ms = None
        self.elapsed_s = 0.0
        self.wall_elapsed_s = None
        self.distance_m = 0.0
        self.center_error_m = None
        self.max_radius_m = 0.0
        self.first_search_start_s = None
        self.first_search_duration_s = None
        self.first_search_rotation_rad = 0.0
        self.first_search_turn_rad = 0.0
        self.first_fix_error_m = None

    def set_mission(self, state_name: str, detail: str) -> None:
        if self.center_error_m is None and state_name in ('SCATTER_PILE', 'SEARCH_AND_SERVO_CARGO'):
            self.center_error_m = math.hypot(self.true_x, self.true_y)
        if self.first_search_start_s is None and state_name == 'NAV_TO_SAFE_ZONE':
            self.first_search_start_s = self.elapsed_s
        if self.first_search_start_s is not None and self.first_search_duration_s is None:
            if state_name == 'ALIGN_SAFE_HALF_ZONE' or detail == 'approach_whole':
                self.first_search_duration_s = self.elapsed_s - self.first_search_start_s
        if state_name == 'ROI_FAIL_RECOVERY':
            self._release_kind = 'discard'
        elif state_name == 'VISUAL_RELEASE_RETREAT':
            self._release_kind = 'delivery'
        self.state_name = state_name or ''
        self.detail = detail or ''

    def body_to_world(self, body_x: float, body_y: float):
        cosine = math.cos(self.true_yaw)
        sine = math.sin(self.true_yaw)
        return (
            self.true_x + cosine * body_x - sine * body_y,
            self.true_y + sine * body_x + cosine * body_y,
        )

    def world_to_body(self, x_m: float, y_m: float):
        return world_to_robot((x_m, y_m, 0.0), (self.true_x, self.true_y, self.true_yaw))

    def _violation_context(self) -> dict:
        elapsed = self.wall_elapsed_s if self.wall_elapsed_s is not None else self.elapsed_s
        return {
            'elapsed_s': round(float(elapsed), 3),
            'state': self.state_name,
            'detail': self.detail,
            'robot_pose': [round(self.true_x, 3), round(self.true_y, 3), round(self.true_yaw, 3)],
        }

    def _in_corral(self, block: Block) -> bool:
        body = self.world_to_body(block.x, block.y)
        return CORRAL_X[0] <= body[0] <= CORRAL_X[1] and abs(body[1]) <= CORRAL_Y

    def loose_blocks_in_roi(self, camera, params):
        """仅用于回放，定位画面中仍在爪外的块。"""
        loose = []
        cargo_z = camera.cargo_height
        for block in self.blocks:
            x, y, _ = self.world_to_body(block.x, block.y)
            image = camera.project_robot(x, y, cargo_z)
            if image is None:
                continue
            u, v = image[:2]
            if (params['roi_x'] <= u <= params['roi_x'] + params['roi_w'] and
                    params['roi_y'] <= v <= params['roi_y'] + params['roi_h']):
                loose.append({'class_id': block.class_id, 'body_m': [x, y], 'image_norm': [u, v]})
        return loose

    def _scatter(self, dt: float) -> None:
        if self.state_name != 'SCATTER_PILE':
            return
        for index, block in enumerate(self.blocks):
            dx = block.x - self.true_x
            dy = block.y - self.true_y
            dist = math.hypot(dx, dy)
            goal = 0.28 + (index % 6) * 0.06
            if dist >= goal or dist > 0.70:
                continue
            if dist < 1e-4:
                angle = (index + 1) * (math.tau / max(1, len(self.blocks)))
                dx = math.cos(angle)
                dy = math.sin(angle)
                step = min(0.40 * dt, goal)
                block.x += step * dx
                block.y += step * dy
                continue
            step = min(0.40 * dt, goal - dist)
            block.x += step * dx / dist
            block.y += step * dy / dist

    def _separate_robot(self) -> None:
        min_dist = ROBOT_RADIUS_M + BLOCK_RADIUS_M
        for block in self.blocks:
            if self._in_corral(block):
                continue
            dx = block.x - self.true_x
            dy = block.y - self.true_y
            dist = math.hypot(dx, dy)
            if dist >= min_dist:
                continue
            if dist < 1e-6:
                dx, dy, dist = 1.0, 0.0, 1.0
            block.x = self.true_x + dx / dist * min_dist
            block.y = self.true_y + dy / dist * min_dist

    def _clamp_blocks(self) -> None:
        # 在约束落点前判罚，避免越界蓝块被移回场内后漏判。
        self.referee.observe_blocks(self.blocks, self._violation_context())
        for block in self.blocks:
            block.x = clamp(block.x, -BLOCK_CLAMP_M, BLOCK_CLAMP_M)
            block.y = clamp(block.y, -BLOCK_CLAMP_M, BLOCK_CLAMP_M)

    def _slip_hot(self, vx: float, wz: float) -> bool:
        if self.state_name == 'SCATTER_PILE' or self.detail == 'release_approach':
            return True
        if self.state_name == 'VISUAL_RELEASE_RETREAT' and vx > 0.15:
            return True
        return abs(wz) >= 1.5

    def _apply_slip(self, vx: float, wz: float, dt: float) -> None:
        # 打滑只加在真实位姿上。mock 的原始里程计不加。每段高速动作最多 0.03 m。
        episode = self.state_name if self._slip_hot(vx, wz) else ''
        if episode != self._slip_episode:
            self._slip_episode = episode
            self._slip_used = 0.0
            if episode:
                # 每段打滑沿进入该段时的车头方向，红蓝区镜像一致。
                self._slip_direction = (math.cos(self.true_yaw), math.sin(self.true_yaw))
        if not episode:
            return
        step = min(SLIP_CAP_M - self._slip_used, SLIP_RATE_MPS * dt)
        if step <= 0.0:
            return
        self.true_x += step * self._slip_direction[0]
        self.true_y += step * self._slip_direction[1]
        self._slip_used += step

    def _capture(self) -> None:
        caught = []
        kept = []
        for block in self.blocks:
            if block.class_id != CLASS_BLUE and self._in_corral(block):
                caught.append(block)
            else:
                kept.append(block)
        caught.sort(key=lambda block: abs(self.world_to_body(block.x, block.y)[1]))
        self.blocks = kept
        self.held.extend(block.class_id for block in caught)

    def _release(self, measured=None) -> None:
        if not self.held:
            return
        held = list(self.held)
        kind = self._release_kind
        is_delivery = kind == 'delivery'
        context = self._violation_context()
        if is_delivery and self.state_name == 'VISUAL_RELEASE_RETREAT':
            # 开爪时按模拟车真值复核平行度，不能只看状态机报告的对准结果。
            heading = math.pi if self.own_negative_x else 0.0
            if abs(wrap_angle(self.true_yaw - heading)) > self.parallel_tol_rad:
                self.referee.violate('RELEASE_YAW', 'vehicle not parallel to the safe zone', context)
        correct_landings = []
        landings = []
        count = len(self.held)
        for index, class_id in enumerate(self.held):
            # 位置按实体名匹配。缺帧时仅估算该物块，不挪用其他物块的落点。
            position = None if measured is None else measured.get(self.gripped_names[index])
            if position is None:
                offset_y = (index - (count - 1) / 2.0) * 0.05
                world_x, world_y = self.body_to_world(0.22, offset_y)
                if measured is None:
                    self.blocks.append(Block(world_x, world_y, class_id))
            else:
                world_x, world_y = position[:2]
            inside = in_supply_zone(world_x, world_y, self.own_negative_x)
            correct = is_delivery and inside and self.referee.correct_half(class_id, world_y)
            landings.append({
                'class_id': class_id, 'x_m': world_x, 'y_m': world_y,
                'in_zone': inside, 'correct_half': correct,
            })
            if correct:
                correct_landings.append(class_id)
            elif is_delivery and inside and class_id != CLASS_BLUE:
                self.referee.violate(
                    'WRONG_HALF', f'class {class_id} landed in the wrong half', context)
        self.held = []
        if measured is None:
            self._clamp_blocks()
        self.referee.observe_release(held, correct_landings, kind, context)
        # 持续供料试验只改变场地输入。投放成功且堆区已空才补料，不改计数和裁判规则。
        if self.continuous_feed and correct_landings and not any(abs(b.x) < 0.8 for b in self.blocks):
            self.blocks.extend([Block(-0.035, 0.0, CLASS_GREEN), Block(0.025, 0.0, CLASS_BLACK)])
        self.releases.append({
            'state': self.state_name,
            'detail': self.detail,
            'kind': kind,
            'held': held,
            'pose': [self.true_x, self.true_y, self.true_yaw],
            'landings': landings,
            'deliveries': self.referee.deliveries,
        })

    def update_gripper(self) -> None:
        closed = self.gripper_deg <= GRIPPER_CLOSED_DEG
        if closed and not self._gripper_closed:
            self._capture()
        elif self._gripper_closed and not closed:
            self._release()
        self._gripper_closed = closed

    def step_telemetry(self, stamp_ms: int, vx: float, vy: float, wz: float) -> None:
        # 遥测约 100 Hz，视觉约 20 Hz。用下位机时钟保留定时器抖动期间的位移。
        if self.last_stamp_ms is not None:
            dt_ms = (stamp_ms - self.last_stamp_ms) & 0xFFFFFFFF
            if dt_ms >= 0x80000000:
                self.referee.violate('TELEMETRY_ORDER', 'STM32 timestamp moved backwards',
                                     self._violation_context())
                return
            if dt_ms:
                self.step(vx, vy, wz, dt_ms / 1000.0)
        self.last_stamp_ms = stamp_ms

    def step(self, vx: float, vy: float, wz: float, dt: float) -> None:
        if dt > 0.0:
            old_x, old_y = self.true_x, self.true_y
            self.elapsed_s += dt
            if self.gazebo is not None:
                self.true_x, self.true_y, self.true_yaw = self.gazebo.step(vx, vy, wz, self.gripper_deg)
            else:
                self.true_x, self.true_y, self.true_yaw = integrate_twist(
                    self.true_x, self.true_y, self.true_yaw, vx, vy, wz, dt)
                self._apply_slip(vx, wz, dt)
                self.true_x = clamp(self.true_x, -POSE_CLAMP_M, POSE_CLAMP_M)
                self.true_y = clamp(self.true_y, -POSE_CLAMP_M, POSE_CLAMP_M)
            self.distance_m += math.hypot(self.true_x - old_x, self.true_y - old_y)
            if self.center_error_m is not None:
                self.max_radius_m = max(self.max_radius_m, math.hypot(self.true_x, self.true_y))
            if self.first_search_start_s is not None and self.first_search_duration_s is None:
                self.first_search_rotation_rad += abs(wz) * dt
                self.first_search_turn_rad += wz * dt
            if self.gazebo is not None and self.gazebo.wheel_geometry:
                _, block_positions = self.gazebo.snapshot_state()
                self.observe_physical_blocks(block_positions)
            else:
                self._scatter(dt)
                self._separate_robot()
                self._clamp_blocks()
                self.update_gripper()
        self.referee.observe_robot(
            self.true_x, self.true_y, vx, vy, wz, dt, self._violation_context())

    def observe_physical_blocks(self, positions):
        # 真值只供裁判、日志和回放。夹持靠碰撞维持，严禁重设物块位姿。
        closed = self.gripper_deg <= GRIPPER_CLOSED_DEG
        if self._gripper_closed and not closed:
            self._release(positions)
        self._gripper_closed = closed
        self.blocks = []
        self.gripped_names = []
        self.held = []
        for name, (x, y, z) in positions.items():
            kind = name.split('_')[1]
            forward, left, _ = self.world_to_body(x, y)
            if closed and 0.17 <= forward <= 0.27 and abs(left) < 0.045 and z < 0.08:
                self.gripped_names.append(name)
                self.held.append(kind)
            else:
                self.blocks.append(Block(x, y, kind))
        self.referee.observe_blocks(self.blocks, self._violation_context())


def calibrate_physical_camera(compiled):
    # 仿真按同一视场降采样，内参与任务、选目标节点的像素尺寸一起缩放。
    params = compiled['mission_node']
    width, height = params['image_width'] // 2, params['image_height'] // 2
    params.update(image_width=width, image_height=height,
                  camera_fx_px=params['camera_fx_px']/2, camera_fy_px=params['camera_fy_px']/2,
                  camera_x_m=0.115, camera_cx_px=width/2, camera_cy_px=height/2,
                  gripper_roi_x_min_m=0.17, gripper_roi_x_max_m=0.27)
    detector = compiled['detect_node']
    detector.update(camera_width=width, camera_height=height)
    for key in ('camera_fx_px', 'camera_fy_px', 'camera_cx_px', 'camera_cy_px',
                'camera_z_m', 'camera_pitch_rad'):
        detector[key] = params[key]
    # 闭爪前缘在 0.27 m，先停在块前张爪，再推进至夹口中心。
    approach = 0.32
    params['grasp_advance_duration_s'] = (approach - 0.217) / params['grasp_advance_speed_mps']
    camera = camera_from_mission_params(params)
    for target, distance, height in [('cargo', approach, 0.028), ('whole', 0.52, 0),
                                     ('left_half', 0.52, 0), ('right_half', 0.52, 0)]:
        u, v = camera.project_robot(distance, 0, height)[:2]
        params[target + '_target_x'] = u
        params[target + '_target_y'] = v
    tracker = compiled['target_tracker_node']
    shared_fields = ('image_width', 'image_height', 'cargo_center_height_m', 'cargo_lateral_gate_norm', 'cargo_align_tol_y',
                     'grasp_advance_speed_mps', 'grasp_advance_duration_s')
    for key in tracker.keys() & params.keys():
        if key in shared_fields or key.startswith(('camera_', 'cargo_target_', 'gripper_roi_')):
            tracker[key] = params[key]


def format_ros_scalar(value):
    # rcl 把不带小数点的数当成整数。双精度参数必须写出小数点。
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        text = f'{value:.8f}'.rstrip('0').rstrip('.')
        if text in ('', '-', '-0'):
            text = '0'
        if '.' not in text:
            text += '.0'
        return text
    if isinstance(value, str):
        return json.dumps(value)
    raise TypeError(f'unsupported ROS parameter value {value!r}')


def format_ros_value(value) -> str:
    if isinstance(value, (list, tuple)):
        return '[' + ', '.join(format_ros_scalar(item) for item in value) + ']'
    return format_ros_scalar(value)


def format_ros_params_yaml(compiled: dict) -> str:
    """每个节点名下只放 ros__parameters。一维列表写成一行。"""
    lines = []
    for node_name in sorted(compiled):
        params = compiled[node_name]
        if lines:
            lines.append('')
        lines.append(f'{node_name}:')
        lines.append('  ros__parameters:')
        for key in sorted(params):
            lines.append(f'    {key}: {format_ros_value(params[key])}')
    lines.append('')
    return '\n'.join(lines)


def import_config_loader():
    system_pkg = str(SYSTEM_ROOT)
    if system_pkg not in sys.path:
        sys.path.insert(0, system_pkg)
    from omni_system.config_loader import compile_node_params, load_and_validate
    return load_and_validate, compile_node_params


def compiled_params(zone: str, serial_device: str | None = None, safe_zone: str = '') -> dict:
    load_and_validate, compile_node_params = import_config_loader()
    compiled = compile_node_params(
        load_and_validate(ROBOT_YAML, SCHEMA_JSON),
        workspace_root=JETSON_ROOT,
        departure_zone_override=zone,
        safe_zone_override=safe_zone,
    )
    if serial_device is not None:
        compiled['chassis_node']['serial_device'] = serial_device
    return compiled


def executable_path(install_prefix: Path, package: str, executable: str) -> Path:
    return install_prefix / package / 'lib' / package / executable


def _stop_process(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    if os.name == 'nt':
        proc.terminate()
    else:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            proc.terminate()
    try:
        proc.wait(timeout=2.0)
    except subprocess.TimeoutExpired:
        if os.name == 'nt':
            proc.kill()
        else:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                proc.kill()
        try:
            proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            pass


def _read_pty_path(stream, timeout_s: float) -> str:
    import selectors
    selector = selectors.DefaultSelector()
    selector.register(stream, selectors.EVENT_READ)
    buffer = bytearray()
    deadline = time.monotonic() + timeout_s
    try:
        while time.monotonic() < deadline:
            events = selector.select(max(0.0, deadline - time.monotonic()))
            if not events:
                break
            chunk = os.read(stream.fileno(), 256)
            if not chunk:
                break
            buffer.extend(chunk)
            if b'\n' in buffer:
                line, _, _ = bytes(buffer).partition(b'\n')
                return line.decode().strip()
    finally:
        selector.close()
    raise TimeoutError('mock_stm32_chassis did not print a PTY slave path')


def expect(condition: bool, message: str) -> None:
    if not condition:
        raise AssertionError(message)


def class_counts(blocks) -> dict:
    counts = {CLASS_GREEN: 0, CLASS_BLUE: 0, CLASS_BLACK: 0, CLASS_ORANGE: 0}
    for block in blocks:
        counts[block.class_id] = counts.get(block.class_id, 0) + 1
    return counts


def mean_radius(blocks) -> float:
    if not blocks:
        return 0.0
    return sum(math.hypot(block.x, block.y) for block in blocks) / len(blocks)


def test_blocks_and_scatter() -> None:
    world = ArenaWorld((0.0, 0.0, 0.0), True)
    counts = class_counts(world.blocks)
    expect(len(world.blocks) == 20, f'expected 20 blocks, got {len(world.blocks)}')
    expect(counts == INITIAL_CLASS_COUNTS, f'class counts {counts}')
    before = mean_radius(world.blocks)
    world.set_mission('SCATTER_PILE', 'scattering')
    for _ in range(100):
        world.step(0.0, 0.0, 2.0, 0.02)
    after = mean_radius(world.blocks)
    expect(after > before + 0.12, f'scatter radius {before:.3f} -> {after:.3f}')
    for block in world.blocks:
        expect(abs(block.x) <= BLOCK_CLAMP_M and abs(block.y) <= BLOCK_CLAMP_M, 'block left the inner arena')
        expect(not in_any_supply_zone(block.x, block.y), 'scatter pushed a block into a safe zone')
    expect(class_counts(world.blocks) == INITIAL_CLASS_COUNTS, 'scatter changed block classes')

    # 物块与机器人中心重合时只把物块向外推，不能反向推出大段距离。
    coincident = ArenaWorld((0.0, 0.0, 0.0), True)
    coincident.blocks = [Block(0.0, 0.0, CLASS_GREEN)]
    coincident.set_mission('SCATTER_PILE', 'scattering')
    coincident._scatter(0.1)
    radius = math.hypot(coincident.blocks[0].x, coincident.blocks[0].y)
    expect(0.0 < radius <= 0.28 + 1e-9, f'coincident block moved to {radius:.3f} m')


def test_corral_and_delivery() -> None:
    world = ArenaWorld((0.0, 0.0, 0.0), True)
    world.blocks = [Block(0.14, 0.0, CLASS_GREEN), Block(0.50, 0.40, CLASS_BLUE)]
    world.gripper_deg = -50.0
    world.update_gripper()
    expect(world.held == [CLASS_GREEN], f'held {world.held}')
    expect(all(block.class_id != CLASS_GREEN for block in world.blocks), 'green stayed on the floor')
    world.true_x = -1.22
    world.true_y = -0.15
    world.true_yaw = math.pi
    world.gripper_deg = 0.0
    world.update_gripper()
    expect(world.held == [], 'gripper did not release')
    expect(world.referee.deliveries == 1, f'deliveries {world.referee.deliveries}')
    expect(world.referee.trip_subsequent, 'trip did not become subsequent')
    expect(world.referee.violations == [], f'violations {world.referee.violations}')
    released = [block for block in world.blocks if block.class_id == CLASS_GREEN]
    expect(len(released) == 1 and in_supply_zone(released[0].x, released[0].y, True), 'green missed the supply zone')
    expect(world.releases[0]['landings'][0]['in_zone'], 'valid landing missing from log')
    world.held = [CLASS_BLACK]
    world.true_y = 0.41
    world._release()
    expect(not world.releases[-1]['landings'][0]['in_zone'], 'lateral miss counted as a delivery')
    expect(world.referee.deliveries == 1, 'referee credited an out-of-zone release')
    for negative, sign, heading in [(True, -1, math.pi), (False, 1, 0.0)]:
        world = ArenaWorld((sign * 1.10, sign * 0.15, heading), negative)
        for class_id in (CLASS_GREEN, CLASS_BLACK):
            world.held = [class_id]
            world._release()
        world.true_y *= -1
        world.held = [CLASS_ORANGE]
        world._release()
        expect(world.referee.deliveries == 3, 'legal mirrored delivery rejected')
        world.held = [CLASS_BLACK]
        world._release()
        expect(world.referee.deliveries == 3, 'wrong half credited')
        expect(world.referee.violations[0]['rule'] == 'WRONG_HALF', 'wrong half not penalized')
        expect(not world.releases[-1]['landings'][0]['correct_half'], 'wrong half logged as correct')

    # 误夹恢复时开爪只是丢弃，随后正常投放才计件。
    world = ArenaWorld((0.0, 0.0, 0.0), True)
    world.blocks = []
    world.held = [CLASS_GREEN]
    world.true_x = -1.17
    world.true_y = -0.15
    world.true_yaw = math.pi
    world.set_mission('ROI_FAIL_RECOVERY', 'roi_fail_open')
    world._release()
    expect(world.referee.deliveries == 0, 'mis-grip release counted as delivery')
    expect(world.releases[-1]['kind'] == 'discard', 'mis-grip release not classified as discard')
    world.held = [CLASS_GREEN]
    world.set_mission('VISUAL_RELEASE_RETREAT', 'opening_to_release')
    world._release()
    expect(world.referee.deliveries == 1, 'delivery after mis-grip release not counted')

    # 误夹开爪不是投放，不做半区判定；独立场地越界判罚仍保留。
    wrong_half_discard = ArenaWorld((1.02, -0.15, 0.0), False)
    wrong_half_discard.blocks = []
    wrong_half_discard.held = [CLASS_GREEN]
    wrong_half_discard.set_mission('ROI_FAIL_RECOVERY', 'roi_fail_open')
    wrong_half_discard._release()
    expect(wrong_half_discard.referee.violations == [],
           f'discard release penalized as wrong half: {wrong_half_discard.referee.violations}')
    expect(wrong_half_discard.referee.deliveries == 0, 'wrong-half discard counted as delivery')
    edge_discard = ArenaWorld((1.40, 0.0, 0.0), False)
    edge_discard.blocks = []
    edge_discard.held = [CLASS_BLUE]
    edge_discard.set_mission('ROI_FAIL_RECOVERY', 'roi_fail_open')
    edge_discard._release()
    expect(any(item['rule'] == 'BLUE_OUT' for item in edge_discard.referee.violations),
           'discard skipped independent arena boundary penalty')


def test_trajectory() -> None:
    world = ArenaWorld((0.0, 0.0, 0.0), True)
    world.blocks = []
    world.step_telemetry(0xFFFFFFF0, 0.5, 0, 0)
    world.step_telemetry(44, 0.5, 0, 0)
    world.step_telemetry(44, 0.5, 0, 0)
    world.step_telemetry(84, 0.5, 0, 0)
    expect(abs(world.distance_m - 0.05) < 1e-9, 'jitter, duplicate or wrapped stamp changed distance')
    world.set_mission('SEARCH_AND_SERVO_CARGO', 'searching_cargo')
    world.set_mission('NAV_TO_SAFE_ZONE', 'roi_passed')
    world.step(0, 0, -1.0, 0.4)
    world.step(0, 0, 1.0, 0.1)
    world.set_mission('ALIGN_SAFE_HALF_ZONE', 'align_half')
    world.step(0, 0, 1.0, 0.2)
    expect(abs(world.center_error_m - 0.05) < 1e-9, 'wrong departure endpoint')
    expect(abs(world.first_search_duration_s - 0.5) < 1e-9, 'search duration includes alignment')
    expect(abs(world.first_search_rotation_rad - 0.5) < 1e-9, 'turn distance lost reversal')
    expect(abs(world.first_search_turn_rad + 0.3) < 1e-9, 'signed turn lost reversal')
    world.blocks = [Block(1.51, 0.6, CLASS_BLUE)]
    world.step(0, 0, 0, 0.01)
    expect(world.referee.violations[0]['rule'] == 'BLUE_OUT', 'out-of-bounds block clamped before judging')


def test_slip_and_calibrator() -> None:
    calibrator = OdometryCalibrator()
    raw = (0.0, 0.0, 0.0)
    calibrator.anchor_full_pose(raw, ZONE1_START)
    arena = calibrator.to_arena(raw)
    expect(abs(arena[0] - ZONE1_START[0]) < 1e-9, 'anchor x')
    expect(abs(arena[1] - ZONE1_START[1]) < 1e-9, 'anchor y')
    expect(abs(arena[2] - ZONE1_START[2]) < 1e-9, 'anchor yaw')

    world = ArenaWorld((0.0, 0.0, 0.0), True)
    world.set_mission('SCATTER_PILE', 'scattering')
    raw_x, raw_y, raw_yaw = 0.0, 0.0, 0.0
    calibrator = OdometryCalibrator()
    calibrator.anchor_full_pose((raw_x, raw_y, raw_yaw), (0.0, 0.0, 0.0))
    for _ in range(100):
        world.step(0.0, 0.0, 2.0, 0.01)
        raw_x, raw_y, raw_yaw = integrate_twist(raw_x, raw_y, raw_yaw, 0.0, 0.0, 2.0, 0.01)
    slip = math.hypot(world.true_x - raw_x, world.true_y - raw_y)
    expect(abs(slip - SLIP_CAP_M) < 1e-6, f'slip {slip}')
    mapped = calibrator.to_arena((raw_x, raw_y, raw_yaw))
    expect(math.hypot(mapped[0] - world.true_x, mapped[1] - world.true_y) > 0.02, 'slip was already in the map')
    calibrator.recalibrate_position((raw_x, raw_y, raw_yaw), world.true_x, world.true_y)
    mapped = calibrator.to_arena((raw_x, raw_y, raw_yaw))
    expect(abs(mapped[0] - world.true_x) < 1e-9, 'recalibrated x')
    expect(abs(mapped[1] - world.true_y) < 1e-9, 'recalibrated y')
    expect(abs(wrap_angle(mapped[2] - world.true_yaw)) < 1e-9, 'recalibrated yaw')

    # 红蓝区视觉投放镜像：打滑都应沿各自车头方向，前向偏移量相同。
    for yaw in (0.0, math.pi):
        world = ArenaWorld((0.0, 0.0, yaw), True)
        world.blocks = []
        world.set_mission('VISUAL_RELEASE_RETREAT', 'release_approach')
        raw_pose = (0.0, 0.0, yaw)
        for _ in range(100):
            world.step(0.25, 0.0, 0.0, 0.01)
            raw_pose = integrate_twist(*raw_pose, 0.25, 0.0, 0.0, 0.01)
        dx = world.true_x - raw_pose[0]
        dy = world.true_y - raw_pose[1]
        forward = dx * math.cos(yaw) + dy * math.sin(yaw)
        expect(abs(forward - SLIP_CAP_M) < 1e-6, f'asymmetric slip at yaw {yaw}: {forward}')


def test_camera_and_field() -> None:
    camera = CameraProjector()
    cargo = camera.cargo_body_point()
    projected = camera.project_robot(*cargo)
    expect(projected is not None, 'cargo point is behind the camera')
    norm_x, norm_y, pixel_u, pixel_v, _optical_z = projected
    expect(abs(pixel_u - CARGO_TARGET[0] * IMAGE_WIDTH) < 2.0, f'cargo u {pixel_u}')
    expect(abs(pixel_v - CARGO_TARGET[1] * IMAGE_HEIGHT) < 2.0, f'cargo v {pixel_v}')
    expect(abs(norm_x - CARGO_TARGET[0]) < 0.01, f'cargo norm x {norm_x}')
    expect(abs(norm_y - CARGO_TARGET[1]) < 0.01, f'cargo norm y {norm_y}')

    left_pose = half_pose(ZONE1_SAFE, ZONE1_LEFT_LATERAL)
    right_pose = half_pose(ZONE1_SAFE, ZONE1_RIGHT_LATERAL)
    landmark = FieldLandmark(True)
    expect(CORRAL_X[0] <= cargo[0] <= CORRAL_X[1] and abs(cargo[1]) <= CORRAL_Y, 'grasp outside gripper')
    origin = (0.0, 0.0, 0.0)
    expect(camera.cargo_box(cargo, origin) is not None, 'held block out of view')
    expect(camera.cargo_box((0.3, 1.0, camera.cargo_height), origin) is None, 'off-screen box admitted')
    expect(camera.cargo_box((-0.5, 0.0, camera.cargo_height), origin) is None, 'rear box admitted')

    def center_error(corners, pose, target):
        image = landmark.project_corners(corners, pose)
        expect(image, 'landmark left the camera frustum')
        center = projective_center([(point[0], point[1]) for point in image])
        expect(center is not None, 'projective center missing')
        return (
            abs(center[0] - target[0]),
            abs(center[1] - target[1]),
            image,
        )

    whole_u, whole_v, whole_image = center_error(landmark.whole, ZONE1_SAFE, WHOLE_TARGET)
    left_u, left_v, left_image = center_error(landmark.left, left_pose, HALF_TARGET)
    right_u, right_v, right_image = center_error(landmark.right, right_pose, HALF_TARGET)
    expect(max(whole_u, whole_v) < 0.01, f'whole target error {(whole_u, whole_v)}')
    expect(max(left_u, left_v) < 0.01, f'left half error {(left_u, left_v)}')
    expect(max(right_u, right_v) < 0.01, f'right half error {(right_u, right_v)}')
    for negative, heading in [(True, math.pi), (False, 0.0)]:
        arena = FieldLandmark(negative)
        for delta in [-0.3, 0.0, 0.3]:
            pose = (0.0, 0.0, heading + delta)
            whole = arena.project_corners(arena.whole, pose)
            left = arena.project_corners(arena.left, pose)
            right = arena.project_corners(arena.right, pose)
            expect(whole and left and right, 'missing zone at arena center')
            expect(observation_valid(whole, left, right, left[1:3]), 'inconsistent split line')
            for region in [whole, left, right]:
                slope = (region[1][1] - region[0][1]) / (region[1][0] - region[0][0])
                expect(abs(slope) < 1e-8 if delta == 0 else slope * delta > 0, 'wrong yaw sign')
        expect(not arena.project_corners(arena.whole, (0.0, 0.0, heading + math.pi)), 'zone behind camera')
    expect(observation_valid(whole_image, [], [], []), 'whole-zone observation rejected')
    split = (left_image[1], left_image[2])
    expect(observation_valid([], left_image, [], split), 'left-half observation rejected')
    split = (right_image[0], right_image[3])
    expect(observation_valid([], [], right_image, split), 'right-half observation rejected')


def test_referee() -> None:
    legal = Referee(True)
    legal.observe_release([CLASS_GREEN], [CLASS_GREEN])
    legal.observe_release([CLASS_GREEN, CLASS_BLACK], [CLASS_GREEN, CLASS_BLACK])
    legal.observe_release([CLASS_ORANGE], [CLASS_ORANGE])
    legal.observe_robot(-0.8, 0.0, 0.2, 0.0, 0.0, 0.2)
    legal.observe_robot(-0.8, 0.0, 0.0, 0.0, 0.0, 1.0)
    legal.observe_robot(-0.8, 0.0, 0.3, 0.0, 0.0, 0.2)
    legal.observe_blocks([Block(0.2, 0.2, CLASS_BLUE)])
    expect(legal.violations == [], f'legal sequence flagged {legal.violations}')
    expect(legal.deliveries == 4, f'legal deliveries {legal.deliveries}')
    expect(legal.supply_deliveries == 3, f'legal supply deliveries {legal.supply_deliveries}')
    expect(legal.trip_subsequent, 'legal trip stayed on first')
    expect(legal.max_stationary_s < STATIONARY_LIMIT_S, 'legal stationary limit')
    legal.observe_mission(4, 'repeat_half_aligned', 2, 1)
    expect(legal.saw_repeat and not legal.skipped_align, 'corrected visit counted as skipped')
    legal.observe_mission(4, 'post_drop_realign', 2, 1)
    expect(not legal.saw_realign, 'realign in progress mistaken for success')
    legal.observe_mission(4, 'realign_timeout', 2, 1)
    expect(not legal.passed(4), 'timeout mistaken for completed realignment')
    expect(not legal.saw_realign, 'realign timeout counted as success')
    legal.observe_mission(5, 'odom_realigned', 2, 1)
    expect(not legal.passed(5), 'mission report credited a missing delivery')
    legal.observe_mission(4, 'odom_realigned', 2, 1)
    expect(legal.passed(4), 'verified deliveries and realignment rejected')

    no_repeat = Referee(True)
    no_repeat.observe_mission(0, '', 1, 1)
    expect(not no_repeat.saw_repeat, 'one visit per half counted as a repeat')
    no_repeat.observe_mission(0, '', 2, 1)
    expect(no_repeat.saw_repeat, 'same-half revisit not latched from visit counts')

    def flagged(action, rule: str) -> None:
        referee = Referee(True)
        action(referee)
        expect(any(item['rule'] == rule for item in referee.violations), f'{rule} not flagged: {referee.violations}')

    flagged(
        lambda ref: ref.observe_release([CLASS_GREEN, CLASS_GREEN], [CLASS_GREEN, CLASS_GREEN]),
        'R10')
    flagged(
        lambda ref: (
            ref.observe_release([CLASS_GREEN], [CLASS_GREEN]),
            ref.observe_release([CLASS_GREEN] * 4, [CLASS_GREEN] * 4),
        ),
        'R11')
    flagged(
        lambda ref: (
            ref.observe_release([CLASS_GREEN], [CLASS_GREEN]),
            ref.observe_release([CLASS_ORANGE, CLASS_GREEN], [CLASS_ORANGE, CLASS_GREEN]),
        ),
        'R12',
    )
    flagged(lambda ref: ref.observe_blocks([Block(-1.30, 0.0, CLASS_BLUE)]), 'BLUE_SAFE')
    flagged(lambda ref: ref.observe_blocks([Block(1.70, 0.0, CLASS_BLUE)]), 'BLUE_OUT')
    flagged(lambda ref: ref.observe_robot(1.0, 0.0, 0.2, 0.0, 0.0, 0.05), 'OPPONENT_SAFE')
    flagged(lambda ref: ref.observe_robot(0.0, 0.0, 0.0, 0.0, 0.0, STATIONARY_LIMIT_S), 'STATIONARY')

    # 组合按整爪判断，计件只按正确落点。
    whole = Referee(True)
    whole.observe_release([CLASS_GREEN, CLASS_BLACK], [CLASS_GREEN])
    expect(any(item['rule'] == 'R10' for item in whole.violations), 'whole-grip combination not flagged')
    expect(whole.deliveries == 1, 'delivery count must follow correct landings')
    expect(whole.supply_deliveries == 1, 'supply delivery count must follow correct landings')

    # 误夹后的开爪释放不是投放，不组合判罚也不计件。
    discard = Referee(True)
    discard.observe_release([CLASS_GREEN, CLASS_BLACK], [CLASS_GREEN], kind='discard')
    expect(discard.deliveries == 0 and not discard.trip_subsequent, 'mis-grip release counted as delivery')
    expect(discard.violations == [], f'mis-grip release flagged rules: {discard.violations}')

    # 首趟单绿开关与任务配置一致：关闭时首趟可放多块绿，但仍只允许绿。
    multi_green = Referee(True, first_trip_single_green=False)
    multi_green.observe_release([CLASS_GREEN, CLASS_GREEN], [CLASS_GREEN, CLASS_GREEN])
    expect(multi_green.violations == [], f'first-trip multi-green rejected: {multi_green.violations}')
    expect(multi_green.deliveries == 2, 'first-trip multi-green not counted')
    multi_black = Referee(True, first_trip_single_green=False)
    multi_black.observe_release([CLASS_GREEN, CLASS_BLACK], [CLASS_GREEN, CLASS_BLACK])
    expect(any(item['rule'] == 'R10' for item in multi_black.violations), 'first-trip black not penalized')
    single_green = Referee(True, first_trip_single_green=True)
    single_green.observe_release([CLASS_GREEN, CLASS_GREEN], [CLASS_GREEN, CLASS_GREEN])
    expect(any(item['rule'] == 'R10' for item in single_green.violations), 'single-green switch not enforced')

    # 累计计件不触发停止或罚分。超过旧的场次上限仍应连续搬运。
    continuous = Referee(True, max_targets_per_trip=1)
    for _ in range(20):
        continuous.observe_release([CLASS_GREEN], [CLASS_GREEN])
    expect(continuous.deliveries == 20 and continuous.supply_deliveries == 20,
           'continuous delivery count stopped at the old quota')
    expect(not continuous.violations, 'cumulative count triggered a violation')
    per_trip = Referee(True, max_targets_per_trip=1)
    per_trip.observe_release([CLASS_GREEN], [CLASS_GREEN])
    per_trip.observe_release([CLASS_GREEN, CLASS_BLACK], [CLASS_GREEN, CLASS_BLACK])
    expect(any(item['rule'] == 'R11' for item in per_trip.violations), 'configured per-trip limit not flagged')


def wheel_geometry(params: dict) -> tuple[float, float]:
    geometry = params['urdf_args']
    return float(geometry['chassis_radius']), float(geometry['wheel_radius'])


def test_wheel_geometry() -> None:
    import xml.etree.ElementTree as ET
    from gazebo_world import write_world

    params = compiled_params('zone_1')
    wheels = wheel_geometry(params)
    expect(wheels == (0.115, 0.035), 'nominal wheel geometry changed')
    world = ArenaWorld((0.0, 0.0, 0.0), True)
    with tempfile.TemporaryDirectory() as directory:
        scene = Path(directory) / 'wheels.sdf'
        write_world(scene, world, params['mission_node'], wheels)
        robot = ET.parse(scene).find("world/model[@name='rescue']")
    body_radius = float(robot.findtext("link[@name='base']/collision/geometry/cylinder/radius"))
    expect(body_radius == ROBOT_RADIUS_M, 'collision radius changed with wheel geometry')
    for name, angle in (('rear', math.pi), ('front_right', -math.pi / 3), ('front_left', math.pi / 3)):
        link = robot.find(f"link[@name='wheel_{name}_link']")
        x, y, z = map(float, link.findtext('pose').split()[:3])
        radius = float(link.findtext('collision/geometry/cylinder/radius'))
        expect(abs(x - wheels[0] * math.cos(angle)) < 1e-6, f'{name} wheel x')
        expect(abs(y - wheels[0] * math.sin(angle)) < 1e-6, f'{name} wheel y')
        expect(z == radius == wheels[1], f'{name} wheel radius')


def test_params_yaml() -> None:
    compiled = compiled_params('zone_1', serial_device='/tmp/rescue_omni_pty')
    mission = compiled['mission_node']
    world = ArenaWorld((0.0, 0.0, 0.0), True)
    world.blocks = [Block(0.16, 0, CLASS_BLACK), Block(0.201194, 0.000532, CLASS_BLACK)]
    world._capture()
    loose = world.loose_blocks_in_roi(camera_from_mission_params(mission), mission)
    expect(world.held == [CLASS_BLACK] and len(loose) == 1, 'outside black block missing from ROI trace')
    expect(abs(loose[0]['image_norm'][1] - 0.686) < 0.001, 'outside black projection changed')
    expect(abs(mission['start_x_m'] - ZONE1_START[0]) < 1e-9, 'zone_1 start x')
    expect(abs(mission['start_y_m'] - ZONE1_START[1]) < 1e-9, 'zone_1 start y')
    expect(abs(mission['start_yaw_rad'] - ZONE1_START[2]) < 1e-9, 'zone_1 start yaw')
    expect(abs(mission['cargo_target_x'] - CARGO_TARGET[0]) < 1e-9, 'cargo target x')
    expect(abs(mission['cargo_target_y'] - CARGO_TARGET[1]) < 1e-9, 'cargo target y')
    expect(abs(mission['whole_target_x'] - WHOLE_TARGET[0]) < 1e-9, 'whole target x')
    expect(abs(mission['whole_target_y'] - WHOLE_TARGET[1]) < 1e-9, 'whole target y')
    expect(mission['first_trip_single_green'] is True, 'first trip single green not compiled')
    expect(compiled['target_tracker_node']['reset_timeout_s'] == 1.0, 'tracker reset timeout')
    text = format_ros_params_yaml(compiled)
    expect('\r' not in text, 'YAML must use LF newlines')
    expect('reset_timeout_s: 1.0' in text, 'reset_timeout_s was not preserved as 1.0')
    from omni_system.config_loader import load_yaml
    with tempfile.NamedTemporaryFile('w', encoding='utf-8', suffix='.yaml', delete=False, newline='\n') as handle:
        handle.write(text)
        yaml_path = Path(handle.name)
    try:
        loaded = load_yaml(yaml_path)
    finally:
        yaml_path.unlink(missing_ok=True)
    chassis = loaded['chassis_node']['ros__parameters']
    tracker = loaded['target_tracker_node']['ros__parameters']
    expect(chassis['serial_device'] == '/tmp/rescue_omni_pty', chassis['serial_device'])
    expect(tracker['reset_timeout_s'] == 1.0, tracker['reset_timeout_s'])
    expect(tracker['candidate_class_ids'] == [0, 2, 3], tracker['candidate_class_ids'])
    expect(tracker['candidate_class_points'] == [5.0, 10.0, 15.0], tracker['candidate_class_points'])
    calibrate_physical_camera(compiled)
    detector = compiled['detect_node']
    expect(detector['camera_width'] == mission['image_width'] and
           detector['camera_height'] == mission['image_height'], 'physical camera size mismatch')
    for key in ('camera_fx_px', 'camera_fy_px', 'camera_cx_px', 'camera_cy_px',
                'camera_z_m', 'camera_pitch_rad'):
        expect(detector[key] == mission[key], f'physical field projection mismatch: {key}')
    physical_tracker = compiled['target_tracker_node']
    for key in ('image_width', 'image_height', 'camera_fx_px', 'camera_cx_px', 'camera_x_m',
                'cargo_target_x', 'cargo_target_y', 'gripper_roi_x_min_m', 'gripper_roi_x_max_m'):
        if key in physical_tracker:
            expect(physical_tracker[key] == mission[key], f'physical camera field not shared: {key}')
    layout = executable_path(Path('/tmp/rescue_omni_colcon/install'), 'omni_perception', 'perception_node')
    expect(layout.as_posix().endswith('omni_perception/lib/omni_perception/perception_node'), layout.as_posix())


def test_config_camera() -> None:
    mission = dict(compiled_params('zone_1')['mission_node'])
    full = camera_from_mission_params(mission)
    point = (0.16, 0.0, full.cargo_height)
    full_image = full.project_robot(*point)
    expect(full_image is not None, 'configured camera missed test point')

    half_mission = dict(mission)
    half_mission['image_width'] = mission['image_width'] // 2
    half_mission['image_height'] = mission['image_height'] // 2
    for key in ('camera_fx_px', 'camera_fy_px', 'camera_cx_px', 'camera_cy_px'):
        half_mission[key] = mission[key] / 2.0
    half = camera_from_mission_params(half_mission)
    half_image = half.project_robot(*point)
    expect(half_image is not None, 'half-resolution camera missed test point')
    expect(abs(half_image[2] - full_image[2] / 2.0) < 1e-9,
           f'half-resolution pixel u {half_image[2]} vs {full_image[2]}')
    expect(abs(half_image[3] - full_image[3] / 2.0) < 1e-9,
           f'half-resolution pixel v {half_image[3]} vs {full_image[3]}')
    expect(abs(half_image[0] - full_image[0]) < 1e-12 and
           abs(half_image[1] - full_image[1]) < 1e-12,
           'normalized point changed with image size')

    height_mission = dict(mission)
    height_mission['cargo_center_height_m'] = float(mission['cargo_center_height_m']) + 0.02
    height_camera = camera_from_mission_params(height_mission)
    expect(abs(height_camera.cargo_height - height_mission['cargo_center_height_m']) < 1e-12,
           'cargo center height not passed to camera')

    # 非零相机横偏：反投影需带回 cam_y，正逆投影才能闭合。
    shifted_mission = dict(mission)
    shifted_mission['camera_y_m'] = float(mission['camera_y_m']) + 0.04
    shifted = camera_from_mission_params(shifted_mission)
    base_cargo = full.cargo_body_point()
    shifted_cargo = shifted.cargo_body_point()
    expect(abs((shifted_cargo[1] - base_cargo[1]) - 0.04) < 1e-9,
           'inverse projection missed camera_y_m')
    cargo_image = shifted.project_robot(*shifted_cargo)
    expect(cargo_image is not None and
           abs(cargo_image[0] - CARGO_TARGET[0]) < 1e-9 and
           abs(cargo_image[1] - CARGO_TARGET[1]) < 1e-9,
           'shifted camera cargo round-trip failed')

    ground = shifted.inverse_ground(0.5, 0.8, 0.0)
    expect(ground is not None, 'ground inverse failed with lateral offset')
    ground_image = shifted.project_robot(*ground)
    expect(ground_image is not None and
           abs(ground_image[0] - 0.5) < 1e-9 and
           abs(ground_image[1] - 0.8) < 1e-9,
           'ground inverse/forward mismatch')
    recovered = shifted.inverse_ground(ground_image[0], ground_image[1], 0.0)
    expect(recovered is not None and
           abs(recovered[0] - ground[0]) < 1e-9 and
           abs(recovered[1] - ground[1]) < 1e-9,
           'ground round-trip lost camera_y_m')

    landmark = FieldLandmark(True, half)
    expect(landmark.camera is half, 'field landmark did not share configured camera')
    world = ArenaWorld((0.0, 0.0, 0.0), True)
    expect(abs(world.held_body_x - CameraProjector().cargo_body_point()[0]) < 1e-12,
           'visual camera changed mechanical gripper position')


def test_violation_context() -> None:
    world = ArenaWorld((0.0, 0.0, 0.0), True)
    world.blocks = [Block(-1.20, 0.0, CLASS_BLUE)]
    world.set_mission('SEARCH_AND_SERVO_CARGO', 'scanning')
    world.wall_elapsed_s = 49.36
    world.step(0.0, 0.0, 0.0, 0.01)
    expect(len(world.referee.violations) == 1, f'violations {world.referee.violations}')
    first = world.referee.violations[0]
    expect(first['rule'] == 'BLUE_SAFE', f"first rule {first['rule']}")
    expect(first['elapsed_s'] == 49.36, f"first elapsed {first['elapsed_s']}")
    expect(first['state'] == 'SEARCH_AND_SERVO_CARGO', f"first state {first['state']}")
    expect(first['detail'] == 'scanning', f"first detail {first['detail']}")
    expect(first['robot_pose'] == [0.0, 0.0, 0.0], f"first robot pose {first['robot_pose']}")


def test_partial_physical_release() -> None:
    world = ArenaWorld((0.0, 0.0, 0.0), True)
    world.gripper_deg = GRIPPER_CLOSED_DEG
    world.observe_physical_blocks({'cargo_0_a': (0.2, -0.02, 0.03), 'cargo_2_b': (0.2, 0.02, 0.03)})
    world.gripper_deg = 0.0
    world.observe_physical_blocks({'cargo_2_b': (0.4, 0.15, 0.03)})
    first, second = world.releases[-1]['landings']
    expect(first['class_id'] == '0' and first['x_m'] == 0.22, 'missing block must use fallback')
    expect(second['class_id'] == '2' and second['x_m'] == 0.4, 'measured block changed identity')
    expect(not world.held and len(world.blocks) == 1, 'estimated release spawned a physical block')


def test_missing_ros_cleanup() -> None:
    from contextlib import redirect_stdout
    from io import StringIO
    from unittest.mock import patch

    report = StringIO()
    with patch.dict(sys.modules, {'rclpy': None}), redirect_stdout(report):
        result = run_closed_loop(parse_args(['--ros2-closed-loop']))
    expect(result == 1 and 'rclpy is required' in json.loads(report.getvalue())['error'],
           'missing ROS must return the original import error')


def test_continuous_observation() -> None:
    if sys.platform.startswith('linux'):
        first, first_lease = reserve_sim_domain()
        with first_lease:
            second, second_lease = reserve_sim_domain()
            with second_lease:
                expect(first != second, 'concurrent simulations share a ROS domain')
    replay = ArenaWorld((0, 0, 0), True)
    replay.step_telemetry(200, 0.5, 0, 0)
    replay.step_telemetry(10, 0.5, 0, 0)
    expect(replay.referee.violations[0]['rule'] == 'TELEMETRY_ORDER', 'backwards time accepted')
    expect(replay.true_x == 0 and replay.elapsed_s == 0, 'backwards time advanced simulation')
    feed = parse_args(['--ros2-closed-loop', '--continuous-feed', '--duration-s', '220'])
    world = ArenaWorld((-1.05, -0.15, math.pi), True, continuous_feed=feed.continuous_feed)
    expect([b.class_id for b in world.blocks] == [CLASS_GREEN], 'feed must start with one green')
    world.held = [world.blocks.pop().class_id]
    world._release()
    remaining = [b.class_id for b in world.blocks if abs(b.x) < 0.8]
    expect(remaining == [CLASS_GREEN, CLASS_BLACK], 'empty pile was not replenished')
    expect(world.referee.deliveries == 1, 'replenishment must not add to the delivery count')
    world.held = [world.blocks.pop().class_id]
    world._release()
    expect(sum(abs(b.x) < 0.8 for b in world.blocks) == 1, 'nonempty pile was replenished')
    args = parse_args(['--duration-s', '240'])
    expect(args.duration_s == 240.0 and args.timeout_s is None, 'duration option not parsed')
    expect(closed_loop_result(True, False, 85.0, 85.0, 240.0) is None,
           'continuous run stopped once scoring threshold was reached')
    expect(closed_loop_result(True, False, 240.0, 85.0, 240.0) is True, 'duration success rejected')
    expect(closed_loop_result(False, False, 240.0, 85.0, 240.0) is False, 'duration failure passed')
    expect(closed_loop_result(True, True, 200.0, 85.0, 240.0) is False, 'exited child passed')
    expect(closed_loop_result(True, False, 80.0, 85.0, None) is True, 'short run cannot finish early')
    expect(closed_loop_result(False, False, 85.0, 85.0, None) is False, 'short timeout not enforced')
    referee = Referee(True)
    referee.observe_mission_state('IDLE')
    referee.observe_mission_state('STARTUP_PREP')
    expect(not referee.violations, 'startup IDLE invalidated mission')
    referee.observe_mission_state('IDLE')
    expect(any(v['rule'] == 'MISSION_STOP' for v in referee.violations), 'unexpected pause not flagged')
    skipped = Referee(True)
    skipped.observe_mission_state('NAV_TO_SAFE_ZONE')
    skipped.observe_mission_state('VISUAL_RELEASE_RETREAT')
    expect(skipped.skipped_align and skipped.violations, 'direct release bypassed alignment')
    aligned = Referee(True)
    aligned.observe_mission_state('ALIGN_SAFE_HALF_ZONE')
    aligned.observe_mission_state('VISUAL_RELEASE_RETREAT')
    aligned.observe_mission_state('VISUAL_RELEASE_RETREAT')
    expect(not aligned.violations, 'release status refresh mistaken for a skipped alignment')
    skew = ArenaWorld((-1.05, -0.15, math.pi - math.radians(3.0)), True)
    skew.held = [CLASS_GREEN]
    skew.set_mission('VISUAL_RELEASE_RETREAT', 'opening_to_release')
    skew._release()
    expect(any(v['rule'] == 'RELEASE_YAW' for v in skew.referee.violations), 'skewed release accepted')
    complete = Referee(True)
    complete.observe_mission_state('MISSION_COMPLETE')
    expect(bool(complete.violations), 'legacy completion accepted')


def run_self_test() -> None:
    test_continuous_observation()
    test_missing_ros_cleanup()
    test_partial_physical_release()
    test_blocks_and_scatter()
    test_corral_and_delivery()
    test_trajectory()
    test_slip_and_calibrator()
    test_camera_and_field()
    test_referee()
    test_wheel_geometry()
    test_params_yaml()
    test_config_camera()
    test_violation_context()
    print('ros2_sim_harness self-test PASSED')


def closed_loop_result(
    passed: bool, child_exited: bool, elapsed_s: float, timeout_s: float, duration_s: float | None
) -> bool | None:
    """None 表示继续运行；持续验收只在观测窗口结束时评分。"""
    if child_exited:
        return False
    if duration_s is not None:
        return passed if elapsed_s >= duration_s else None
    if passed:
        return True
    return False if elapsed_s >= timeout_s else None


def reserve_sim_domain() -> tuple[int, socket.socket]:
    """Linux 抽象套接字随进程退出释放，保证本机并发仿真各自独占一个 ROS 域。"""
    lease = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    for domain in range(80, 100):
        try:
            lease.bind(f'\0rescue_omni_sim_domain_{domain}')
        except OSError as exc:
            if exc.errno == errno.EADDRINUSE:
                continue
            lease.close()
            raise
        return domain, lease
    lease.close()
    raise RuntimeError('No free local Rescue_omni simulation domain')


def run_closed_loop(args) -> int:
    """只在这条路径导入 rclpy。失败时 finally 里关掉 mock 和三个 C++ 进程。"""
    procs = []
    domain_lease = None
    saved_range = os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")
    node = None
    rclpy_mod = None
    mock_log = None
    display = None
    gazebo = None
    temp_dir = None
    trace_file = None
    trace = None
    summary = {
        'zone': args.zone,
        'deliveries': 0,
        'mission_deliveries': 0,
        'min_deliveries': args.min_deliveries,
        'trip_phase': 'FIRST',
        'post_drop_realign_odom': False,
        'repeat_half_zone_skipped_align': False,
        'repeat_half_zone': False,
        'rule_violations': [],
        'max_stationary_s': 0.0,
        'passed': False,
    }
    exit_code = 1
    report_dir = Path(args.log_dir).resolve() if args.log_dir else None
    try:
        try:
            import rclpy
            from geometry_msgs.msg import Point32
            from omni_interfaces.msg import (
                ChassisTelemetry,
                FieldCenter,
                FieldObservation,
                MissionStatus,
                VisionTaskState,
            )
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
            from std_srvs.srv import SetBool
            from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
        except ImportError as exc:
            summary['error'] = f'rclpy is required for --ros2-closed-loop: {exc}'
            print(json.dumps(summary, ensure_ascii=False, indent=2))
            return 1
        rclpy_mod = rclpy

        if report_dir is not None:
            work = report_dir
            work.mkdir(parents=True, exist_ok=True)
        else:
            temp_dir = Path(tempfile.mkdtemp(prefix='rescue_omni_sim_'))
            work = temp_dir

        prefix = Path(args.install_prefix).resolve()
        resolved = []
        for node_name, package, executable, role_args in NODE_LAYOUT:
            path = executable_path(prefix, package, executable)
            if not path.is_file():
                raise FileNotFoundError(path)
            resolved.append((node_name, path, role_args))

        domain, domain_lease = reserve_sim_domain()
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        env = os.environ.copy()
        env['ROS_DOMAIN_ID'] = str(domain)
        popen_kwargs = {'start_new_session': True} if os.name != 'nt' else {}

        mock_script = TOOLS_ROOT / 'protocol' / 'mock_stm32_chassis.py'
        mock_log = open(work / 'mock_stm32.log', 'w', encoding='utf-8')
        mock_command = [sys.executable, str(mock_script)]
        if args.chassis_stress:
            mock_command.append('--chassis-stress')
        if args.onnx:
            mock_command.append('--gazebo-imu')
            env['GZ_PARTITION'] = f'rescue_physics_{os.getpid()}'
        mock = subprocess.Popen(
            mock_command,
            stdout=subprocess.PIPE,
            stderr=mock_log,
            env=env,
            cwd=str(JETSON_ROOT),
            **popen_kwargs,
        )
        procs.append(mock)
        pty_path = _read_pty_path(mock.stdout, 5.0)
        if not pty_path.startswith('/'):
            raise RuntimeError(f'mock printed {pty_path!r}, expected a PTY path')

        params = compiled_params(args.zone, serial_device=pty_path, safe_zone=args.safe_zone)
        mission_params = params['mission_node']
        if args.onnx:
            calibrate_physical_camera(params)
        timeout_s = args.timeout_s if args.timeout_s is not None else 85.0
        yaml_path = work / 'ros_params.yaml'
        yaml_path.write_text(format_ros_params_yaml(params), encoding='utf-8', newline='\n')

        start_pose = (
            float(mission_params['start_x_m']),
            float(mission_params['start_y_m']),
            float(mission_params['start_yaw_rad']),
        )
        safe_pose = (
            float(mission_params['safe_zone_x_m']),
            float(mission_params['safe_zone_y_m']),
            float(mission_params['safe_zone_yaw_rad']),
        )
        camera = camera_from_mission_params(mission_params)
        landmark = FieldLandmark(safe_pose[0] < 0.0, camera)
        limits = {
            'zone_parallel_tol_rad': float(mission_params['zone_parallel_tol_rad']),
            'max_targets_per_trip': int(mission_params['max_targets_per_trip']),
            'first_trip_single_green': bool(mission_params['first_trip_single_green']),
        }
        world = ArenaWorld(start_pose, safe_pose[0] < 0.0, limits, continuous_feed=args.continuous_feed)
        if args.gazebo:
            from gazebo_backend import GazeboBackend
            from gazebo_world import cargo_poses, write_world
            scene = work / 'rescue_field.sdf'
            wheels = wheel_geometry(params) if args.onnx else None
            write_world(scene, world, mission_params if args.onnx else None, wheels)
            gazebo = GazeboBackend(scene, work, gui=args.gui, wheel_geometry=wheels,
                                    partition=env.get('GZ_PARTITION') if args.onnx else None)
            world.gazebo = gazebo
            if args.onnx:
                world.held_body_x = 0.217
                resolved.append(('gazebo_vision', Path(args.vision_bin).resolve(),
                                 [str(Path(args.onnx).resolve()), str(work)]))
            elif args.gui:
                display = subprocess.Popen(
                    [sys.executable, str(TOOLS_ROOT / 'sim' / 'gazebo_world.py')],
                    stdin=subprocess.PIPE, text=True, bufsize=1,
                    env=dict(env, GZ_PARTITION=gazebo.partition), **popen_kwargs,
                )
                procs.append(display)

        # 等场地位姿就绪再启动自动比赛，避免 Gazebo 加载时间吃掉出发直行段。
        for node_name, path, role_args in resolved:
            command = [str(path), *role_args, '--ros-args', '--params-file', str(yaml_path)]
            with (work / f'{node_name}.log').open('w', encoding='utf-8') as log_handle:
                procs.append(subprocess.Popen(
                    command, stdout=log_handle, stderr=subprocess.STDOUT,
                    env=env, cwd=str(JETSON_ROOT), **popen_kwargs,
                ))
        if report_dir is not None:
            (work / 'events.jsonl').write_text('', encoding='utf-8')
            trace_file = (work / 'trajectory.csv').open('w', newline='', encoding='utf-8')
            trace = csv.writer(trace_file)
            trace.writerow(TRAJECTORY_COLUMNS)

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        task_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        telemetry_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        class ArenaSimNode(Node):
            def __init__(self) -> None:
                super().__init__('arena_sim_node')
                self.world = world
                self.landmark = landmark
                self.task = 'seg'
                self.epoch = 1
                self.task_stamp = None
                self.last_stamp = None
                self.arena_pose = ('', '', '')
                self.last_blocks = None
                self.last_display = None
                self.trip_phase = 0
                self.started = time.monotonic()
                self.last_status_at = self.started
                self.last_telemetry_at = self.started
                if gazebo is not None:
                    self.gazebo_start_s = gazebo.sim_time_s
                self.summary = dict(summary)
                self.exit_code = 1
                self.finished = False
                self.create_subscription(ChassisTelemetry, '/chassis/telemetry', self._on_telemetry, telemetry_qos)
                self.create_subscription(MissionStatus, '/mission/status', self._on_status, status_qos)
                if not args.onnx:
                    self.det_pub = self.create_publisher(Detection2DArray, '/detect_node/seg/detections', sensor_qos)
                    self.field_pub = self.create_publisher(FieldObservation, '/detect_node/field/results', sensor_qos)
                if report_dir:
                    self.last_target_id = ''
                    self.create_subscription(Detection2DArray, mission_params['target_topic'],
                                             self._on_target, sensor_qos)
                self.task_pub = self.create_publisher(VisionTaskState, '/detect_node/active_task', task_qos)
                self.create_service(SetBool, '/detect_node/set_field', self._on_set_field)
                self.create_timer(0.05, self._tick)

            def _on_target(self, msg):
                target = msg.detections[0] if msg.detections else None
                track_id = target.id if target else ''
                if track_id != self.last_target_id:
                    observation = {}
                    if target is not None:
                        hypothesis = target.results[0].hypothesis if target.results else None
                        width, height = self.landmark.camera.image_width, self.landmark.camera.image_height
                        observation = {
                            'class_id': hypothesis.class_id if hypothesis else None,
                            'score': hypothesis.score if hypothesis else None,
                            'image_norm': [target.bbox.center.position.x / width,
                                           target.bbox.center.position.y / height],
                            'size_norm': [target.bbox.size_x / width, target.bbox.size_y / height],
                        }
                    self._log_event('target', previous=self.last_target_id, track=track_id,
                                    state=world.state_name, **observation)
                    self.last_target_id = track_id

            def _on_set_field(self, request, response):
                # 与 detect_node 一样：只有任务真的切换才增加 epoch，重复请求不会清掉跟踪。
                requested = 'field' if request.data else 'seg'
                if requested != self.task:
                    self.task = requested
                    self.epoch += 1
                    self.task_stamp = None
                    self._publish_task()
                response.success = True
                response.message = f'active_task={self.task}'
                return response

            def _stamp(self):
                stamp = self.get_clock().now().to_msg()
                if self.last_stamp is not None:
                    last_ns = self.last_stamp.sec * 1_000_000_000 + self.last_stamp.nanosec
                    now_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                    if now_ns <= last_ns:
                        stamp.sec = self.last_stamp.sec
                        stamp.nanosec = self.last_stamp.nanosec + 1_000_000
                        if stamp.nanosec >= 1_000_000_000:
                            stamp.sec += 1
                            stamp.nanosec -= 1_000_000_000
                if stamp.sec == 0 and stamp.nanosec == 0:
                    return None
                self.last_stamp = stamp
                return stamp

            def _publish_task(self) -> None:
                if self.task_stamp is None:
                    self.task_stamp = self._stamp()
                if self.task_stamp is None:
                    return
                msg = VisionTaskState()
                msg.header.stamp = self.task_stamp
                msg.header.frame_id = 'camera_optical_frame'
                msg.task = self.task
                msg.epoch = self.epoch
                self.task_pub.publish(msg)

            def _on_telemetry(self, msg) -> None:
                if not msg.link_online:
                    world.last_stamp_ms = None
                    return
                if msg.stm32_stamp_ms == world.last_stamp_ms:
                    return
                self.last_telemetry_at = time.monotonic()
                release_count = len(world.releases)
                world.gripper_deg = float(msg.gripper_pos_deg)
                world.wall_elapsed_s = time.monotonic() - self.started
                world.step_telemetry(msg.stm32_stamp_ms, msg.vx_mps, msg.vy_mps, msg.wz_rad_s)
                if len(world.releases) > release_count:
                    self._log_event('release', **world.releases[-1])
                if trace is not None:
                    trace.writerow((
                        time.monotonic() - self.started, world.state_name, world.detail,
                        world.true_x, world.true_y, world.true_yaw, msg.vx_mps, msg.vy_mps, msg.wz_rad_s,
                        *self.arena_pose, world.gripper_deg, len(world.held), world.referee.deliveries,
                        int(msg.imu_ready), msg.yaw_rad, msg.gyro_z_rad_s,
                    ))

            def _log_event(self, event: str, **data) -> None:
                if report_dir is None:
                    return
                record = {'elapsed_s': time.monotonic() - self.started, 'event': event, **data}
                with (work / 'events.jsonl').open('a', encoding='utf-8') as stream:
                    stream.write(json.dumps(record, ensure_ascii=False) + '\n')

            def _on_status(self, msg) -> None:
                self.last_status_at = time.monotonic()
                state_name = msg.state_name
                if world.first_fix_error_m is None and state_name == 'VISUAL_RELEASE_RETREAT':
                    world.first_fix_error_m = math.hypot(msg.arena_x_m - world.true_x, msg.arena_y_m - world.true_y)
                if world.first_fix_error_m is not None:
                    self.arena_pose = (msg.arena_x_m, msg.arena_y_m, msg.arena_yaw_rad)
                self.world.referee.observe_mission(
                    int(msg.delivered_total_count), msg.detail,
                    int(msg.left_half_visits), int(msg.right_half_visits))
                if (state_name, msg.detail) != (self.world.state_name, self.world.detail):
                    if report_dir and state_name == 'CONFIRM_CARGO_ROI' and state_name != self.world.state_name:
                        self._log_event('roi', held=world.held,
                                        loose=world.loose_blocks_in_roi(landmark.camera, mission_params))
                    self._log_event(
                        'state', state=state_name, detail=msg.detail, task=self.task,
                        pose=[self.world.true_x, self.world.true_y, self.world.true_yaw],
                        odom=[msg.arena_x_m, msg.arena_y_m, msg.arena_yaw_rad],
                        held=self.world.held, drop_side=msg.drop_side,
                        deliveries=self.world.referee.deliveries, mission_deliveries=msg.delivered_total_count)
                self.world.set_mission(state_name, msg.detail)
                self.world.referee.observe_mission_state(state_name, self.world._violation_context())
                self.trip_phase = int(msg.trip_phase)

            def _publish_detections(self, stamp) -> None:
                array = Detection2DArray()
                array.header.stamp = stamp
                array.header.frame_id = 'camera_optical_frame'
                pose = (self.world.true_x, self.world.true_y, self.world.true_yaw)
                # 爪外/爪内块心投影都使用相机的 cargo 中心平面；机械夹位 held_body_x 不变。
                cargo_z = self.landmark.camera.cargo_height
                samples = []
                for index, block in enumerate(self.world.blocks):
                    samples.append((f'b{index}', block.class_id, (block.x, block.y, cargo_z)))
                for index, class_id in enumerate(self.world.held):
                    offset_y = (index - (len(self.world.held) - 1) / 2.0) * 0.04
                    body = (self.world.held_body_x, offset_y, cargo_z)
                    samples.append((f'h{index}', class_id, robot_to_world(body, pose)))
                for det_id, class_id, point in samples:
                    box = self.landmark.camera.cargo_box(point, pose)
                    if box is None:
                        continue
                    pixel_u, pixel_v, size = box
                    det = Detection2D()
                    det.id = det_id
                    det.bbox.center.position.x = pixel_u
                    det.bbox.center.position.y = pixel_v
                    det.bbox.center.theta = 0.0
                    det.bbox.size_x = size
                    det.bbox.size_y = size
                    hyp = ObjectHypothesisWithPose()
                    hyp.hypothesis.class_id = class_id
                    hyp.hypothesis.score = 0.95
                    det.results.append(hyp)
                    array.detections.append(det)
                self.det_pub.publish(array)

            def _point32(self, norm_point) -> Point32:
                point = Point32()
                point.x = float(norm_point[0])
                point.y = float(norm_point[1])
                point.z = 0.0
                return point

            def _center(self, image_points):
                center = projective_center([(point[0], point[1]) for point in image_points])
                msg = FieldCenter()
                if center is None or not (0.0 <= center[0] <= 1.0 and 0.0 <= center[1] <= 1.0):
                    msg.valid = False
                    return msg
                msg.valid = True
                msg.x = float(center[0])
                msg.y = float(center[1])
                return msg

            def _publish_field(self, stamp) -> None:
                pose = (self.world.true_x, self.world.true_y, self.world.true_yaw)
                obs = FieldObservation()
                obs.header.stamp = stamp
                obs.header.frame_id = 'camera_optical_frame'
                whole = self.landmark.project_corners(self.landmark.whole, pose)
                left = self.landmark.project_corners(self.landmark.left, pose)
                right = self.landmark.project_corners(self.landmark.right, pose)
                split = []
                if left:
                    split = left[1:3]
                elif right:
                    split = [right[0], right[3]]
                valid = observation_valid(whole, left, right, split)
                if valid:
                    obs.corners = [self._point32(point) for point in whole]
                    obs.left_region = [self._point32(point) for point in left]
                    obs.right_region = [self._point32(point) for point in right]
                    obs.split_line = [self._point32(point) for point in split]
                    obs.whole_center = self._center(whole)
                    obs.left_center = self._center(left)
                    obs.right_center = self._center(right)
                obs.state = 'TRACK' if valid else 'SEARCH'
                obs.quality = 'measured' if valid else 'lost'
                obs.valid = valid
                obs.committed = valid
                obs.measured_edges = 4 if valid else 0
                obs.edge_states = [0, 0, 0, 0] if valid else [2, 2, 2, 2]
                self.field_pub.publish(obs)

            def _finish(self, passed: bool) -> None:
                if self.finished:
                    return
                self.finished = True
                self.summary = {
                    'zone': mission_params['active_departure_zone'],
                    'safe_zone': 'red' if self.world.own_negative_x else 'blue',
                    'last_state': self.world.state_name,
                    'last_detail': self.world.detail,
                    'elapsed_s': round(time.monotonic() - self.started, 3),
                    'duration_s': args.duration_s,
                    'continuous_feed': args.continuous_feed,
                    'ros_domain_id': domain,
                    'deliveries': self.world.referee.deliveries,
                    'mission_deliveries': self.world.referee.mission_deliveries,
                    'releases': self.world.releases,
                    'distance_m': world.distance_m,
                    'center_error_m': world.center_error_m,
                    'max_radius_m': world.max_radius_m,
                    'first_search_duration_s': world.first_search_duration_s,
                    'first_search_rotation_rad': world.first_search_rotation_rad,
                    'first_search_turn_rad': world.first_search_turn_rad,
                    'first_fix_error_m': world.first_fix_error_m,
                    'min_deliveries': args.min_deliveries,
                    'trip_phase': 'SUBSEQUENT' if self.trip_phase == MissionStatus.TRIP_SUBSEQUENT else 'FIRST',
                    'post_drop_realign_odom': self.world.referee.saw_realign,
                    'repeat_half_zone_skipped_align': self.world.referee.skipped_align,
                    'repeat_half_zone': self.world.referee.saw_repeat,
                    'rule_violations': list(self.world.referee.violations),
                    'max_stationary_s': self.world.referee.max_stationary_s,
                    'passed': passed,
                }
                if gazebo is not None:
                    sim_time_s, _ = gazebo.snapshot_state()
                    sim_elapsed = sim_time_s - self.gazebo_start_s
                    self.summary['gazebo_elapsed_s'] = round(sim_elapsed, 3)
                    self.summary['gazebo_real_time_factor'] = round(
                        sim_elapsed / max(1e-9, time.monotonic() - self.started), 4)
                self.exit_code = 0 if passed else 1

            def _tick(self) -> None:
                if self.finished:
                    return
                now = time.monotonic()
                self.world.wall_elapsed_s = now - self.started
                if args.gui and not args.onnx:
                    poses = list(cargo_poses(world))
                    if poses != self.last_display:
                        try:
                            display.stdin.write(json.dumps(poses) + '\n')
                            self.last_display = poses
                        except BrokenPipeError:
                            pass
                if report_dir:
                    # 回放按相机节拍记录变化，物块坐标为场地真值，不参与任务判断。
                    blocks = [(b.class_id, round(b.x, 3), round(b.y, 3)) for b in world.blocks]
                    if blocks != self.last_blocks:
                        self._log_event('blocks', positions=blocks, held=world.held)
                        self.last_blocks = blocks
                self._publish_task()
                stamp = self._stamp()
                if stamp is not None and not args.onnx:
                    if self.task == 'field':
                        self._publish_field(stamp)
                    else:
                        self._publish_detections(stamp)
                # 节点可能仍存活但已经停止提供任务状态或有效遥测，持续验收不能据旧计件通过。
                if self.world.referee.started:
                    for topic, last_at in (('mission/status', self.last_status_at),
                                           ('chassis/telemetry', self.last_telemetry_at)):
                        if now - last_at >= STATIONARY_LIMIT_S:
                            self.world.referee.violate(
                                'MISSION_STOP', f'/{topic} stopped updating',
                                self.world._violation_context())
                passed = (
                    self.world.referee.passed(args.min_deliveries)
                    and self.trip_phase == MissionStatus.TRIP_SUBSEQUENT
                )
                dead = [proc.args[0] for proc in procs if proc.poll() is not None]
                if dead:
                    self.world.referee.violate(
                        'PROCESS', 'child exited: ' + ', '.join(str(item) for item in dead),
                        self.world._violation_context())
                result = closed_loop_result(
                    passed, bool(dead), now - self.started, timeout_s, args.duration_s)
                if result is not None:
                    self._finish(result)

        rclpy.init(domain_id=domain)
        node = ArenaSimNode()
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
        summary = node.summary
        exit_code = node.exit_code
        if not node.finished:
            summary['error'] = 'ROS stopped before observation completed'
    except Exception as exc:
        summary['error'] = str(exc)
        summary['passed'] = False
        exit_code = 1
    finally:
        if trace_file is not None:
            trace_file.close()
        if display is not None and display.stdin is not None:
            try:
                display.stdin.close()
            except OSError:
                pass
        if mock_log is not None:
            mock_log.close()
        if node is not None:
            node.destroy_node()
        if rclpy_mod is not None and rclpy_mod.ok():
            rclpy_mod.shutdown()
        for proc in procs:
            _stop_process(proc)
        if domain_lease is not None:
            domain_lease.close()
            if saved_range is None:
                os.environ.pop('ROS_AUTOMATIC_DISCOVERY_RANGE', None)
            else:
                os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = saved_range
        if gazebo is not None:
            gazebo.close()
        if temp_dir is not None:
            import shutil
            shutil.rmtree(temp_dir, ignore_errors=True)
    if args.chassis_stress:
        sys.path.insert(0, str(TOOLS_ROOT / 'protocol'))
        from mock_stm32_chassis import STRESS_PROFILE
        summary['chassis_stress'] = STRESS_PROFILE
    summary['motion_backend'] = 'gazebo' if args.gazebo else 'integrated'
    if args.onnx:
        summary['motion_backend'] = 'gazebo_wheels'
        summary['vision_backend'] = 'gazebo_rgb_onnx_field'
    report = json.dumps(summary, ensure_ascii=False, indent=2)
    if report_dir is not None:
        (report_dir / 'summary.json').write_text(report + '\n', encoding='utf-8')
    print(report)
    return exit_code


def parse_args(argv):
    parser = argparse.ArgumentParser(description='2027 arena ROS 2 simulation harness')
    parser.add_argument('--self-test', action='store_true', help='Run deterministic host tests')
    parser.add_argument('--chassis-stress', action='store_true', help='Simulate command delay, drive lag and load')
    parser.add_argument('--ros2-closed-loop', action='store_true', help='Launch mock chassis and ROS 2 nodes')
    parser.add_argument('--gazebo', action='store_true', help='Run the ROS 2 closed loop with Gazebo Sim')
    parser.add_argument('--onnx', help='Use Gazebo wheels, contacts, IMU and camera with this YOLO26-seg model')
    parser.add_argument('--vision-bin', default='Jetson/build/gazebo_vision/gazebo_vision')
    parser.add_argument('--gui', action='store_true', help='Show the Gazebo field (implies --gazebo)')
    parser.add_argument('--zone', default='', help='1..4, zone_1..zone_4 or alias (default: robot.yaml)')
    parser.add_argument('--safe-zone', default='', choices=('', 'auto', 'red', 'blue'))
    parser.add_argument('--preview', action='store_true', help='Show effective routes without ROS or hardware')
    parser.add_argument('--continuous-feed', action='store_true',
                        help='Integrated ROS 2 endurance test with replenished green and black blocks')
    parser.add_argument('--min-deliveries', type=int, default=3)
    timing = parser.add_mutually_exclusive_group()
    timing.add_argument('--duration-s', type=float, help='Observe continuously for this many seconds before scoring')
    timing.add_argument('--timeout-s', type=float, help='Maximum time to reach the acceptance criteria (default: 85 s)')
    parser.add_argument('--install-prefix', default='/tmp/rescue_omni_colcon/install')
    parser.add_argument('--log-dir', default='')
    args = parser.parse_args(argv)
    for value in (args.duration_s, args.timeout_s):
        if value is not None and (not math.isfinite(value) or value <= 0.0):
            parser.error('duration and timeout must be positive finite seconds')
    if args.min_deliveries <= 0:
        parser.error('--min-deliveries must be positive')
    args.gazebo = args.gazebo or args.gui or bool(args.onnx)
    if args.continuous_feed and (args.gazebo or not args.ros2_closed_loop or not args.duration_s):
        parser.error('--continuous-feed requires --ros2-closed-loop and --duration-s without Gazebo')
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.preview:
        import_config_loader()
        from omni_system.config_loader import route_summary
        for zone in ([args.zone] if args.zone else ('1', '2', '3', '4')):
            print(route_summary(compiled_params(zone, safe_zone=args.safe_zone)))
        return 0
    if args.self_test:
        try:
            run_self_test()
        except AssertionError as exc:
            print(f'ros2_sim_harness self-test FAILED: {exc}', file=sys.stderr)
            return 1
        return 0
    if args.ros2_closed_loop or args.gazebo:
        return run_closed_loop(args)
    print('specify --self-test, --preview, --ros2-closed-loop or --gazebo', file=sys.stderr)
    return 2


if __name__ == '__main__':
    raise SystemExit(main())
