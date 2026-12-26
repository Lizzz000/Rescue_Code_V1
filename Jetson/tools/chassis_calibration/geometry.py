"""由地面光流、陀螺和实测轮角辨识底盘。距离用 mm，积分角用 rad。"""

import cv2
import numpy as np


class GroundCamera:
    def __init__(self, config):
        image = config['shared']['image']
        self.size = (image['width'], image['height'])
        projection = config['camera']['projection']
        self.fx, self.fy, self.cx, self.cy = projection['intrinsics_px']
        self.distortion = np.asarray(projection.get('distortion', []), dtype=float)
        if self.distortion.shape not in ((0,), (4,), (5,), (8,)) or not np.isfinite(self.distortion).all():
            raise ValueError('相机畸变参数需要 OpenCV 的 4、5 或 8 个有限系数')
        self.intrinsics = np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1]], float)
        self.xyz = np.asarray(projection['position_m'], float) * 1000
        pitch = np.deg2rad(projection['pitch_deg'])
        self.s, self.c = np.sin(pitch), np.cos(pitch)
        values = [*self.size, self.fx, self.fy, self.cx, self.cy, *self.xyz, pitch]
        if (not np.isfinite(values).all() or min(*self.size, self.fx, self.fy, self.xyz[2]) <= 0
                or not 0 < pitch <= np.pi / 2):
            raise ValueError('相机内参、俯角或高度无效')

    def project(self, pixels, shape):
        ground, _ = self._project_valid(pixels, shape)
        return ground

    def _project_valid(self, pixels, shape):
        # 保留原索引，前后两帧必须使用同一组有效地标。
        pixels = np.asarray(pixels, dtype=float)
        height, width = shape[:2]
        valid = np.isfinite(pixels).all(axis=1)
        valid &= (pixels >= 0).all(axis=1) & (pixels < [width, height]).all(axis=1)
        indices = np.flatnonzero(valid)
        source = (pixels[indices] + 0.5) * (np.array(self.size) / [width, height]) - 0.5
        if self.distortion.size and len(source):
            source = cv2.undistortPoints(source, self.intrinsics, self.distortion,
                                         P=self.intrinsics).reshape(-1, 2)
        u, v = source.T
        down = (v - self.cy) / self.fy
        denom = self.s + self.c * down
        valid = np.isfinite(source).all(axis=1) & (denom > 1e-6)
        depth = self.xyz[2] / denom[valid]
        ground = self.xyz[:2] + np.column_stack((
            depth * (self.c - self.s * down[valid]), -depth * (u[valid] - self.cx) / self.fx))
        finite = np.isfinite(ground).all(axis=1)
        return ground[finite], indices[valid][finite]

    def corners(self, frame):
        h, w = frame.shape
        # 避开地平线和下边缘的夹爪。
        mask = np.zeros_like(frame)
        mask[int(h * .48):int(h * .88), w // 10:9 * w // 10] = 255
        points = cv2.goodFeaturesToTrack(frame, 180, .015, 9, mask=mask)
        if points is None or len(points) < 16:
            raise ValueError('地面纹理不足，请检查光照和场地')
        return points

    def displacement(self, before, after, yaw):
        points = self.corners(before)
        tracked, status, _ = cv2.calcOpticalFlowPyrLK(before, after, points, None)
        valid = status.ravel().astype(bool)
        old, old_ids = self._project_valid(points[valid, 0], before.shape)
        new, new_ids = self._project_valid(tracked[valid, 0], after.shape)
        _, old_rows, new_rows = np.intersect1d(old_ids, new_ids, assume_unique=True, return_indices=True)
        old, new = old[old_rows], new[new_rows]
        # 静止地标在前一车体系中的位置 = 平移 + R(yaw) * 新坐标。
        c, s = np.cos(yaw), np.sin(yaw)
        offsets = old - new @ np.array([[c, s], [-s, c]])
        if len(old) < 12:
            raise ValueError('地面跟踪点不足')
        inlier = np.linalg.norm(offsets - np.median(offsets, axis=0), axis=1) < 3
        if inlier.sum() < max(12, .65 * len(old)):
            raise ValueError('地面跟踪点不一致')
        a = old[inlier] - old[inlier].mean(axis=0)
        b = new[inlier] - new[inlier].mean(axis=0)
        visual_yaw = np.arctan2(b[:, 0] @ a[:, 1] - b[:, 1] @ a[:, 0], (a * b).sum())
        # 每小段转到中点车体系，累加的是车体系速度积分，而非世界系端点。
        c, s = np.cos(yaw / 2), np.sin(yaw / 2)
        return np.array([[c, s], [-s, c]]) @ offsets[inlier].mean(axis=0), visual_yaw


def samples(rows, columns, max_gap=.1):
    data = np.asarray(rows, dtype=float)
    if data.ndim != 2 or data.shape[1] != columns or len(data) < 2 or not np.isfinite(data).all():
        raise ValueError('采样缺失或数值无效')
    gaps = np.diff(data[:, 0])
    if gaps.min() <= 0 or gaps.max() > max_gap:
        raise ValueError('时间戳倒退、重复或采样中断')
    return data


def measure(camera, frames, gyro, wheels, bias):
    rates = samples(gyro, 2)
    joints = samples(wheels, 7)
    times = np.asarray([t for t, _ in frames])
    samples(times[:, None], 1, .12)
    start, end = times[[0, -1]]
    if start < max(rates[0, 0], joints[0, 0]) or end > min(rates[-1, 0], joints[-1, 0]):
        raise ValueError('图像时间段未被陀螺和轮角覆盖')
    if np.abs(joints[[0, -1], 4:]).max() > .15:
        raise ValueError('动作起止时轮子没有停稳')
    dt = np.diff(rates[:, 0])
    increments = dt * ((rates[1:, 1] + rates[:-1, 1]) / 2 - bias)
    angles = np.interp(times, rates[:, 0], np.r_[0, np.cumsum(increments)])
    delta = np.array([np.diff(np.interp([start, end], joints[:, 0], col))[0]
                      for col in joints[:, 1:4].T])
    xy = np.zeros(2)
    visual_yaw = 0.
    for i, yaw in enumerate(np.diff(angles)):
        step, rotation = camera.displacement(frames[i][1], frames[i + 1][1], yaw)
        xy += step
        visual_yaw += rotation
    yaw = angles[-1] - angles[0]
    if abs(visual_yaw - yaw) > .025:
        raise ValueError('视觉转角与陀螺不一致')
    return np.r_[xy, yaw], delta


def matrix(geometry):
    radius, direction, arm = np.asarray(geometry).T
    theta = np.deg2rad(direction)
    return np.column_stack((np.cos(theta), np.sin(theta), arm)) / radius[:, None]


def verify(geometry, runs):
    body, rotation = map(np.asarray, zip(*runs))
    estimated = np.linalg.solve(matrix(geometry), rotation.T).T
    error = np.abs(estimated - body)
    if not np.isfinite(error).all() or (error > [6., 6., .025]).any():
        raise ValueError(f'分轮模型误差过大，检查打滑或采样异常 {error.max(axis=0)}')
    return error.max(axis=0)


def solve(runs):
    body, rotation = map(np.asarray, zip(*runs))
    if not np.isfinite(body).all() or not np.isfinite(rotation).all():
        raise ValueError('非有限观测值')
    # 将 yaw 按名义旋臂缩放到毫米量级，检查平移、横移和旋转是否独立。
    scaled = body * [1., 1., 115.]
    if len(body) < 6 or np.linalg.cond(scaled) > 12 or (np.ptp(scaled, axis=0) < 50).any():
        raise ValueError('运动激励不足')
    x, y, turn = np.linalg.lstsq(scaled, rotation, rcond=None)[0]
    inverse_radius = np.hypot(x, y)
    if (inverse_radius < 1 / 42).any() or (inverse_radius > 1 / 28).any():
        raise ValueError('轮半径异常')
    direction = np.rad2deg(np.arctan2(y, x))
    arm = turn * 115 / inverse_radius
    if (np.abs(direction - [-90, 30, 150]) > 15).any() or (np.abs(arm - 115) > 35).any():
        raise ValueError('轮序、驱动方向或等效旋臂异常')
    geometry = np.column_stack((1 / inverse_radius, direction, arm))
    verify(geometry, runs)
    return geometry


def header(geometry):
    rows = ['    {' + ', '.join(f'{v:.6f}f' for v in row) + '},' for row in geometry]
    return ('#pragma once\n\n/* rear, front right, front left: radius mm, direction deg, arm mm */\n'
            'static const float chassis_calibration[3][3] = {\n' + '\n'.join(rows) + '\n};\n')
