import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import numpy as np

from calibrate import CHECK, FIT, Recorder, STOP, write_header
from geometry import GroundCamera, header, matrix, measure, solve, verify


GEOMETRY = np.array([[34.6, -89., 112.], [35.4, 31., 117.], [35.1, 149., 114.]])
CONFIG = {
    'shared': {'image': {'width': 640, 'height': 480}},
    'camera': {'projection': {'intrinsics_px': [400, 400, 320, 240],
                              'position_m': [.05, 0, .25], 'pitch_deg': 45.}},
}


def run_data(commands):
    result = []
    for command in commands:
        motion = np.asarray(command) * [1000, 1000, 1]
        result.append((motion, matrix(GEOMETRY) @ motion))
    return result


class CalibrationTests(unittest.TestCase):
    def test_half_gray_matches_bgr_even_with_padding(self):
        rec = Recorder.__new__(Recorder)
        rec.camera = SimpleNamespace(size=(8, 6))
        rec.frames, rec.start_time = [], 0.
        bgr = np.random.default_rng(9).integers(0, 256, (6, 8, 3), np.uint8)
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)),
                              width=8, height=6, encoding='bgr8', step=24, data=bgr.tobytes())
        rec.image(msg)
        gray = cv2.cvtColor(cv2.resize(bgr, (4, 3), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        msg.header.stamp.sec = 2
        msg.width, msg.height, msg.encoding, msg.step = 4, 3, 'mono8', 6
        msg.data = np.pad(gray, ((0, 0), (0, 2)), constant_values=255).tobytes()
        rec.image(msg)
        self.assertEqual(len(rec.frames), 2)
        np.testing.assert_array_equal(rec.frames[0][1], rec.frames[1][1])
        msg.header.stamp.sec = 1
        rec.image(msg)
        self.assertEqual(len(rec.frames), 2)
        msg.header.stamp.sec = 2
        for ns in (0, 20_000_000, 120_000_000):
            msg.header.stamp.nanosec = ns
            rec.image(msg)
        self.assertEqual(len(rec.frames), 4)

    def test_camera_cold_start_and_timeout_stay_disabled(self):
        recorder = Mock()
        recorder.frames = []
        recorder.collect.side_effect = lambda _: recorder.frames.append((2., None))
        with patch('calibrate.monotonic', side_effect=[0., 2.]):
            Recorder.wait_for_image(recorder)
        recorder.collect.assert_called_once_with(.05)
        recorder.frames.clear()
        with patch('calibrate.monotonic', side_effect=[0., 5.]):
            with self.assertRaisesRegex(RuntimeError, '等待标定图像超时'):
                Recorder.wait_for_image(recorder)
        recorder.publish.assert_not_called()
        recorder.switch.assert_not_called()

    def test_header_replaced_only_on_success(self):
        with TemporaryDirectory() as directory:
            dest = Path(directory) / 'chassis_calibration.h'
            dest.write_text('previous', encoding='utf-8')
            with patch('calibrate.header', side_effect=ValueError('invalid fit')):
                with self.assertRaises(ValueError):
                    write_header(dest, GEOMETRY)
            self.assertEqual(dest.read_text(encoding='utf-8'), 'previous')
            write_header(dest, GEOMETRY)
            self.assertEqual(dest.read_text(encoding='utf-8'), header(GEOMETRY))
            self.assertEqual(list(dest.parent.iterdir()), [dest])

    def test_asymmetric_wheels_and_independent_retest(self):
        fitted = solve(run_data(FIT))
        np.testing.assert_allclose(fitted, GEOMETRY)
        np.testing.assert_allclose(verify(fitted, run_data(CHECK)), 0, atol=1e-10)
        self.assertIn('static const float chassis_calibration[3][3]', header(fitted))
        self.assertIn('{34.600000f, -89.000000f, 112.000000f}', header(fitted))

    def test_reject_bad_geometry_and_slip(self):
        with self.assertRaises(ValueError):
            solve(run_data(FIT[:2] * 3))
        invalid = run_data(FIT)
        invalid[0][1][0] = np.nan
        with self.assertRaises(ValueError):
            solve(invalid)
        with self.assertRaises(ValueError):
            solve([(body, phi[::-1]) for body, phi in run_data(FIT)])
        slipped = run_data(CHECK)
        slipped[0][1][2] += .8
        with self.assertRaises(ValueError):
            verify(GEOMETRY, slipped)

    def test_lens_distortion_with_resized_image(self):
        model = GroundCamera(CONFIG)
        projection = dict(CONFIG['camera']['projection'], distortion=[-.18, .02, .001, .001, 0])
        camera = GroundCamera(dict(CONFIG, camera={'projection': projection}))
        rays = np.array([[-.35, .2, 1.], [.3, .25, 1.]])
        distorted, _ = cv2.projectPoints(rays, np.zeros(3), np.zeros(3),
                                         camera.intrinsics, camera.distortion)
        half = (distorted[:, 0] + .5) / 2 - .5
        reference = model.project(rays[:, :2] * 400 + [320, 240], (480, 640))
        np.testing.assert_allclose(camera.project(half, (240, 320)), reference, atol=.001)

    def test_bad_flow_points_are_excluded_in_pairs(self):
        config = {'shared': CONFIG['shared'], 'camera': {
            'projection': dict(CONFIG['camera']['projection'], pitch_deg=15.)}}
        camera = GroundCamera(config)
        frame = np.zeros((480, 640), np.uint8)
        pixels = np.array([[100 + 20 * i, 300 + i] for i in range(20)], np.float32)
        camera.corners = Mock(return_value=pixels[:, None, :])
        tracked = pixels.copy()
        tracked[:3] = [[300, 0], [np.nan, 80], [640, 300]]
        status = np.ones((len(pixels), 1), np.uint8)
        with patch('cv2.calcOpticalFlowPyrLK', return_value=(tracked[:, None, :], status, None)):
            motion, yaw = camera.displacement(frame, frame, 0.)
        np.testing.assert_allclose(motion, [0, 0], atol=1e-10)
        self.assertAlmostEqual(yaw, 0.)

    def test_real_optical_flow_with_known_floor_transform(self):
        camera = GroundCamera(CONFIG)
        noise = np.random.default_rng(42).integers(0, 256, (480, 640), dtype=np.uint8)
        before = cv2.GaussianBlur(noise, (5, 5), 1)
        pixels = np.float32([[90, 250], [500, 250], [90, 400], [500, 400]])
        floor = camera.project(pixels, before.shape)
        np.testing.assert_allclose(camera.project(np.array([[320, 240]]), before.shape),
                                   [[300, 0]], atol=1e-10)
        yaw = .015
        c, s = np.cos(yaw), np.sin(yaw)
        x, y = ((floor - [4., -2.]) @ [[c, -s], [s, c]]).T
        depth = (x - 50 + 250) / np.sqrt(2)
        uv = np.column_stack((320 - 400 * y / depth, 240 + 400 * (300 - x) / (x + 200)))
        transform = cv2.getPerspectiveTransform(pixels, uv.astype(np.float32))
        after = cv2.warpPerspective(before, transform, (640, 480))
        xy, visual_yaw = camera.displacement(before, after, yaw)
        np.testing.assert_allclose(xy, [4, -2], atol=.15)
        self.assertAlmostEqual(yaw, visual_yaw, delta=.001)
        with self.assertRaises(ValueError):
            camera.corners(np.zeros_like(before))

    def test_asynchronous_measurements_with_bias(self):
        camera = Mock()
        camera.displacement.return_value = (np.array([1., 0.]), .01)
        frames = [(t, None) for t in (.01, .06, .11)]
        gyro = [(t, .22) for t in (0., .04, .08, .12)]
        wheels = [(t, t, -t, 2*t, 0., 0., 0.) for t in (0., .07, .13)]
        motion, angles = measure(camera, frames, gyro, wheels, .02)
        np.testing.assert_allclose(motion, [2, 0, .02])
        np.testing.assert_allclose(angles, [.1, -.1, .2])
        for bad in (gyro[1:], gyro[::-1], gyro[::3], gyro + [gyro[-1]]):
            with self.assertRaises(ValueError):
                measure(camera, frames, bad, wheels, .02)

    def test_snapshot_does_not_reintegrate_old_gyro(self):
        recorder = Recorder.__new__(Recorder)
        recorder.start_time = 0.
        recorder.gyro, recorder.state = [], None
        stamp = SimpleNamespace(sec=1, nanosec=3)
        msg = SimpleNamespace(header=SimpleNamespace(stamp=stamp), stm32_stamp_ms=12,
                              gyro_z_rad_s=.1, link_online=True, imu_ready=True)
        recorder.telemetry(msg)
        recorder.telemetry(msg)
        self.assertEqual(len(recorder.gyro), 1)

    def test_gyro_requires_online_and_ready(self):
        recorder = Recorder.__new__(Recorder)
        recorder.start_time = 0.
        recorder.gyro, recorder.state = [], None
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)),
                              gyro_z_rad_s=.1, stm32_stamp_ms=1)
        for online, ready in ((False, True), (True, False)):
            msg.link_online, msg.imu_ready = online, ready
            recorder.telemetry(msg)
            msg.stm32_stamp_ms += 1
        self.assertEqual(recorder.gyro, [])

    def test_switch_timeout_and_empty_response(self):
        recorder = Mock()
        future = recorder.client.call_async.return_value
        with patch.dict('sys.modules', rclpy=Mock()):
            future.done.return_value = False
            with self.assertRaisesRegex(RuntimeError, '超时'):
                Recorder.switch(recorder, 0)
            recorder.client.remove_pending_request.assert_called_once_with(future)
            future.cancel.assert_called_once()
            future.done.return_value = True
            future.result.return_value = None
            with self.assertRaisesRegex(RuntimeError, '切换失败'):
                Recorder.switch(recorder, 0)

    def test_stop_and_disable_on_interrupted_run(self):
        recorder = Mock()
        recorder.node.count_publishers.return_value = 0
        recorder.gyro = [(i / 50, 0.) for i in range(51)]
        recorder.wheels = [(i / 50, *STOP, *STOP) for i in range(51)]
        recorder.frames = [(1., None)]
        recorder.run.side_effect = KeyboardInterrupt
        recorder.switch.side_effect = [None, None, RuntimeError('禁用失败')]
        with self.assertRaises(KeyboardInterrupt):
            Recorder.calibrate(recorder)
        recorder.publish.assert_called_once_with(STOP)
        recorder.node.get_logger().warning.assert_called_once()
        self.assertEqual(recorder.switch.call_args.args, (recorder.mode.MODE_DISABLED,))
        recorder.switch.side_effect = None
        recorder.publish.side_effect = RuntimeError('零速发送失败')
        with self.assertRaises(KeyboardInterrupt):
            Recorder.calibrate(recorder)
        self.assertEqual(recorder.switch.call_args.args, (recorder.mode.MODE_DISABLED,))
        self.assertEqual(recorder.switch.call_count, 6)


if __name__ == '__main__':
    unittest.main()
