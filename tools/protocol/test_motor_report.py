#!/usr/bin/env python3
"""用离线诊断字节验证原始 CAN 极性、同窗积分和失能确认。"""
import json
import struct
import unittest

if __package__:
    from . import motor_report as report
else:
    import motor_report as report


def batch(i, *, mode=1, states=(1, 1, 1), targets=(500, -1000, 1500), p=100, v=2106,
          age=1, count=None, start=100, enabled=True, tor_set=None):
    pack = report.mc.codec.pack_frame
    stamp = (start + i * 10) & 0xffffffff
    # 0x12 故意保持常量，不能拿它代替原始 p_int 解绕或速度积分。
    wheels = struct.pack('<IH6i', stamp, i, 100, 200, 300, 1, 2, 3)
    body = struct.pack('<I22xBB', stamp, 5 if mode == 1 and enabled else 4, 0)
    tag = (i % 3 + 1) | (0x80 if tor_set is not None else 0)
    feedback = struct.pack('<IHBB', stamp, i, mode, tag)
    for can, state in enumerate(states, 1):
        vt = ((v << 12) | 1365).to_bytes(3, 'big')
        feedback += struct.pack('>BH3sBB', state << 4 | can, p & 65535, vt, age,
                                i if count is None else count)
    extra = tor_set if tor_set is not None else (1, 2, 3)
    settings = struct.pack('<IH6h3f', stamp, i, *targets, *extra, 12.5, 40, 1)
    return pack(0x12, wheels) + pack(0x10, body) + pack(0x13, feedback) + pack(0x14, settings)


def off(i, **kwargs):
    return batch(i, mode=0, targets=(0, 0, 0), states=(0, 0, 0), **kwargs)


class MotorReportTests(unittest.TestCase):
    def test_mit_feedforward_distinct_from_legacy_and_feedback(self):
        data = (batch(0) + batch(1, tor_set=(-5000, 3, -10)) + batch(2, tor_set=(1000, -4, 10))
                + off(3, tor_set=(0, 0, 0)) + off(4, tor_set=(0, 0, 0)))
        legacy, mit = report.build_report(data, 3)['segments']
        self.assertNotIn('tor_set_mean_nm', legacy['motors'][0]['runs'][0])
        self.assertNotIn('tor_set_peak_nm', legacy['motors'][0]['runs'][0])
        for motor, peak, mean in zip(mit['motors'], (-0.05, -0.00004, -0.0001), (-0.02, -0.000005, 0)):
            run = motor['runs'][0]
            self.assertAlmostEqual(run['tor_set_peak_nm'], peak)
            self.assertAlmostEqual(run['tor_set_mean_nm'], mean)
            self.assertAlmostEqual(run['torque_mean_nm'], -1 / 3)
            self.assertEqual(motor['releases'][0]['window']['tor_set_peak_nm'], 0)

    def test_low_speed_sign_wrap_and_sample_time(self):
        start = 0xfffffff8
        data = (batch(0, p=65534, v=0, start=start) + batch(1, p=1, v=4095, age=3, start=start)
                + batch(2, p=65535, v=4095, start=start)
                + batch(3, targets=(0, 0, 0), start=start)
                + batch(4, mode=2, targets=(0, 0, 0), start=start))
        motors = report.build_report(data)['segments'][0]['motors']
        self.assertEqual([m['wheel'] for m in motors], ['rear', 'front_left', 'front_right'])
        self.assertEqual([m['runs'][0]['phase'] for m in motors], ['low_positive', 'low_negative', 'zero'])
        run, zero, brake = motors[1]['runs']
        self.assertEqual((run['set_mean_rad_s'], run['duration_ms']), (-2, 20))
        self.assertAlmostEqual(run['torque_mean_nm'], -1 / 3)
        self.assertEqual(run['encoder_counts'], 1)  # +2, -1
        self.assertAlmostEqual(run['encoder_rad'], 25 / 65535)
        self.assertAlmostEqual(run['vel_integral_rad'], 0.48)  # 8 ms × 0 + 12 ms × 40
        self.assertEqual((zero['phase'], brake['phase']), ('zero', 'brake'))
        self.assertIsNone(zero['encoder_rad'])
        self.assertIsNone(zero['vel_integral_rad'])

    def test_per_motor_confirmation_and_window(self):
        data = batch(0) + batch(1, mode=0, targets=(0, 0, 0), states=(1, 0, 0))
        data += b''.join(off(i, p=65532 + i, v=1024 if i == 3 else 2048) for i in range(2, 23))
        data += off(23, p=2000, v=4095)  # 窗外的大幅变化不能进入峰值或净转角。
        motors = report.build_report(data)['segments'][0]['motors']
        a, b, c = [m['releases'][0] for m in motors]
        self.assertEqual((a['command_ms'], a['command_seq']), (110, 1))
        self.assertEqual((a['confirm_report_ms'], a['confirm_sample_ms']), (120, 119))
        self.assertEqual((b['confirm_sample_ms'], c['confirm_sample_ms']), (109, 109))
        w = a['window']
        self.assertTrue(w['complete'])
        # 65535 和 0 映射到同一圈边界，20 次采样间隔仅走了 19 码。
        self.assertEqual((w['duration_ms'], w['samples'], w['encoder_counts']), (200, 21, 19))
        self.assertEqual(w['vel_peak_ms'], 129)
        self.assertAlmostEqual(w['vel_peak_rad_s'], (2048 / 4095 - 1) * 40)
        self.assertAlmostEqual(w['encoder_minus_vel_rad'], 19 * 25 / 65535 - w['vel_integral_rad'])

    def test_stale_gap_missing_scale_and_unconfirmed(self):
        data = (batch(0) + off(1) + off(2, count=1) + off(3, p=999)
                + off(6) + batch(7) + batch(8, mode=0, targets=(0, 0, 0)) + off(10))
        result = report.build_report(data)
        first, second, third = result['segments']
        self.assertEqual(result['stats']['gaps'], 2)
        w = first['motors'][0]['releases'][0]['window']
        self.assertFalse(w['complete'])
        self.assertEqual(w['samples'], 1)
        self.assertIsNone(w['encoder_rad'])
        self.assertIsNone(second['motors'][0]['releases'][0]['window'])
        self.assertFalse(third['motors'][0]['releases'])
        self.assertEqual(third['motors'][0]['missing_scale'], 1)
        unscaled = report.build_report(batch(0) + batch(1), 3)['segments'][0]['motors'][2]['runs'][0]
        for key in ('encoder_rad', 'vel_integral_rad', 'vel_peak_rad_s', 'torque_mean_nm'):
            self.assertIsNone(unscaled[key])
        json.dumps(result, allow_nan=False)

    def test_reenable_stops_window_and_skips_protective_zero(self):
        data = (batch(0) + off(1) + off(2) + batch(3, targets=(0, 0, 0), enabled=False)
                + batch(4) + off(5) + off(6))
        motor = report.build_report(data)['segments'][0]['motors'][0]
        self.assertEqual([run['phase'] for run in motor['runs']], ['low_positive'] * 2)
        self.assertEqual([r['command_ms'] for r in motor['releases']], [110, 150])
        self.assertEqual([r['window']['duration_ms'] for r in motor['releases']], [10, 10])

    def test_bad_inputs(self):
        with self.assertRaises(ValueError):
            report.build_report(b'')
        for limit in (0, -1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                report.build_report(batch(0), limit)

    def test_relative_torque_by_id_preserves_raw_and_rejects_wrong_scale(self):
        baseline = dict(motors=[
            dict(can_id=i, wheel=wheel, pmax_rad=12.5, vmax_rad_s=40, tmax_nm=1, median_code=2046+i)
            for i, (wheel, _) in enumerate(report.mc.WHEELS, 1)][::-1])
        data = batch(0, tor_set=(1, 2, 3)) + batch(1, tor_set=(1, 2, 3))
        data += off(2, tor_set=(0, 0, 0)) + off(3, tor_set=(0, 0, 0))
        result = report.build_report(data, low_speed=3, baseline=baseline)
        self.assertEqual(result['baseline_codes_by_can'], {'1': 2047, '2': 2048, '3': 2049})
        for motor in result['segments'][0]['motors']:
            self.assertAlmostEqual(motor['runs'][0]['tor_set_mean_nm'], motor['can_id'] * 1e-5)
            for metrics in (motor['runs'][0], motor['releases'][0]['window']):
                self.assertAlmostEqual(metrics['torque_mean_nm'], -1 / 3)
                expected = (1365 - 2046 - motor['can_id']) * 2 / 4095
                self.assertAlmostEqual(metrics['relative_mean_nm'], expected)
                self.assertAlmostEqual(metrics['relative_peak_nm'], expected)
        for invalid in ({}, dict(tmax_nm=3), dict(wheel='rear'), dict(can_id=1),
                        dict(median_code=float('nan'))):
            broken = dict(motors=[dict(baseline['motors'][0], **invalid)] + baseline['motors'][1:])
            with self.assertRaises(ValueError):
                report.build_report(data, baseline=broken if invalid else {})


if __name__ == '__main__':
    unittest.main()
