#!/usr/bin/env python3
"""只用合成的四帧组验证静置转矩反馈基线。"""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

if __package__:
    from . import torque_zero as zero
else:
    import torque_zero as zero


def sample(i, mode=0, flags=4, gyro=1, state=0, age=1, stale=False, p=None, v=2048,
           torque=None, scale_id=None, tmax=None, rate=0, target=0, correction=0, tor_set=None):
    pack = zero.motor_capture.codec.pack_frame
    ms = (10 * i - 1000) & 0xffffffff
    scale_id = scale_id or i % 3 + 1
    wheels = struct.pack('<IH6i', ms, 3, 0, 0, 0, 0, rate, 0)
    body = struct.pack('<IiihhhhhHhBB', ms, 0, 0, 0, 0, 0, 0, gyro, 24000, 0, flags, 0)
    tag = scale_id | (0x80 if tor_set is not None else 0)
    raw = struct.pack('<IHBB', ms, 3, mode, tag)
    for motor, center in enumerate((2047, 2049, 2041), 1):
        code = center + (-1 if i % 2 else 1)
        pos = (65534 if i % 2 else 1) if p is None else p
        if motor == 2 and torque is not None:
            code = torque
        status = (state << 4 if motor == 2 else 0) | motor
        count = (i + 192 - (stale and motor == 2)) & 255
        raw += struct.pack('>BH3sBB', status, pos, (v << 12 | code).to_bytes(3, 'big'), age, count)
    scale = (12.5, 100 * scale_id, scale_id if tmax is None else tmax)
    extra = correction if tor_set is None else tor_set
    command = struct.pack('<IH6h3f', ms, 3, 0, target, 0, 0, 0, extra, *scale)
    return pack(0x12, wheels) + pack(0x10, body) + pack(0x13, raw) + pack(0x14, command)


def trace(begin, end, **kwargs):
    return b''.join(sample(i, **kwargs) for i in range(begin, end))


class TorqueZeroTests(unittest.TestCase):
    def test_mit_zero_matches_legacy_and_rejects_nonzero_feedforward(self):
        self.assertEqual(zero.estimate(trace(0, 150)), zero.estimate(trace(0, 150, tor_set=0)))
        with self.assertRaises(ValueError):
            zero.estimate(trace(0, 120) + trace(120, 240, tor_set=0))
        for code in (-1, 1):
            with self.subTest(code=code), self.assertRaises(ValueError):
                zero.estimate(trace(0, 120, tor_set=0) + sample(120, tor_set=code)
                              + trace(121, 240, tor_set=0))

    def test_independent_scales_wrap_and_settle(self):
        data = trace(-10, 0, mode=1, flags=5) + trace(0, 50, torque=2150) + trace(50, 150)
        result = zero.estimate(data)
        self.assertEqual(result['samples'], 100)
        self.assertEqual((result['start_ms'], result['end_ms']), ((-500) & 0xffffffff, 490))
        for i, center in enumerate((2047, 2049, 2041), 1):
            r = result['motors'][i - 1]
            self.assertEqual((r['can_id'], r['tmax_nm'], r['vmax_rad_s']), (i, i, i * 100))
            self.assertEqual(r['position_span_counts'], 2)
            self.assertEqual((r['median_code'], r['mad_code']), (center, 1))
            self.assertEqual((r['min_code'], r['max_code']), (center - 1, center + 1))
            self.assertAlmostEqual(r['bias_nm'], (center - 2047.5) * 2 * i / 4095)
            self.assertAlmostEqual(r['mad_nm'], 2 * i / 4095)

    def test_no_bridging_invalid_or_missing_samples(self):
        before, after = trace(0, 120), trace(121, 240)
        for bad in (None, dict(mode=2), dict(flags=5), dict(state=1), dict(gyro=21),
                    dict(flags=0), dict(v=2060), dict(rate=200), dict(age=255), dict(stale=True),
                    dict(target=1), dict(correction=-1),
                    dict(torque=4095), dict(torque=0), dict(torque=2500), dict(tmax=3)):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                zero.estimate(before + (sample(120, **bad) if bad else b'') + after)

    def test_short_drift_and_missing_scale(self):
        for data in (b'', trace(0, 149), trace(0, 200, gyro=4), trace(0, 200, scale_id=1),
                     b''.join(sample(i, p=i) for i in range(200))):
            with self.assertRaisesRegex(ValueError, '连续静置段'):
                zero.estimate(data)

    def test_longest_window_and_rebound(self):
        data = trace(0, 151, torque=2051) + trace(151, 155, p=200) + trace(155, 315, torque=2045)
        result = zero.estimate(data)
        self.assertEqual(result['samples'], 110)
        self.assertEqual(result['motors'][1]['median_code'], 2045)

    def test_json_only_and_no_overwrite(self):
        with TemporaryDirectory() as tmp:
            source, output = Path(tmp) / 'test.bin', Path(tmp) / 'result.json'
            data = trace(0, 150)
            source.write_bytes(data)
            args = ['torque_zero.py', str(source)]
            with patch.object(sys, 'argv', args), redirect_stdout(io.StringIO()) as stdout:
                zero.main()
            with patch.object(sys, 'argv', args + ['--output', str(output)]):
                zero.main()
                self.assertEqual(json.loads(output.read_text(encoding='utf-8')), json.loads(stdout.getvalue()))
                with self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
                    zero.main()
            self.assertEqual(source.read_bytes(), data)


if __name__ == '__main__':
    unittest.main()
