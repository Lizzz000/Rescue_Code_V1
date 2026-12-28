#!/usr/bin/env python3
"""离线构造 USART6 采样，不依赖 pyserial 或实际板卡。"""
from collections import Counter
import csv
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

if __package__:
    from . import motor_capture as mc
else:
    import motor_capture as mc


def frames(ms, seq=7, mode=1, scale_id=1, scale=None, p=100, age=1, count=1,
           state=1, first_id=1, flags=5, mit=False, extra=(-1, 2, -3)):
    pack = mc.codec.pack_frame
    wheels = struct.pack('<IH6i', ms, seq, 100, 200, -300, 40, 50, -60)
    body = struct.pack('<IiihhhhhHhBB', ms, 0, 0, 123, 0, 0, 0, -17, 24000, 0, flags, 0)
    feedback = struct.pack('<IHBB', ms, seq, mode, scale_id | (0x80 if mit else 0))
    for motor in (first_id, 2, 3):
        feedback += struct.pack('>BH3sBB', state << 4 | motor, p, b'\xab\xcd\xef', age, count)
    limits = scale or (10.0 * scale_id, 20.0 * scale_id, 5.0 * scale_id)
    settings = struct.pack('<IH3h3h3f', ms, seq, 500, -1000, 1500, *extra, *limits)
    return [pack(0x12, wheels), pack(0x10, body), pack(0x13, feedback), pack(0x14, settings)]


def batch(ms, **kwargs):
    return b''.join(frames(ms, **kwargs))


class MotorCaptureTests(unittest.TestCase):
    def test_can_order_raw_codes_and_rotating_limits(self):
        data = b''.join(batch(i * 10, scale_id=i, count=i) for i in (1, 2, 3))
        rows = list(mc.decode_rows(data))
        self.assertEqual(len(rows), 9)
        for key, values in (
            ('can_id', [1, 2, 3]), ('wheel', ['rear', 'front_left', 'front_right']),
            ('wheel_angle_rad', [0.1, -0.3, 0.2]), ('wheel_rate_rad_s', [0.04, -0.06, 0.05]),
            ('set_rad_s', [1, -2, 3]), ('correction_rad_s', [-0.001, 0.002, -0.003]),
            ('pmax_rad', [10, 20, 30]), ('vmax_rad_s', [20, 40, 60]), ('tmax_nm', [5, 10, 15]),
        ):
            self.assertEqual([r[key] for r in rows], values * 3)
        r = rows[1]
        self.assertEqual((r['p_int'], r['v_int'], r['t_int']), (100, 0xabc, 0xdef))
        self.assertAlmostEqual(r['pos_rad'], (200 / 65535 - 1) * 20)
        self.assertAlmostEqual(r['vel_rad_s'], (2 * 0xabc / 4095 - 1) * 40)
        self.assertAlmostEqual(r['torque_nm'], (2 * 0xdef / 4095 - 1) * 10)
        self.assertEqual((r['yaw_rad'], r['gyro_z_rad_s']), (0.123, -0.017))

    def test_release_and_wraps(self):
        data = (batch(0xfffffff8, seq=65535, count=255, p=65534)
                + batch(2, seq=0, count=0, age=3, p=1, mode=0, state=0, flags=4)
                + batch(12, seq=0, count=1, p=65535, mode=0, state=0, flags=4))
        rows = list(mc.decode_rows(data))[::3]
        self.assertEqual([r['mode'] for r in rows], [1, 0, 0])
        self.assertEqual([r['sample_ms'] for r in rows], [0xfffffff7, 0xffffffff, 11])
        self.assertEqual([r['dt_ms'] for r in rows], [None, 8, 12])
        self.assertEqual([r['delta_counts'] for r in rows], [None, 2, -1])
        self.assertAlmostEqual(rows[1]['delta_rad'], 40 / 65535)

    def test_mit_torque_protocol_boundaries_and_mixed_csv(self):
        # 连续时间、相同量程，只有协议位切换。两端的旧组不得借用中段量程或位移。
        data = (batch(10) + b''.join(batch(i * 10, count=i, scale_id=i - 1, mit=True,
                                         extra=(-5000, 1, 5000)) for i in (2, 3, 4))
                + batch(50, count=5))
        stats = Counter()
        rows = list(mc.decode_rows(data, stats))
        self.assertEqual(stats['protocol_changes'], 2)
        self.assertEqual([r['segment'] for r in rows[::3]], [1, 2, 2, 2, 3])
        self.assertEqual([r['tor_set_nm'] for r in rows[3:12]], [-0.05, 0.00001, 0.05] * 3)
        self.assertEqual([r['tmax_nm'] for r in rows[3:6]], [5, 10, 15])
        self.assertTrue(all('correction_rad_s' not in r for r in rows[3:12]))
        self.assertTrue(all('tor_set_nm' not in r for r in rows[:3] + rows[12:]))
        self.assertIsNone(rows[1]['tmax_nm'])
        self.assertIsNone(rows[-1]['tmax_nm'])
        self.assertIsNone(rows[3]['delta_counts'])
        self.assertIsNone(rows[12]['delta_counts'])
        with TemporaryDirectory() as tmp:
            binary, output = Path(tmp) / 'mixed.bin', Path(tmp) / 'mixed.csv'
            binary.write_bytes(data)
            mc.decode_file(binary, output)
            with output.open(encoding='utf-8', newline='') as stream:
                csv_rows = list(csv.DictReader(stream))
            self.assertEqual((csv_rows[0]['correction_rad_s'], csv_rows[0]['tor_set_nm']), ('-0.001', ''))
            self.assertEqual((csv_rows[3]['correction_rad_s'], csv_rows[3]['tor_set_nm']), ('', '-0.05'))

    def test_invalid_or_replayed_feedback_breaks_differencing(self):
        for bad in (dict(age=255), dict(age=31), dict(first_id=2), dict(state=8), dict(flags=8),
                    dict(count=1), dict(age=11), dict(age=15), dict(count=250)):
            with self.subTest(bad=bad):
                params = dict(count=2, flags=0)
                params.update(bad)
                data = (batch(10) + batch(20, **params) + batch(30, count=3, p=120)
                        + batch(40, count=4, p=130))
                rows = list(mc.decode_rows(data))[::3]
                self.assertEqual(rows[1]['fresh'], 0)
                self.assertIsNone(rows[1]['gyro_z_rad_s'])
                self.assertEqual([r['delta_counts'] for r in rows], [None, None, None, 10])
                if bad.get('age') == 255:
                    self.assertIsNone(rows[1]['sample_ms'])
                    self.assertIsNone(rows[1]['vel_rad_s'])

    def test_crc_truncation_loss_resync_and_segments(self):
        damaged = bytearray(batch(20))
        damaged[-1] ^= 1
        data = (b'noise' + mc.SYNC + b'\x13\xff' + batch(10) + damaged
                + batch(30, scale_id=2, count=3) + batch(50, scale_id=3, count=5)
                + batch(0, count=6) + batch(10, scale=(8, 12, 18), count=7)
                + frames(20)[0][:19])
        stats = Counter()
        rows = list(mc.decode_rows(data, stats))[::3]
        self.assertEqual([r['segment'] for r in rows], [1, 2, 3, 4, 5])
        self.assertEqual([r['pmax_rad'] for r in rows], [10, None, None, 10, 8])
        self.assertTrue(all(r['delta_counts'] is None for r in rows))
        for name in ('truncated', 'bad_length', 'bad_crc', 'incomplete', 'scale_changes'):
            self.assertEqual(stats[name], 1)
        self.assertEqual(stats['gaps'], 2)

    def test_only_complete_unambiguous_groups(self):
        good = frames(10)
        for index in range(4):
            mixed = good.copy()
            mixed[index] = frames(11)[index]
            self.assertFalse(list(mc.decode_rows(b''.join(mixed))))
            if index != 1:  # 0x10 只有时间戳
                mixed[index] = frames(10, seq=8)[index]
                self.assertFalse(list(mc.decode_rows(b''.join(mixed))))
        for bad in (batch(10) + good[1], batch(10, scale_id=4), batch(10, mode=3),
                    batch(10, mit=True, scale_id=0), batch(10, mit=True, scale_id=4),
                    batch(10, scale=(10, 20, 0)), batch(10, scale=(float('nan'), 20, 3))):
            self.assertFalse(list(mc.decode_rows(bad)))

    def test_read_only_capture_and_csv(self):
        raw = batch(10)

        class SerialStub:
            def open(self):
                self.at_open = self.port, self.dtr, self.rts
                self.drained = False
                self.events = []

            def reset_input_buffer(self):
                self.events.append('clear')
                self.drained = True

            def read(self, size):
                self.events.append('read')
                return raw if self.drained else b'old USB data'

            def close(self):
                self.closed = True

        with TemporaryDirectory() as tmp:
            binary, output = Path(tmp) / 'test.bin', Path(tmp) / 'test.csv'
            serial = Mock()
            serial.Serial.return_value = uart = SerialStub()
            with patch.dict(sys.modules, serial=serial):
                with patch.object(mc.time, 'monotonic', side_effect=[0, 0.01, 0.2]):
                    self.assertEqual(mc.capture('SIM', 0.1, binary), len(raw))
                serial.Serial.assert_called_once_with(port=None, baudrate=921600, timeout=0.05)
                self.assertEqual(uart.at_open, ('SIM', False, False))
                self.assertEqual(uart.events, ['read', 'clear', 'read'])
                self.assertTrue(uart.closed)
            self.assertEqual(binary.read_bytes(), raw)
            self.assertEqual(mc.decode_file(binary, output)['groups'], 1)
            with output.open(encoding='utf-8', newline='') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 3)
            self.assertEqual(rows[2]['vel_rad_s'], '')
            with self.assertRaises(FileExistsError):
                mc.decode_file(binary, output)
            binary.write_bytes(raw[:-1])
            with self.assertRaisesRegex(ValueError, '没有有效配对组'):
                mc.decode_file(binary, Path(tmp) / 'empty.csv')
            self.assertFalse((Path(tmp) / 'empty.csv').exists())


def check_firmware_capture(path):
    """test_motor_loop.cpp 通过生产固件编码器和虚拟 CAN 生成的字节流。"""
    stats = Counter()
    rows = list(mc.decode_rows(Path(path).read_bytes(), stats))
    assert stats == {'groups': 56} and len(rows) == 56 * 3
    assert all((r['pmax_rad'], r['vmax_rad_s'], r['tmax_nm']) == (12.5, 40, 1) for r in rows)
    assert all('correction_rad_s' not in r and abs(r['tor_set_nm']) <= 0.05 for r in rows)
    assert all(r['state'] == 1 and r['mode'] == 1 for r in rows[:102])
    assert [r['t_int'] for r in rows[:102]] == [1701, 1762, 1823] * 34
    assert all(r['v_int'] == 2024 for r in rows[:60])
    # +X 平移 60 mm/s。物理 CAN 1/2/3 顺序为后、左前、右前。
    assert [r['set_rad_s'] for r in rows[:60]] == [0, 1.484, -1.484] * 20
    assert [r['tor_set_nm'] for r in rows[:60]] == [0, 0.01122, -0.01122] * 20
    assert rows[0]['p_int'] == 65534
    assert all(r['delta_counts'] == -5 for r in rows[3:60])
    assert all(r['set_rad_s'] == 0 for r in rows[60:])
    # 前轮在零速指令的首拍仍有减速前馈，之后才进入静置。
    assert [r['tor_set_nm'] for r in rows[60:63]] == [0, -0.02728, 0.02728]
    assert all(r['tor_set_nm'] == 0 for r in rows[63:])
    assert all(r['state'] == r['mode'] == 0 and r['t_int'] == 2048 for r in rows[102:])
    assert rows[108]['p_int'] == 4  # CAN 1 的第二次回弹跨过正负 PMAX
    assert [r['delta_counts'] for r in rows[105:111]] == [50, 51, 52] * 2
    print('[OK] USART6 MIT firmware to Python: 56 groups, 168 raw motor samples')


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--fixture':
        check_firmware_capture(sys.argv[2])
        del sys.argv[1:]
    unittest.main()
