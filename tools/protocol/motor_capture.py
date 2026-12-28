#!/usr/bin/env python3
"""只读采集 USART6 镜像，离线对齐车体、逻辑轮与达妙 CAN 原始反馈。"""
import argparse
from collections import Counter, deque
import csv
from itertools import chain, groupby
import math
from pathlib import Path
import struct
import time
from typing import NamedTuple

if __package__:
    from . import serial_codec_cli as codec
else:
    import serial_codec_cli as codec


SYNC = bytes((codec.SOF, codec.VERSION))
LENGTHS = {0x10: 28, 0x12: 30, 0x13: 32, 0x14: 30}
MASK32 = 0xffffffff
PERIOD_MS = 10  # CHASSIS_POLL_PERIOD_MS
OFFLINE_MS = 30  # DM_MOTOR_OFFLINE_MS
MIT_FLAG = 0x80  # 0x13 的量程编号最高位标记 0x14 的后三个 int16 为 MIT 前馈转矩
# CAN 1/2/3 对应的轮位、0x12 逻辑槽位。仅最后两列沿用底盘逻辑符号。
WHEELS = (('rear', 0), ('front_left', 2), ('front_right', 1))


class Group(NamedTuple):
    stamp: int
    seq: int
    mode: int
    scale_id: int
    mit: bool
    feedback: bytes
    settings: tuple
    scale: tuple
    wheels: dict
    telemetry: dict


def capture(port, seconds, output):
    """仅在实机采集时依赖 pyserial。原始字节直接落盘，保留错帧与残帧。"""
    if not math.isfinite(seconds) or seconds <= 0:
        raise ValueError('采集时长必须是有限正数')
    import serial
    uart = serial.Serial(port=None, baudrate=921600, timeout=min(seconds, 0.05))
    uart.dtr = uart.rts = False
    uart.port = port
    with Path(output).open('xb') as raw:
        uart.open()
        try:
            # DAPLink 可能保留上次断开前的 USB 数据。先排空桥接器，再开始计时录制。
            uart.read(4096)
            uart.reset_input_buffer()
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                raw.write(uart.read(4096))
            return raw.tell()
        finally:
            uart.close()


def _frames(data, stats):
    pos = 0
    while True:
        start = data.find(SYNC, pos)
        if start < 0:
            break
        pos = start + 1  # 坏长度或 CRC 时从下一个字节找帧头，避免吞掉下一帧。
        if start + 4 > len(data):
            stats['truncated'] += 1
            break
        msg, length = data[start + 2:start + 4]
        end = start + length + 6
        if length > codec.MAX_PAYLOAD:
            stats['bad_length'] += 1
            continue
        if end > len(data):
            stats['truncated'] += 1
            continue
        frame = data[start:end]
        if codec.crc16_ibm(frame[1:-2]) != int.from_bytes(frame[-2:], 'little'):
            stats['bad_crc'] += 1
            continue
        pos = end
        if msg not in LENGTHS:
            continue
        if length != LENGTHS[msg]:
            stats['bad_length'] += 1
            continue
        yield struct.unpack_from('<I', frame, 4)[0], msg, frame


def _groups(data, stats):
    # 0x10 不含序号。同一时戳只接受唯一的一组，拒绝重复帧或序号冲突。
    for stamp, frames in groupby(_frames(data, stats), key=lambda item: item[0]):
        batch = {}
        duplicate = False
        for _, msg, frame in frames:
            duplicate |= msg in batch
            batch[msg] = frame
        if duplicate or len(batch) != 4:
            stats['conflicts' if duplicate else 'incomplete'] += 1
            yield None
            continue
        wheels = codec.unpack_frame(batch[0x12].hex())
        _, seq, mode, tag = struct.unpack_from('<IHBB', batch[0x13], 4)
        scale_id, mit = tag & 0x7f, bool(tag & MIT_FLAG)
        _, seq14, *values = struct.unpack_from('<IH3h3h3f', batch[0x14], 4)
        scale = tuple(values[6:])
        if not (seq == seq14 == wheels['command_seq']) or mode > 2 or scale_id not in (1, 2, 3):
            stats['conflicts'] += 1
            yield None
        elif not all(math.isfinite(v) and v > 0 for v in scale):
            stats['bad_scale'] += 1
            yield None
        else:
            yield Group(stamp, seq, mode, scale_id, mit, batch[0x13][12:-2], tuple(values[:6]),
                        scale, wheels, codec.unpack_frame(batch[0x10].hex()))


def _scaled_groups(data, stats):
    """量程每帧轮换。最多延后两组，不能跨失配、重启或漏掉的 10 ms 周期回填。"""
    pending = deque()
    scales = {}
    last = None
    segment = 0
    for group in chain(_groups(data, stats), [None]):
        if group is not None and last is not None:
            reason = None
            if group.mit != last.mit:
                reason = 'protocol_changes'
            elif not 0 < ((group.stamp - last.stamp) & MASK32) < 2 * PERIOD_MS:
                reason = 'gaps'
            elif group.scale_id in scales and scales[group.scale_id] != group.scale:
                reason = 'scale_changes'
            if reason:
                stats[reason] += 1
                last = None
        if group is None or last is None:
            while pending:
                yield segment, pending.popleft(), scales
            scales = {}
            last = None
            if group is None:
                continue
            segment += 1
        scales[group.scale_id] = group.scale
        last = group
        pending.append(group)
        while pending and (len(scales) == 3 or len(pending) >= 3):
            yield segment, pending.popleft(), scales


def decode_rows(data, stats=None):
    """从 bin 字节迭代 CSV 行。无效反馈和未收到的量程留空，原始码仍保留。"""
    if stats is None:
        stats = Counter()
    previous = {}
    for segment, group, scales in _scaled_groups(data, stats):
        stats['groups'] += 1
        t = group.telemetry
        imu = bool(t['flags'] & 4)
        # 旧协议单位为 1 mrad/s，新协议为 0.01 mN·m。不能按数值推测协议。
        field, divisor = ('tor_set_nm', 100000) if group.mit else ('correction_rad_s', 1000)
        for i, (wheel, slot) in enumerate(WHEELS):
            can_id = i + 1
            raw = group.feedback[8 * i:8 * (i + 1)]
            state, feedback_id = raw[0] >> 4, raw[0] & 15
            p = int.from_bytes(raw[1:3], 'big')
            vt = int.from_bytes(raw[3:6], 'big')
            v, torque = vt >> 12, vt & 4095
            age, count = raw[6:]
            sample = (group.stamp - age) & MASK32 if age != 255 else None
            valid = age <= OFFLINE_MS and feedback_id == can_id and state <= 1 and not (t['flags'] & 8)
            scale = scales.get(can_id)
            pmax, vmax, tmax = scale or (None, None, None)
            if not scale:
                stats['missing_scale'] += 1
            pos = vel = nm = dt = delta = delta_rad = None
            fresh = valid
            old = previous.get(can_id)
            if valid and scale:
                pos = (2 * p / 65535 - 1) * pmax
                vel = (2 * v / 4095 - 1) * vmax
                nm = (2 * torque / 4095 - 1) * tmax
            if not valid:
                stats['invalid'] += 1
                previous.pop(can_id, None)
            else:
                if old and old[0] == segment:
                    _, old_time, old_count, old_p, old_fresh = old
                    elapsed = (sample - old_time) & MASK32
                    fresh = 0 < elapsed <= OFFLINE_MS and 0 < ((count - old_count) & 255) < 128
                    if not fresh:
                        stats['stale'] += 1
                    elif old_fresh:
                        dt = elapsed
                        # 正负 PMAX 位于同一周期边界。与固件的 2*PMAX 最短弧一致。
                        delta = (p - old_p + 32767) % 65535 - 32767
                        if scale:
                            delta_rad = delta * 2 * pmax / 65535
                previous[can_id] = segment, sample, count, p, fresh
            yield dict(
                segment=segment, stamp_ms=group.stamp, seq=group.seq, mode=group.mode,
                flags=t['flags'], gyro_z_rad_s=t['gyro_z_rad_s'] if imu else None,
                yaw_rad=t['yaw_rad'] if imu else None, can_id=can_id, wheel=wheel,
                feedback_id=feedback_id, state=state, age_ms=age, sample_ms=sample,
                rx_cnt=count, valid=int(valid), fresh=int(fresh), p_int=p, v_int=v, t_int=torque,
                pmax_rad=pmax, vmax_rad_s=vmax, tmax_nm=tmax, pos_rad=pos, vel_rad_s=vel,
                torque_nm=nm, delta_counts=delta, delta_rad=delta_rad, dt_ms=dt,
                set_rad_s=group.settings[i] / 500, **{field: group.settings[i + 3] / divisor},
                wheel_angle_rad=group.wheels['angle_rad'][slot],
                wheel_rate_rad_s=group.wheels['rate_rad_s'][slot])


def decode_file(source, output):
    stats = Counter()
    rows = decode_rows(Path(source).read_bytes(), stats)
    first = next(rows, None)
    if first is None:
        raise ValueError(f'没有有效配对组，需要同批 0x12/0x10/0x13/0x14 帧。统计 {dict(stats)}')
    with Path(output).open('x', encoding='utf-8', newline='') as csv_file:
        # 同一文件可能跨固件版本。保留两列，每行只填其协议定义的那一列。
        fields = list(first)
        index = fields.index('tor_set_nm' if 'tor_set_nm' in first else 'correction_rad_s')
        fields[index:index + 1] = ['tor_set_nm', 'correction_rad_s']
        writer = csv.DictWriter(csv_file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(chain((first,), rows))
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='cmd', required=True)
    record = commands.add_parser('capture', help='只读采集 DAPLink 串口，921600 8N1')
    record.add_argument('--port', required=True)
    record.add_argument('--seconds', type=float, default=10)
    record.add_argument('--output', required=True, help='新建原始 bin 文件')
    decode = commands.add_parser('decode', help='离线解码，每组按 CAN ID 1/2/3 各写一行')
    decode.add_argument('source')
    decode.add_argument('--output', required=True, help='新建 CSV 文件')
    args = parser.parse_args()
    try:
        if args.cmd == 'capture':
            print(f'{capture(args.port, args.seconds, args.output)} bytes')
        else:
            print(dict(decode_file(args.source, args.output)))
    except (ImportError, OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
