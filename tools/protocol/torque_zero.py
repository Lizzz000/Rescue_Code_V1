#!/usr/bin/env python3
"""离线估计三轮失能静置时的转矩反馈基线，不标定绝对转矩或写电调。"""
import argparse
import json
from pathlib import Path
from statistics import mean, median

if __package__:
    from . import motor_capture
else:
    import motor_capture


SETTLE_MS = 500
MIN_SAMPLES = 100
# 沿用底盘编码器静止判据与 IMU 的静置峰值、均值阈值。
POSITION_SPAN = 7
SPEED_LIMIT = 0.12
GYRO_PEAK = 0.020
GYRO_MEAN = 0.003


def _quiet(group):
    first = group[0]
    gyro = first['gyro_z_rad_s']
    if first['mode'] != 0 or first['flags'] & 1 or gyro is None or abs(gyro) > GYRO_PEAK:
        return False
    # 三台电调都需回报失能。饱和或超过 ±10% 量程的可疑反馈不计作零偏。
    return all(r['valid'] and r['fresh'] and r['state'] == 0 and r['tmax_nm'] is not None
               and r['set_rad_s'] == 0 and r.get('tor_set_nm', r.get('correction_rad_s')) == 0
               and abs(r['torque_nm']) <= 0.10 * r['tmax_nm']
               and abs(r['vel_rad_s']) <= SPEED_LIMIT and abs(r['wheel_rate_rad_s']) <= SPEED_LIMIT
               for r in group)


def _windows(data):
    rows = iter(motor_capture.decode_rows(data))
    start = None
    samples = []
    for group in zip(rows, rows, rows):  # decode_rows 每组固定为 CAN 1/2/3
        first = group[0]
        quiet = _quiet(group)
        if quiet and start and first['segment'] == start['segment']:
            # 累加解码器的最短弧差值，避免在正负 PMAX 边界误判运动。
            pos = tuple(p + r['delta_counts'] for p, r in zip(pos, group))
            low, high = tuple(map(min, low, pos)), tuple(map(max, high, pos))
            if all(hi - lo <= POSITION_SPAN for hi, lo in zip(high, low)):
                if (first['stamp_ms'] - start['stamp_ms']) & motor_capture.MASK32 >= SETTLE_MS:
                    samples.append((group, pos))
                continue
        if samples:
            yield samples
        samples = []
        start = first if quiet else None
        pos = low = high = (0, 0, 0)
    if samples:
        yield samples


def _motor(rows, positions):
    r = rows[0]
    codes = [row['t_int'] for row in rows]
    center = median(codes)
    mad = median(abs(code - center) for code in codes)
    step = 2 * r['tmax_nm'] / 4095
    return dict(can_id=r['can_id'], wheel=r['wheel'], pmax_rad=r['pmax_rad'],
                vmax_rad_s=r['vmax_rad_s'], tmax_nm=r['tmax_nm'],
                position_span_counts=max(positions) - min(positions),
                velocity_peak_rad_s=max(abs(row['vel_rad_s']) for row in rows),
                median_code=center, mad_code=mad, min_code=min(codes), max_code=max(codes),
                bias_nm=(center - 2047.5) * step, mad_nm=mad * step)


def estimate(data):
    """只选最长的一个合格窗口，不合并断档、不同量程或不同失能阶段。"""
    best = None
    for samples in _windows(data):
        if len(samples) < MIN_SAMPLES or (best and len(samples) <= best['samples']):
            continue
        groups, offsets = zip(*samples)
        gyro = mean(group[0]['gyro_z_rad_s'] for group in groups)
        if abs(gyro) > GYRO_MEAN:
            continue
        first = groups[0][0]
        best = dict(scope='失能静置反馈基线，仅用于观察零偏与噪声，不代表绝对转矩标定',
                    segment=first['segment'], start_ms=first['stamp_ms'],
                    end_ms=groups[-1][0]['stamp_ms'], samples=len(groups), settle_ms=SETTLE_MS,
                    gyro_mean_rad_s=gyro,
                    motors=[_motor(rows, pos) for rows, pos in zip(zip(*groups), zip(*offsets))])
    if not best:
        raise ValueError(f'没有合格的连续静置段。需三轮确认失能、IMU 有效且静止，'
                         f'跳过 {SETTLE_MS} ms 后至少 {MIN_SAMPLES} 组完整新鲜反馈，转矩在 ±10% 量程内')
    return best


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='motor_capture 采集的原始 bin')
    parser.add_argument('--output', type=Path, help='新建 JSON 文件，默认输出到终端')
    args = parser.parse_args()
    try:
        result = json.dumps(estimate(args.source.read_bytes()), ensure_ascii=False, indent=2)
        if args.output:
            with args.output.open('x', encoding='utf-8') as output:
                print(result, file=output)
        else:
            print(result)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
