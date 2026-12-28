#!/usr/bin/env python3
"""离线汇总 USART6 三轮诊断。速度、转矩和转角均保留原始 CAN 极性。"""
import argparse
from collections import Counter
from itertools import groupby
import json
import math
from pathlib import Path
from statistics import fmean

if __package__:
    from . import motor_capture as mc
else:
    import motor_capture as mc


WINDOW_MS = 200
SCALE_KEYS = ('pmax_rad', 'vmax_rad_s', 'tmax_nm')


def _baseline_motors(baseline):
    """按物理 CAN ID 匹配静置结果，避免拿另一轮或另一套量程的零点做差。"""
    try:
        entries = baseline['motors']
        motors = {m['can_id']: m for m in entries}
        if len(entries) != 3 or set(motors) != {1, 2, 3}:
            raise ValueError('静置基线需包含三台不同的电机')
        for can_id, (wheel, _) in enumerate(mc.WHEELS, 1):
            m = motors[can_id]
            if (m['wheel'] != wheel or not 0.4 * 4095 <= m['median_code'] <= 0.6 * 4095
                    or not all(math.isfinite(m[k]) and m[k] > 0 for k in SCALE_KEYS)):
                raise ValueError(f'CAN {can_id} 静置基线的轮位、零点或量程无效')
        return motors
    except (TypeError, KeyError, OverflowError) as error:
        raise ValueError('需要 torque_zero.py 生成的静置基线 JSON') from error


def _metrics(rows):
    """只比较同一连续区间内的采样点。首点的 delta 属于上一个区间，不计入。"""
    first, last = rows[0], rows[-1]
    scaled = all(r['vel_rad_s'] is not None for r in rows)
    peak = max(rows, key=lambda r: abs(r['vel_rad_s'])) if scaled else None
    counts = encoder = integral = None
    if len(rows) > 1 and all(r['dt_ms'] is not None for r in rows[1:]):
        counts = sum(r['delta_counts'] for r in rows[1:])
        if scaled:
            # decode_rows 已按当轮的 2 * PMAX 周期解绕位置。
            encoder = sum(r['delta_rad'] for r in rows[1:])
            integral = sum((a['vel_rad_s'] + b['vel_rad_s']) * b['dt_ms'] / 2000
                           for a, b in zip(rows, rows[1:]))
    result = dict(
        samples=len(rows), start_ms=first['sample_ms'], end_ms=last['sample_ms'],
        duration_ms=(last['sample_ms'] - first['sample_ms']) & mc.MASK32,
        set_mean_rad_s=fmean(r['set_rad_s'] for r in rows),
        set_peak_rad_s=max((r['set_rad_s'] for r in rows), key=abs),
        vel_mean_rad_s=fmean(r['vel_rad_s'] for r in rows) if scaled else None,
        vel_peak_rad_s=peak['vel_rad_s'] if peak else None,
        vel_peak_ms=peak['sample_ms'] if peak else None,
        torque_mean_nm=fmean(r['torque_nm'] for r in rows) if scaled else None,
        torque_peak_nm=max((r['torque_nm'] for r in rows), key=abs) if scaled else None,
        encoder_counts=counts, encoder_rad=encoder, vel_integral_rad=integral,
        encoder_minus_vel_rad=encoder - integral if encoder is not None else None)
    if 'tor_set_nm' in first:
        result['tor_set_mean_nm'] = fmean(r['tor_set_nm'] for r in rows)
        result['tor_set_peak_nm'] = max((r['tor_set_nm'] for r in rows), key=abs)
    if 'relative_nm' in first:
        result['relative_mean_nm'] = fmean(r['relative_nm'] for r in rows) if scaled else None
        result['relative_peak_nm'] = max((r['relative_nm'] for r in rows), key=abs) if scaled else None
    return result


def _runs(rows, limit):
    def phase(row):
        if not row['fresh'] or row['state'] != 1 or row['mode'] == 0:
            return None
        # 等待其余电机确认期间的保护零速不算零速保持。主动制动会清除使能标志。
        if row['mode'] == 1 and not (row['flags'] & 1):
            return None
        target = row['set_rad_s']
        if target == 0:
            return 'brake' if row['mode'] == 2 else 'zero'
        if row['mode'] == 1 and abs(target) <= limit:
            return 'low_positive' if target > 0 else 'low_negative'
        return None

    return [dict(phase=key, **_metrics(list(group)))
            for key, group in groupby(rows, phase) if key]


def _releases(rows):
    """命令按报文时间，确认和回弹按电机反馈采样时间。两者不能直接相减当作响应延迟。"""
    releases = []
    pending = None
    for i, row in enumerate(rows):
        if row['mode'] != 0:
            pending = None
            continue
        if i and rows[i - 1]['mode'] != 0:
            pending = dict(command_ms=row['stamp_ms'], command_seq=row['seq'],
                           confirm_report_ms=None, confirm_sample_ms=None, window=None)
            releases.append(pending)
        if (not i or row['dt_ms'] is None or rows[i - 1]['state'] != 1 or row['state'] != 0):
            continue
        if pending is None:
            # 记录从 mode=0 开始，或在同一失能段再次出现 1→0。不能臆测命令时刻。
            pending = dict(command_ms=None, command_seq=None)
            releases.append(pending)
        window = [row]
        for j in range(i + 1, len(rows)):
            r = rows[j]
            if (r['mode'] != 0 or r['state'] != 0 or r['dt_ms'] is None or
                    ((r['sample_ms'] - row['sample_ms']) & mc.MASK32) > WINDOW_MS):
                break
            window.append(r)
        metrics = _metrics(window)
        metrics['complete'] = metrics['duration_ms'] == WINDOW_MS and metrics['encoder_rad'] is not None
        pending.update(confirm_report_ms=row['stamp_ms'], confirm_sample_ms=row['sample_ms'],
                       window=metrics)
        pending = None
    return releases


def build_report(data, low_speed=2.0, baseline=None):
    if not math.isfinite(low_speed) or low_speed <= 0:
        raise ValueError('低速上限须为有限正数')
    zeros = _baseline_motors(baseline) if baseline is not None else None
    stats, segments = Counter(), []
    for segment, group in groupby(mc.decode_rows(data, stats), lambda r: r['segment']):
        by_can = {1: [], 2: [], 3: []}
        for r in group:
            can_id = r['can_id']
            if zeros:
                zero = zeros[can_id]
                if r['tmax_nm'] is not None and any(r[k] != zero[k] for k in SCALE_KEYS):
                    raise ValueError(f'CAN {can_id} 量程与静置基线不一致')
                r['relative_nm'] = ((r['t_int'] - zero['median_code']) * 2 * r['tmax_nm'] / 4095
                                    if r['torque_nm'] is not None else None)
            by_can[can_id].append(r)
        motors = []
        for can_id, rows in by_can.items():
            motors.append(dict(can_id=can_id, wheel=rows[0]['wheel'],
                               unusable=sum(not r['fresh'] for r in rows),
                               missing_scale=sum(r['pmax_rad'] is None for r in rows),
                               runs=_runs(rows, low_speed), releases=_releases(rows)))
        segments.append(dict(segment=segment, groups=len(by_can[1]), motors=motors))
    if not segments:
        raise ValueError(f'没有有效诊断组，统计 {dict(stats)}')
    result = dict(stats=dict(stats), low_speed_rad_s=low_speed, window_ms=WINDOW_MS, segments=segments)
    if zeros:
        result['baseline_codes_by_can'] = {str(k): m['median_code'] for k, m in zeros.items()}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='已有的 USART6 诊断 bin')
    parser.add_argument('--low-speed', type=float, default=2.0, help='低速目标绝对值上限，默认 2 rad/s')
    parser.add_argument('--baseline', type=Path, help='用 torque_zero.py 的 JSON 计算相对转矩')
    parser.add_argument('--output', type=Path, help='新建 JSON 文件，省略时输出到标准输出')
    args = parser.parse_args()
    try:
        baseline = json.loads(args.baseline.read_text(encoding='utf-8')) if args.baseline else None
        if args.baseline and baseline is None:
            raise ValueError('静置基线不能为空')
        report = build_report(args.source.read_bytes(), args.low_speed, baseline)
        text = json.dumps(report, indent=2, allow_nan=False)
        if args.output:
            with args.output.open('x', encoding='utf-8') as output:
                print(text, file=output)
        else:
            print(text)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
