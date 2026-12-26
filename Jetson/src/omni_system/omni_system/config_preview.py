"""从编译结果与出发区选择生成赛前预览。
路线摘要供仿真调用，完整预检展示现场覆盖及模型路径。
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from .zone_compiler import ZONE_ALIASES, ZoneSelection, _ALIASES, _DEFAULT_SIDES


def _warning(default: str, side: str) -> str:
    return f' [WARN: safe_zone 覆盖 {default}->{side}]' if side != default else ''


def route_summary(compiled: dict[str, dict[str, Any]], selection: ZoneSelection | None = None) -> str:
    """从节点实收参数生成预览。"""
    m = compiled['mission_node']
    side = 'blue' if compiled['detect_node']['field.use_blue_interior'] else 'red'
    start_deg = math.degrees(m['start_yaw_rad'])
    safe_deg = math.degrees(m['safe_zone_yaw_rad'])
    turn = math.remainder(safe_deg - start_deg, 360.0)
    name = m['active_departure_zone']
    number = ZONE_ALIASES.get(name, name)
    alias = _ALIASES[number]
    default = selection.default_safe_zone if selection else _DEFAULT_SIDES[number]
    warning = _warning(default, side)
    return (
        f"{number}({alias}) ({m['start_x_m']:+.2f}, {m['start_y_m']:+.2f}) "
        f"{start_deg:+.1f}° | {m['initial_speed_mps']:.2f} m/s × {m['initial_duration_s']:.2f} s "
        f"→ {side} ({m['safe_zone_x_m']:+.2f}, {m['safe_zone_y_m']:+.2f}) {safe_deg:.1f}° "
        f"| 相对起始航向 {turn:+.1f}° (左正右负){warning}"
    )


def format_launch_preflight(compiled: dict[str, dict[str, Any]], selection: ZoneSelection) -> str:
    m = compiled['mission_node']
    detect = compiled['detect_node']
    chassis = compiled['chassis_node']
    side = selection.resolved_safe_zone
    sources = {'zone_override': '本区覆盖', 'global_control': '全局', 'auto_distance': '距离自动换算'}
    x, y = selection.start_xy_m
    speed, duration = selection.initial_speed_mps, selection.initial_duration_s
    forbidden = '+X > 0.85' if side == 'red' else '-X < -0.85'
    if m['avoid_opponent_safe_zone']:
        forbidden += ' 且 |y| < 0.50'
    else:
        forbidden = '关闭'
    lines = [
        f'出发区 {selection.display_name} 起点 ({x:+.2f}, {y:+.2f}) m，朝向堆心 {selection.start_yaw_deg:+.1f}°',
        f'直行 {speed:.2f} m/s（{sources[selection.speed_source]}）× {duration:.2f} s'
        f'（{sources[selection.duration_source]}），名义距离 {speed * duration:.2f} m',
        f"安全区 {side} 停靠 ({m['safe_zone_x_m']:+.2f}, {m['safe_zone_y_m']:+.2f}) m，"
        f"航向 {math.degrees(m['safe_zone_yaw_rad']):.1f}°，内场 {side}"
        f" use_blue_interior={detect['field.use_blue_interior']}"
        + _warning(selection.default_safe_zone, side),
        f"边界 ±{m['arena_half_extent_m']:.2f} m，对方禁区 {forbidden}",
        f"串口 {chassis['serial_device']}，波特率 {chassis['baudrate']}，auto_start={m['auto_start']}",
    ]
    for key, label in (('seg_model_path', '模型'), ('seg_labels_path', '标签')):
        path = detect[key]
        state = '存在' if Path(path).is_file() else '缺失'
        lines.append(f'{label} {path}（{state}）')
    return '\n'.join(lines)
