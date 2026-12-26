"""出发区、停靠位与开局直行参数的解析及赛前预检。"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from .config_validators import ConfigError, _as_number, _nonneg, _positive, _vec

ZONE_ALIASES = {
    'left_red': 'zone_1',
    'right_red': 'zone_2',
    'right_blue': 'zone_3',
    'left_blue': 'zone_4',
}

_ALIASES = {number: alias for alias, number in ZONE_ALIASES.items()}
_DEFAULT_SIDES = {'zone_1': 'red', 'zone_2': 'red', 'zone_3': 'blue', 'zone_4': 'blue'}


@dataclass(frozen=True)
class ZoneSelection:
    canonical_id: str
    alias: str
    input_name: str
    default_safe_zone: str
    resolved_safe_zone: str
    start_xy_m: tuple[float, float]
    start_yaw_deg: float
    initial_speed_mps: float
    initial_duration_s: float
    duration_source: str
    speed_source: str

    @property
    def display_name(self) -> str:
        return f'{self.canonical_id} ({self.alias})'

    @property
    def safe_zone_overridden(self) -> bool:
        return self.default_safe_zone != self.resolved_safe_zone


def _normalize_zone_name(raw: str) -> str:
    """归一化出发区名称（支持数字、zoneN、短横线与大小写别名）。"""
    name = raw.strip().lower().replace('-', '_')
    if name in ('1', '2', '3', '4'):
        return f'zone_{name}'
    if len(name) == 5 and name.startswith('zone') and name[4] in ('1', '2', '3', '4'):
        return f'zone_{name[4]}'
    return name


def resolve_zone(
    cfg: dict[str, Any], departure_zone_override: str | None = None,
    safe_zone_override: str | None = None,
) -> ZoneSelection:
    arena = cfg['arena']
    zones = arena['departure_zones']
    targets = arena['safe_zones']
    match = cfg['match']
    name = _normalize_zone_name((departure_zone_override or '').strip() or str(match['active_departure_zone']))
    number = ZONE_ALIASES.get(name, name)
    if number not in _ALIASES or number not in zones:
        raise ConfigError(f'Unknown departure_zone {name!r}, available: {sorted(zones)}')
    extent = _positive(arena['arena_half_extent_m'], 'arena.arena_half_extent_m')
    pile = _vec(arena['pile_scatter_xy_m'], 2, 'arena.pile_scatter_xy_m')
    if max(map(abs, pile)) > extent:
        raise ConfigError('arena.pile_scatter_xy_m 越界')
    limit = _nonneg(cfg['chassis']['max_linear_mps'], 'chassis.max_linear_mps')
    control = cfg['control']
    for color in ('red', 'blue'):
        path = f'arena.safe_zones.{color}'
        target = targets.get(color, {})
        pose = _vec(target.get('safe_zone_standoff_xy_yaw_deg'), 3, f'{path}.safe_zone_standoff_xy_yaw_deg')
        if max(abs(pose[0]), abs(pose[1])) > extent + 1e-6 or (pose[0] >= 0 if color == 'red' else pose[0] <= 0):
            raise ConfigError(f'{path}.safe_zone_standoff_xy_yaw_deg 越界或阵营方向错误')
        yaw = math.radians(pose[2])
        if (color == 'red' and math.cos(yaw) >= -1e-12) or (color == 'blue' and math.cos(yaw) <= 1e-12):
            raise ConfigError(f'{path}.safe_zone_standoff_xy_yaw_deg 航向错误')
        for key, sign in (('left_half_lateral_offset_m', 1), ('right_half_lateral_offset_m', -1)):
            lateral = _as_number(target.get(key), f'{path}.{key}')
            if max(abs(pose[0] - lateral * math.sin(yaw)), abs(pose[1] + lateral * math.cos(yaw))) > extent:
                raise ConfigError(f'{path}.{key} 停靠点越界')
            if sign * lateral <= 0:
                raise ConfigError(f'{path}.{key} 左右偏移方向错误')

    requested = (safe_zone_override or '').strip() or str(match.get('safe_zone', 'auto'))
    requested = requested.strip().lower()
    if requested not in ('auto', 'red', 'blue'):
        raise ConfigError(f'Unknown safe_zone {requested!r}. Use auto, red or blue')
    for key, start in zones.items():
        path = f'arena.departure_zones.{key}'
        default = str(start.get('safe_zone', '')).strip().lower()
        if default not in ('red', 'blue'):
            raise ConfigError(f'{path}.safe_zone 必须为 red 或 blue')
        x, y = _vec(start.get('start_xy_m'), 2, f'{path}.start_xy_m')
        dx, dy = pile[0] - x, pile[1] - y
        distance = math.hypot(dx, dy)
        if max(abs(x), abs(y)) > extent + 1e-6 or distance <= 0.10:
            raise ConfigError(f'{path}.start_xy_m 越界或距物块堆不足 0.10 m')
        speed = _positive(start.get('initial_speed_mps', control.get('initial_speed_mps', 0.50)),
                          f'{path}.initial_speed_mps')
        if limit > 0 and speed > limit:
            raise ConfigError(f'{path}.initial_speed_mps 超过 chassis.max_linear_mps')
        duration = _nonneg(start.get('initial_duration_s', control.get('initial_duration_s', 0.0)),
                           f'{path}.initial_duration_s')
        source = 'zone_override' if 'initial_duration_s' in start else 'global_control'
        if duration == 0:
            duration = distance / speed
            source = 'auto_distance'
        if duration > 15:
            raise ConfigError(f'{path}.initial_duration_s 超过 15 s')
        if key == number:
            selection = ZoneSelection(
                number, _ALIASES[number], name, default, default if requested == 'auto' else requested,
                (x, y), math.degrees(math.atan2(dy, dx)), speed, duration, source,
                'zone_override' if 'initial_speed_mps' in start else 'global_control')
    return selection
