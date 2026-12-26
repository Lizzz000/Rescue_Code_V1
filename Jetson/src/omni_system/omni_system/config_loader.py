"""Rescue_omni 配置加载与 ROS 2 节点参数编译器。"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import yaml


ZONE_ALIASES = {
    'left_red': 'zone_1',
    'right_red': 'zone_2',
    'right_blue': 'zone_3',
    'left_blue': 'zone_4',
}

_VALID_BAUDRATES = {115200, 230400, 460800, 921600, 1000000, 2000000}


class ConfigError(ValueError):
    """Raised when robot configuration is invalid."""


def _deep_merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    out = dict(base)
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_merge(out[k], v)
        else:
            out[k] = v
    return out


def _get_nested(cfg: dict[str, Any], dotted: str) -> Any:
    cur: Any = cfg
    for part in dotted.split('.'):
        if not isinstance(cur, dict) or part not in cur:
            return None
        cur = cur[part]
    return cur


def load_yaml(path: Path) -> dict[str, Any]:
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ConfigError(f'{path} must contain a YAML mapping')
    return data


def _normalize_zone_name(raw: str) -> str:
    """归一化出发区名称（支持数字、zoneN、短横线与大小写别名）。"""
    name = raw.strip().lower().replace('-', '_')
    if name in ('1', '2', '3', '4'):
        return f'zone_{name}'
    if len(name) == 5 and name.startswith('zone') and name[4] in ('1', '2', '3', '4'):
        return f'zone_{name[4]}'
    return name


def load_and_validate(config_path: Path, schema_path: Path | None = None) -> dict[str, Any]:
    """加载主配置与高级配置并按 schema.json 校验必填项。"""
    base = load_yaml(config_path)
    adv_ref = base.pop('advanced_config', None)
    merged = base
    if isinstance(adv_ref, str) and adv_ref.strip():
        adv_path = Path(adv_ref)
        if not adv_path.is_absolute():
            adv_path = config_path.parent / adv_path
        merged = _deep_merge(load_yaml(adv_path), base)

    if schema_path is None:
        schema_path = config_path.parent / 'schema.json'
    if schema_path.exists():
        schema = json.loads(schema_path.read_text(encoding='utf-8'))
        missing = [k for k in schema.get('required', []) if _get_nested(merged, k) is None]
        if missing:
            raise ConfigError(f'Missing required config keys: {missing}')
    return merged


def _resolve_model_path(
    path_value: str,
    base_dir: Path,
    vision_share: Path | None = None,
) -> str:
    s = str(path_value).strip()
    if not s:
        return ''
    p = Path(s)
    if p.is_absolute():
        return str(p.resolve())

    rel_variants = [p]
    if len(p.parts) >= 2 and p.parts[0] == 'models':
        rel_variants.append(Path('Models', *p.parts[1:]))

    candidates: list[Path] = []
    for rel in rel_variants:
        candidates.append(base_dir / rel)
        candidates.append(base_dir / 'src' / 'omni_perception' / 'vision' / rel)
    if vision_share is not None:
        candidates.append(vision_share / 'models' / p.name)
        for rel in rel_variants:
            candidates.append(vision_share / rel)
    for ancestor in list(base_dir.parents)[:4]:
        for rel in rel_variants:
            candidates.append(ancestor / rel)
            candidates.append(ancestor / 'src' / 'omni_perception' / 'vision' / rel)

    for candidate in candidates:
        if candidate.exists():
            return str(candidate.resolve())
    return str((base_dir / p).resolve())


def _compile_field_params(vision: dict[str, Any]) -> dict[str, Any]:
    f = vision.get('field', {})

    def pair(key: str, default_lo: float, default_hi: float) -> tuple[float, float]:
        val = f.get(key, [default_lo, default_hi])
        return float(val[0]), float(val[1])

    p_lo, p_hi = pair('purple_hue_range_deg', -80.0, -15.0)
    pl_min, pl_max = pair('purple_L_range', 8.0, 96.0)
    mr_lo, mr_hi = pair('min_rect_ratio_range', 1.2, 12.0)
    qs_lo, qs_hi = pair('quad_side_ratio_range', 0.2, 6.0)
    bs_lo, bs_hi = pair('black_search_range', 0.14, 0.86)
    br_lo, br_hi = pair('black_row_range', 0.12, 0.88)
    rh_lo, rh_hi = pair('red_hue_range_deg', -12.0, 46.0)
    bh_lo, bh_hi = pair('blue_hue_range_deg', -140.0, -80.0)

    return {
        'field.proc_width': int(f.get('proc_width', 1280)),
        'field.neutral_reference_luma': int(f.get('neutral_reference_luma', 0)),
        'field.proc_height': int(f.get('proc_height', 720)),
        'field.field_w_m': float(vision.get('field_w_m', 0.66)),
        'field.field_h_m': float(vision.get('field_h_m', 0.36)),
        'field.bev_px_per_m': float(f.get('bev_px_per_m', 400.0)),
        'field.bev_width': int(f.get('bev_width', 0)),
        'field.bev_height': int(f.get('bev_height', 0)),
        'field.wall_thickness_m': float(f.get('wall_thickness_m', 0.030)),
        'field.purple_hue_lo_deg': p_lo,
        'field.purple_hue_hi_deg': p_hi,
        'field.purple_chroma_ratio_min': float(f.get('purple_chroma_ratio_min', 0.5)),
        'field.purple_L_min': pl_min,
        'field.purple_L_max': pl_max,
        'field.morph_close_ksize': int(f.get('morph_close_ksize', 5)),
        'field.morph_close_iter': int(f.get('morph_close_iter', 2)),
        'field.morph_dilate_ksize': int(f.get('morph_dilate_ksize', 3)),
        'field.morph_dilate_iter': int(f.get('morph_dilate_iter', 2)),
        'field.min_area_frac': float(f.get('min_area_frac', 0.004)),
        'field.min_rect_ratio_lo': mr_lo,
        'field.min_rect_ratio_hi': mr_hi,
        'field.max_border_touch': int(f.get('max_border_touch', 2)),
        'field.min_fill_ratio': float(f.get('min_fill_ratio', 0.45)),
        'field.max_candidates_try': int(f.get('max_candidates_try', 4)),
        'field.corner_exclude_frac': float(f.get('corner_exclude_frac', 0.06)),
        'field.edge_bins': int(f.get('edge_bins', 32)),
        'field.edge_band_frac': float(f.get('edge_band_frac', 0.18)),
        'field.fit_outlier_px': float(f.get('fit_outlier_px', 2.0)),
        'field.fit_iterations': int(f.get('fit_iterations', 4)),
        'field.min_side_points': int(f.get('min_side_points', 8)),
        'field.min_side_inliers': int(f.get('min_side_inliers', 6)),
        'field.prior_corner_tol_frac': float(f.get('prior_corner_tol_frac', 0.12)),
        'field.quad_min_area_frac': float(f.get('quad_min_area_frac', 0.004)),
        'field.quad_side_ratio_lo': qs_lo,
        'field.quad_side_ratio_hi': qs_hi,
        'field.use_aspect_check': bool(f.get('use_aspect_check', False)),
        'field.quad_max_aspect_err': float(f.get('quad_max_aspect_err', 2.0)),
        'field.black_width_m': float(vision.get('black_width_m', 0.020)),
        'field.black_search_lo': bs_lo,
        'field.black_search_hi': bs_hi,
        'field.black_row_lo': br_lo,
        'field.black_row_hi': br_hi,
        'field.black_min_depth': float(f.get('black_min_depth', 0.35)),
        'field.black_conf_depth': float(f.get('black_conf_depth', 0.7)),
        'field.black_score_frac': float(f.get('black_score_frac', 0.6)),
        'field.black_max_width_frac': float(f.get('black_max_width_frac', 0.06)),
        'field.black_max_lift': float(f.get('black_max_lift', 0.25)),
        'field.black_max_offset_frac': float(f.get('black_max_offset_frac', 0.04)),
        'field.red_hue_lo_deg': rh_lo,
        'field.red_hue_hi_deg': rh_hi,
        'field.red_chroma_ratio_min': float(f.get('red_chroma_ratio_min', 0.6)),
        'field.red_L_min': float(f.get('red_L_min', 15.0)),
        'field.use_blue_interior': bool(f.get('use_blue_interior', False)),
        'field.blue_hue_lo_deg': bh_lo,
        'field.blue_hue_hi_deg': bh_hi,
        'field.blue_chroma_ratio_min': float(f.get('blue_chroma_ratio_min', 0.6)),
        'field.blue_L_min': float(f.get('blue_L_min', 12.0)),
        'field.interior_open_ksize': int(f.get('interior_open_ksize', 3)),
        'field.bev_border_margin_frac': float(f.get('bev_border_margin_frac', 0.04)),
        'field.locate_hits_needed': int(f.get('locate_hits_needed', 2)),
        'field.lost_frames_to_search': int(f.get('lost_frames_to_search', 6)),
        'field.refit_every': int(f.get('refit_every', 10)),
        'field.track_window_scale': float(f.get('track_window_scale', 1.35)),
        'field.edge_samples': int(f.get('edge_samples', 40)),
        'field.edge_probe_radius': int(f.get('edge_probe_radius', 3)),
        'field.edge_support_min': float(f.get('edge_support_min', 0.25)),
        'field.edge_support_strong': float(f.get('edge_support_strong', 0.35)),
        'field.w_purple': float(f.get('w_purple', 0.3)),
        'field.w_temporal': float(f.get('w_temporal', 0.3)),
        'field.w_red_inside': float(f.get('w_red_inside', 0.2)),
        'field.w_red_outside': float(f.get('w_red_outside', 0.15)),
        'field.w_geometry': float(f.get('w_geometry', 0.05)),
        'field.min_total_score': float(f.get('min_total_score', 0.45)),
        'field.min_purple_score': float(f.get('min_purple_score', 0.28)),
        'field.purple_lost_threshold': float(f.get('purple_lost_threshold', 0.15)),
        'field.red_inside_min': float(f.get('red_inside_min', 0.15)),
        'field.red_cells_min': int(f.get('red_cells_min', 4)),
        'field.red_outside_max': float(f.get('red_outside_max', 0.25)),
        'field.expand_frac': float(f.get('expand_frac', 0.08)),
        'field.red_grid_cols': int(f.get('red_grid_cols', 4)),
        'field.red_grid_rows': int(f.get('red_grid_rows', 2)),
        'field.red_cell_min': float(f.get('red_cell_min', 0.1)),
        'field.pred_velocity_gain': float(f.get('pred_velocity_gain', 0.7)),
        'field.max_jump_frac': float(f.get('max_jump_frac', 0.35)),
        'field.jump_accept_frac': float(f.get('jump_accept_frac', 0.35)),
        'field.switch_confirm_frames': int(f.get('switch_confirm_frames', 2)),
        'field.fast_switch_purple': float(f.get('fast_switch_purple', 0.45)),
        'field.fast_switch_red_inside': float(f.get('fast_switch_red_inside', 0.45)),
        'field.fast_switch_red_outside': float(f.get('fast_switch_red_outside', 0.12)),
        'field.max_hold_frames': int(f.get('max_hold_frames', 5)),
    }


def _as_bool(value: Any, name: str) -> bool:
    # YAML 中带引号的 "false" 是非空字符串，不能按 Python 真值启动底盘。
    if not isinstance(value, bool):
        raise ConfigError(f'{name} must be a YAML boolean (true or false)')
    return value


def _as_number(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f'{name} must be a number')
    number = float(value)
    if not math.isfinite(number):
        raise ConfigError(f'{name} must be finite')
    return number


def _as_int(
    value: Any,
    name: str,
    *,
    minimum: int | None = None,
    maximum: int | None = None,
) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ConfigError(f'{name} must be an integer')
    if minimum is not None and value < minimum:
        raise ConfigError(f'{name} must be >= {minimum}')
    if maximum is not None and value > maximum:
        raise ConfigError(f'{name} must be <= {maximum}')
    return value


def _shared_class_config(cfg: dict[str, Any]) -> tuple[dict[str, int], list[int], list[float]]:
    shared = cfg.get('shared', {})
    if not isinstance(shared, dict):
        raise ConfigError('shared must be a mapping')
    classes = shared.get('classes', {})
    if not isinstance(classes, dict):
        raise ConfigError('shared.classes must be a mapping')
    class_ids = {
        name: _as_int(classes.get(name, default), f'shared.classes.{name}', minimum=0, maximum=0x7FFFFFFF)
        for name, default in (('green', 0), ('blue', 1), ('black', 2), ('orange', 3))
    }
    if len(set(class_ids.values())) != len(class_ids):
        raise ConfigError('shared.classes IDs must be distinct')

    raw_candidates = shared.get('candidate_ids', [0, 2, 3])
    if not isinstance(raw_candidates, list) or not raw_candidates:
        raise ConfigError('shared.candidate_ids must be a non-empty list')
    candidate_ids = [
        _as_int(item, 'shared.candidate_ids', minimum=0, maximum=0x7FFFFFFF)
        for item in raw_candidates
    ]
    if len(set(candidate_ids)) != len(candidate_ids):
        raise ConfigError('shared.candidate_ids must not contain duplicates')
    if class_ids['blue'] in candidate_ids:
        raise ConfigError('shared.candidate_ids must not contain shared.classes.blue')
    if class_ids['green'] not in candidate_ids:
        raise ConfigError('shared.candidate_ids must contain shared.classes.green')

    raw_points = shared.get('candidate_class_points', [5.0, 10.0, 15.0])
    if not isinstance(raw_points, list):
        raise ConfigError('shared.candidate_class_points must be a list')
    candidate_points = [_nonneg(item, 'shared.candidate_class_points') for item in raw_points]
    if candidate_points and len(candidate_points) != len(candidate_ids):
        raise ConfigError('shared.candidate_class_points length must match shared.candidate_ids')
    return class_ids, candidate_ids, candidate_points


def _vec(value: Any, length: int, name: str) -> list[float]:
    if not isinstance(value, list) or len(value) != length:
        raise ConfigError(f'{name} must have length {length}')
    return [_as_number(item, name) for item in value]


def _nonneg(value: Any, name: str) -> float:
    number = _as_number(value, name)
    if number < 0.0:
        raise ConfigError(f'{name} must be >= 0')
    return number


def _positive(value: Any, name: str) -> float:
    number = _as_number(value, name)
    if number <= 0.0:
        raise ConfigError(f'{name} must be > 0')
    return number


def _reject_empty_lists(value: Any, path: str) -> None:
    if isinstance(value, list):
        if len(value) == 0:
            raise ConfigError(f'empty list at {path}')
        for index, item in enumerate(value):
            _reject_empty_lists(item, f'{path}[{index}]')
    elif isinstance(value, dict):
        for key, item in value.items():
            _reject_empty_lists(item, f'{path}.{key}')


def _selected_zone(
    cfg: dict[str, Any], departure_zone_override: str | None, safe_zone_override: str | None,
) -> tuple[str, dict[str, Any]]:
    """解析当前出发区及其对应的安全区配置。"""
    arena = cfg.get('arena', {})
    zones = arena.get('departure_zones', {})
    if not isinstance(zones, dict) or not zones:
        raise ConfigError('arena.departure_zones is empty')
    match = cfg.get('match', {})
    override = (departure_zone_override or '').strip()
    zone_name = _normalize_zone_name(override or str(match.get('active_departure_zone', '')))
    number = ZONE_ALIASES.get(zone_name, zone_name)
    if number not in zones or not isinstance(zones[number], dict):
        available = ', '.join(sorted(str(key) for key in zones))
        raise ConfigError(f"Unknown departure_zone {zone_name!r}, available: {available}")
    start = zones[number]
    side_raw = (safe_zone_override or '').strip() or str(match.get('safe_zone', 'auto'))
    side = side_raw.strip().lower()
    if side == 'auto':
        if 'safe_zone' in start:
            side = str(start['safe_zone']).strip().lower()
        elif 'safe_zone_standoff_xy_yaw_deg' in start:
            return zone_name, start
        else:
            raise ConfigError(f'Departure zone {number!r} is missing safe_zone mapping')
    targets = arena.get('safe_zones', {})
    if side not in ('red', 'blue') or side not in targets:
        raise ConfigError(f'Unknown safe_zone {side!r}. Use auto, red or blue and check arena.safe_zones')
    return zone_name, {**start, **targets[side], 'use_blue_interior': side == 'blue'}


def route_summary(compiled: dict[str, dict[str, Any]]) -> str:
    """从节点实收参数生成预览。"""
    m = compiled['mission_node']
    side = 'blue' if compiled['detect_node']['field.use_blue_interior'] else 'red'
    start_deg = math.degrees(m['start_yaw_rad'])
    safe_deg = math.degrees(m['safe_zone_yaw_rad'])
    turn = math.remainder(safe_deg - start_deg, 360.0)
    return (
        f"{m['active_departure_zone']} ({m['start_x_m']:+.2f}, {m['start_y_m']:+.2f}) "
        f"{start_deg:+.1f}° | {m['initial_speed_mps']:.2f} m/s × {m['initial_duration_s']:.2f} s "
        f"→ {side} ({m['safe_zone_x_m']:+.2f}, {m['safe_zone_y_m']:+.2f}) {safe_deg:.1f}° "
        f"| 相对起始航向 {turn:+.1f}° (左正右负)"
    )


def _cargo_geometry_params(cfg: dict[str, Any]) -> dict[str, Any]:
    projection = cfg.get('camera', {}).get('projection', {})
    roi = cfg['gripper']['roi']
    avoid = cfg['control'].get('blue_avoid', {})
    fx, fy, cx, cy = _vec(projection.get('intrinsics_px', [780, 780, 967.392, 540]),
                          4, 'camera.projection.intrinsics_px')
    x, y, z = _vec(projection.get('position_m', [0.05, 0, 0.25]), 3, 'camera.projection.position_m')
    pitch = _as_number(projection.get('pitch_deg', 41.06654546), 'camera.projection.pitch_deg')
    height = _nonneg(projection.get('cargo_center_height_m', 0.03), 'camera.projection.cargo_center_height_m')
    near, far = _vec(roi.get('forward_range_m', [0.08, 0.20]), 2, 'gripper.roi.forward_range_m')
    if fx <= 0 or fy <= 0 or z <= height:
        raise ConfigError('camera.projection requires positive focal lengths and camera above cargo centers')
    if near >= far:
        raise ConfigError('gripper.roi.forward_range_m must be ordered [near, far]')
    return {
        'camera_fx_px': fx, 'camera_fy_px': fy, 'camera_cx_px': cx, 'camera_cy_px': cy,
        'camera_x_m': x, 'camera_y_m': y, 'camera_z_m': z,
        'camera_pitch_rad': math.radians(pitch),
        'cargo_center_height_m': height,
        'gripper_roi_x_min_m': near, 'gripper_roi_x_max_m': far,
        'gripper_roi_half_width_m': _positive(roi.get('half_width_m', 0.045), 'gripper.roi.half_width_m'),
        'blue_avoid_enabled': _as_bool(avoid.get('enabled', True), 'control.blue_avoid.enabled'),
        'blue_avoid_clearance_m': _nonneg(avoid.get('clearance_m', 0.25), 'control.blue_avoid.clearance_m'),
        'blue_avoid_lookahead_m': _nonneg(avoid.get('lookahead_m', 1.2), 'control.blue_avoid.lookahead_m'),
        'blue_avoid_min_confidence': _nonneg(avoid.get('min_confidence', 0.25), 'control.blue_avoid.min_confidence'),
    }


def _mission_params(cfg: dict[str, Any], zone_name: str, zone: dict[str, Any]) -> dict[str, Any]:
    match = cfg.get('match', {})
    mission = cfg.get('mission', {})
    for section in ('match', 'mission'):
        for name in ('max_supply_count', 'max_total_deliveries', 'match_duration_s'):
            if name in cfg.get(section, {}):
                raise ConfigError(f'{section}.{name} 已停用。连续搬运请用 PAUSE 停车，移除此键后启动。')
    arena = cfg.get('arena', {})
    scatter = cfg.get('scatter', {})
    gripper = cfg.get('gripper', {})
    roi = gripper.get('roi', {})
    recover = gripper.get('roi_fail_recovery', {})
    drop = cfg.get('drop', {})
    control = cfg.get('control', {})
    if 'blind_push_duration_s' in drop or 'blind_push_speed_mps' in drop:
        raise ConfigError('请移除定时盲推参数，按现场停靠位置标定 drop.release_advance_m 和 drop.release_speed_mps。')
    if 'enabled' in roi:
        raise ConfigError('gripper.roi.enabled 已停用，闭爪后必须验收，请移除此键。')
    if 'servo_kp_cargo_x' in control or 'servo_kp_cargo_y' in control:
        raise ConfigError('请用 control.servo_kp_cargo（1/s）替换旧的图像轴增益。')
    confirm_frames = _positive(drop.get('zone_align_confirm_frames', 2), 'drop.zone_align_confirm_frames')
    if not confirm_frames.is_integer() or confirm_frames > 0xFFFFFFFF:
        raise ConfigError('drop.zone_align_confirm_frames must be a positive uint32')
    parallel_deg = _as_number(drop.get('zone_parallel_tol_deg', 2.0), 'drop.zone_parallel_tol_deg')
    if not 0.0 < parallel_deg <= 10.0:
        raise ConfigError('drop.zone_parallel_tol_deg must be in (0, 10]')
    delay = _nonneg(control.get('command_delay_s', 0.04), 'control.command_delay_s')
    boost = _nonneg(control.get('load_boost_limit', 0.10), 'control.load_boost_limit')
    if delay > 0.15 or boost > 0.15:
        raise ConfigError('control.command_delay_s and control.load_boost_limit must be <= 0.15')
    class_ids, _, _ = _shared_class_config(cfg)
    max_targets_per_trip = _as_int(
        match['max_targets_per_trip'], 'match.max_targets_per_trip', minimum=0, maximum=0x7FFFFFFF)
    roi_confirm_frames = _as_int(
        roi.get('confirm_frames', 3), 'gripper.roi.confirm_frames', minimum=1, maximum=0x7FFFFFFF)
    roi_min_pass_frames = _as_int(
        roi.get('min_pass_frames', 2), 'gripper.roi.min_pass_frames', minimum=1)
    if roi_min_pass_frames > roi_confirm_frames:
        raise ConfigError('gripper.roi.min_pass_frames must be <= gripper.roi.confirm_frames')
    cargo_align_confirm_frames = _as_int(
        control.get('cargo_align_confirm_frames', 2),
        'control.cargo_align_confirm_frames',
        minimum=1,
        maximum=0x7FFFFFFF,
    )
    tracking = cfg.get('tracking', {})
    trk = tracking.get('track', {})

    start = _vec(zone.get('start_xy_m'), 2, f'{zone_name}.start_xy_m')
    safe = _vec(zone.get('safe_zone_standoff_xy_yaw_deg'), 3, f'{zone_name}.safe_zone_standoff_xy_yaw_deg')
    pile = _vec(arena.get('pile_scatter_xy_m', [0.0, 0.0]), 2, 'arena.pile_scatter_xy_m')
    dx = pile[0] - start[0]
    dy = pile[1] - start[1]
    speed = _as_number(zone.get('initial_speed_mps', control.get('initial_speed_mps', 0.50)),
                       f'{zone_name}.initial_speed_mps')
    if speed <= 0:
        raise ConfigError(f'{zone_name}.initial_speed_mps must be > 0')
    duration = _nonneg(zone.get('initial_duration_s', control.get('initial_duration_s', 0.0)),
                       f'{zone_name}.initial_duration_s')
    if duration == 0:
        duration = math.hypot(dx, dy) / speed

    roi_xywh = _vec(roi.get('xywh_norm', [0.35, 0.66, 0.30, 0.32]), 4, 'gripper.roi.xywh_norm')
    whole = _vec(drop.get('whole_target_xy', [0.5077, 0.3250]), 2, 'drop.whole_target_xy')
    left_half = _vec(drop.get('left_half_target_xy', [0.50, 0.34]), 2, 'drop.left_half_target_xy')
    right_half = _vec(drop.get('right_half_target_xy', [0.50, 0.34]), 2, 'drop.right_half_target_xy')
    zone_tol = _vec(drop.get('zone_align_tol_xy', [0.020, 0.012]), 2, 'drop.zone_align_tol_xy')
    cargo_xy = _vec(control.get('cargo_target_xy', [0.50, 0.80]), 2, 'control.cargo_target_xy')
    cargo_tol = _vec(control.get('cargo_align_tol_xy', [0.025, 0.025]), 2, 'control.cargo_align_tol_xy')
    if zone.get('transit_waypoints'):
        raise ConfigError('定时直行不使用 transit_waypoints，请改用 control.initial_speed_mps 和 initial_duration_s')

    def deg(name: str, value: Any) -> float:
        return _as_number(value, name) * math.pi / 180.0

    return {
        'auto_start': _as_bool(match['auto_start'], 'match.auto_start'),
        'max_targets_per_trip': max_targets_per_trip,
        'first_trip_single_green': _as_bool(match['first_trip_single_green'], 'match.first_trip_single_green'),
        'operator_clear_required': _as_bool(match['operator_clear_required'], 'match.operator_clear_required'),
        'active_departure_zone': zone_name,
        'green_class_id': class_ids['green'],
        'blue_class_id': class_ids['blue'],
        'black_class_id': class_ids['black'],
        'orange_class_id': class_ids['orange'],
        'start_x_m': start[0],
        'start_y_m': start[1],
        'start_yaw_rad': math.atan2(dy, dx),
        'initial_speed_mps': speed,
        'initial_duration_s': duration,
        'safe_search_half_angle_rad': deg('control.safe_search_half_angle_deg',
                                          control.get('safe_search_half_angle_deg', 45.0)),
        'safe_search_wz_rad_s': _nonneg(control.get('safe_search_wz_rad_s', 1.50),
                                        'control.safe_search_wz_rad_s'),
        'pile_x_m': pile[0],
        'pile_y_m': pile[1],
        'center_search_standoff_m': _nonneg(arena.get('center_search_standoff_m', 0.20), 'arena.center_search_standoff_m'),
        'arena_half_extent_m': _nonneg(arena.get('arena_half_extent_m', 1.35), 'arena.arena_half_extent_m'),
        'avoid_opponent_safe_zone': _as_bool(arena.get('avoid_opponent_safe_zone', True), 'arena.avoid_opponent_safe_zone'),
        'safe_zone_x_m': safe[0],
        'safe_zone_y_m': safe[1],
        'safe_zone_yaw_rad': deg(f'{zone_name}.safe_yaw_deg', safe[2]),
        'left_half_lateral_offset_m': _as_number(zone.get('left_half_lateral_offset_m', 0.155), 'left_half_lateral_offset_m'),
        'right_half_lateral_offset_m': _as_number(zone.get('right_half_lateral_offset_m', -0.155), 'right_half_lateral_offset_m'),
        'scatter_enabled': _as_bool(scatter.get('enabled', True), 'scatter.enabled'),
        'scatter_spin_angle_rad': deg('scatter.spin_angle_deg', scatter.get('spin_angle_deg', 360.0)),
        'scatter_spin_wz_rad_s': _as_number(scatter.get('spin_wz_rad_s', 2.20), 'scatter.spin_wz_rad_s'),
        'scatter_spin_vx_mps': _as_number(scatter.get('spin_vx_mps', 0.0), 'scatter.spin_vx_mps'),
        'scatter_timeout_s': _nonneg(scatter.get('timeout_s', 5.0), 'scatter.timeout_s'),
        'gripper_open_deg': _as_number(gripper.get('open_deg', 0.0), 'gripper.open_deg'),
        'gripper_close_deg': _as_number(gripper.get('close_deg', -50.0), 'gripper.close_deg'),
        'gripper_cmd_timeout_ms': int(_nonneg(gripper.get('cmd_timeout_ms', 1500), 'gripper.cmd_timeout_ms')),
        'gripper_wait_timeout_s': _nonneg(gripper.get('wait_timeout_s', 0.0), 'gripper.wait_timeout_s'),
        'keep_closed_while_moving': _as_bool(gripper.get('keep_closed_while_moving', True), 'gripper.keep_closed_while_moving'),
        'grasp_advance_speed_mps': _nonneg(gripper.get('grasp_advance_speed_mps', 0.18), 'gripper.grasp_advance_speed_mps'),
        'grasp_advance_duration_s': _nonneg(gripper.get('grasp_advance_duration_s', 0.12), 'gripper.grasp_advance_duration_s'),
        **_cargo_geometry_params(cfg),
        'roi_x': roi_xywh[0],
        'roi_y': roi_xywh[1],
        'roi_w': _positive(roi_xywh[2], 'gripper.roi.width'),
        'roi_h': _positive(roi_xywh[3], 'gripper.roi.height'),
        'roi_min_confidence': _nonneg(roi.get('min_confidence', 0.25), 'gripper.roi.min_confidence'),
        'roi_confirm_frames': roi_confirm_frames,
        'roi_min_pass_frames': roi_min_pass_frames,
        'roi_timeout_s': _nonneg(roi.get('timeout_s', 0.65), 'gripper.roi.timeout_s'),
        'roi_fail_retreat_speed_mps': _nonneg(recover.get('retreat_speed_mps', 0.22), 'gripper.roi_fail_recovery.retreat_speed_mps'),
        'roi_fail_retreat_duration_s': _nonneg(recover.get('retreat_duration_s', 0.70), 'gripper.roi_fail_recovery.retreat_duration_s'),
        'roi_fail_turn_away_rad': deg('gripper.roi_fail_recovery.turn_away_deg', recover.get('turn_away_deg', 45.0)),
        'roi_fail_strafe_speed_mps': _nonneg(recover.get('strafe_speed_mps', 0.18), 'gripper.roi_fail_recovery.strafe_speed_mps'),
        'whole_target_x': whole[0],
        'whole_target_y': whole[1],
        'left_half_target_x': left_half[0],
        'left_half_target_y': left_half[1],
        'right_half_target_x': right_half[0],
        'right_half_target_y': right_half[1],
        'zone_align_tol_x': _nonneg(zone_tol[0], 'drop.zone_align_tol_x'),
        'zone_align_tol_y': _nonneg(zone_tol[1], 'drop.zone_align_tol_y'),
        'zone_align_confirm_frames': int(confirm_frames),
        'zone_parallel_tol_rad': math.radians(parallel_deg),
        'zone_align_timeout_s': _positive(drop.get('zone_align_timeout_s', 4.0), 'drop.zone_align_timeout_s'),
        'release_speed_mps': _positive(drop.get('release_speed_mps', 0.25), 'drop.release_speed_mps'),
        'release_advance_m': _positive(drop.get('release_advance_m', 0.25), 'drop.release_advance_m'),
        'retreat_speed_mps': _nonneg(drop.get('retreat_speed_mps', 0.25), 'drop.retreat_speed_mps'),
        'retreat_duration_s': _nonneg(drop.get('retreat_duration_s', 1.15), 'drop.retreat_duration_s'),
        'realign_update_yaw': _as_bool(drop.get('realign_update_yaw', False), 'drop.realign_update_yaw'),
        'nav_kp_xy': _nonneg(control.get('nav_kp_xy', 1.40), 'control.nav_kp_xy'),
        'command_delay_s': delay,
        'load_boost_limit': boost,
        'nav_max_speed_mps': _nonneg(control.get('nav_max_speed_mps', 0.50), 'control.nav_max_speed_mps'),
        'nav_kp_yaw': _nonneg(control.get('nav_kp_yaw', 2.20), 'control.nav_kp_yaw'),
        'nav_max_wz_rad_s': _nonneg(control.get('nav_max_wz_rad_s', 2.00), 'control.nav_max_wz_rad_s'),
        'nav_pos_tol_m': _nonneg(control.get('nav_pos_tol_m', 0.05), 'control.nav_pos_tol_m'),
        'nav_yaw_tol_rad': deg('control.nav_yaw_tol_deg', control.get('nav_yaw_tol_deg', 3.5)),
        'cargo_target_x': cargo_xy[0],
        'cargo_target_y': cargo_xy[1],
        'cargo_align_tol_x': _nonneg(cargo_tol[0], 'control.cargo_align_tol_x'),
        'cargo_align_tol_y': _nonneg(cargo_tol[1], 'control.cargo_align_tol_y'),
        'cargo_align_confirm_frames': cargo_align_confirm_frames,
        'cargo_lateral_gate_norm': _positive(control.get('cargo_lateral_gate_norm', 0.10), 'control.cargo_lateral_gate_norm'),
        'cargo_servo_timeout_s': _nonneg(control.get('cargo_servo_timeout_s', 6.0), 'control.cargo_servo_timeout_s'),
        'search_patrol_period_s': _nonneg(control.get('search_patrol_period_s', 8.0), 'control.search_patrol_period_s'),
        'servo_kp_zone': _nonneg(control.get('servo_kp_zone', 2.20), 'control.servo_kp_zone'),
        'servo_max_zone_mps': _nonneg(control.get('servo_max_zone_mps', 0.30), 'control.servo_max_zone_mps'),
        'servo_kp_cargo': _positive(control.get('servo_kp_cargo', 1.8), 'control.servo_kp_cargo'),
        'servo_max_cargo_mps': _nonneg(control.get('servo_max_cargo_mps', 0.35), 'control.servo_max_cargo_mps'),
        'scan_wz_rad_s': _nonneg(control.get('scan_wz_rad_s', 0.45), 'control.scan_wz_rad_s'),
        'scan_half_sector_rad': deg('control.scan_half_sector_deg', control.get('scan_half_sector_deg', 75.0)),
        'vision_task_topic': str(mission.get('vision_task_topic', '/detect_node/active_task')),
        'field_topic': str(mission.get('field_topic', '/detect_node/field/results')),
        'target_topic': str(mission.get('target_topic', '/target_tracker_node/target')),
        'vision_service': str(mission.get('vision_service', '/detect_node/set_field')),
        'detections_topic': str(trk.get('detections_topic', '/detect_node/seg/detections')),
    }


def validate_baudrate(value: int | str) -> int:
    if isinstance(value, str) and value.strip().isdecimal():
        value = int(value)
    if not isinstance(value, int) or value not in _VALID_BAUDRATES:
        raise ConfigError(f'Invalid serial.baudrate {value}, valid: {sorted(_VALID_BAUDRATES)}')
    return value


def compile_node_params(
    cfg: dict[str, Any],
    workspace_root: Path | None = None,
    vision_share: Path | None = None,
    departure_zone_override: str | None = None,
    safe_zone_override: str | None = None,
    profile: str = 'autonomy',
) -> dict[str, dict[str, Any]]:
    """将 YAML 配置编译并校验为各 ROS 2 节点参数字典。"""
    base_dir = workspace_root or Path(__file__).resolve().parents[3]
    serial = cfg.get('serial', {})
    chassis = cfg.get('chassis', {})
    camera = cfg.get('camera', {})
    shared = cfg.get('shared', {})
    img = shared.get('image', {})
    class_ids, candidate_ids, candidate_points = _shared_class_config(cfg)
    vision = cfg.get('vision', {})
    det = vision.get('detect', {})
    tracking = cfg.get('tracking', {})
    trk = tracking.get('track', {})
    sel = tracking.get('select', {})
    gripper = cfg.get('gripper', {})
    console = cfg.get('console', {})
    lifecycle = cfg.get('lifecycle', {})
    service_timeout = _as_number(lifecycle.get('service_timeout_s', 5.0), 'lifecycle.service_timeout_s')
    configure_timeout = _as_number(lifecycle.get('configure_timeout_s', 30.0), 'lifecycle.configure_timeout_s')
    if min(service_timeout, configure_timeout) <= 0:
        raise ConfigError('lifecycle.service_timeout_s and lifecycle.configure_timeout_s must be positive')
    zone_name, zone = _selected_zone(cfg, departure_zone_override, safe_zone_override)

    # 检测框坐标是采集像素，采集、选块与夹爪投影必须共用一套尺寸。
    for axis in ('width', 'height'):
        size = img.get(axis)
        if isinstance(size, bool) or not isinstance(size, int) or size <= 0:
            raise ConfigError(f'shared.image.{axis} must be a positive integer')
        if axis in camera and camera[axis] != size:
            raise ConfigError(f'camera.{axis} conflicts with shared.image.{axis}')

    detect_params: dict[str, Any] = {
        'task': str(det.get('task', 'both')),
        'seg_model_path': _resolve_model_path(
            str(vision.get('seg_model_path', 'models/seg.fp16.trt')), base_dir, vision_share),
        'seg_labels_path': _resolve_model_path(
            str(vision.get('seg_labels_path', '')), base_dir, vision_share),
        'dla_core': int(det.get('dla_core', -1)),
        'conf_threshold_seg': float(vision.get('conf_threshold_seg', 0.25)),
        'nms_threshold': float(det.get('nms_threshold', 0.7)),
        'max_detections': int(det.get('max_detections', 300)),
        'mask_scale': int(det.get('mask_scale', 2)),
        'mask_label_offset': int(det.get('mask_label_offset', 1)),
        'max_masks': int(det.get('max_masks', 32)),
        'publish_masks': bool(det.get('publish_masks', False)),
        'publish_field_results': _as_bool(det.get('publish_field_results', True), 'vision.detect.publish_field_results'),
        'publish_raw': profile == 'calibration' or bool(det.get('publish_raw', False)),
        'publish_processed': bool(det.get('publish_processed', False)),
        'raw_max_fps': float(det.get('raw_max_fps', 100.0)),
        'camera_device': str(camera.get('device', '/dev/video0')),
        'camera_width': img['width'],
        'camera_height': img['height'],
        'camera_fps': int(camera.get('fps', 120)),
        'camera_brightness': int(det.get('camera_brightness', 175)),
        'camera_fourcc': str(camera.get('fourcc', 'MJPG')),
        'camera_buffer_size': int(camera.get('buffer_size', 2)),
        'camera_backend': str(camera.get('backend', 'gstreamer')),
        'camera_pipeline': str(camera.get('pipeline', '')),
        'publish_timing': bool(det.get('publish_timing', True)),
        'seg_max_fps': float(det.get('seg_max_fps', 100.0)),
        'field_max_fps': float(det.get('field_max_fps', 100.0)),
        'active_task': str(det.get('active_task', 'seg')),
        'publish_status': bool(det.get('publish_status', True)),
        'frame_id': str(det.get('frame_id', 'camera_optical_frame')),
    }
    if profile == 'calibration':
        # 标定只消费地面图像，避免加载分割模型和发布无用的场地结果。
        detect_params.update(task='field', active_task='field', publish_field_results=False,
                             raw_max_fps=30.0, field_max_fps=1.0)
    if profile == 'autonomy':
        if detect_params['task'] != 'both':
            raise ConfigError('自动搬运需要 vision.detect.task: both')
        if not detect_params['publish_field_results']:
            raise ConfigError('自动搬运需要 vision.detect.publish_field_results: true')
    detect_params.update(_compile_field_params(vision))
    if 'use_blue_interior' in zone:
        detect_params['field.use_blue_interior'] = bool(zone['use_blue_interior'])
    mission_params = _mission_params(cfg, zone_name, zone)
    mission_params.update(image_width=img['width'], image_height=img['height'])
    # 场地边界恢复与半区伺服共用地面投影，横向和前向安装偏移不影响边界间距。
    ground_projection = (
        'camera_fx_px', 'camera_fy_px', 'camera_cx_px', 'camera_cy_px',
        'camera_z_m', 'camera_pitch_rad',
    )
    detect_params.update({key: mission_params[key] for key in ground_projection})

    baudrate = validate_baudrate(serial.get('baudrate', 921600))
    cmd_timeout_ms = int(serial.get('cmd_timeout_ms', 300))
    teleop_timeout_ms = int(serial.get('teleop_timeout_ms', 250))
    if cmd_timeout_ms <= 0 or teleop_timeout_ms <= 0:
        raise ConfigError('serial timeouts must be > 0')

    max_linear_mps = _nonneg(chassis.get('max_linear_mps', 0.80), 'chassis.max_linear_mps')
    max_wz_rad_s = _nonneg(chassis.get('max_wz_rad_s', 3.50), 'chassis.max_wz_rad_s')
    min_linear_mps = _nonneg(chassis.get('min_linear_mps', 0.06), 'chassis.min_linear_mps')
    min_wz_rad_s = _nonneg(chassis.get('min_wz_rad_s', 0.25), 'chassis.min_wz_rad_s')
    if max_linear_mps > 0.0 and min_linear_mps > max_linear_mps:
        raise ConfigError('chassis.min_linear_mps must be <= chassis.max_linear_mps')
    if max_wz_rad_s > 0.0 and min_wz_rad_s > max_wz_rad_s:
        raise ConfigError('chassis.min_wz_rad_s must be <= chassis.max_wz_rad_s')
    chassis_radius_m = _as_number(chassis['chassis_radius_m'], 'chassis.chassis_radius_m')
    wheel_radius_m = _as_number(chassis['wheel_radius_m'], 'chassis.wheel_radius_m')
    loop_hz = _as_number(chassis.get('loop_hz', 100.0), 'chassis.loop_hz')
    if chassis_radius_m <= 0.0 or wheel_radius_m <= 0.0 or loop_hz <= 0.0:
        raise ConfigError('chassis_radius_m, wheel_radius_m, and loop_hz must be > 0')
    max_acc_vx_mps2 = _nonneg(chassis.get('max_acc_vx_mps2', 2.00), 'chassis.max_acc_vx_mps2')
    max_acc_vy_mps2 = _nonneg(chassis.get('max_acc_vy_mps2', 2.00), 'chassis.max_acc_vy_mps2')
    max_acc_wz_rad_s2 = _nonneg(chassis.get('max_acc_wz_rad_s2', 6.00), 'chassis.max_acc_wz_rad_s2')
    max_jerk_linear_mps3 = _nonneg(chassis.get('max_jerk_linear_mps3', 30.0), 'chassis.max_jerk_linear_mps3')
    max_jerk_wz_rad_s3 = _nonneg(chassis.get('max_jerk_wz_rad_s3', 90.0), 'chassis.max_jerk_wz_rad_s3')

    compiled = {
        'chassis_node': {
            'serial_device': str(serial.get('device', '/dev/ttyUSB0')),
            'baudrate': baudrate,
            'publish_odom_tf': bool(chassis.get('publish_odom_tf', True)),
            'cmd_timeout_ms': cmd_timeout_ms,
            'teleop_timeout_ms': teleop_timeout_ms,
            'max_linear_mps': max_linear_mps,
            'max_wz_rad_s': max_wz_rad_s,
            'min_linear_mps': min_linear_mps,
            'min_wz_rad_s': min_wz_rad_s,
            'max_acc_vx_mps2': max_acc_vx_mps2,
            'max_acc_vy_mps2': max_acc_vy_mps2,
            'max_acc_wz_rad_s2': max_acc_wz_rad_s2,
            'max_jerk_linear_mps3': max_jerk_linear_mps3,
            'max_jerk_wz_rad_s3': max_jerk_wz_rad_s3,
            'loop_hz': loop_hz,
        },
        'detect_node': detect_params,
        'target_tracker_node': {
            'detections_topic': str(trk.get('detections_topic', '/detect_node/seg/detections')),
            'active_task_topic': str(trk.get('active_task_topic', '/detect_node/active_task')),
            'mission_status_topic': str(sel.get('mission_status_topic', '/mission/status')),
            'det_threshold': float(trk.get('det_threshold', 0.25)),
            'iou_threshold': float(trk.get('iou_threshold', 0.3)),
            'inertia': float(trk.get('inertia', 0.2)),
            'max_age': int(trk.get('max_age', 10)),
            'min_hits': int(trk.get('min_hits', 3)),
            'delta_t': int(trk.get('delta_t', 3)),
            'use_byte': bool(trk.get('use_byte', False)),
            'reset_timeout_s': float(trk.get('reset_timeout_s', 1.0)),
            'image_width': img['width'],
            'image_height': img['height'],
            'candidate_class_ids': candidate_ids,
            'candidate_class_points': candidate_points,
            'blue_class_id': class_ids['blue'],
            'first_class_id': class_ids['green'],
            'orange_class_id': mission_params['orange_class_id'],
            **{key: mission_params[key] for key in (
                *ground_projection, 'camera_x_m', 'camera_y_m',
                'cargo_center_height_m', 'cargo_target_x', 'cargo_target_y', 'cargo_align_tol_y',
                'roi_x', 'roi_y', 'roi_w', 'roi_h',
                'gripper_roi_x_min_m', 'gripper_roi_x_max_m', 'gripper_roi_half_width_m',
                'grasp_advance_speed_mps', 'grasp_advance_duration_s', 'cargo_lateral_gate_norm',
                'first_trip_single_green', 'max_targets_per_trip',
            )},
        },
        'mission_node': mission_params,
        'system_console_node': {
            'teleop_profile': profile == 'teleop',
            'departure_zone': mission_params['active_departure_zone'],
            'safe_zone': 'blue' if detect_params['field.use_blue_interior'] else 'red',
            'web_host': str(console.get('web_host', '127.0.0.1')),
            'web_port': int(console.get('web_port', 8092)),
            'teleop_timeout_ms': teleop_timeout_ms,
            'gripper_open_deg': float(gripper.get('open_deg', 0.0)),
            'gripper_close_deg': float(gripper.get('close_deg', -50.0)),
            'gripper_cmd_timeout_ms': int(gripper.get('cmd_timeout_ms', 1500)),
            'max_linear_mps': max_linear_mps,
            'max_wz_rad_s': max_wz_rad_s,
        },
        'lifecycle_manager_node': {
            'autostart': True,
            'service_timeout_s': service_timeout,
            'configure_timeout_s': configure_timeout,
        },
        'urdf_args': {
            'chassis_radius': str(chassis_radius_m),
            'wheel_radius': str(wheel_radius_m),
            'camera_x': str(mission_params['camera_x_m']),
            'camera_y': str(mission_params['camera_y_m']),
            'camera_z': str(mission_params['camera_z_m']),
            'camera_pitch_rad': str(mission_params['camera_pitch_rad']),
        },
    }
    _reject_empty_lists(compiled, 'params')
    return compiled
