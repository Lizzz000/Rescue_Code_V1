"""将已校验的配置转换为节点实收的 ROS 参数。
共享类别与相机投影只编译一次，检测、跟踪和任务使用同一坐标系。
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from .config_validators import (
    ConfigError, _as_bool, _as_int, _as_number, _as_str, _nonneg, _positive, _range, _vec,
    validate_baudrate,
)
from .zone_compiler import ZoneSelection


def _resolve_model_path(
    path_value: str,
    base_dir: Path,
    vision_share: Path | None = None,
) -> str:
    s = str(path_value).strip()
    if not s:
        return ''
    p = Path(s).expanduser()
    if not p.name or p.name == '..':
        raise ConfigError(f'模型或标签路径必须指向文件 {s!r}')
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
        for rel in rel_variants:
            candidates.append(vision_share / rel)
        # 只有未指定目录的文件名可回退到安装包默认目录，避免同名引擎覆盖自定义路径。
        if len(p.parts) == 1:
            candidates.append(vision_share / 'models' / p)
    for ancestor in list(base_dir.parents)[:4]:
        for rel in rel_variants:
            candidates.append(ancestor / rel)
            candidates.append(ancestor / 'src' / 'omni_perception' / 'vision' / rel)

    for candidate in candidates:
        if candidate.is_file():
            return str(candidate.resolve())
    if vision_share is not None and p.parts[0] == 'models':
        return str((vision_share / p).resolve())
    return str((base_dir / p).resolve())


def _compile_field_params(vision: dict[str, Any]) -> dict[str, Any]:
    f = vision.get('field', {})

    def pair(key: str, default_lo: float, default_hi: float) -> tuple[float, float]:
        val = f.get(key, [default_lo, default_hi])
        lo, hi = _vec(val, 2, f'vision.field.{key}')
        return lo, hi

    p_lo, p_hi = pair('purple_hue_range_deg', -80.0, -15.0)
    pl_min, pl_max = pair('purple_L_range', 8.0, 96.0)
    mr_lo, mr_hi = pair('min_rect_ratio_range', 1.2, 12.0)
    qs_lo, qs_hi = pair('quad_side_ratio_range', 0.2, 6.0)
    bs_lo, bs_hi = pair('black_search_range', 0.14, 0.86)
    br_lo, br_hi = pair('black_row_range', 0.12, 0.88)
    rh_lo, rh_hi = pair('red_hue_range_deg', -12.0, 46.0)
    bh_lo, bh_hi = pair('blue_hue_range_deg', -140.0, -80.0)

    return {
        'field.proc_width': _as_int(f.get('proc_width', 1280), 'vision.field.proc_width', minimum=16, maximum=4096),
        'field.neutral_reference_luma': _as_int(f.get('neutral_reference_luma', 0), 'vision.field.neutral_reference_luma'),
        'field.proc_height': _as_int(f.get('proc_height', 720), 'vision.field.proc_height'),
        'field.field_w_m': _as_number(vision.get('field_w_m', 0.66), 'vision.field_w_m'),
        'field.field_h_m': _as_number(vision.get('field_h_m', 0.36), 'vision.field_h_m'),
        'field.bev_px_per_m': _range(f.get('bev_px_per_m', 400.0), 'vision.field.bev_px_per_m', 0.001, 100000),
        'field.bev_width': _as_int(f.get('bev_width', 0), 'vision.field.bev_width'),
        'field.bev_height': _as_int(f.get('bev_height', 0), 'vision.field.bev_height'),
        'field.wall_thickness_m': _as_number(f.get('wall_thickness_m', 0.030), 'vision.field.wall_thickness_m'),
        'field.purple_hue_lo_deg': p_lo,
        'field.purple_hue_hi_deg': p_hi,
        'field.purple_chroma_ratio_min': _as_number(f.get('purple_chroma_ratio_min', 0.5), 'vision.field.purple_chroma_ratio_min'),
        'field.purple_L_min': pl_min,
        'field.purple_L_max': pl_max,
        'field.morph_close_ksize': _as_int(f.get('morph_close_ksize', 5), 'vision.field.morph_close_ksize'),
        'field.morph_close_iter': _as_int(f.get('morph_close_iter', 2), 'vision.field.morph_close_iter'),
        'field.morph_dilate_ksize': _as_int(f.get('morph_dilate_ksize', 3), 'vision.field.morph_dilate_ksize'),
        'field.morph_dilate_iter': _as_int(f.get('morph_dilate_iter', 2), 'vision.field.morph_dilate_iter'),
        'field.min_area_frac': _as_number(f.get('min_area_frac', 0.004), 'vision.field.min_area_frac'),
        'field.min_rect_ratio_lo': mr_lo,
        'field.min_rect_ratio_hi': mr_hi,
        'field.max_border_touch': _as_int(f.get('max_border_touch', 2), 'vision.field.max_border_touch'),
        'field.min_fill_ratio': _as_number(f.get('min_fill_ratio', 0.45), 'vision.field.min_fill_ratio'),
        'field.max_candidates_try': _as_int(f.get('max_candidates_try', 4), 'vision.field.max_candidates_try'),
        'field.corner_exclude_frac': _as_number(f.get('corner_exclude_frac', 0.06), 'vision.field.corner_exclude_frac'),
        'field.edge_bins': _as_int(f.get('edge_bins', 32), 'vision.field.edge_bins'),
        'field.edge_band_frac': _as_number(f.get('edge_band_frac', 0.18), 'vision.field.edge_band_frac'),
        'field.fit_outlier_px': _as_number(f.get('fit_outlier_px', 2.0), 'vision.field.fit_outlier_px'),
        'field.fit_iterations': _as_int(f.get('fit_iterations', 4), 'vision.field.fit_iterations'),
        'field.min_side_points': _as_int(f.get('min_side_points', 8), 'vision.field.min_side_points'),
        'field.min_side_inliers': _as_int(f.get('min_side_inliers', 6), 'vision.field.min_side_inliers'),
        'field.prior_corner_tol_frac': _as_number(f.get('prior_corner_tol_frac', 0.12), 'vision.field.prior_corner_tol_frac'),
        'field.quad_min_area_frac': _as_number(f.get('quad_min_area_frac', 0.004), 'vision.field.quad_min_area_frac'),
        'field.quad_side_ratio_lo': qs_lo,
        'field.quad_side_ratio_hi': qs_hi,
        'field.use_aspect_check': _as_bool(f.get('use_aspect_check', False), 'vision.field.use_aspect_check'),
        'field.quad_max_aspect_err': _as_number(f.get('quad_max_aspect_err', 2.0), 'vision.field.quad_max_aspect_err'),
        'field.black_width_m': _as_number(vision.get('black_width_m', 0.020), 'vision.black_width_m'),
        'field.black_search_lo': bs_lo,
        'field.black_search_hi': bs_hi,
        'field.black_row_lo': br_lo,
        'field.black_row_hi': br_hi,
        'field.black_min_depth': _as_number(f.get('black_min_depth', 0.35), 'vision.field.black_min_depth'),
        'field.black_conf_depth': _as_number(f.get('black_conf_depth', 0.7), 'vision.field.black_conf_depth'),
        'field.black_score_frac': _as_number(f.get('black_score_frac', 0.6), 'vision.field.black_score_frac'),
        'field.black_max_width_frac': _as_number(f.get('black_max_width_frac', 0.06), 'vision.field.black_max_width_frac'),
        'field.black_max_lift': _as_number(f.get('black_max_lift', 0.25), 'vision.field.black_max_lift'),
        'field.black_max_offset_frac': _as_number(f.get('black_max_offset_frac', 0.04), 'vision.field.black_max_offset_frac'),
        'field.red_hue_lo_deg': rh_lo,
        'field.red_hue_hi_deg': rh_hi,
        'field.red_chroma_ratio_min': _as_number(f.get('red_chroma_ratio_min', 0.6), 'vision.field.red_chroma_ratio_min'),
        'field.red_L_min': _as_number(f.get('red_L_min', 15.0), 'vision.field.red_L_min'),
        'field.use_blue_interior': _as_bool(f.get('use_blue_interior', False), 'vision.field.use_blue_interior'),
        'field.blue_hue_lo_deg': bh_lo,
        'field.blue_hue_hi_deg': bh_hi,
        'field.blue_chroma_ratio_min': _as_number(f.get('blue_chroma_ratio_min', 0.6), 'vision.field.blue_chroma_ratio_min'),
        'field.blue_L_min': _as_number(f.get('blue_L_min', 12.0), 'vision.field.blue_L_min'),
        'field.interior_open_ksize': _as_int(f.get('interior_open_ksize', 3), 'vision.field.interior_open_ksize'),
        'field.bev_border_margin_frac': _as_number(f.get('bev_border_margin_frac', 0.04), 'vision.field.bev_border_margin_frac'),
        'field.locate_hits_needed': _as_int(f.get('locate_hits_needed', 2), 'vision.field.locate_hits_needed'),
        'field.lost_frames_to_search': _as_int(f.get('lost_frames_to_search', 6), 'vision.field.lost_frames_to_search'),
        'field.refit_every': _as_int(f.get('refit_every', 10), 'vision.field.refit_every'),
        'field.track_window_scale': _as_number(f.get('track_window_scale', 1.35), 'vision.field.track_window_scale'),
        'field.edge_samples': _as_int(f.get('edge_samples', 40), 'vision.field.edge_samples'),
        'field.edge_probe_radius': _as_int(f.get('edge_probe_radius', 3), 'vision.field.edge_probe_radius'),
        'field.edge_support_min': _as_number(f.get('edge_support_min', 0.25), 'vision.field.edge_support_min'),
        'field.edge_support_strong': _as_number(f.get('edge_support_strong', 0.35), 'vision.field.edge_support_strong'),
        'field.w_purple': _as_number(f.get('w_purple', 0.3), 'vision.field.w_purple'),
        'field.w_temporal': _as_number(f.get('w_temporal', 0.3), 'vision.field.w_temporal'),
        'field.w_red_inside': _as_number(f.get('w_red_inside', 0.2), 'vision.field.w_red_inside'),
        'field.w_red_outside': _as_number(f.get('w_red_outside', 0.15), 'vision.field.w_red_outside'),
        'field.w_geometry': _as_number(f.get('w_geometry', 0.05), 'vision.field.w_geometry'),
        'field.min_total_score': _as_number(f.get('min_total_score', 0.45), 'vision.field.min_total_score'),
        'field.min_purple_score': _as_number(f.get('min_purple_score', 0.28), 'vision.field.min_purple_score'),
        'field.purple_lost_threshold': _as_number(f.get('purple_lost_threshold', 0.15), 'vision.field.purple_lost_threshold'),
        'field.red_inside_min': _as_number(f.get('red_inside_min', 0.15), 'vision.field.red_inside_min'),
        'field.red_cells_min': _as_int(f.get('red_cells_min', 4), 'vision.field.red_cells_min'),
        'field.red_outside_max': _as_number(f.get('red_outside_max', 0.25), 'vision.field.red_outside_max'),
        'field.expand_frac': _as_number(f.get('expand_frac', 0.08), 'vision.field.expand_frac'),
        'field.red_grid_cols': _as_int(f.get('red_grid_cols', 4), 'vision.field.red_grid_cols'),
        'field.red_grid_rows': _as_int(f.get('red_grid_rows', 2), 'vision.field.red_grid_rows'),
        'field.red_cell_min': _as_number(f.get('red_cell_min', 0.1), 'vision.field.red_cell_min'),
        'field.pred_velocity_gain': _as_number(f.get('pred_velocity_gain', 0.7), 'vision.field.pred_velocity_gain'),
        'field.max_jump_frac': _as_number(f.get('max_jump_frac', 0.35), 'vision.field.max_jump_frac'),
        'field.jump_accept_frac': _as_number(f.get('jump_accept_frac', 0.35), 'vision.field.jump_accept_frac'),
        'field.switch_confirm_frames': _as_int(f.get('switch_confirm_frames', 2), 'vision.field.switch_confirm_frames'),
        'field.fast_switch_purple': _as_number(f.get('fast_switch_purple', 0.45), 'vision.field.fast_switch_purple'),
        'field.fast_switch_red_inside': _as_number(f.get('fast_switch_red_inside', 0.45), 'vision.field.fast_switch_red_inside'),
        'field.fast_switch_red_outside': _as_number(f.get('fast_switch_red_outside', 0.12), 'vision.field.fast_switch_red_outside'),
        'field.max_hold_frames': _as_int(f.get('max_hold_frames', 5), 'vision.field.max_hold_frames'),
    }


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
    if not isinstance(raw_points, list) or not raw_points:
        raise ConfigError('shared.candidate_class_points must be a non-empty list')
    candidate_points = [_nonneg(item, 'shared.candidate_class_points') for item in raw_points]
    if candidate_points and len(candidate_points) != len(candidate_ids):
        raise ConfigError('shared.candidate_class_points length must match shared.candidate_ids')
    return class_ids, candidate_ids, candidate_points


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
        'blue_avoid_min_confidence': _range(avoid.get('min_confidence', 0.25), 'control.blue_avoid.min_confidence', 0, 1),
    }


def _mission_params(cfg: dict[str, Any], selection: ZoneSelection) -> dict[str, Any]:
    match = cfg.get('match', {})
    mission = cfg.get('mission', {})
    arena = cfg.get('arena', {})
    scatter = cfg.get('scatter', {})
    gripper = cfg.get('gripper', {})
    roi = gripper.get('roi', {})
    recover = gripper.get('roi_fail_recovery', {})
    drop = cfg.get('drop', {})
    control = cfg.get('control', {})
    confirm_frames = _as_int(drop.get('zone_align_confirm_frames', 2),
                             'drop.zone_align_confirm_frames', minimum=1, maximum=0xFFFFFFFF)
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

    zone_name = selection.input_name
    zone = arena['safe_zones'][selection.resolved_safe_zone]
    start = selection.start_xy_m
    safe = zone['safe_zone_standoff_xy_yaw_deg']
    pile = arena['pile_scatter_xy_m']
    speed = selection.initial_speed_mps
    duration = selection.initial_duration_s

    roi_xywh = _vec(roi.get('xywh_norm', [0.35, 0.66, 0.30, 0.32]), 4, 'gripper.roi.xywh_norm')
    whole = _vec(drop.get('whole_target_xy', [0.5077, 0.3250]), 2, 'drop.whole_target_xy')
    left_half = _vec(drop.get('left_half_target_xy', [0.50, 0.34]), 2, 'drop.left_half_target_xy')
    right_half = _vec(drop.get('right_half_target_xy', [0.50, 0.34]), 2, 'drop.right_half_target_xy')
    roi_width = _positive(roi_xywh[2], 'gripper.roi.width')
    roi_height = _positive(roi_xywh[3], 'gripper.roi.height')
    for name, values in (('gripper.roi.xywh_norm', roi_xywh), ('drop.whole_target_xy', whole),
                         ('drop.left_half_target_xy', left_half), ('drop.right_half_target_xy', right_half)):
        if any(not 0 <= value <= 1 for value in values):
            raise ConfigError(f'{name} must be in [0, 1]')
    if roi_xywh[0] + roi_width > 1 or roi_xywh[1] + roi_height > 1:
        raise ConfigError('gripper.roi.xywh_norm 必须为图像内的正面积矩形')
    zone_tol = _vec(drop.get('zone_align_tol_xy', [0.020, 0.012]), 2, 'drop.zone_align_tol_xy')
    cargo_xy = _vec(control.get('cargo_target_xy', [0.50, 0.80]), 2, 'control.cargo_target_xy')
    cargo_tol = _vec(control.get('cargo_align_tol_xy', [0.025, 0.025]), 2, 'control.cargo_align_tol_xy')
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
        'start_yaw_rad': math.radians(selection.start_yaw_deg),
        'initial_speed_mps': speed,
        'initial_duration_s': duration,
        'safe_search_half_angle_rad': deg('control.safe_search_half_angle_deg',
                                          control.get('safe_search_half_angle_deg', 45.0)),
        'safe_search_wz_rad_s': _nonneg(control.get('safe_search_wz_rad_s', 1.50),
                                        'control.safe_search_wz_rad_s'),
        'pile_x_m': pile[0],
        'pile_y_m': pile[1],
        'center_search_standoff_m': _nonneg(arena.get('center_search_standoff_m', 0.28), 'arena.center_search_standoff_m'),
        'arena_half_extent_m': _nonneg(arena.get('arena_half_extent_m', 1.35), 'arena.arena_half_extent_m'),
        'avoid_opponent_safe_zone': _as_bool(arena.get('avoid_opponent_safe_zone', True), 'arena.avoid_opponent_safe_zone'),
        'safe_zone_x_m': safe[0],
        'safe_zone_y_m': safe[1],
        'safe_zone_yaw_rad': deg(f'{zone_name}.safe_yaw_deg', safe[2]),
        'left_half_lateral_offset_m': _as_number(zone.get('left_half_lateral_offset_m', 0.155), 'left_half_lateral_offset_m'),
        'right_half_lateral_offset_m': _as_number(zone.get('right_half_lateral_offset_m', -0.155), 'right_half_lateral_offset_m'),
        'scatter_enabled': _as_bool(scatter.get('enabled', True), 'scatter.enabled'),
        'scatter_spin_angle_rad': deg('scatter.spin_angle_deg', scatter.get('spin_angle_deg', 360.0)),
        'scatter_spin_wz_rad_s': _as_number(scatter.get('spin_wz_rad_s', 2.00), 'scatter.spin_wz_rad_s'),
        'scatter_spin_vx_mps': _as_number(scatter.get('spin_vx_mps', 0.0), 'scatter.spin_vx_mps'),
        'scatter_timeout_s': _nonneg(scatter.get('timeout_s', 5.0), 'scatter.timeout_s'),
        'gripper_open_deg': _as_number(gripper.get('open_deg', 0.0), 'gripper.open_deg'),
        'gripper_close_deg': _as_number(gripper.get('close_deg', -50.0), 'gripper.close_deg'),
        'gripper_cmd_timeout_ms': _as_int(gripper.get('cmd_timeout_ms', 1500), 'gripper.cmd_timeout_ms', minimum=0, maximum=65535),
        'gripper_wait_timeout_s': _nonneg(gripper.get('wait_timeout_s', 2.5), 'gripper.wait_timeout_s'),
        'keep_closed_while_moving': _as_bool(gripper.get('keep_closed_while_moving', True), 'gripper.keep_closed_while_moving'),
        'grasp_advance_speed_mps': _nonneg(gripper.get('grasp_advance_speed_mps', 0.18), 'gripper.grasp_advance_speed_mps'),
        'grasp_advance_duration_s': _nonneg(gripper.get('grasp_advance_duration_s', 0.12), 'gripper.grasp_advance_duration_s'),
        **_cargo_geometry_params(cfg),
        'roi_x': roi_xywh[0],
        'roi_y': roi_xywh[1],
        'roi_w': roi_width,
        'roi_h': roi_height,
        'roi_min_confidence': _range(roi.get('min_confidence', 0.25), 'gripper.roi.min_confidence', 0, 1),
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
        'zone_align_confirm_frames': confirm_frames,
        'zone_parallel_tol_rad': math.radians(parallel_deg),
        'zone_align_timeout_s': _positive(drop.get('zone_align_timeout_s', 4.0), 'drop.zone_align_timeout_s'),
        'release_speed_mps': _positive(drop.get('release_speed_mps', 0.25), 'drop.release_speed_mps'),
        'release_advance_m': _positive(drop.get('release_advance_m', 0.25), 'drop.release_advance_m'),
        'retreat_speed_mps': _nonneg(drop.get('retreat_speed_mps', 0.25), 'drop.retreat_speed_mps'),
        'retreat_duration_s': _nonneg(drop.get('retreat_duration_s', 1.10), 'drop.retreat_duration_s'),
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
        'vision_task_topic': _as_str(mission.get('vision_task_topic', '/detect_node/active_task'), 'mission.vision_task_topic'),
        'field_topic': _as_str(mission.get('field_topic', '/detect_node/field/results'), 'mission.field_topic'),
        'target_topic': _as_str(mission.get('target_topic', '/target_tracker_node/target'), 'mission.target_topic'),
        'vision_service': _as_str(mission.get('vision_service', '/detect_node/set_field'), 'mission.vision_service'),
        'detections_topic': _as_str(trk.get('detections_topic', '/detect_node/seg/detections'), 'tracking.track.detections_topic'),
    }


def compile_node_params(
    cfg: dict[str, Any], selection: ZoneSelection, base_dir: Path, vision_share: Path | None, profile: str,
) -> dict[str, dict[str, Any]]:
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

    max_linear_mps = _nonneg(chassis.get('max_linear_mps', 0.80), 'chassis.max_linear_mps')
    max_wz_rad_s = _nonneg(chassis.get('max_wz_rad_s', 3.50), 'chassis.max_wz_rad_s')
    min_linear_mps = _nonneg(chassis.get('min_linear_mps', 0.06), 'chassis.min_linear_mps')
    min_wz_rad_s = _nonneg(chassis.get('min_wz_rad_s', 0.25), 'chassis.min_wz_rad_s')
    if max_linear_mps > 0.0 and min_linear_mps > max_linear_mps:
        raise ConfigError('chassis.min_linear_mps must be <= chassis.max_linear_mps')
    if max_wz_rad_s > 0.0 and min_wz_rad_s > max_wz_rad_s:
        raise ConfigError('chassis.min_wz_rad_s must be <= chassis.max_wz_rad_s')
        # 检测框坐标是采集像素，采集、选块与夹爪投影必须共用一套尺寸。
    for axis in ('width', 'height'):
        size = img.get(axis)
        if isinstance(size, bool) or not isinstance(size, int) or not 1 <= size <= 16384:
            raise ConfigError(f'shared.image.{axis} must be an integer in [1, 16384]')
        if axis in camera and camera[axis] != size:
            raise ConfigError(f'camera.{axis} conflicts with shared.image.{axis}')

    detect_params: dict[str, Any] = {
        'task': _as_str(det.get('task', 'both'), 'vision.detect.task', ('seg', 'field', 'both')),
        'seg_model_path': _resolve_model_path(
            _as_str(vision.get('seg_model_path', 'models/seg.fp16.trt'), 'vision.seg_model_path'), base_dir, vision_share),
        'seg_labels_path': _resolve_model_path(
            _as_str(vision.get('seg_labels_path', 'models/classes.txt'), 'vision.seg_labels_path'), base_dir, vision_share),
        'dla_core': _as_int(det.get('dla_core', -1), 'vision.detect.dla_core', minimum=-1, maximum=2147483647),
        'conf_threshold_seg': _range(vision.get('conf_threshold_seg', 0.25), 'vision.conf_threshold_seg', 0, 1),
        'nms_threshold': _range(det.get('nms_threshold', 0.7), 'vision.detect.nms_threshold', 0, 1),
        'max_detections': _as_int(det.get('max_detections', 300), 'vision.detect.max_detections', minimum=1, maximum=10000),
        'mask_scale': _as_int(det.get('mask_scale', 2), 'vision.detect.mask_scale', minimum=1, maximum=64),
        'mask_label_offset': _as_int(det.get('mask_label_offset', 1), 'vision.detect.mask_label_offset'),
        'max_masks': _as_int(det.get('max_masks', 32), 'vision.detect.max_masks', minimum=0, maximum=10000),
        'publish_masks': _as_bool(det.get('publish_masks', False), 'vision.detect.publish_masks'),
        'publish_field_results': _as_bool(det.get('publish_field_results', True), 'vision.detect.publish_field_results'),
        'publish_raw': _as_bool(det.get('publish_raw', False), 'vision.detect.publish_raw') or profile == 'calibration',
        'publish_processed': _as_bool(det.get('publish_processed', False), 'vision.detect.publish_processed'),
        'raw_max_fps': _as_number(det.get('raw_max_fps', 100.0), 'vision.detect.raw_max_fps'),
        'camera_device': _as_str(camera.get('device', '/dev/video0'), 'camera.device'),
        'camera_width': img['width'],
        'camera_height': img['height'],
        'camera_fps': _as_int(camera.get('fps', 120), 'camera.fps'),
        'camera_brightness': _as_int(det.get('camera_brightness', 175), 'vision.detect.camera_brightness'),
        'camera_fourcc': _as_str(camera.get('fourcc', 'MJPG'), 'camera.fourcc'),
        'camera_buffer_size': _as_int(camera.get('buffer_size', 2), 'camera.buffer_size'),
        'camera_backend': _as_str(camera.get('backend', 'gstreamer'), 'camera.backend', ('gstreamer', 'v4l2', 'file')),
        'camera_pipeline': _as_str(camera.get('pipeline', ''), 'camera.pipeline'),
        'publish_timing': _as_bool(det.get('publish_timing', True), 'vision.detect.publish_timing'),
        'seg_max_fps': _as_number(det.get('seg_max_fps', 100.0), 'vision.detect.seg_max_fps'),
        'field_max_fps': _as_number(det.get('field_max_fps', 100.0), 'vision.detect.field_max_fps'),
        'active_task': _as_str(det.get('active_task', 'seg'), 'vision.detect.active_task', ('seg', 'field')),
        'publish_status': _as_bool(det.get('publish_status', True), 'vision.detect.publish_status'),
        'frame_id': _as_str(det.get('frame_id', 'camera_optical_frame'), 'vision.detect.frame_id'),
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
    if detect_params['task'] != 'both' and detect_params['active_task'] != detect_params['task']:
        raise ConfigError('vision.detect.active_task 需要已加载的检测任务')
    detect_params.update(_compile_field_params(vision))
    detect_params['field.use_blue_interior'] = selection.resolved_safe_zone == 'blue'
    mission_params = _mission_params(cfg, selection)
    mission_params.update(image_width=img['width'], image_height=img['height'])
    # 场地边界恢复与半区伺服共用地面投影，横向和前向安装偏移不影响边界间距。
    ground_projection = (
        'camera_fx_px', 'camera_fy_px', 'camera_cx_px', 'camera_cy_px',
        'camera_z_m', 'camera_pitch_rad',
    )
    detect_params.update({key: mission_params[key] for key in ground_projection})

    baudrate = validate_baudrate(serial.get('baudrate', 921600))
    cmd_timeout_ms = _as_int(serial.get('cmd_timeout_ms', 300), 'serial.cmd_timeout_ms', minimum=1)
    teleop_timeout_ms = _as_int(serial.get('teleop_timeout_ms', 250), 'serial.teleop_timeout_ms', minimum=1)

    chassis_radius_m = _as_number(chassis['chassis_radius_m'], 'chassis.chassis_radius_m')
    wheel_radius_m = _as_number(chassis['wheel_radius_m'], 'chassis.wheel_radius_m')
    loop_hz = _as_number(chassis.get('loop_hz', 100.0), 'chassis.loop_hz')
    if chassis_radius_m <= 0.0 or wheel_radius_m <= 0.0:
        raise ConfigError('chassis_radius_m and wheel_radius_m must be > 0')
    if not 25 < loop_hz <= 1000:
        raise ConfigError('chassis.loop_hz must be in (25, 1000] Hz (100 Hz recommended)')
    max_acc_vx_mps2 = _nonneg(chassis.get('max_acc_vx_mps2', 2.00), 'chassis.max_acc_vx_mps2')
    max_acc_vy_mps2 = _nonneg(chassis.get('max_acc_vy_mps2', 2.00), 'chassis.max_acc_vy_mps2')
    max_acc_wz_rad_s2 = _nonneg(chassis.get('max_acc_wz_rad_s2', 6.00), 'chassis.max_acc_wz_rad_s2')
    max_jerk_linear_mps3 = _nonneg(chassis.get('max_jerk_linear_mps3', 30.0), 'chassis.max_jerk_linear_mps3')
    max_jerk_wz_rad_s3 = _nonneg(chassis.get('max_jerk_wz_rad_s3', 90.0), 'chassis.max_jerk_wz_rad_s3')

    compiled = {
        'chassis_node': {
            'serial_device': _as_str(serial.get('device', '/dev/ttyACM0'), 'serial.device'),
            'baudrate': baudrate,
            'publish_odom_tf': _as_bool(chassis.get('publish_odom_tf', True), 'chassis.publish_odom_tf'),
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
            'detections_topic': _as_str(trk.get('detections_topic', '/detect_node/seg/detections'), 'tracking.track.detections_topic'),
            'active_task_topic': _as_str(trk.get('active_task_topic', '/detect_node/active_task'), 'tracking.track.active_task_topic'),
            'mission_status_topic': _as_str(sel.get('mission_status_topic', '/mission/status'), 'tracking.select.mission_status_topic'),
            'det_threshold': _range(trk.get('det_threshold', 0.25), 'tracking.track.det_threshold', 0, 1),
            'iou_threshold': _range(trk.get('iou_threshold', 0.3), 'tracking.track.iou_threshold', 0, 1),
            'inertia': _as_number(trk.get('inertia', 0.2), 'tracking.track.inertia'),
            'max_age': _as_int(trk.get('max_age', 10), 'tracking.track.max_age', minimum=1, maximum=10000),
            'min_hits': _as_int(trk.get('min_hits', 3), 'tracking.track.min_hits', minimum=1, maximum=10000),
            'delta_t': _as_int(trk.get('delta_t', 3), 'tracking.track.delta_t'),
            'use_byte': _as_bool(trk.get('use_byte', False), 'tracking.track.use_byte'),
            'reset_timeout_s': _as_number(trk.get('reset_timeout_s', 1.0), 'tracking.track.reset_timeout_s'),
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
            'web_host': _as_str(console.get('web_host', '127.0.0.1'), 'console.web_host'),
            'web_port': _as_int(console.get('web_port', 8092), 'console.web_port', minimum=1, maximum=65535),
            'teleop_timeout_ms': teleop_timeout_ms,
            'gripper_open_deg': _as_number(gripper.get('open_deg', 0.0), 'gripper.open_deg'),
            'gripper_close_deg': _as_number(gripper.get('close_deg', -50.0), 'gripper.close_deg'),
            'gripper_cmd_timeout_ms': mission_params['gripper_cmd_timeout_ms'],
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
    tracker = compiled['target_tracker_node']
    if tracker['min_hits'] > tracker['max_age']:
        raise ConfigError('tracking.track.min_hits must be <= max_age')
    if tracker['det_threshold'] >= 1 or tracker['iou_threshold'] <= 0:
        raise ConfigError('tracking.track.det_threshold must be < 1 and iou_threshold must be > 0')
    return compiled
