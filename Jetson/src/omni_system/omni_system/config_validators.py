"""配置结构与类型约束，主配置、高级配置及覆盖文件共用。"""
from __future__ import annotations

import json
import math
from pathlib import Path
from difflib import get_close_matches
from typing import Any

import yaml


class ConfigError(ValueError):
    """配置无效，错误消息包含对应的配置路径。"""


_ALLOWED = {
    'lifecycle': {'service_timeout_s': None, 'configure_timeout_s': None},
    'shared': {
        'classes': {'green': None, 'blue': None, 'black': None, 'orange': None},
        'candidate_ids': None,
        'image': {'width': None, 'height': None},
        'candidate_class_points': None,
    },
    'vision': {
        'detect': {'task': None, 'dla_core': None, 'nms_threshold': None, 'max_detections': None,
            'publish_masks': None, 'mask_scale': None, 'mask_label_offset': None,
            'max_masks': None, 'publish_field_results': None, 'publish_raw': None,
            'publish_processed': None, 'raw_max_fps': None, 'camera_brightness': None,
            'seg_max_fps': None, 'field_max_fps': None, 'active_task': None,
            'publish_status': None, 'frame_id': None, 'publish_timing': None},
        'field': {'proc_width': None, 'neutral_reference_luma': None, 'proc_height': None,
            'bev_px_per_m': None, 'bev_width': None, 'bev_height': None, 'wall_thickness_m': None,
            'purple_hue_range_deg': None, 'purple_chroma_ratio_min': None, 'purple_L_range': None,
            'morph_close_ksize': None, 'morph_close_iter': None, 'morph_dilate_ksize': None,
            'morph_dilate_iter': None, 'min_area_frac': None, 'min_rect_ratio_range': None,
            'max_border_touch': None, 'min_fill_ratio': None, 'max_candidates_try': None,
            'corner_exclude_frac': None, 'edge_bins': None, 'edge_band_frac': None,
            'fit_outlier_px': None, 'fit_iterations': None, 'min_side_points': None,
            'min_side_inliers': None, 'prior_corner_tol_frac': None, 'quad_min_area_frac': None,
            'quad_side_ratio_range': None, 'use_aspect_check': None, 'quad_max_aspect_err': None,
            'black_search_range': None, 'black_row_range': None, 'black_min_depth': None,
            'black_conf_depth': None, 'black_score_frac': None, 'black_max_width_frac': None,
            'black_max_lift': None, 'black_max_offset_frac': None, 'bev_border_margin_frac': None,
            'red_hue_range_deg': None, 'red_chroma_ratio_min': None, 'red_L_min': None,
            'use_blue_interior': None, 'blue_hue_range_deg': None, 'blue_chroma_ratio_min': None,
            'blue_L_min': None, 'interior_open_ksize': None, 'locate_hits_needed': None,
            'lost_frames_to_search': None, 'refit_every': None, 'track_window_scale': None,
            'edge_samples': None, 'edge_probe_radius': None, 'edge_support_min': None,
            'edge_support_strong': None, 'w_purple': None, 'w_temporal': None,
            'w_red_inside': None, 'w_red_outside': None, 'w_geometry': None,
            'min_total_score': None, 'min_purple_score': None, 'red_inside_min': None,
            'red_cells_min': None, 'red_outside_max': None, 'purple_lost_threshold': None,
            'expand_frac': None, 'red_grid_cols': None, 'red_grid_rows': None,
            'red_cell_min': None, 'pred_velocity_gain': None, 'max_jump_frac': None,
            'jump_accept_frac': None, 'switch_confirm_frames': None, 'fast_switch_purple': None,
            'fast_switch_red_inside': None, 'fast_switch_red_outside': None,
            'max_hold_frames': None},
        'seg_model_path': None,
        'seg_labels_path': None,
        'conf_threshold_seg': None,
        'field_w_m': None,
        'field_h_m': None,
        'black_width_m': None,
    },
    'tracking': {
        'track': {'det_threshold': None, 'detections_topic': None, 'active_task_topic': None,
            'iou_threshold': None, 'inertia': None, 'max_age': None, 'min_hits': None,
            'delta_t': None, 'use_byte': None, 'reset_timeout_s': None},
        'select': {'mission_status_topic': None},
    },
    'mission': {'vision_task_topic': None, 'field_topic': None, 'target_topic': None,
        'vision_service': None},
    'console': {'web_host': None, 'web_port': None},
    'version': None,
    'match': {'active_departure_zone': None, 'safe_zone': None, 'auto_start': None,
        'max_targets_per_trip': None, 'operator_clear_required': None,
        'first_trip_single_green': None},
    'arena': {
        'pile_scatter_xy_m': None,
        'center_search_standoff_m': None,
        'arena_half_extent_m': None,
        'avoid_opponent_safe_zone': None,
        'departure_zones': {
            'zone_1': {'start_xy_m': None, 'safe_zone': None, 'initial_speed_mps': None,
                'initial_duration_s': None},
            'zone_2': {'start_xy_m': None, 'safe_zone': None, 'initial_speed_mps': None,
                'initial_duration_s': None},
            'zone_3': {'start_xy_m': None, 'safe_zone': None, 'initial_speed_mps': None,
                'initial_duration_s': None},
            'zone_4': {'start_xy_m': None, 'safe_zone': None, 'initial_speed_mps': None,
                'initial_duration_s': None},
        },
        'safe_zones': {
            'red': {'safe_zone_standoff_xy_yaw_deg': None, 'left_half_lateral_offset_m': None,
                'right_half_lateral_offset_m': None},
            'blue': {'safe_zone_standoff_xy_yaw_deg': None, 'left_half_lateral_offset_m': None,
                'right_half_lateral_offset_m': None},
        },
    },
    'scatter': {'enabled': None, 'spin_angle_deg': None, 'spin_wz_rad_s': None,
        'spin_vx_mps': None, 'timeout_s': None},
    'gripper': {
        'open_deg': None,
        'close_deg': None,
        'cmd_timeout_ms': None,
        'wait_timeout_s': None,
        'keep_closed_while_moving': None,
        'grasp_advance_speed_mps': None,
        'grasp_advance_duration_s': None,
        'roi': {'xywh_norm': None, 'forward_range_m': None, 'half_width_m': None,
            'min_confidence': None, 'confirm_frames': None, 'min_pass_frames': None,
            'timeout_s': None},
        'roi_fail_recovery': {'retreat_speed_mps': None, 'retreat_duration_s': None,
            'turn_away_deg': None, 'strafe_speed_mps': None},
    },
    'drop': {'whole_target_xy': None, 'left_half_target_xy': None, 'right_half_target_xy': None,
        'zone_align_tol_xy': None, 'zone_align_confirm_frames': None,
        'zone_parallel_tol_deg': None, 'zone_align_timeout_s': None, 'release_speed_mps': None,
        'release_advance_m': None, 'retreat_speed_mps': None, 'retreat_duration_s': None,
        'realign_update_yaw': None},
    'control': {
        'initial_speed_mps': None,
        'initial_duration_s': None,
        'safe_search_half_angle_deg': None,
        'safe_search_wz_rad_s': None,
        'blue_avoid': {'enabled': None, 'clearance_m': None, 'lookahead_m': None,
            'min_confidence': None},
        'command_delay_s': None,
        'load_boost_limit': None,
        'nav_kp_xy': None,
        'nav_max_speed_mps': None,
        'nav_kp_yaw': None,
        'nav_max_wz_rad_s': None,
        'nav_pos_tol_m': None,
        'nav_yaw_tol_deg': None,
        'cargo_target_xy': None,
        'cargo_align_tol_xy': None,
        'cargo_align_confirm_frames': None,
        'cargo_lateral_gate_norm': None,
        'cargo_servo_timeout_s': None,
        'search_patrol_period_s': None,
        'servo_kp_zone': None,
        'servo_max_zone_mps': None,
        'servo_kp_cargo': None,
        'servo_max_cargo_mps': None,
        'scan_wz_rad_s': None,
        'scan_half_sector_deg': None,
    },
    'serial': {'device': None, 'baudrate': None, 'cmd_timeout_ms': None, 'teleop_timeout_ms': None},
    'chassis': {'chassis_radius_m': None, 'wheel_radius_m': None, 'max_linear_mps': None,
        'max_wz_rad_s': None, 'min_linear_mps': None, 'min_wz_rad_s': None,
        'max_acc_vx_mps2': None, 'max_acc_vy_mps2': None, 'max_acc_wz_rad_s2': None,
        'max_jerk_linear_mps3': None, 'max_jerk_wz_rad_s3': None, 'loop_hz': None,
        'publish_odom_tf': None},
    'camera': {
        'projection': {'intrinsics_px': None, 'position_m': None, 'pitch_deg': None,
            'cargo_center_height_m': None, 'distortion': None},
        'device': None,
        'fps': None,
        'fourcc': None,
        'backend': None,
        'buffer_size': None,
        'pipeline': None,
        'width': None,
        'height': None,
    },
    'advanced_config': None,
}


def validate_keys(cfg: dict[str, Any], allowed: dict = _ALLOWED, prefix: str = '') -> None:
    for key, value in cfg.items():
        path = f'{prefix}.{key}' if prefix else str(key)
        if key not in allowed:
            if key == 'transit_waypoints':
                raise ConfigError(f'{path} 已停用，请改用 initial_speed_mps 和 initial_duration_s')
            if key in ('max_supply_count', 'max_total_deliveries', 'match_duration_s'):
                raise ConfigError(f'{path} 已停用。连续搬运请用 PAUSE 停车，移除此键后启动。')
            if str(key).startswith('blind_push_'):
                raise ConfigError(f'{path} 已停用，请标定 drop.release_advance_m 和 drop.release_speed_mps')
            if key in ('servo_kp_cargo_x', 'servo_kp_cargo_y'):
                raise ConfigError(f'{path} 已停用，请用 control.servo_kp_cargo（1/s）')
            if path == 'gripper.roi.enabled':
                raise ConfigError(f'{path} 已停用，闭爪后必须验收，请移除此键。')
            match = get_close_matches(str(key), allowed, n=1, cutoff=0.5)
            hint = f'，是否想写 {match[0]}？' if match else ''
            raise ConfigError(f'未知配置键 {path}{hint}')
        children = allowed[key]
        if children is not None:
            if not isinstance(value, dict):
                raise ConfigError(f'{path} 必须是映射')
            validate_keys(value, children, path)
        elif isinstance(value, dict):
            raise ConfigError(f'{path} 不接受嵌套配置')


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


def _as_str(value: Any, name: str, choices: tuple[str, ...] = ()) -> str:
    if not isinstance(value, str):
        raise ConfigError(f'{name} must be a string')
    if choices and value not in choices:
        raise ConfigError(f'{name} must be one of {choices}')
    return value


def _range(value: Any, name: str, low: float, high: float) -> float:
    number = _as_number(value, name)
    if not low <= number <= high:
        raise ConfigError(f'{name} must be in [{low}, {high}]')
    return number


_VALID_BAUDRATES = {115200, 230400, 460800, 921600, 1000000, 2000000}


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
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
    except FileNotFoundError as error:
        raise ConfigError(f'配置文件不存在 {path}') from error
    if not isinstance(data, dict):
        raise ConfigError(f'{path} must contain a YAML mapping')
    return data


def load_and_validate(config_path: Path, schema_path: Path | None = None, override_path: Path | None = None) -> dict[str, Any]:
    """加载主配置与高级配置并按 schema.json 校验必填项。"""
    base = load_yaml(config_path)
    adv_ref = base.pop('advanced_config', None)
    merged = base
    if adv_ref is not None:
        if not isinstance(adv_ref, str) or not adv_ref.strip():
            raise ConfigError('advanced_config 必须为非空字符串或 null')
        adv_path = Path(adv_ref)
        if not adv_path.is_absolute():
            adv_path = config_path.parent / adv_path
        merged = _deep_merge(load_yaml(adv_path), base)

    if override_path is not None:
        override = load_yaml(override_path)
        if 'advanced_config' in override:
            raise ConfigError('override 不接受 advanced_config')
        merged = _deep_merge(merged, override)
    validate_keys(merged)
    if schema_path is None:
        schema_path = config_path.parent / 'schema.json'
    if schema_path.exists():
        schema = json.loads(schema_path.read_text(encoding='utf-8'))
        missing = [k for k in schema.get('required', []) if _get_nested(merged, k) is None]
        if missing:
            raise ConfigError(f'Missing required config keys: {missing}')
    return merged


def validate_baudrate(value: int | str) -> int:
    if isinstance(value, str) and value.strip().isdecimal():
        value = int(value)
    if not isinstance(value, int) or value not in _VALID_BAUDRATES:
        raise ConfigError(f'Invalid serial.baudrate {value}, valid: {sorted(_VALID_BAUDRATES)}')
    return value
