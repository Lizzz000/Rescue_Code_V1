"""Configuration loader & ROS parameter compiler for rescue_omni_jetson."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

try:
    import yaml  # type: ignore
except ImportError:
    yaml = None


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


def _parse_scalar(text: str) -> Any:
    s = text.strip()
    if s in ('true', 'True'):
        return True
    if s in ('false', 'False'):
        return False
    if s.startswith('[') and s.endswith(']'):
        inner = s[1:-1].strip()
        return [_parse_scalar(item) for item in inner.split(',')] if inner else []
    try:
        return int(s)
    except ValueError:
        pass
    try:
        return float(s)
    except ValueError:
        pass
    return s.strip('"').strip("'")


def _minimal_yaml_load(path: Path) -> dict[str, Any]:
    root: dict[str, Any] = {}
    stack: list[tuple[int, dict[str, Any]]] = [(-1, root)]
    for raw_line in path.read_text(encoding='utf-8').splitlines():
        line = raw_line.split('#', 1)[0].rstrip()
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip(' '))
        while len(stack) > 1 and indent <= stack[-1][0]:
            stack.pop()
        key, _, rest = line.strip().partition(':')
        if not rest.strip():
            child: dict[str, Any] = {}
            stack[-1][1][key.strip()] = child
            stack.append((indent, child))
        else:
            stack[-1][1][key.strip()] = _parse_scalar(rest)
    return root


def load_yaml(path: Path) -> dict[str, Any]:
    if yaml is not None:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
        return data if isinstance(data, dict) else {}
    return _minimal_yaml_load(path)


def load_and_validate(config_path: Path, schema_path: Path | None = None) -> dict[str, Any]:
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


def compile_node_params(cfg: dict[str, Any]) -> dict[str, dict[str, Any]]:
    serial = cfg.get('serial', {})
    chassis = cfg.get('chassis', {})
    shared = cfg.get('shared', {})
    img = shared.get('image', {})
    classes = shared.get('classes', {})
    mission = cfg.get('mission', {})
    console = cfg.get('console', {})
    return {
        'chassis_driver_node': {
            'serial_device': str(serial.get('device', '/dev/ttyUSB0')),
            'baudrate': int(serial.get('baudrate', 921600)),
            'cmd_timeout_ms': int(serial.get('cmd_timeout_ms', 300)),
            'teleop_timeout_ms': int(serial.get('teleop_timeout_ms', 250)),
            'chassis_radius_m': float(chassis.get('chassis_radius_m', 0.160)),
            'wheel_radius_m': float(chassis.get('wheel_radius_m', 0.038)),
            'max_linear_mps': float(chassis.get('max_linear_mps', 0.80)),
            'max_wz_rad_s': float(chassis.get('max_wz_rad_s', 3.50)),
            'max_acc_vx_mps2': float(chassis.get('max_acc_vx_mps2', 2.00)),
            'max_acc_vy_mps2': float(chassis.get('max_acc_vy_mps2', 2.00)),
            'max_acc_wz_rad_s2': float(chassis.get('max_acc_wz_rad_s2', 6.00)),
        },
        'mission_node': {
            'auto_start': bool(mission.get('auto_start', True)),
            'max_supply_count': int(mission.get('max_supply_count', 2)),
            'max_total_deliveries': int(mission.get('max_total_deliveries', 4)),
            'green_class_id': int(classes.get('green', 0)),
            'blue_class_id': int(classes.get('blue', 1)),
            'black_class_id': int(classes.get('black', 2)),
            'orange_class_id': int(classes.get('orange', 3)),
            'whole_target_x': float(mission.get('whole_target_x', 0.5077)),
            'whole_target_y': float(mission.get('whole_target_y', 0.3250)),
            'cargo_target_x': float(mission.get('cargo_target_x', 0.50)),
            'cargo_target_y': float(mission.get('cargo_target_y', 0.80)),
            'image_width': int(img.get('width', 1920)),
            'image_height': int(img.get('height', 1080)),
            'vision_task_topic': str(mission.get('vision_task_topic', '/detect_node/active_task')),
            'field_topic': str(mission.get('field_topic', '/detect_node/field/results')),
            'target_topic': str(mission.get('target_topic', '/select_node/target')),
            'vision_service': str(mission.get('vision_service', '/detect_node/set_field')),
        },
        'omni_console_node': {
            'web_host': str(console.get('web_host', '127.0.0.1')),
            'web_port': int(console.get('web_port', 8092)),
        },
    }
