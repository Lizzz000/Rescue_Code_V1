import math
import re
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT.parent
sys.path.insert(0, str(ROOT))

from omni_system.config_loader import (
    ConfigError,
    _minimal_yaml_load,
    compile_node_params,
    load_and_validate,
)
from omni_system.profiles import COMPOSABLE_PLUGINS, MANAGED_LIFECYCLE_ORDER, PROFILES


def _extract_required_keys(cpp_path: Path) -> set[str]:
    text = cpp_path.read_text(encoding='utf-8')
    return set(re.findall(r'declareRequired<[^>]+>\(\s*\*this,\s*"([^"]+)"', text))


def _extract_field_keys(field_hpp: Path) -> set[str]:
    text = field_hpp.read_text(encoding='utf-8')
    return {f'field.{m}' for m in re.findall(r'^\s*X\([^,]+,\s*([a-zA-Z0-9_]+)\)', text, re.M)}


def test_system_config() -> None:
    assert set(PROFILES) == {'observe', 'teleop', 'autonomy'}
    assert set(COMPOSABLE_PLUGINS) == {'driver', 'vision', 'tracker', 'mission'}
    assert MANAGED_LIFECYCLE_ORDER == (
        'chassis_node', 'detect_node', 'target_tracker_node', 'mission_node')

    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml', ROOT / 'config' / 'schema.json')
    params = compile_node_params(cfg, workspace_root=SRC.parent)
    assert params['chassis_node']['baudrate'] == 921600
    assert params['mission_node']['auto_start'] is True
    assert params['mission_node']['image_width'] == 1920
    assert params['system_console_node']['gripper_cmd_timeout_ms'] == 1500
    assert Path(params['detect_node']['seg_model_path']).is_absolute()
    assert Path(params['detect_node']['seg_labels_path']).is_file()
    assert params['urdf_args']['camera_x'] == '0.05'
    assert params['urdf_args']['camera_z'] == '0.25'

    expected_detect = _extract_required_keys(
        SRC / 'omni_perception' / 'vision' / 'node' / 'detect_node.cpp')
    expected_detect |= _extract_field_keys(
        SRC / 'omni_perception' / 'vision' / 'field' / 'field.hpp')
    missing_detect = expected_detect - set(params['detect_node'])
    assert not missing_detect, f'Missing detect_node params: {sorted(missing_detect)}'

    expected_tracker = _extract_required_keys(
        SRC / 'omni_perception' / 'tracking' / 'node' / 'target_tracker_node.cpp')
    missing_tracker = expected_tracker - set(params['target_tracker_node'])
    assert not missing_tracker, f'Missing target_tracker_node params: {sorted(missing_tracker)}'

    expected_chassis = _extract_required_keys(
        SRC / 'omni_control' / 'src' / 'driver' / 'chassis_node.cpp')
    chassis_keys = set(params['chassis_node'])
    missing_chassis = expected_chassis - chassis_keys
    extra_chassis = chassis_keys - expected_chassis
    assert not missing_chassis, f'Missing chassis_node params: {sorted(missing_chassis)}'
    assert not extra_chassis, f'Unused compiled chassis_node params: {sorted(extra_chassis)}'

    expected_mission = _extract_required_keys(
        SRC / 'omni_control' / 'src' / 'mission' / 'node' / 'mission_node.cpp')
    mission_keys = set(params['mission_node'])
    missing_mission = expected_mission - mission_keys
    extra_mission = mission_keys - expected_mission
    assert not missing_mission, f'Missing mission_node params: {sorted(missing_mission)}'
    assert not extra_mission, f'Unused compiled mission_node params: {sorted(extra_mission)}'

    _test_model_path_from_install_prefix(cfg)


def _test_model_path_from_install_prefix(cfg) -> None:
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        install_root = root / 'opt' / 'rescue' / 'install'
        system_share = install_root / 'omni_system' / 'share' / 'omni_system'
        perception_share = install_root / 'omni_perception' / 'share' / 'omni_perception'
        model = perception_share / 'models' / 'seg.fp16.trt'
        labels = perception_share / 'models' / 'classes.txt'
        model.parent.mkdir(parents=True)
        model.write_bytes(b'engine')
        labels.write_text('green\nblue\nblack\norange\n', encoding='utf-8')
        system_share.mkdir(parents=True)

        located = compile_node_params(
            cfg, workspace_root=system_share, vision_share=perception_share)
        assert located['detect_node']['seg_model_path'] == str(model.resolve())
        assert located['detect_node']['seg_labels_path'] == str(labels.resolve())

        workspace_model = root / 'Jetson' / 'models' / 'seg.fp16.trt'
        workspace_model.parent.mkdir(parents=True)
        workspace_model.write_bytes(b'workspace')
        deep_share = root / 'Jetson' / 'install' / 'omni_system' / 'share' / 'omni_system'
        deep_share.mkdir(parents=True)
        climbed = compile_node_params(cfg, workspace_root=deep_share)
        assert climbed['detect_node']['seg_model_path'] == str(workspace_model.resolve())


def _empty_lists(value, found: list) -> None:
    if isinstance(value, list):
        if len(value) == 0:
            found.append(True)
        for item in value:
            _empty_lists(item, found)
    elif isinstance(value, dict):
        for item in value.values():
            _empty_lists(item, found)


def test_departure_zones_without_pyyaml() -> None:
    yaml_path = ROOT / 'config' / 'robot.yaml'
    minimal = _minimal_yaml_load(yaml_path)
    assert minimal['match']['active_departure_zone'] == 'left_red'
    assert len(minimal['gripper']['roi']['xywh_norm']) == 4
    cfg = load_and_validate(yaml_path, ROOT / 'config' / 'schema.json')
    expected = {
        'zone_1': ('left_red', -1.35, 1.35, -45, False),
        'zone_2': ('right_red', -1.35, -1.35, 45, False),
        'zone_3': ('right_blue', 1.35, 1.35, -135, True),
        'zone_4': ('left_blue', 1.35, -1.35, 135, True),
    }
    assert set(minimal['arena']['departure_zones']) == set(expected)
    for name, (alias, x, y, yaw, blue) in expected.items():
        zone = compile_node_params(cfg, departure_zone_override=name)
        named = compile_node_params(cfg, departure_zone_override=alias)
        params = zone['mission_node']
        assert named['mission_node'] == dict(params, active_departure_zone=alias)
        assert params['active_departure_zone'] == name
        assert zone['detect_node']['field.use_blue_interior'] is blue
        assert named['detect_node']['field.use_blue_interior'] is blue
        assert (params['start_x_m'], params['start_y_m']) == (x, y)
        assert math.isclose(params['start_yaw_rad'], math.radians(yaw))
        assert math.isclose(params['initial_duration_s'], math.hypot(x, y) / 0.50)
        assert params['safe_zone_x_m'] == (0.80 if blue else -0.80)
        assert params['safe_zone_y_m'] == 0.0
        assert params['safe_zone_yaw_rad'] == (0.0 if blue else math.pi)
        assert params['left_half_lateral_offset_m'] == 0.155
        assert params['right_half_lateral_offset_m'] == -0.155

    try:
        compile_node_params(cfg, departure_zone_override='middle')
        raise AssertionError('unknown departure zone must fail')
    except ConfigError as exc:
        assert 'middle' in str(exc)

    compiled = compile_node_params(cfg)
    empty: list = []
    _empty_lists(compiled, empty)
    assert not empty
    assert compiled['mission_node']['target_topic'] == '/target_tracker_node/target'
    assert compiled['mission_node']['servo_kp_zone'] == 2.20


def test_safe_zone_selection() -> None:
    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml')
    for i in range(1, 5):
        name = f'zone_{i}'
        base = compile_node_params(cfg, departure_zone_override=name)['mission_node']
        for side in ('red', 'blue'):
            nodes = compile_node_params(cfg, departure_zone_override=str(i), safe_zone_override=side)
            m = nodes['mission_node']
            assert m['active_departure_zone'] == name
            for key in ('start_x_m', 'start_y_m', 'start_yaw_rad', 'initial_duration_s'):
                assert m[key] == base[key]
            assert nodes['detect_node']['field.use_blue_interior'] == (side == 'blue')
            assert nodes['system_console_node']['safe_zone'] == side
            assert m['safe_zone_x_m'] == (0.80 if side == 'blue' else -0.80)
            assert m['safe_zone_yaw_rad'] == (0.0 if side == 'blue' else math.pi)

    try:
        compile_node_params(cfg, safe_zone_override='green')
        raise AssertionError('unknown safe zone must fail')
    except ConfigError as exc:
        assert 'green' in str(exc)


def test_gripper_projection() -> None:
    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml')
    camera = cfg['camera']['projection']
    camera['intrinsics_px'] = [810, 815, 970, 545]
    camera['pitch_deg'] = 35.0
    cfg['gripper']['roi']['forward_range_m'] = [0.07, 0.18]
    cfg['control']['blue_avoid']['enabled'] = False
    cfg['shared']['image'] = {'width': 1280, 'height': 720}
    compiled = compile_node_params(cfg)
    mission = compiled['mission_node']
    assert compiled['detect_node']['camera_width'] == mission['image_width'] == 1280
    assert compiled['detect_node']['camera_height'] == compiled['target_tracker_node']['image_height'] == 720
    assert mission['camera_fy_px'] == 815
    assert math.isclose(mission['camera_pitch_rad'], math.radians(35))
    assert mission['gripper_roi_x_max_m'] == 0.18
    assert mission['blue_avoid_enabled'] is False


def test_minimal_yaml_quoted_hash_and_commas() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        sample = Path(tmp) / 'sample.yaml'
        sample.write_text(
            'label: "foo # bar"  # trailing comment\n'
            'items: ["a,b", \'c # d\', 42]\n',
            encoding='utf-8',
        )
        parsed = _minimal_yaml_load(sample)
        assert parsed['label'] == 'foo # bar'
        assert parsed['items'] == ['a,b', 'c # d', 42]


def test_zone_normalization_and_param_validation() -> None:
    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml', ROOT / 'config' / 'schema.json')
    z1 = compile_node_params(cfg, departure_zone_override='ZONE1', safe_zone_override='AUTO')
    assert z1['mission_node']['active_departure_zone'] == 'zone_1'
    assert z1['system_console_node']['departure_zone'] == 'zone_1'
    assert z1['system_console_node']['safe_zone'] == 'red'
    assert z1['detect_node']['field.use_blue_interior'] is False

    lr = compile_node_params(cfg, departure_zone_override='Left-Red', safe_zone_override='RED')
    assert lr['mission_node']['active_departure_zone'] == 'left_red'
    assert lr['system_console_node']['departure_zone'] == 'left_red'
    assert lr['system_console_node']['safe_zone'] == 'red'

    bad_baud = load_and_validate(ROOT / 'config' / 'robot.yaml', ROOT / 'config' / 'schema.json')
    bad_baud['serial']['baudrate'] = 12345
    try:
        compile_node_params(bad_baud)
        raise AssertionError('invalid baudrate must fail')
    except ConfigError as exc:
        assert 'baudrate' in str(exc)

    bad_speed = load_and_validate(ROOT / 'config' / 'robot.yaml', ROOT / 'config' / 'schema.json')
    bad_speed['chassis']['min_linear_mps'] = 0.90
    bad_speed['chassis']['max_linear_mps'] = 0.50
    try:
        compile_node_params(bad_speed)
        raise AssertionError('min_linear_mps > max_linear_mps must fail')
    except ConfigError as exc:
        assert 'min_linear_mps' in str(exc)


if __name__ == '__main__':
    test_system_config()
    test_departure_zones_without_pyyaml()
    test_safe_zone_selection()
    test_gripper_projection()
    test_minimal_yaml_quoted_hash_and_commas()
    test_zone_normalization_and_param_validation()
    print('test_system_config PASSED')
