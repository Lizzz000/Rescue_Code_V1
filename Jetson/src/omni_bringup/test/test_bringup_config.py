import math
import re
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT.parent
sys.path.insert(0, str(ROOT))

from omni_bringup.config_loader import (
    ConfigError,
    _minimal_yaml_load,
    compile_node_params,
    load_and_validate,
)
from omni_bringup.profiles import COMPOSABLE_PLUGINS, PROFILES


def _extract_required_keys(cpp_path: Path) -> set[str]:
    text = cpp_path.read_text(encoding='utf-8')
    return set(re.findall(r'declareRequired<[^>]+>\(\s*\*this,\s*"([^"]+)"', text))


def _extract_field_keys(field_hpp: Path) -> set[str]:
    text = field_hpp.read_text(encoding='utf-8')
    return {f'field.{m}' for m in re.findall(r'^\s*X\([^,]+,\s*([a-zA-Z0-9_]+)\)', text, re.M)}


def _extract_declared_parameter_keys(cpp_path: Path) -> set[str]:
    text = cpp_path.read_text(encoding='utf-8')
    return set(re.findall(r'declare_parameter<[^>]+>\(\s*"([^"]+)"', text))


def test_bringup_config() -> None:
    assert set(PROFILES) == {'observe', 'teleop', 'autonomy'}
    assert set(COMPOSABLE_PLUGINS) == {'vision', 'track', 'select', 'mission'}
    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml', ROOT / 'config' / 'schema.json')
    params = compile_node_params(cfg, workspace_root=SRC.parent)
    assert params['chassis_driver_node']['baudrate'] == 921600
    assert params['mission_node']['auto_start'] is True
    assert params['mission_node']['image_width'] == 1920
    assert Path(params['detect_node']['seg_model_path']).is_absolute()

    expected_detect = _extract_required_keys(SRC / 'omni_vision' / 'node' / 'detect_node.cpp')
    expected_detect |= _extract_field_keys(SRC / 'omni_vision' / 'field' / 'field.hpp')
    missing_detect = expected_detect - set(params['detect_node'])
    assert not missing_detect, f'Missing detect_node params: {sorted(missing_detect)}'

    expected_track = _extract_required_keys(SRC / 'omni_tracking' / 'node' / 'track_node.cpp')
    missing_track = expected_track - set(params['track_node'])
    assert not missing_track, f'Missing track_node params: {sorted(missing_track)}'

    expected_select = _extract_required_keys(SRC / 'omni_tracking' / 'node' / 'select_node.cpp')
    missing_select = expected_select - set(params['select_node'])
    assert not missing_select, f'Missing select_node params: {sorted(missing_select)}'

    expected_mission = _extract_declared_parameter_keys(
        SRC / 'omni_mission' / 'src' / 'node' / 'mission_node.cpp')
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
        bringup_share = install_root / 'omni_bringup' / 'share' / 'omni_bringup'
        vision_share = install_root / 'omni_vision' / 'share' / 'omni_vision'
        model = vision_share / 'models' / 'seg.fp16.trt'
        model.parent.mkdir(parents=True)
        model.write_bytes(b'engine')
        bringup_share.mkdir(parents=True)

        located = compile_node_params(cfg, workspace_root=bringup_share, vision_share=vision_share)
        assert located['detect_node']['seg_model_path'] == str(model.resolve())

        workspace_model = root / 'Jetson' / 'Models' / 'seg.fp16.trt'
        workspace_model.parent.mkdir(parents=True)
        workspace_model.write_bytes(b'workspace')
        deep_share = root / 'Jetson' / 'install' / 'omni_bringup' / 'share' / 'omni_bringup'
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
    assert compiled['mission_node']['detections_topic'] == '/detect_node/seg/detections'
    mission = compiled['mission_node']
    assert abs(mission['start_x_m'] + 1.35) < 1e-9
    assert abs(mission['start_y_m'] - 1.35) < 1e-9
    assert mission['max_supply_count'] == 12
    assert mission['max_total_deliveries'] == 16
    assert mission['max_targets_per_trip'] == 3
    assert mission['first_trip_single_green'] is True
    assert mission['operator_clear_required'] is False
    assert mission['match_duration_s'] == 180.0
    assert mission['initial_speed_mps'] == 0.50
    assert math.isclose(mission['safe_search_half_angle_rad'], math.pi / 4)
    assert mission['safe_search_wz_rad_s'] == 1.50
    assert mission['arena_half_extent_m'] == 1.35
    assert mission['avoid_opponent_safe_zone'] is True
    assert mission['gripper_wait_timeout_s'] == 2.5
    assert abs(mission['center_search_standoff_m'] - 0.28) < 1e-12
    assert abs(mission['blind_push_duration_s'] - 1.00) < 1e-12
    assert abs(mission['zone_align_tol_y'] - 0.012) < 1e-12
    assert math.isclose(mission['roi_fail_turn_away_rad'], math.radians(45))
    assert abs(mission['retreat_duration_s'] - 1.10) < 1e-12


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
            assert nodes['omni_console_node']['safe_zone'] == side
            assert m['safe_zone_x_m'] == (0.80 if side == 'blue' else -0.80)
            assert m['safe_zone_yaw_rad'] == (0.0 if side == 'blue' else math.pi)

    cfg['match']['safe_zone'] = 'blue'
    cfg['arena']['safe_zones']['blue']['left_half_lateral_offset_m'] = 0.17
    assert compile_node_params(cfg)['mission_node']['left_half_lateral_offset_m'] == 0.17
    assert compile_node_params(cfg, safe_zone_override='auto')['mission_node']['safe_zone_x_m'] < 0
    try:
        compile_node_params(cfg, safe_zone_override='green')
        raise AssertionError('unknown safe zone must fail')
    except ConfigError as exc:
        assert 'green' in str(exc)

    # 原版每个起点单独保存停靠位与内场颜色。
    del cfg['match']['safe_zone']
    del cfg['arena']['safe_zones']
    zone = cfg['arena']['departure_zones']['zone_1']
    del zone['safe_zone']
    zone.update(safe_zone_standoff_xy_yaw_deg=[-0.78, 0.01, 179.0], use_blue_interior=False)
    assert compile_node_params(cfg)['mission_node']['safe_zone_x_m'] == -0.78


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
    assert compiled['detect_node']['camera_height'] == compiled['select_node']['image_height'] == 720
    assert mission['camera_fy_px'] == 815
    assert math.isclose(mission['camera_pitch_rad'], math.radians(35))
    assert mission['gripper_roi_x_max_m'] == 0.18
    assert mission['blue_avoid_enabled'] is False


def test_departure_calibration() -> None:
    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml')
    zone = cfg['arena']['departure_zones']['zone_2']
    zone['start_xy_m'] = [-1.1, -0.9]
    cfg['arena']['pile_scatter_xy_m'] = [0.1, 0.0]
    cfg['control']['initial_duration_s'] = 3.8
    assert compile_node_params(cfg)['mission_node']['initial_duration_s'] == 3.8

    # 分区速度与时长独立覆盖全局。显式 0 恢复自动计算。
    zone['initial_speed_mps'] = 0.4
    zone['initial_duration_s'] = 0.0
    params = compile_node_params(cfg, departure_zone_override='right_red')['mission_node']
    assert params['initial_speed_mps'] == 0.4
    assert math.isclose(params['start_yaw_rad'], math.atan2(0.9, 1.2))
    assert math.isclose(params['initial_duration_s'], 1.5 / 0.4)
    zone['initial_duration_s'] = 2.7
    assert compile_node_params(cfg, departure_zone_override='zone_2')['mission_node']['initial_duration_s'] == 2.7
    del cfg['control']['initial_duration_s']
    del zone['initial_duration_s']
    params = compile_node_params(cfg, departure_zone_override='zone_2')['mission_node']
    assert math.isclose(params['initial_duration_s'], 1.5 / 0.4)
    zone['initial_speed_mps'] = 0.0
    try:
        compile_node_params(cfg, departure_zone_override='zone_2')
        raise AssertionError('zero speed must fail')
    except ConfigError as exc:
        assert 'initial_speed_mps' in str(exc)


def test_legacy_departure_config() -> None:
    # 旧档案只有颜色名，并把朝向写在三元组内。车头始终朝中心。
    source = (ROOT / 'config' / 'robot.yaml').read_text(encoding='utf-8')
    aliases = ('left_red', 'right_red', 'right_blue', 'left_blue')
    for index, alias in enumerate(aliases, 1):
        source = source.replace(f'    zone_{index}:', f'    {alias}:')
    source = re.sub(r'start_xy_m: \[([^\]]+)\]', r'start_xy_yaw_deg: [\1, 12.0]', source)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'robot.yaml'
        advanced = ROOT / 'config' / 'robot_advanced.yaml'
        path.write_text(source.replace('robot_advanced.yaml', advanced.as_posix()), encoding='utf-8')
        cfg = load_and_validate(path, ROOT / 'config' / 'schema.json')
    params = compile_node_params(cfg, departure_zone_override='zone_4')['mission_node']
    assert math.isclose(params['start_yaw_rad'], math.radians(135))
    assert compile_node_params(cfg)['mission_node']['active_departure_zone'] == 'left_red'


if __name__ == '__main__':
    test_bringup_config()
    test_departure_zones_without_pyyaml()
    test_safe_zone_selection()
    test_gripper_projection()
    test_departure_calibration()
    test_legacy_departure_config()
    print('test_bringup_config PASSED')
