import math
import runpy
import signal
from types import SimpleNamespace
from unittest.mock import Mock, patch
import re
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT.parent
sys.path.insert(0, str(ROOT))

from omni_system.config_loader import (
    ConfigError,
    resolve_zone,
    format_launch_preflight,
    route_summary,
    load_yaml,
    compile_node_params,
    load_and_validate,
    validate_baudrate,
)
from omni_system.profiles import COMPOSABLE_PLUGINS, MANAGED_LIFECYCLE_ORDER, PROFILES, profile_roles


def _extract_required_keys(cpp_path: Path) -> set[str]:
    text = cpp_path.read_text(encoding='utf-8')
    keys = set(re.findall(r'declareRequired<[^>]+>\(\s*(?:\*this|node),\s*"([^"]+)"', text))
    keys.update(re.findall(r'checkedDouble\(\s*"([^"]+)"', text))
    return keys


def _extract_field_keys(field_hpp: Path) -> set[str]:
    text = field_hpp.read_text(encoding='utf-8')
    return {f'field.{m}' for m in re.findall(r'^\s*X\([^,]+,\s*([a-zA-Z0-9_]+)\)', text, re.M)}


def test_system_config() -> None:
    assert 'console' not in profile_roles('autonomy')
    assert 'console' in profile_roles('autonomy', 'true')
    assert 'console' in profile_roles('teleop')
    assert 'console' not in profile_roles('teleop', 'false')
    assert set(PROFILES) == {'observe', 'teleop', 'autonomy', 'calibration'}
    assert PROFILES['calibration'] == ('driver', 'vision')
    assert set(COMPOSABLE_PLUGINS) == {'driver', 'vision', 'tracker', 'mission'}
    assert MANAGED_LIFECYCLE_ORDER == (
        'chassis_node', 'detect_node', 'target_tracker_node', 'mission_node')

    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml', ROOT / 'config' / 'schema.json')
    params = compile_node_params(cfg, workspace_root=SRC.parent)
    assert params['chassis_node']['baudrate'] == 921600
    assert 'chassis_radius_m' not in params['chassis_node']
    assert 'wheel_radius_m' not in params['chassis_node']
    assert float(params['urdf_args']['chassis_radius']) == 0.115
    assert float(params['urdf_args']['wheel_radius']) == 0.035
    calibration = compile_node_params(cfg, profile='calibration')
    assert calibration['detect_node']['publish_raw'] is True
    assert calibration['detect_node']['task'] == calibration['detect_node']['active_task'] == 'field'
    assert params['detect_node']['publish_raw'] == bool(cfg['vision']['detect'].get('publish_raw', False))
    assert params['mission_node']['auto_start'] is True
    for removed in ('match_duration_s', 'max_total_deliveries', 'max_supply_count'):
        assert removed not in cfg['match']
        assert removed not in params['mission_node']
        assert removed not in params['target_tracker_node']
        cfg['match'][removed] = 5
        try:
            compile_node_params(cfg)
        except ConfigError as exc:
            assert removed in str(exc)
        else:
            raise AssertionError(f'legacy stop condition {removed} ignored')
        del cfg['match'][removed]
    for group, key, value in (
        (cfg['drop'], 'blind_push_duration_s', 1.0),
        (cfg['drop'], 'blind_push_speed_mps', 0.25),
        (cfg['drop'], 'zone_align_timeout_s', 0.0),
        (cfg['drop'], 'zone_align_confirm_frames', 0),
        (cfg['drop'], 'zone_align_confirm_frames', 1.5),
        (cfg['drop'], 'release_advance_m', 0.0),
        (cfg['drop'], 'release_speed_mps', 0.0),
        (cfg['control'], 'servo_kp_cargo_x', 0.65),
        (cfg['control'], 'servo_kp_cargo_y', 0.60),
        (cfg['gripper']['roi'], 'enabled', False),
        (cfg['control'], 'cargo_lateral_gate_norm', 0.0),
        (cfg['control'], 'servo_kp_cargo', 0.0),
    ):
        original = dict(group)
        group[key] = value
        try:
            compile_node_params(cfg)
        except ConfigError:
            pass
        else:
            raise AssertionError(f'invalid setting {key} accepted')
        group.clear()
        group.update(original)
    assert math.isclose(params['mission_node']['servo_kp_cargo'], 1.8)
    assert 'supply_class_ids' not in params['target_tracker_node']
    assert params['mission_node']['max_targets_per_trip'] == 3
    assert math.isclose(params['mission_node']['zone_parallel_tol_rad'], math.radians(2))
    assert params['mission_node']['command_delay_s'] == 0.04
    assert params['mission_node']['load_boost_limit'] == 0.10
    for name in ('command_delay_s', 'load_boost_limit'):
        for invalid in (-0.01, 0.16, float('nan')):
            bad = load_and_validate(ROOT / 'config' / 'robot.yaml')
            bad['control'][name] = invalid
            try:
                compile_node_params(bad)
            except ConfigError:
                continue
            raise AssertionError(f'invalid {name} accepted')
    assert params['mission_node']['image_width'] == 1920
    assert params['system_console_node']['gripper_cmd_timeout_ms'] == 1500
    assert Path(params['detect_node']['seg_model_path']).is_absolute()
    assert Path(params['detect_node']['seg_labels_path']).is_file()
    assert params['urdf_args']['camera_x'] == '0.05'
    assert params['urdf_args']['camera_z'] == '0.25'

    expected_detect = _extract_required_keys(
        SRC / 'omni_perception' / 'vision' / 'node' / 'detect_node.cpp')
    expected_detect |= _extract_required_keys(SRC / 'omni_perception/vision/node/detect_params.cpp')
    expected_detect |= _extract_field_keys(
        SRC / 'omni_perception' / 'vision' / 'field' / 'field.hpp')
    expected_detect.update({'camera_fx_px', 'camera_fy_px', 'camera_cx_px', 'camera_cy_px',
                            'camera_z_m', 'camera_pitch_rad'})
    assert expected_detect == set(params['detect_node']), expected_detect ^ set(params['detect_node'])
    missing_detect = expected_detect - set(params['detect_node'])
    assert not missing_detect, f'Missing detect_node params: {sorted(missing_detect)}'

    expected_tracker = _extract_required_keys(
        SRC / 'omni_perception' / 'tracking' / 'node' / 'target_tracker_node.cpp')
    shared_geometry = (SRC / 'omni_interfaces/common/ros/ros.hpp').read_text(encoding='utf-8')
    projection_keys = set(re.findall(r'declareRequired<double>\(node, "([^"]+)"', shared_geometry))
    expected_tracker |= projection_keys
    missing_tracker = expected_tracker - set(params['target_tracker_node'])
    assert not missing_tracker, f'Missing target_tracker_node params: {sorted(missing_tracker)}'
    assert expected_tracker | {'candidate_class_ids', 'candidate_class_points'} == set(params['target_tracker_node'])

    expected_chassis = _extract_required_keys(
        SRC / 'omni_control' / 'src' / 'driver' / 'chassis_node.cpp')
    chassis_keys = set(params['chassis_node'])
    missing_chassis = expected_chassis - chassis_keys
    extra_chassis = chassis_keys - expected_chassis
    assert not missing_chassis, f'Missing chassis_node params: {sorted(missing_chassis)}'
    assert not extra_chassis, f'Unused compiled chassis_node params: {sorted(extra_chassis)}'

    expected_mission = _extract_required_keys(
        SRC / 'omni_control' / 'src' / 'mission' / 'node' / 'mission_node.cpp')
    expected_mission |= _extract_required_keys(
        SRC / 'omni_control/src/mission/node/mission_params.cpp')
    expected_mission |= projection_keys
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
        # 自定义路径必须保留子目录，不可误用安装包默认同名引擎。
        custom = root / 'Jetson' / 'models' / 'trial' / model.name
        custom.parent.mkdir()
        custom.write_bytes(b'trial')
        custom_cfg = dict(cfg, vision=dict(cfg['vision'], seg_model_path='models/trial/' + model.name))

        def selected():
            params = compile_node_params(custom_cfg, workspace_root=deep_share, vision_share=perception_share)
            return params['detect_node']['seg_model_path']

        assert selected() == str(custom.resolve())
        custom_cfg['vision']['seg_model_path'] = 'custom/' + model.name
        assert selected() == str((deep_share / 'custom' / model.name).resolve())
        custom_cfg['vision']['seg_model_path'] = str(custom)
        assert selected() == str(custom.resolve())
        custom_cfg['vision']['seg_model_path'] = model.name
        assert selected() == str(model.resolve())


def _empty_lists(value, found: list) -> None:
    if isinstance(value, list):
        if len(value) == 0:
            found.append(True)
        for item in value:
            _empty_lists(item, found)
    elif isinstance(value, dict):
        for item in value.values():
            _empty_lists(item, found)


def test_departure_zones() -> None:
    yaml_path = ROOT / 'config' / 'robot.yaml'
    cfg = load_and_validate(yaml_path, ROOT / 'config' / 'schema.json')
    assert cfg['match']['active_departure_zone'] == 'left_red'
    assert len(cfg['gripper']['roi']['xywh_norm']) == 4
    expected = {
        'zone_1': ('left_red', -1.35, 1.35, -45, False),
        'zone_2': ('right_red', -1.35, -1.35, 45, False),
        'zone_3': ('right_blue', 1.35, 1.35, -135, True),
        'zone_4': ('left_blue', 1.35, -1.35, 135, True),
    }
    assert set(cfg['arena']['departure_zones']) == set(expected)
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
    camera['position_m'] = [0.12, -0.01, 0.29]
    cfg['gripper']['roi']['forward_range_m'] = [0.07, 0.18]
    cfg['control']['blue_avoid']['enabled'] = False
    cfg['shared']['image'] = {'width': 1280, 'height': 720}
    compiled = compile_node_params(cfg)
    mission = compiled['mission_node']
    assert compiled['detect_node']['camera_width'] == mission['image_width'] == 1280
    assert compiled['detect_node']['camera_height'] == compiled['target_tracker_node']['image_height'] == 720
    assert mission['camera_fy_px'] == 815
    assert mission['camera_z_m'] == 0.29
    for key in ('camera_fx_px', 'camera_fy_px', 'camera_cx_px', 'camera_cy_px',
                'camera_z_m', 'camera_pitch_rad'):
        assert compiled['detect_node'][key] == mission[key] == compiled['target_tracker_node'][key], key
    for key in ('camera_y_m', 'cargo_target_x', 'cargo_target_y', 'cargo_align_tol_y',
                'gripper_roi_x_max_m', 'gripper_roi_half_width_m', 'cargo_lateral_gate_norm',
                'roi_x', 'roi_y', 'roi_w', 'roi_h',
                'max_targets_per_trip', 'first_trip_single_green', 'orange_class_id'):
        assert compiled['target_tracker_node'][key] == mission[key], key
    assert math.isclose(mission['camera_pitch_rad'], math.radians(35))
    assert mission['gripper_roi_x_max_m'] == 0.18
    assert mission['blue_avoid_enabled'] is False


def test_autonomy_startup_contract() -> None:
    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml')
    cfg['match']['auto_start'] = False
    cfg['camera'].update(width=1920, height=1080)
    nodes = compile_node_params(cfg)
    assert nodes['mission_node']['auto_start'] is False
    assert nodes['system_console_node']['teleop_profile'] is False
    assert compile_node_params(cfg, profile='teleop')['system_console_node']['teleop_profile'] is True

    for group, key, value, name in (
        (cfg['match'], 'auto_start', 'false', 'match.auto_start'),
        (cfg['scatter'], 'enabled', 'false', 'scatter.enabled'),
        (cfg['camera'], 'width', 960, 'camera.width'),
        (cfg['camera'], 'height', 540, 'camera.height'),
        (cfg['shared']['image'], 'width', 0, 'shared.image.width'),
        (cfg['shared']['image'], 'height', 720.5, 'shared.image.height'),
        (cfg['vision']['detect'], 'publish_field_results', False, 'publish_field_results'),
        (cfg['vision']['detect'], 'task', 'seg', 'vision.detect.task'),
        (cfg['vision']['detect'], 'task', 'field', 'vision.detect.task'),
    ):
        original = group[key]
        group[key] = value
        try:
            compile_node_params(cfg)
        except ConfigError as exc:
            assert name in str(exc), str(exc)
        else:
            raise AssertionError(f'invalid autonomy setting accepted: {name}={value!r}')
        group[key] = original

    cfg['vision']['detect'].update(task='seg', publish_field_results=False)
    assert compile_node_params(cfg, profile='observe')['detect_node']['task'] == 'seg'


def test_yaml_quoted_hash_and_commas() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        sample = Path(tmp) / 'sample.yaml'
        sample.write_text(
            'label: "foo # bar"  # trailing comment\n'
            'items: ["a,b", \'c # d\', 42]\n',
            encoding='utf-8',
        )
        parsed = load_yaml(sample)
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


def test_chassis_loop_hz() -> None:
    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml')
    cfg['chassis'].pop('loop_hz', None)
    assert compile_node_params(cfg)['chassis_node']['loop_hz'] == 100.0
    for hz in (25.1, 50, 1000):
        cfg['chassis']['loop_hz'] = hz
        assert compile_node_params(cfg)['chassis_node']['loop_hz'] == hz
    for hz in (4, 20, 25, 1000.1):
        cfg['chassis']['loop_hz'] = hz
        try:
            compile_node_params(cfg)
        except ConfigError as exc:
            assert 'chassis.loop_hz' in str(exc) and '100 Hz' in str(exc)
        else:
            raise AssertionError(f'invalid chassis.loop_hz accepted: {hz}')


def test_serial_device_fallback() -> None:
    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml')
    cfg['serial'].pop('device', None)
    assert compile_node_params(cfg)['chassis_node']['serial_device'] == '/dev/ttyACM0'
    cfg['serial']['device'] = '/dev/omni_chassis'
    assert compile_node_params(cfg)['chassis_node']['serial_device'] == '/dev/omni_chassis'
    del cfg['serial']
    chassis = compile_node_params(cfg)['chassis_node']
    assert chassis['serial_device'] == '/dev/ttyACM0' and chassis['baudrate'] == 921600


def test_console_serial_params() -> None:
    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml')
    cfg['serial']['teleop_timeout_ms'] = 180
    assert 'reset_timeout_s' not in cfg['tracking']['select']
    assert 'active_task_topic' not in cfg['tracking']['select']
    nodes = compile_node_params(cfg, safe_zone_override='Blue')
    assert nodes['system_console_node']['teleop_timeout_ms'] == 180
    assert nodes['chassis_node']['teleop_timeout_ms'] == 180
    assert nodes['system_console_node']['safe_zone'] == 'blue'
    assert validate_baudrate('921600') == 921600
    for value in ('abc', '12345', -1, 115200.5):
        try:
            validate_baudrate(value)
        except ConfigError:
            continue
        raise AssertionError(f'invalid baudrate {value} accepted')


def test_lifecycle_timeouts() -> None:
    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml')
    with tempfile.TemporaryDirectory() as tmp:
        empty = Path(tmp) / 'robot.yaml'
        empty.write_text('version: 1\n', encoding='utf-8')
        try:
            load_and_validate(empty, ROOT / 'config' / 'schema.json')
        except ConfigError as exc:
            assert 'lifecycle.configure_timeout_s' in str(exc)
        else:
            raise AssertionError('schema accepted missing lifecycle timeouts')
    defaults = compile_node_params(cfg)['lifecycle_manager_node']
    assert defaults['configure_timeout_s'] == 30.0 and defaults['service_timeout_s'] == 5.0
    cfg['lifecycle'].update(configure_timeout_s=42.0, service_timeout_s=3.0)
    custom = compile_node_params(cfg)['lifecycle_manager_node']
    assert custom['configure_timeout_s'] == 42.0 and custom['service_timeout_s'] == 3.0
    for key in ('configure_timeout_s', 'service_timeout_s'):
        for value in (0, -1, True, float('inf')):
            cfg['lifecycle'][key] = value
            try:
                compile_node_params(cfg)
            except ConfigError as exc:
                assert key in str(exc)
            else:
                raise AssertionError(f'invalid {key} accepted')
        cfg['lifecycle'][key] = defaults[key]


def test_override_and_zone_validation() -> None:
    base = ROOT / 'config' / 'robot.yaml'
    with tempfile.TemporaryDirectory() as folder:
        override = Path(folder) / 'local.yaml'
        override.write_text(
            'match: {active_departure_zone: zone_3}\n'
            'vision: {detect: {publish_raw: true}}\n'
            'arena: {departure_zones: {zone_3: {initial_speed_mps: 0.6, initial_duration_s: 3.1}}}\n',
            encoding='utf-8')
        cfg = load_and_validate(base, override_path=override)
        selection = resolve_zone(cfg)
        assert selection.canonical_id == 'zone_3' and selection.duration_source == 'zone_override'
        assert selection.speed_source == 'zone_override'
        params = compile_node_params(cfg)
        assert params['detect_node']['publish_raw']
        assert params['mission_node']['initial_speed_mps'] == 0.6
        assert params['mission_node']['initial_duration_s'] == 3.1
        params = compile_node_params(cfg, departure_zone_override='1', safe_zone_override='blue')
        selection = resolve_zone(cfg, '1', 'blue')
        assert selection.safe_zone_overridden
        assert 'zone_1 (left_red)' in format_launch_preflight(params, selection)
        assert 'WARN: safe_zone 覆盖 red->blue' in format_launch_preflight(params, selection)
        assert 'WARN: safe_zone 覆盖 red->blue' in route_summary(params)

    cases = [
        ('match.departure_zone', 'zone_1'), ('drop.release_advance', 0.1),
        ('arena.departure_zones.zone_1.initial_speed', 0.2),
        ('arena.departure_zones.zone_1.start_xy_m', [-13.5, 1.35]),
        ('arena.departure_zones.zone_2.start_xy_m', [0, 0]),
        ('arena.safe_zones.red.safe_zone_standoff_xy_yaw_deg', [0.8, 0, 180]),
        ('arena.safe_zones.blue.left_half_lateral_offset_m', -0.1),
        ('arena.departure_zones.zone_4.initial_speed_mps', 1.0),
        ('arena.departure_zones.zone_3.initial_duration_s', 16.0),
        ('serial.teleop_timeout_ms', 0), ('serial.cmd_timeout_ms', 1.5),
        ('gripper.cmd_timeout_ms', 70000), ('console.web_port', 0), ('console.web_port', 70000),
        ('shared.candidate_class_points', []), ('vision.field.purple_L_range', [1]),
    ]
    for key in ('use_aspect_check', 'use_blue_interior'):
        cases.append((f'vision.field.{key}', 'false'))
    for key in ('publish_masks', 'publish_raw', 'publish_processed', 'publish_timing', 'publish_status'):
        cases.append((f'vision.detect.{key}', 'false'))
    cases.extend([('chassis.publish_odom_tf', 'false'), ('tracking.track.use_byte', 'false')])
    for path, value in cases:
        cfg = load_and_validate(base)
        group = cfg
        for name in path.split('.')[:-1]:
            group = group[name]
        group[path.split('.')[-1]] = value
        try:
            compile_node_params(cfg)
        except ConfigError as exc:
            assert path in str(exc), str(exc)
        else:
            raise AssertionError(f'accepted {path}={value!r}')


def test_integer_roi_and_class_validation() -> None:
    def assert_rejected(mutate, expected_fragment: str) -> None:
        cfg = load_and_validate(ROOT / 'config' / 'robot.yaml', ROOT / 'config' / 'schema.json')
        mutate(cfg)
        try:
            compile_node_params(cfg)
        except ConfigError as exc:
            assert expected_fragment in str(exc), f'Expected {expected_fragment!r} in {str(exc)!r}'
        else:
            raise AssertionError(f'Expected ConfigError containing {expected_fragment!r}')

    # Valid boundary cases must still pass
    cfg_zero_cap = load_and_validate(ROOT / 'config' / 'robot.yaml', ROOT / 'config' / 'schema.json')
    cfg_zero_cap['match']['max_targets_per_trip'] = 0
    cfg_zero_cap['gripper']['roi']['confirm_frames'] = 2
    cfg_zero_cap['gripper']['roi']['min_pass_frames'] = 2
    cfg_zero_cap['control']['cargo_align_confirm_frames'] = 1
    cfg_zero_cap['shared']['candidate_class_points'] = [0.0, 5.0, 10.0]
    compiled_ok = compile_node_params(cfg_zero_cap)
    assert compiled_ok['mission_node']['max_targets_per_trip'] == 0
    assert compiled_ok['mission_node']['roi_min_pass_frames'] == 2
    assert compiled_ok['mission_node']['cargo_align_confirm_frames'] == 1
    assert compiled_ok['target_tracker_node']['candidate_class_points'] == [0.0, 5.0, 10.0]

    # match.max_targets_per_trip: reject negative, bool, float, overflow
    for bad in (-1, True, False, 2.5, 2.0, 0x80000000):
        assert_rejected(lambda c, v=bad: c['match'].__setitem__('max_targets_per_trip', v), 'max_targets_per_trip')

    # gripper.roi.xywh_norm width & height must be strictly positive
    assert_rejected(lambda c: c['gripper']['roi'].__setitem__('xywh_norm', [0.35, 0.66, 0.0, 0.32]), 'gripper.roi.width')
    assert_rejected(lambda c: c['gripper']['roi'].__setitem__('xywh_norm', [0.35, 0.66, -0.1, 0.32]), 'gripper.roi.width')
    assert_rejected(lambda c: c['gripper']['roi'].__setitem__('xywh_norm', [0.35, 0.66, 0.30, 0.0]), 'gripper.roi.height')
    assert_rejected(lambda c: c['gripper']['roi'].__setitem__('xywh_norm', [0.35, 0.66, 0.30, -0.2]), 'gripper.roi.height')

    # gripper.roi confirm_frames / min_pass_frames: 1 <= min_pass_frames <= confirm_frames, non-bool ints
    for bad in (0, -1, True, 2.5):
        assert_rejected(lambda c, v=bad: c['gripper']['roi'].__setitem__('confirm_frames', v), 'confirm_frames')
        assert_rejected(lambda c, v=bad: c['gripper']['roi'].__setitem__('min_pass_frames', v), 'min_pass_frames')
    assert_rejected(
        lambda c: c['gripper']['roi'].update({'confirm_frames': 2, 'min_pass_frames': 3}),
        'min_pass_frames',
    )

    # control.cargo_align_confirm_frames: non-bool int >= 1
    for bad in (0, -1, True, 1.5):
        assert_rejected(lambda c, v=bad: c['control'].__setitem__('cargo_align_confirm_frames', v), 'cargo_align_confirm_frames')

    # shared.classes: distinct non-negative integers, blue excluded from candidate_ids, green included
    assert_rejected(lambda c: c['shared']['classes'].__setitem__('green', -1), 'shared.classes.green')
    assert_rejected(lambda c: c['shared']['classes'].__setitem__('blue', True), 'shared.classes.blue')
    assert_rejected(lambda c: c['shared']['classes'].__setitem__('orange', 0), 'distinct')
    assert_rejected(lambda c: c['shared'].__setitem__('candidate_ids', [0, 1, 2]), 'blue')
    assert_rejected(lambda c: c['shared'].__setitem__('candidate_ids', [2, 3, 2]), 'duplicates')
    assert_rejected(lambda c: c['shared'].__setitem__('candidate_ids', [2, 3]), 'green')
    assert_rejected(lambda c: c['shared'].__setitem__('candidate_ids', [True, 2, 3]), 'candidate_ids')

    # shared.candidate_class_points: length parity & finite non-negative numbers
    assert_rejected(lambda c: c['shared'].__setitem__('candidate_class_points', [5.0, 10.0]), 'length')
    assert_rejected(lambda c: c['shared'].__setitem__('candidate_class_points', [5.0, -1.0, 15.0]), 'candidate_class_points')
    assert_rejected(lambda c: c['shared'].__setitem__('candidate_class_points', [5.0, float('nan'), 15.0]), 'candidate_class_points')
    assert_rejected(lambda c: c['shared'].__setitem__('candidate_class_points', [5.0, float('inf'), 15.0]), 'candidate_class_points')
    assert_rejected(lambda c: c['shared'].__setitem__('candidate_class_points', [5.0, True, 15.0]), 'candidate_class_points')
    assert_rejected(lambda c: c['shared'].__setitem__('candidate_class_points', []), 'empty list')


def test_bringup_dry_run() -> None:
    class LaunchConfiguration:
        def __init__(self, name):
            self.name = name

        def perform(self, context):
            return context.get(self.name, '')

    def package_share(name):
        return str(ROOT if name == 'omni_system' else SRC / 'omni_perception')

    def action(*args, **kwargs):
        return SimpleNamespace(**kwargs)

    modules = {
        'ament_index_python.packages': SimpleNamespace(
            get_package_share_directory=package_share, PackageNotFoundError=LookupError),
        'launch': SimpleNamespace(LaunchDescription=action),
        'launch.actions': SimpleNamespace(
            DeclareLaunchArgument=action, EmitEvent=action, LogInfo=action, OpaqueFunction=action),
        'launch.events': SimpleNamespace(Shutdown=action),
        'launch.events.process': SimpleNamespace(SignalProcess=action),
        'launch.substitutions': SimpleNamespace(
            Command=action, LaunchConfiguration=LaunchConfiguration),
        'launch_ros.actions': SimpleNamespace(ComposableNodeContainer=action, Node=action),
        'launch_ros.descriptions': SimpleNamespace(ComposableNode=action),
        'launch_ros.parameter_descriptions': SimpleNamespace(ParameterValue=action),
    }
    with patch.dict(sys.modules, modules):
        launch = runpy.run_path(str(ROOT / 'launch' / 'bringup.launch.py'))
        setup = launch['_launch_setup']
    # 模拟管理器先正常发送心跳，再冻结。启动器应先通知停车，再关停整组。
    receiver = Mock()
    receiver.recv.side_effect = [BlockingIOError, b'1', BlockingIOError, BlockingIOError]
    loop = Mock()
    loop.time.return_value = 0.0
    context = SimpleNamespace(asyncio_loop=loop, is_shutdown=False, emit_event_sync=Mock())
    stop_processes = object()
    with patch('socket.AF_UNIX', create=True), patch('socket.socket', return_value=receiver):
        launch['_watch_manager'](context, 'test', stop_processes)
    check = loop.call_later.call_args.args[1]
    loop.time.return_value = 1.0
    check()
    context.emit_event_sync.assert_not_called()
    loop.time.return_value = 1.8
    check()
    halt, shutdown = context.emit_event_sync.call_args_list
    assert halt.args[0] is stop_processes and 'heartbeat' in shutdown.args[0].reason
    receiver.close.assert_called_once()
    args = dict(profile='autonomy', use_composable='false', preview='true', enable_console='auto')
    with tempfile.TemporaryDirectory() as tmp:
        override = Path(tmp) / 'override.yaml'
        override.write_text('match: {active_departure_zone: zone_2}', encoding='utf-8')
        route, = setup(dict(args, override=str(override)))
        assert 'zone_2' in route.msg and 'omni_perception' in route.msg
        calibration, = setup(dict(args, profile='calibration'))
        assert '标定模式' in calibration.msg and '出发区' not in calibration.msg and '缺失' not in calibration.msg
        teleop, = setup(dict(args, profile='teleop', serial_device='/dev/pts/7'))
        assert '/dev/pts/7' in teleop.msg and '921600' in teleop.msg
        assert 'auto_start' not in teleop.msg and '缺失' not in teleop.msg
    for value in ('true', 'false', 'auto'):
        actions = setup(dict(args, enable_console=value, preview='false'))
        names = {getattr(item, 'name', None) for item in actions}
        assert ('system_console_node' in names) == (value == 'true')
        assert 'mission_node' in names
    for composed in ('false', 'true'):
        # 验证实际启动动作和参数链，不止核对 preview 文本。
        teleop_actions = setup(dict(args, profile='teleop', preview='false',
                                    use_composable=composed, serial_device='/dev/pts/7'))
        teleop_nodes = {item.name: item for item in teleop_actions if hasattr(item, 'name')}
        chassis = 'omni_pipeline_container' if composed == 'true' else 'chassis_node'
        assert set(teleop_nodes) == {
            'robot_state_publisher', 'lifecycle_manager_node', 'system_console_node', chassis}
        driver = teleop_nodes[chassis]
        if composed == 'true':
            driver, = driver.composable_node_descriptions
            assert driver.name == 'chassis_node'
        else:
            assert driver.arguments == ['--managed']
        cfg, = driver.parameters
        console, = teleop_nodes['system_console_node'].parameters
        manager, = teleop_nodes['lifecycle_manager_node'].parameters
        assert cfg['serial_device'] == '/dev/pts/7' and cfg['baudrate'] == 921600
        assert manager['managed_nodes'] == ['chassis_node'] and manager['autostart']
        assert console['teleop_profile']
        assert teleop_nodes[chassis].sigterm_timeout == '0.8'
        for key in ('teleop_timeout_ms', 'max_linear_mps', 'max_wz_rad_s'):
            assert console[key] == cfg[key]
        observe = setup(dict(args, profile='observe', preview='false', use_composable=composed))
        vision = 'detect_node' if composed == 'false' else 'omni_pipeline_container'
        assert next(i for i in observe if getattr(i, 'name', None) == vision).sigterm_timeout == '2.5'
        actions = setup(dict(args, use_composable=composed, enable_console='true', preview='false'))
        nodes = {item.name: item for item in actions if hasattr(item, 'name')}
        assert not nodes['system_console_node'].parameters[0]['teleop_profile']
        assert nodes[chassis].sigterm_timeout == '0.8'
        if composed == 'false':
            assert nodes['detect_node'].sigterm_timeout == '2.5'
            assert nodes['target_tracker_node'].sigterm_timeout == '2.5'
            assert nodes['mission_node'].sigterm_timeout == '0.8'
        assert nodes['lifecycle_manager_node'].parameters[0]['managed_nodes'] == list(MANAGED_LIFECYCLE_ORDER)
        event = SimpleNamespace(process_name='test', returncode=-9)
        stopping = SimpleNamespace(is_shutdown=True)
        running = SimpleNamespace(is_shutdown=False)
        stop, = nodes['lifecycle_manager_node'].on_exit(event, stopping)
        assert stop.event.signal_number == signal.SIGTERM
        expected = {'omni_pipeline_container'} if composed == 'true' else set(MANAGED_LIFECYCLE_ORDER)
        expected.add('robot_state_publisher')
        assert {name for name, node in nodes.items() if stop.event.process_matcher(node)} == expected
        for name, node in nodes.items():
            assert node.prefix == 'env --block-signal=INT'
            halt, shutdown = node.on_exit(event, running)
            assert halt.event is stop.event and '-9' in shutdown.event.reason
            if name != 'lifecycle_manager_node':
                assert not node.on_exit(event, stopping)
    try:
        setup(dict(args, use_composable='ture'))
    except RuntimeError as error:
        assert 'use_composable' in str(error)
    else:
        raise AssertionError('invalid use_composable accepted')


def test_node_boundaries() -> None:
    path = ROOT / 'config' / 'robot.yaml'
    for section, key, value in (
        ('camera', 'pipeline', None), ('serial', 'device', None), ('vision.detect', 'task', None),
        ('vision', 'conf_threshold_seg', 1.1), ('vision.detect', 'nms_threshold', -0.1),
        ('vision.detect', 'mask_scale', 0), ('vision.detect', 'dla_core', -2),
        ('vision.field', 'proc_width', 10), ('vision.field', 'bev_px_per_m', float('nan')),
        ('tracking.track', 'min_hits', 999), ('tracking.track', 'iou_threshold', 0),
        ('gripper.roi', 'min_confidence', 1.1), ('drop', 'whole_target_xy', [0, 1.1]),
        ('arena', 'pile_scatter_xy_m', [10, 0]),
        ('arena.safe_zones.red', 'safe_zone_standoff_xy_yaw_deg', [-0.8, 0, 0]),
        ('arena.safe_zones.blue', 'right_half_lateral_offset_m', -10),
    ):
        cfg = load_and_validate(path)
        target = cfg
        for part in section.split('.'):
            target = target[part]
        target[key] = value
        try:
            compile_node_params(cfg)
        except ConfigError:
            continue
        raise AssertionError(f'{section}.{key} accepted invalid value')
    cfg = load_and_validate(path)
    cfg['arena']['avoid_opponent_safe_zone'] = False
    assert '对方禁区 关闭' in format_launch_preflight(compile_node_params(cfg), resolve_zone(cfg))
    with tempfile.TemporaryDirectory() as tmp:
        missing = Path(tmp) / 'missing.yaml'
        try:
            load_and_validate(path, override_path=missing)
        except ConfigError as error:
            assert str(missing) in str(error)
        else:
            raise AssertionError('missing override accepted')
        for value in ('true', '12', '[]', '""'):
            missing.write_text(f'advanced_config: {value}', encoding='utf-8')
            try:
                load_and_validate(missing)
            except ConfigError as error:
                assert 'advanced_config' in str(error)
            else:
                raise AssertionError('invalid advanced_config accepted')


if __name__ == '__main__':
    test_bringup_dry_run()
    test_node_boundaries()
    test_autonomy_startup_contract()
    test_serial_device_fallback()
    test_console_serial_params()
    test_lifecycle_timeouts()
    test_system_config()
    test_override_and_zone_validation()
    test_integer_roi_and_class_validation()
    test_departure_zones()
    test_safe_zone_selection()
    test_gripper_projection()
    test_yaml_quoted_hash_and_commas()
    test_zone_normalization_and_param_validation()
    test_chassis_loop_hz()
    print('test_system_config PASSED')
