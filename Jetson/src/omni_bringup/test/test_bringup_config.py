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
    assert minimal['arena']['departure_zones']['left_blue']['use_blue_interior'] is True
    assert minimal['arena']['departure_zones']['right_red']['transit_waypoints'] == ''
    assert len(minimal['gripper']['roi']['xywh_norm']) == 4
    assert len(minimal['arena']['departure_zones']['right_blue']['start_xy_yaw_deg']) == 3

    cfg = load_and_validate(yaml_path, ROOT / 'config' / 'schema.json')
    blue = compile_node_params(cfg, departure_zone_override='left_blue')
    assert blue['detect_node']['field.use_blue_interior'] is True
    assert blue['mission_node']['active_departure_zone'] == 'left_blue'
    red = compile_node_params(cfg, departure_zone_override='right_red')
    assert red['detect_node']['field.use_blue_interior'] is False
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
    assert abs(compiled['mission_node']['start_x_m'] + 1.20) < 1e-9


if __name__ == '__main__':
    test_bringup_config()
    test_departure_zones_without_pyyaml()
    print('test_bringup_config PASSED')
