import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT.parent
sys.path.insert(0, str(ROOT))

from runtime.config_loader import compile_node_params, load_and_validate
from runtime.profiles import COMPOSABLE_PLUGINS, PROFILES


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


if __name__ == '__main__':
    test_bringup_config()
    print('test_bringup_config PASSED')
