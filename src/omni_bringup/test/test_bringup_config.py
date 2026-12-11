import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from runtime.config_loader import compile_node_params, load_and_validate
from runtime.profiles import COMPOSABLE_PLUGINS, PROFILES


def test_bringup_config() -> None:
    assert set(PROFILES) == {'observe', 'teleop', 'autonomy'}
    assert set(COMPOSABLE_PLUGINS) == {'vision', 'track', 'select', 'mission'}
    cfg = load_and_validate(ROOT / 'config' / 'robot.yaml', ROOT / 'config' / 'schema.json')
    params = compile_node_params(cfg)
    assert params['chassis_driver_node']['baudrate'] == 921600
    assert params['mission_node']['auto_start'] is True
    assert params['mission_node']['image_width'] == 1920


if __name__ == '__main__':
    test_bringup_config()
    print('test_bringup_config PASSED')
