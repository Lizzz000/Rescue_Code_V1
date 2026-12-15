#!/usr/bin/env python3
"""把统一配置里 detect_node 的 field.* 参数展开成 SET(name, value) 行，供 host 测试使用生产参数。"""
from pathlib import Path
import sys

# 宿主环境不一定安装 PyYAML，参数展开统一走 omni_bringup.config_loader。
root = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(root / 'src/omni_bringup'))
from omni_bringup.config_loader import compile_node_params, load_and_validate


def c_literal(value):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return repr(value)


cfg = load_and_validate(root / 'src/omni_bringup/config/robot.yaml')
detect = compile_node_params(
    cfg, workspace_root=root, departure_zone_override='left_red')['detect_node']
# 合成红场测试不跟出发区颜色走，固定用 vision.field 里的内部颜色开关。
detect['field.use_blue_interior'] = bool(
    cfg.get('vision', {}).get('field', {}).get('use_blue_interior', False))

lines = []
for name, value in detect.items():
    if not name.startswith('field.'):
        continue
    lines.append(f'SET({name[len("field."):]}, {c_literal(value)})')
Path(sys.argv[1]).write_text('\n'.join(lines) + '\n', encoding='utf-8')
