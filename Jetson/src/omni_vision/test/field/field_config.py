#!/usr/bin/env python3
"""从统一配置（robot.yaml + robot_advanced.yaml）生成测试用参数头。

输出两类宏行，测试与算法读同一份 yaml，不在测试里写死：
  SET(name, value)     detect_node 的 field.* 参数，展开进 FieldConfig
  DETECT(name, value)  测试另需的 detect_node 参数（如 field_max_fps）
用法：field_config.py <输出 .inc 路径>
"""
from pathlib import Path
import sys


def c_literal(value):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return repr(value)


def load_detect(root):
    # 宿主环境不一定安装 PyYAML，参数展开统一走 omni_bringup.config_loader。
    sys.path.insert(0, str(root / 'src/omni_bringup'))
    from omni_bringup.config_loader import compile_node_params, load_and_validate

    cfg = load_and_validate(root / 'src/omni_bringup/config/robot.yaml')
    detect = compile_node_params(
        cfg, workspace_root=root, departure_zone_override='left_red')['detect_node']
    # 合成红场测试不跟出发区颜色走，固定用 vision.field 里的内部颜色开关。
    detect['field.use_blue_interior'] = bool(
        cfg.get('vision', {}).get('field', {}).get('use_blue_interior', False))
    return detect


def render_lines(detect):
    lines = []
    for name, value in detect.items():
        if name.startswith('field.'):
            lines.append(f'SET({name[len("field."):]}, {c_literal(value)})')
    lines.append(f'DETECT(field_max_fps, {c_literal(detect["field_max_fps"])})')
    return lines


def main(argv):
    if len(argv) != 2:
        print(__doc__, file=sys.stderr)
        return 2
    root = Path(__file__).resolve().parents[4]
    detect = load_detect(root)
    Path(argv[1]).write_text('\n'.join(render_lines(detect)) + '\n', encoding='utf-8')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
