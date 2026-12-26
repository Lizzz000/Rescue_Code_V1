"""配置加载与节点编译的公共入口。
按主配置、高级配置和现场覆盖文件合并，再选择出发区并编译各节点参数。
"""
from __future__ import annotations

from pathlib import Path
from typing import Any

from . import node_compilers
from .config_preview import format_launch_preflight, route_summary
from .config_validators import (
    ConfigError, _reject_empty_lists, load_and_validate, load_yaml, validate_baudrate, validate_keys,
)
from .zone_compiler import ZoneSelection, resolve_zone

__all__ = [
    'ConfigError', 'ZoneSelection', 'load_yaml', 'load_and_validate', 'compile_node_params',
    'resolve_zone', 'route_summary', 'format_launch_preflight', 'validate_baudrate',
]


def compile_node_params(
    cfg: dict[str, Any],
    workspace_root: Path | None = None,
    vision_share: Path | None = None,
    departure_zone_override: str | None = None,
    safe_zone_override: str | None = None,
    profile: str = 'autonomy',
    selection: ZoneSelection | None = None,
) -> dict[str, dict[str, Any]]:
    """将 YAML 配置编译并校验为各 ROS 2 节点参数字典。"""
    validate_keys(cfg)
    if selection is None:
        selection = resolve_zone(cfg, departure_zone_override, safe_zone_override)
    base_dir = workspace_root or Path(__file__).resolve().parents[3]
    compiled = node_compilers.compile_node_params(cfg, selection, base_dir, vision_share, profile)
    _reject_empty_lists(compiled, 'params')
    return compiled
