"""Rescue_omni 运行档案、可组合组件插件与生命周期启动顺序定义。"""

PROFILES = {
    'calibration': ('driver', 'vision'),
    'observe': ('vision', 'tracker'),
    'teleop': ('driver', 'console'),
    'autonomy': ('driver', 'vision', 'tracker', 'mission'),
}

# 核心角色按生命周期顺序托管，调试控制台单独启动。
CORE_ROLES = ('driver', 'vision', 'tracker', 'mission')
DEBUG_ROLES = ('console',)


def profile_roles(profile: str, enable_console: str = 'auto') -> tuple[str, ...]:
    if enable_console not in ('auto', 'true', 'false'):
        raise ValueError('enable_console must be auto, true or false')
    roles = tuple(role for role in CORE_ROLES if role in PROFILES[profile])
    if enable_console == 'true' or (enable_console == 'auto' and profile == 'teleop'):
        return roles + DEBUG_ROLES
    return roles


COMPOSABLE_PLUGINS = {
    'driver': ('omni_control', 'omni_control::ChassisNode', 'chassis_node'),
    'vision': ('omni_perception', 'omni_perception::DetectNode', 'detect_node'),
    'tracker': ('omni_perception', 'omni_perception::TargetTrackerNode', 'target_tracker_node'),
    'mission': ('omni_control', 'omni_control::MissionNode', 'mission_node'),
}

MANAGED_LIFECYCLE_ORDER = (
    'chassis_node',
    'detect_node',
    'target_tracker_node',
    'mission_node',
)
