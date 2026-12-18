"""Role, profile, composable plugin, and lifecycle order definitions for Rescue_omni."""

PROFILES = {
    'observe': ('vision', 'tracker'),
    'teleop': ('driver', 'console'),
    'autonomy': ('driver', 'console', 'vision', 'tracker', 'mission'),
}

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
