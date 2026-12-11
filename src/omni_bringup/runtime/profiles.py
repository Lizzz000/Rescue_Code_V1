"""Role and profile definitions for rescue_omni_jetson."""

PROFILES = {
    'observe': ('vision', 'track', 'select'),
    'teleop': ('driver', 'console'),
    'autonomy': ('driver', 'console', 'vision', 'track', 'select', 'mission'),
}

COMPOSABLE_PLUGINS = {
    'vision': ('omni_vision', 'DetectNode', 'detect_node'),
    'track': ('omni_tracking', 'TrackNode', 'track_node'),
    'select': ('omni_tracking', 'SelectNode', 'select_node'),
    'mission': ('omni_mission', 'omni_mission::MissionNode', 'mission_node'),
}
