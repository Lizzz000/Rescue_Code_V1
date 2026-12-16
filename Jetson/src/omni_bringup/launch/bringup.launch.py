from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

from omni_bringup.config_loader import compile_node_params, load_and_validate, route_summary
from omni_bringup.profiles import COMPOSABLE_PLUGINS, PROFILES


def _launch_setup(context, *args, **kwargs):
    profile = LaunchConfiguration('profile').perform(context).strip()
    use_composable = LaunchConfiguration('use_composable').perform(context).strip().lower() in (
        '1', 'true', 'yes', 'on')
    serial_device = LaunchConfiguration('serial_device').perform(context).strip()
    baudrate_text = LaunchConfiguration('baudrate').perform(context).strip()
    departure_zone = LaunchConfiguration('departure_zone').perform(context).strip()
    safe_zone = LaunchConfiguration('safe_zone').perform(context).strip()
    preview = LaunchConfiguration('preview').perform(context) == 'true'
    auto_start = LaunchConfiguration('auto_start').perform(context)
    config_arg = LaunchConfiguration('config').perform(context).strip()

    if profile not in PROFILES:
        raise RuntimeError(f'Unknown profile: {profile!r}. Expected one of {sorted(PROFILES)}')
    roles = PROFILES[profile]

    bringup_share = Path(get_package_share_directory('omni_bringup'))
    vision_share = None if preview else Path(get_package_share_directory('omni_vision'))

    cfg_path = Path(config_arg) if config_arg else (bringup_share / 'config' / 'robot.yaml')
    compiled = compile_node_params(
        load_and_validate(cfg_path, bringup_share / 'config' / 'schema.json'),
        workspace_root=bringup_share,
        vision_share=vision_share,
        departure_zone_override=departure_zone,
        safe_zone_override=safe_zone,
    )
    if auto_start:
        compiled['mission_node']['auto_start'] = auto_start == 'true'
    route = LogInfo(msg=f"{route_summary(compiled)} | auto_start={compiled['mission_node']['auto_start']}")
    if preview:
        return [route]
    # 只有启动参数显式给出非空值时才覆盖 robot.yaml，组合节点和独立节点共用这一份。
    if serial_device:
        compiled['chassis_driver_node']['serial_device'] = serial_device
    if baudrate_text:
        compiled['chassis_driver_node']['baudrate'] = int(baudrate_text)

    desc_share = Path(get_package_share_directory('omni_description'))
    actions = [
        route,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(desc_share / 'launch' / 'description.launch.py'))
        ),
    ]

    composable_nodes = []
    for role in roles:
        if use_composable and role in COMPOSABLE_PLUGINS:
            pkg, plugin, node_name = COMPOSABLE_PLUGINS[role]
            composable_nodes.append(ComposableNode(
                package=pkg,
                plugin=plugin,
                name=node_name,
                parameters=[compiled[node_name]],
                extra_arguments=[{'use_intra_process_comms': True}],
            ))
            continue

        if role == 'driver':
            drv_params = dict(compiled['chassis_driver_node'])
            actions.append(Node(
                package='omni_driver', executable='chassis_driver_node',
                name='chassis_driver_node', output='screen', parameters=[drv_params],
            ))
        elif role == 'console':
            actions.append(Node(
                package='omni_console', executable='console_node.py',
                name='omni_console_node', output='screen',
                parameters=[compiled['omni_console_node']],
            ))
        elif role == 'vision':
            actions.append(Node(
                package='omni_vision', executable='vision_node',
                name='detect_node', arguments=['--role', 'vision'],
                output='screen', parameters=[compiled['detect_node']],
            ))
        elif role == 'track':
            actions.append(Node(
                package='omni_tracking', executable='tracking_node',
                name='track_node', arguments=['--role', 'track'],
                output='screen', parameters=[compiled['track_node']],
            ))
        elif role == 'select':
            actions.append(Node(
                package='omni_tracking', executable='tracking_node',
                name='select_node', arguments=['--role', 'select'],
                output='screen', parameters=[compiled['select_node']],
            ))
        elif role == 'mission':
            actions.append(Node(
                package='omni_mission', executable='mission_node',
                name='mission_node', output='screen', parameters=[compiled['mission_node']],
            ))

    if composable_nodes:
        actions.append(ComposableNodeContainer(
            name='omni_pipeline_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container_mt',
            composable_node_descriptions=composable_nodes,
            output='screen',
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='autonomy',
                              description='observe | teleop | autonomy'),
        DeclareLaunchArgument('use_composable', default_value='false',
                              description='Run vision/track/select/mission in one intra-process container'),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('serial_device', default_value=''),
        DeclareLaunchArgument('baudrate', default_value=''),
        DeclareLaunchArgument('departure_zone', default_value='',
                              description='1..4, zone_1..zone_4 or a color alias'),
        DeclareLaunchArgument('safe_zone', default_value='', choices=['', 'auto', 'red', 'blue']),
        DeclareLaunchArgument('auto_start', default_value='', choices=['', 'true', 'false'],
                              description='false waits for a Start command'),
        DeclareLaunchArgument('preview', default_value='false', choices=['true', 'false'],
                              description='Print the route without starting any nodes'),
        OpaqueFunction(function=_launch_setup),
    ])
