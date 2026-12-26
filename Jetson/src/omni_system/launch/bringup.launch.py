"""Rescue_omni 统一启动文件：编译参数、选择运行档案并拉起生命周期管理。"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

from omni_system.config_loader import compile_node_params, load_and_validate, route_summary, validate_baudrate
from omni_system.profiles import COMPOSABLE_PLUGINS, MANAGED_LIFECYCLE_ORDER, PROFILES


def _launch_setup(context, *args, **kwargs):
    # 读取并归一化启动参数
    profile = LaunchConfiguration('profile').perform(context).strip()
    use_composable = LaunchConfiguration('use_composable').perform(context).strip().lower() in (
        '1', 'true', 'yes', 'on')
    serial_device = LaunchConfiguration('serial_device').perform(context).strip()
    baudrate_text = LaunchConfiguration('baudrate').perform(context).strip()
    departure_zone = LaunchConfiguration('departure_zone').perform(context).strip()
    safe_zone = LaunchConfiguration('safe_zone').perform(context).strip()
    preview_text = LaunchConfiguration('preview').perform(context).strip().lower()
    if preview_text not in ('true', 'false'):
        raise RuntimeError('preview must be true or false')
    preview = preview_text == 'true'
    auto_start = LaunchConfiguration('auto_start').perform(context).strip().lower()
    config_arg = LaunchConfiguration('config').perform(context).strip()

    if profile not in PROFILES:
        raise RuntimeError(f'Unknown profile: {profile!r}. Expected one of {sorted(PROFILES)}')
    roles = PROFILES[profile]

    system_share = Path(get_package_share_directory('omni_system'))
    perception_share = (
        Path(get_package_share_directory('omni_perception'))
        if (not preview and 'vision' in roles) else None
    )

    cfg_path = Path(config_arg) if config_arg else (system_share / 'config' / 'robot.yaml')
    # 编译节点参数并打印路线预览
    compiled = compile_node_params(
        load_and_validate(cfg_path, system_share / 'config' / 'schema.json'),
        workspace_root=system_share,
        vision_share=perception_share,
        departure_zone_override=departure_zone,
        safe_zone_override=safe_zone,
        profile=profile,
    )
    if baudrate_text:
        compiled['chassis_node']['baudrate'] = validate_baudrate(baudrate_text)
    if auto_start not in ('', 'true', 'false'):
        raise RuntimeError('auto_start must be true or false')
    if auto_start:
        compiled['mission_node']['auto_start'] = auto_start == 'true'
    route = LogInfo(
        msg=f"{route_summary(compiled)} | auto_start={compiled['mission_node']['auto_start']}")
    if profile == 'calibration':
        route = LogInfo(msg='底盘标定模式，仅启动底盘和相机。等待标定工具发送指令。')
    if preview:
        return [route]

    if serial_device:
        compiled['chassis_node']['serial_device'] = serial_device

    xacro_file = system_share / 'urdf' / 'omni_robot.urdf.xacro'
    xacro_cmd = ['xacro ', str(xacro_file)]
    for key, val in compiled['urdf_args'].items():
        xacro_cmd.extend([' ', f'{key}:={val}'])
    robot_description = ParameterValue(Command(xacro_cmd), value_type=str)

    actions = [
        route,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
    ]

    # 按档案组装进程内组件节点或独立进程节点
    composable_nodes = []
    active_managed = []
    for role in roles:
        if role in COMPOSABLE_PLUGINS:
            pkg, plugin, node_name = COMPOSABLE_PLUGINS[role]
            active_managed.append(node_name)
            if use_composable:
                composable_nodes.append(ComposableNode(
                    package=pkg,
                    plugin=plugin,
                    name=node_name,
                    parameters=[compiled[node_name]],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ))
                continue

        if role == 'driver':
            actions.append(Node(
                package='omni_control', executable='chassis_node',
                name='chassis_node', arguments=['--managed'],
                output='screen', parameters=[dict(compiled['chassis_node'])],
            ))
        elif role == 'console':
            actions.append(Node(
                package='omni_system', executable='console_node.py',
                name='system_console_node', output='screen',
                parameters=[compiled['system_console_node']],
            ))
        elif role == 'vision':
            actions.append(Node(
                package='omni_perception', executable='perception_node',
                name='detect_node', arguments=['--role', 'detect', '--managed'],
                output='screen', parameters=[compiled['detect_node']],
            ))
        elif role == 'tracker':
            actions.append(Node(
                package='omni_perception', executable='perception_node',
                name='target_tracker_node', arguments=['--role', 'tracker', '--managed'],
                output='screen', parameters=[compiled['target_tracker_node']],
            ))
        elif role == 'mission':
            actions.append(Node(
                package='omni_control', executable='mission_node',
                name='mission_node', arguments=['--managed'],
                output='screen', parameters=[compiled['mission_node']],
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

    # 若存在托管生命周期节点，拉起生命周期管理器
    ordered_managed = [n for n in MANAGED_LIFECYCLE_ORDER if n in active_managed]
    if ordered_managed:
        lm_params = dict(compiled['lifecycle_manager_node'])
        lm_params['managed_nodes'] = ordered_managed
        actions.append(Node(
            package='omni_system',
            executable='lifecycle_manager.py',
            name='lifecycle_manager_node',
            output='screen',
            parameters=[lm_params],
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='autonomy',
                              description='observe | teleop | calibration | autonomy'),
        DeclareLaunchArgument('use_composable', default_value='false',
                              description='Run C++ lifecycle nodes in one intra-process container'),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('serial_device', default_value=''),
        DeclareLaunchArgument('baudrate', default_value=''),
        DeclareLaunchArgument('departure_zone', default_value='',
                              description='1..4, zone_1..zone_4 or a color alias'),
        DeclareLaunchArgument('safe_zone', default_value=''),
        DeclareLaunchArgument('auto_start', default_value='',
                              description='false waits for a Start command'),
        DeclareLaunchArgument('preview', default_value='false',
                              description='Print the route without starting any nodes'),
        OpaqueFunction(function=_launch_setup),
    ])
