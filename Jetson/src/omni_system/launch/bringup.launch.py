"""Rescue_omni 统一启动文件：编译参数、选择运行档案并拉起生命周期管理。"""
import shlex
import signal
import socket
import uuid
from pathlib import Path
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction
from launch.events import Shutdown
from launch.events.process import SignalProcess
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

from omni_system.config_loader import (
    compile_node_params, format_launch_preflight, load_and_validate, resolve_zone, validate_baudrate,
)
from omni_system.profiles import COMPOSABLE_PLUGINS, MANAGED_LIFECYCLE_ORDER, PROFILES, profile_roles


def _watch_manager(context, address, stop_managed):
    # Linux 抽象域套接字随进程释放，每次启动独享，不依赖 ROS 服务或共享文件。
    receiver = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    receiver.bind('\0' + address)
    receiver.setblocking(False)
    loop = context.asyncio_loop
    deadline = loop.time() + 10.0

    def check():
        nonlocal deadline
        if context.is_shutdown:
            receiver.close()
            return
        try:
            while receiver.recv(1):
                deadline = loop.time() + 0.75
        except BlockingIOError:
            pass
        if loop.time() >= deadline:
            receiver.close()
            context.emit_event_sync(stop_managed)
            context.emit_event_sync(Shutdown(reason='Lifecycle manager heartbeat timed out'))
            return
        loop.call_later(0.1, check)

    check()


def _launch_setup(context, *args, **kwargs):
    # 读取并归一化启动参数
    profile = LaunchConfiguration('profile').perform(context).strip()
    compose_text = LaunchConfiguration('use_composable').perform(context).strip().lower()
    use_composable = compose_text in ('1', 'true', 'yes', 'on')
    if not use_composable and compose_text not in ('0', 'false', 'no', 'off'):
        raise RuntimeError('use_composable must be true or false')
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
    override_arg = LaunchConfiguration('override').perform(context).strip()

    if profile not in PROFILES:
        raise RuntimeError(f'Unknown profile: {profile!r}. Expected one of {sorted(PROFILES)}')
    enable_console = LaunchConfiguration('enable_console').perform(context).strip().lower()
    roles = profile_roles(profile, enable_console)

    system_share = Path(get_package_share_directory('omni_system'))
    perception_share = None
    if 'vision' in roles:
        try:
            perception_share = Path(get_package_share_directory('omni_perception'))
        except PackageNotFoundError:
            pass

    cfg_path = Path(config_arg) if config_arg else (system_share / 'config' / 'robot.yaml')
    # 编译节点参数并打印路线预览
    cfg = load_and_validate(cfg_path, system_share / 'config' / 'schema.json',
                            Path(override_arg) if override_arg else None)
    selection = resolve_zone(cfg, departure_zone, safe_zone)
    compiled = compile_node_params(
        cfg,
        workspace_root=system_share,
        vision_share=perception_share,
        selection=selection,
        profile=profile,
    )
    if baudrate_text:
        compiled['chassis_node']['baudrate'] = validate_baudrate(baudrate_text)
    if auto_start not in ('', 'true', 'false'):
        raise RuntimeError('auto_start must be true or false')
    if auto_start:
        compiled['mission_node']['auto_start'] = auto_start == 'true'
    if serial_device:
        compiled['chassis_node']['serial_device'] = serial_device
    if profile == 'calibration':
        route = LogInfo(msg='标定模式仅启动底盘和相机用于标定，不加载分割模型，不运行任务机。')
    elif profile == 'teleop':
        chassis = compiled['chassis_node']
        route = LogInfo(msg=(
            f"遥控模式，串口 {chassis['serial_device']}，波特率 {chassis['baudrate']}，"
            "不启动视觉和任务节点。"))
    else:
        route = LogInfo(msg=format_launch_preflight(compiled, selection))
    if preview:
        return [route]

    xacro_file = system_share / 'urdf' / 'omni_robot.urdf.xacro'
    xacro_cmd = ['xacro ', shlex.quote(str(xacro_file))]
    for key, val in compiled['urdf_args'].items():
        xacro_cmd.extend([' ', f'{key}:={val}'])
    robot_description = ParameterValue(Command(xacro_cmd), value_type=str)

    managed_processes = []
    stop_managed = SignalProcess(
        signal_number=signal.SIGTERM,
        process_matcher=lambda process: any(process is child for child in managed_processes),
    )

    def process_exited(event, context):
        if context.is_shutdown:
            return []
        # 关键进程意外退出，不能等待管理器逐个查询已经消失的服务。
        reason = f'{event.process_name} exited unexpectedly ({event.returncode})'
        return [EmitEvent(event=stop_managed), EmitEvent(event=Shutdown(reason=reason))]

    def manager_exited(event, context):
        if context.is_shutdown:
            return [EmitEvent(event=stop_managed)]
        return process_exited(event, context)

    actions = [route]

    # 按档案组装进程内组件节点或独立进程节点
    composable_nodes = []
    active_managed = []

    def add_managed_process(process_type, *, vision_teardown=False, **kwargs):
        # 终端和 launch 都可能发 SIGINT。保留生命周期服务，等管理器完成逆序清理。
        # 独立视觉进程释放相机和推理资源较慢。含底盘的容器沿用短超时。
        process = process_type(
            prefix='env --block-signal=INT', exec_name=kwargs['name'], on_exit=process_exited,
            sigterm_timeout='2.5' if vision_teardown else '0.8', sigkill_timeout='1.5', **kwargs)
        managed_processes.append(process)
        actions.append(process)

    # 状态发布器没有生命周期服务，也需要避开 ROS 上下文初始化期间的 SIGINT。
    add_managed_process(
        Node, package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    # 只有核心角色加入生命周期管理，调试控制台由 launch 独立托管。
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
            add_managed_process(
                Node,
                package='omni_control', executable='chassis_node',
                name='chassis_node', arguments=['--managed'],
                output='screen', parameters=[dict(compiled['chassis_node'])],
            )
        elif role == 'console':
            actions.append(Node(
                package='omni_system', executable='console_node.py',
                prefix='env --block-signal=INT', exec_name='console_node.py', on_exit=process_exited,
                name='system_console_node', output='screen',
                parameters=[compiled['system_console_node']],
            ))
        elif role == 'vision':
            add_managed_process(
                Node, vision_teardown=True,
                package='omni_perception', executable='perception_node',
                name='detect_node', arguments=['--role', 'detect', '--managed'],
                output='screen', parameters=[compiled['detect_node']],
            )
        elif role == 'tracker':
            add_managed_process(
                Node, vision_teardown=True,
                package='omni_perception', executable='perception_node',
                name='target_tracker_node', arguments=['--role', 'tracker', '--managed'],
                output='screen', parameters=[compiled['target_tracker_node']],
            )
        elif role == 'mission':
            add_managed_process(
                Node,
                package='omni_control', executable='mission_node',
                name='mission_node', arguments=['--managed'],
                output='screen', parameters=[compiled['mission_node']],
            )

    if composable_nodes:
        add_managed_process(
            ComposableNodeContainer,
            vision_teardown='vision' in roles and 'driver' not in roles,
            name='omni_pipeline_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container_mt',
            composable_node_descriptions=composable_nodes,
            output='screen',
        )

    # 若存在托管生命周期节点，拉起生命周期管理器
    ordered_managed = [n for n in MANAGED_LIFECYCLE_ORDER if n in active_managed]
    if ordered_managed:
        lm_params = dict(compiled['lifecycle_manager_node'])
        lm_params['managed_nodes'] = ordered_managed
        address = 'omni-lifecycle-' + uuid.uuid4().hex
        actions.append(OpaqueFunction(function=_watch_manager, args=[address, stop_managed]))
        actions.append(Node(
            package='omni_system',
            executable='lifecycle_manager.py',
            name='lifecycle_manager_node',
            prefix='env --block-signal=INT', exec_name='lifecycle_manager.py',
            additional_env={'OMNI_MANAGER_HEARTBEAT': address},
            on_exit=manager_exited, sigterm_timeout='1.5', sigkill_timeout='1.0',
            output='screen',
            parameters=[lm_params],
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='autonomy',
                              description='observe | teleop | calibration | autonomy'),
        DeclareLaunchArgument('enable_console', default_value='auto',
                              description='auto (teleop only) | true | false'),
        DeclareLaunchArgument('use_composable', default_value='false',
                              description='Run C++ lifecycle nodes in one intra-process container'),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('override', default_value='', description='Local YAML overrides'),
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
