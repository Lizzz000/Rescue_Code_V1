"""生成 Gazebo 场地。轻量模式由裁判移动物块，物理模式交给碰撞求解器。"""
import json
import math
import sys
from collections import Counter


def cargo_poses(world):
    # 同色块可互换。按类别编号，夹起、释放时仍使用最初的 20 个模型。
    counts = Counter()
    for block in world.blocks:
        counts[block.class_id] += 1
        yield f'cargo_{block.class_id}_{counts[block.class_id]}', block.x, block.y, 0.03
    for i, kind in enumerate(world.held):
        counts[kind] += 1
        x, y = world.body_to_world(world.held_body_x, (i - (len(world.held) - 1) / 2) * 0.04)
        yield f'cargo_{kind}_{counts[kind]}', x, y, 0.06


def display_cargo():
    """独立进程处理阻塞式 Gazebo 服务，避免与位姿订阅回调争用 Python 解释器。"""
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    node = Node()
    for line in sys.stdin:
        poses = Pose_V()
        for name, x, y, z in json.loads(line):
            pose = poses.pose.add(name=name)
            pose.position.x, pose.position.y, pose.position.z = x, y, z
            pose.orientation.w = 1.0
        ok, response = node.request('/world/rescue_field/set_pose_vector', poses, Pose_V, Boolean, 1500)
        if not ok or not response.data:
            raise RuntimeError('Gazebo set_pose_vector failed for cargo')


def box(name, pos, size, color):
    return f"""<visual name="{name}">
      <pose>{pos} 0 0 0</pose>
      <geometry><box><size>{size}</size></box></geometry>
      <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>
    </visual>"""


def sensors(params):
    x, y, z = (params[f'camera_{axis}_m'] for axis in 'xyz')
    pitch = params['camera_pitch_rad']
    width, height = params['image_width'], params['image_height']
    fov = 2 * math.atan(width / (2 * params['camera_fx_px']))
    return f"""<sensor type="camera" name="front_camera">
      <pose>{x} {y} {z} 0 {pitch} 0</pose>
      <always_on>true</always_on><update_rate>20</update_rate><topic>/rescue/camera</topic>
      <camera><horizontal_fov>{fov}</horizontal_fov>
        <image><width>{width}</width><height>{height}</height><format>R8G8B8</format></image>
        <clip><near>0.025</near><far>6</far></clip>
      </camera>
    </sensor>
    <sensor name="imu" type="imu"><always_on>true</always_on>
      <update_rate>100</update_rate><topic>/rescue/imu</topic>
    </sensor>"""


def write_world(path, world, physical_params=None, wheel_geometry=None):
    colors = {'0': '0.04 0.72 0.24', '1': '0.02 0.24 1', '2': '0.02 0.02 0.03', '3': '1 0.36 0.02'}
    floor = [box('mat', '0 0 -0.015', '3 3 0.03', '0.76 0.79 0.82')]
    for side, color in [(-1, '0.75 0.025 0.035'), (1, '0.012 0.26 0.7')]:
        floor.append(box(f'border_{side}', f'{1.32*side} 0 0.0002',
                         '0.36 0.66 0.0004', '0.32 0.085 0.50'))
        floor.append(box(f'split_{side}', f'{1.32*side} 0 0.0004',
                         '0.30 0.02 0.0004', '0.005 0.005 0.005'))
        for end in (-1, 1):
            tag = f'{side}_{end}'
            floor.append(box(f'start_{tag}', f'{1.35*side} {1.35*end} 0.001',
                             '0.3 0.3 0.002', color))
            floor.append(box(f'half_{tag}', f'{1.32*side} {0.155*end} 0.0004',
                             '0.30 0.29 0.0004', color))
    cargo = []
    for (name, x, y, z), block in zip(cargo_poses(world), world.blocks):
        visual = box('cube', '0 0 0', '0.056 0.056 0.056', colors[block.class_id])
        body = ''
        if physical_params:
            body = """<inertial><mass>0.045</mass>
              <inertia><ixx>0.00002352</ixx><iyy>0.00002352</iyy><izz>0.00002352</izz></inertia>
            </inertial>
            <collision name="body"><geometry><box><size>0.056 0.056 0.056</size></box></geometry>
              <surface><friction><ode><mu>0.38</mu><mu2>0.38</mu2></ode></friction></surface>
            </collision>"""
        cargo.append(f"""<model name="{name}"><static>{int(not physical_params)}</static>
            <pose>{x} {y} {z} 0 0 0</pose><link name="block">{visual}{body}</link></model>""")

    plugins = ''
    if physical_params:
        from gazebo_robot import robot_sdf
        plugins = """<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
          <render_engine>ogre2</render_engine></plugin>
          <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>"""
        floor.append("""<collision name="ground"><geometry><plane>
          <normal>0 0 1</normal><size>3 3</size></plane></geometry></collision>""")
        robot = robot_sdf(
            (world.true_x, world.true_y, world.true_yaw), sensors(physical_params), wheel_geometry
        )
    else:
        robot = kinematic_robot(world)

    path.write_text(f"""<sdf version="1.9">
  <world name="rescue_field">
    <scene><grid>false</grid><background>0.12 0.18 0.22 1</background></scene>
    <gui>
      <plugin filename="MinimalScene" name="Rescue">
        <gz-gui>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <background_color>0.12 0.18 0.22</background_color>
        <camera_pose>0 -0.03 2.85 0 1.56 1.570796</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager">
        <gz-gui><property type="string" key="state">floating</property>
          <property type="bool" key="showTitleBar">false</property>
          <property type="double" key="height">1</property>
          <property type="double" key="width">1</property></gz-gui>
      </plugin>
      <plugin filename="InteractiveViewControl" name="View Control">
        <gz-gui><property type="string" key="state">floating</property>
          <property type="bool" key="showTitleBar">false</property>
          <property type="double" key="height">1</property>
          <property type="double" key="width">1</property></gz-gui>
      </plugin>
    </gui>
    <physics name="realtime" type="ignored">
      <max_step_size>0.002</max_step_size><real_time_factor>1</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <light name="sun" type="directional">
      <direction>0.2 0.2 -1</direction><diffuse>0.8 0.8 0.8 1</diffuse>
    </light>
    <model name="arena"><static>true</static><link name="floor">{''.join(floor)}</link></model>
    {''.join(cargo)}
    {plugins}
    {robot}
  </world>
</sdf>
""", encoding='utf-8')


def kinematic_robot(world):
    return f"""<model name="rescue">
      <pose>{world.true_x} {world.true_y} 0 0 0 {world.true_yaw}</pose>
      <link name="base">
        <gravity>false</gravity>
        <visual name="chassis">
          <pose>0 0 0.08 0 0 0</pose>
          <geometry><cylinder><radius>0.16</radius><length>0.08</length></cylinder></geometry>
          <material><ambient>0.07 0.14 0.19 1</ambient><diffuse>0.07 0.14 0.19 1</diffuse></material>
        </visual>
        {box('heading', '0.08 0 0.125', '0.15 0.03 0.01', '1 0.83 0.1')}
        {box('left', '0.16 0.055 0.048', '0.14 0.016 0.05', '0.15 0.32 0.39')}
        {box('right', '0.16 -0.055 0.048', '0.14 0.016 0.05', '0.15 0.32 0.39')}
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
        <topic>/model/rescue/cmd_vel</topic>
      </plugin>
    </model>"""


if __name__ == '__main__':
    display_cargo()
