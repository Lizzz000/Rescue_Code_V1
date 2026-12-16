#!/usr/bin/env python3
"""生成 Gazebo Sim 物理车体模型：三轮全向、夹爪、轮地各向异性摩擦。"""
from __future__ import annotations

import math

# ---- 车体与轮系 ----
CHASSIS_RADIUS_M = 0.160
CHASSIS_HEIGHT_M = 0.095
CHASSIS_MASS_KG = 2.40
# 底盘底面与地面留出轮半径高度，避免车壳擦地。
CHASSIS_BOTTOM_Z_M = 0.038
WHEEL_RADIUS_M = 0.038
WHEEL_WIDTH_M = 0.026
WHEEL_RING_RADIUS_M = 0.160
WHEEL_MASS_KG = 0.10
WHEEL_ANGLES_RAD = (0.0, 2.0 * math.pi / 3.0, -2.0 * math.pi / 3.0)
WHEEL_NAMES = ('front', 'left', 'right')

# DART 的 SDF <ode> 摩擦参数：mu 沿 fdir1（轮轴）低，mu2 垂直（切向）高。
# 碰撞圆柱绕 Y 转 90° 后碰撞局部 +Z 对齐轮轴；fdir1 用 0 0 1。
WHEEL_FRICTION_AXIAL = 0.02
WHEEL_FRICTION_TANGENTIAL = 0.90

# ---- 夹爪 ----
# 指中心与总长对应 x=0.164..0.270；下夹板从 x=0.180 开始，在前轮外缘前方 7 mm，
# 后桥在轮顶上方接回 x=0.164，避免夹口与前轮干涉。
JAW_MASS_KG = 0.050
JAW_OPEN_INNER_GAP_M = 0.150
JAW_CLOSED_INNER_GAP_M = 0.050
JAW_TRAVEL_M = 0.5 * (JAW_OPEN_INNER_GAP_M - JAW_CLOSED_INNER_GAP_M)
JAW_CENTER_X_M = 0.217
JAW_LENGTH_M = 0.106
JAW_GRAB_REAR_X_M = 0.180
JAW_GRAB_BOTTOM_Z_M = 0.020
JAW_GRAB_TOP_Z_M = 0.062
# 前轮顶部 z = 2 * r = 0.076，后桥底面留 4 mm 间隙。
JAW_OVER_WHEEL_BOTTOM_Z_M = 2.0 * WHEEL_RADIUS_M + 0.004
JAW_OVER_WHEEL_TOP_Z_M = JAW_OVER_WHEEL_BOTTOM_Z_M + 0.012
JAW_BRIDGE_FRONT_X_M = JAW_GRAB_REAR_X_M + 0.010
JAW_BODY_THICKNESS_Y_M = 0.012
JAW_TIP_BLOCK_Y_M = 0.010
JAW_TIP_LENGTH_X_M = 0.012
JAW_ORIGIN_Z_M = 0.5 * (JAW_GRAB_BOTTOM_Z_M + JAW_OVER_WHEEL_TOP_Z_M)
JAW_FORCE_LIMIT_N = 10.0
JAW_MAX_SPEED_MPS = 0.25
JAW_P_GAIN = 1500.0
JAW_D_GAIN = 60.0
# 指面与物块的各向同性摩擦；DART 接触时与物块摩擦系数取较小值。
JAW_FRICTION = 0.90

CHASSIS_COLOR = '0.07 0.14 0.19'
WHEEL_COLOR = '0.13 0.15 0.17'
# 哑光铝色。青蓝色夹指在仿真中会被识别成蓝块，实车需用空爪图核对。
JAW_COLOR = '0.53 0.53 0.53'


def _num(value: float) -> str:
    return f'{value:.9g}'


def _indent(text: str, spaces: int) -> str:
    prefix = ' ' * spaces
    lines = text.strip().splitlines()
    return '\n'.join(prefix + line if line.strip() else '' for line in lines)


def _chassis_inertia(mass: float, radius: float, height: float) -> tuple[float, float, float]:
    side = mass * (3.0 * radius * radius + height * height) / 12.0
    axial = 0.5 * mass * radius * radius
    return side, side, axial


def _wheel_inertia(mass: float, radius: float, width: float) -> tuple[float, float, float]:
    axial = 0.5 * mass * radius * radius
    side = mass * (3.0 * radius * radius + width * width) / 12.0
    return axial, side, side


def _finger_parts(side: float) -> list[tuple[str, tuple[float, float, float], tuple[float, float, float]]]:
    """返回指体各盒在指 link 坐标系下的 (名称, 中心, 尺寸)；side=+1 左指，-1 右指。"""
    front_x = JAW_CENTER_X_M + JAW_LENGTH_M / 2.0
    back_x = JAW_CENTER_X_M - JAW_LENGTH_M / 2.0
    body_y = side * JAW_BODY_THICKNESS_Y_M / 2.0
    tip_y = -side * JAW_TIP_BLOCK_Y_M / 2.0
    grab_z = (JAW_GRAB_BOTTOM_Z_M + JAW_GRAB_TOP_Z_M) / 2.0
    bridge_z = (JAW_OVER_WHEEL_BOTTOM_Z_M + JAW_OVER_WHEEL_TOP_Z_M) / 2.0
    connector_z = (JAW_GRAB_BOTTOM_Z_M + JAW_OVER_WHEEL_TOP_Z_M) / 2.0
    return [
        ('lower',
         (0.5 * (JAW_GRAB_REAR_X_M + front_x) - JAW_CENTER_X_M, body_y,
          grab_z - JAW_ORIGIN_Z_M),
         (front_x - JAW_GRAB_REAR_X_M, JAW_BODY_THICKNESS_Y_M,
          JAW_GRAB_TOP_Z_M - JAW_GRAB_BOTTOM_Z_M)),
        ('bridge',
         (0.5 * (back_x + JAW_BRIDGE_FRONT_X_M) - JAW_CENTER_X_M, body_y,
          bridge_z - JAW_ORIGIN_Z_M),
         (JAW_BRIDGE_FRONT_X_M - back_x, JAW_BODY_THICKNESS_Y_M,
          JAW_OVER_WHEEL_TOP_Z_M - JAW_OVER_WHEEL_BOTTOM_Z_M)),
        ('connector',
         (0.5 * (JAW_GRAB_REAR_X_M + JAW_BRIDGE_FRONT_X_M) - JAW_CENTER_X_M, body_y,
          connector_z - JAW_ORIGIN_Z_M),
         (JAW_BRIDGE_FRONT_X_M - JAW_GRAB_REAR_X_M, JAW_BODY_THICKNESS_Y_M,
          JAW_OVER_WHEEL_TOP_Z_M - JAW_GRAB_BOTTOM_Z_M)),
        ('tip',
         (front_x - JAW_TIP_LENGTH_X_M / 2.0 - JAW_CENTER_X_M, tip_y,
          grab_z - JAW_ORIGIN_Z_M),
         (JAW_TIP_LENGTH_X_M, JAW_TIP_BLOCK_Y_M,
          JAW_GRAB_TOP_Z_M - JAW_GRAB_BOTTOM_Z_M)),
    ]


def _composite_inertia(
    parts: list[tuple[str, tuple[float, float, float], tuple[float, float, float]]],
    total_mass: float) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    volumes = [size[0] * size[1] * size[2] for _, _, size in parts]
    density = total_mass / sum(volumes)
    masses = [density * volume for volume in volumes]
    com = [0.0, 0.0, 0.0]
    for mass, (_, center, _) in zip(masses, parts):
        for axis in range(3):
            com[axis] += mass * center[axis]
    com = tuple(value / total_mass for value in com)
    inertia = [0.0, 0.0, 0.0]
    for mass, (_, center, size) in zip(masses, parts):
        dx, dy, dz = (center[axis] - com[axis] for axis in range(3))
        sx, sy, sz = size
        inertia[0] += mass * (sy * sy + sz * sz) / 12.0 + mass * (dy * dy + dz * dz)
        inertia[1] += mass * (sx * sx + sz * sz) / 12.0 + mass * (dx * dx + dz * dz)
        inertia[2] += mass * (sx * sx + sy * sy) / 12.0 + mass * (dx * dx + dy * dy)
    return com, tuple(inertia)


def _base_link_xml(camera_sdf: str) -> str:
    center_z = CHASSIS_BOTTOM_Z_M + CHASSIS_HEIGHT_M / 2.0
    ixx, iyy, izz = _chassis_inertia(CHASSIS_MASS_KG, CHASSIS_RADIUS_M, CHASSIS_HEIGHT_M)
    camera_block = ''
    if camera_sdf.strip():
        camera_block = '\n' + _indent(camera_sdf, 2)
    return f"""<link name="base">
  <pose>0 0 0 0 0 0</pose>
  <inertial>
    <pose>0 0 {_num(center_z)} 0 0 0</pose>
    <mass>{_num(CHASSIS_MASS_KG)}</mass>
    <inertia>
      <ixx>{_num(ixx)}</ixx>
      <ixy>0</ixy>
      <ixz>0</ixz>
      <iyy>{_num(iyy)}</iyy>
      <iyz>0</iyz>
      <izz>{_num(izz)}</izz>
    </inertia>
  </inertial>
  <!-- 壳体底面 z=0.038，离地 38 mm；顶部 z=0.133。 -->
  <visual name="chassis_visual">
    <pose>0 0 {_num(center_z)} 0 0 0</pose>
    <geometry>
      <cylinder>
        <radius>{_num(CHASSIS_RADIUS_M)}</radius>
        <length>{_num(CHASSIS_HEIGHT_M)}</length>
      </cylinder>
    </geometry>
    <material>
      <ambient>{CHASSIS_COLOR} 1</ambient>
      <diffuse>{CHASSIS_COLOR} 1</diffuse>
    </material>
  </visual>
  <collision name="chassis_collision">
    <pose>0 0 {_num(center_z)} 0 0 0</pose>
    <geometry>
      <cylinder>
        <radius>{_num(CHASSIS_RADIUS_M)}</radius>
        <length>{_num(CHASSIS_HEIGHT_M)}</length>
      </cylinder>
    </geometry>
  </collision>{camera_block}
</link>"""


def _wheel_link_xml(name: str, angle: float) -> str:
    x = WHEEL_RING_RADIUS_M * math.cos(angle)
    y = WHEEL_RING_RADIUS_M * math.sin(angle)
    ixx, iyy, izz = _wheel_inertia(WHEEL_MASS_KG, WHEEL_RADIUS_M, WHEEL_WIDTH_M)
    return f"""<link name="wheel_{name}_link">
  <pose>{_num(x)} {_num(y)} {_num(WHEEL_RADIUS_M)} 0 0 {_num(angle)}</pose>
  <inertial>
    <pose>0 0 0 0 0 0</pose>
    <mass>{_num(WHEEL_MASS_KG)}</mass>
    <inertia>
      <ixx>{_num(ixx)}</ixx>
      <ixy>0</ixy>
      <ixz>0</ixz>
      <iyy>{_num(iyy)}</iyy>
      <iyz>0</iyz>
      <izz>{_num(izz)}</izz>
    </inertia>
  </inertial>
  <visual name="wheel_{name}_visual">
    <pose>0 0 0 0 1.5707963 0</pose>
    <geometry>
      <cylinder>
        <radius>{_num(WHEEL_RADIUS_M)}</radius>
        <length>{_num(WHEEL_WIDTH_M)}</length>
      </cylinder>
    </geometry>
    <material>
      <ambient>{WHEEL_COLOR} 1</ambient>
      <diffuse>{WHEEL_COLOR} 1</diffuse>
    </material>
  </visual>
  <collision name="wheel_{name}_collision">
    <pose>0 0 0 0 1.5707963 0</pose>
    <geometry>
      <cylinder>
        <radius>{_num(WHEEL_RADIUS_M)}</radius>
        <length>{_num(WHEEL_WIDTH_M)}</length>
      </cylinder>
    </geometry>
    <surface>
      <friction>
        <ode>
          <!-- 圆柱绕 Y 转 90° 后碰撞局部 +Z 即轮轴；mu 沿轮轴低、mu2 切向高。 -->
          <mu>{_num(WHEEL_FRICTION_AXIAL)}</mu>
          <mu2>{_num(WHEEL_FRICTION_TANGENTIAL)}</mu2>
          <fdir1>0 0 1</fdir1>
        </ode>
      </friction>
    </surface>
  </collision>
</link>"""


def _jaw_link_xml(name: str, side: float) -> str:
    parts = _finger_parts(side)
    com, inertia = _composite_inertia(parts, JAW_MASS_KG)
    boxes = []
    for part, center, size in parts:
        boxes.append(f"""<visual name="{name}_{part}_visual">
  <pose>{_num(center[0])} {_num(center[1])} {_num(center[2])} 0 0 0</pose>
  <geometry><box><size>{_num(size[0])} {_num(size[1])} {_num(size[2])}</size></box></geometry>
  <material>
    <ambient>{JAW_COLOR} 1</ambient>
    <diffuse>{JAW_COLOR} 1</diffuse>
  </material>
</visual>
<collision name="{name}_{part}_collision">
  <pose>{_num(center[0])} {_num(center[1])} {_num(center[2])} 0 0 0</pose>
  <geometry><box><size>{_num(size[0])} {_num(size[1])} {_num(size[2])}</size></box></geometry>
  <surface>
    <friction>
      <ode>
        <mu>{_num(JAW_FRICTION)}</mu>
        <mu2>{_num(JAW_FRICTION)}</mu2>
      </ode>
    </friction>
  </surface>
</collision>""")
    boxes_text = _indent('\n'.join(boxes), 2)
    return f"""<link name="{name}">
  <pose>{_num(JAW_CENTER_X_M)} {_num(side * JAW_OPEN_INNER_GAP_M / 2.0)} {_num(JAW_ORIGIN_Z_M)} 0 0 0</pose>
  <inertial>
    <pose>{_num(com[0])} {_num(com[1])} {_num(com[2])} 0 0 0</pose>
    <mass>{_num(JAW_MASS_KG)}</mass>
    <inertia>
      <ixx>{_num(inertia[0])}</ixx>
      <ixy>0</ixy>
      <ixz>0</ixz>
      <iyy>{_num(inertia[1])}</iyy>
      <iyz>0</iyz>
      <izz>{_num(inertia[2])}</izz>
    </inertia>
  </inertial>
{boxes_text}
</link>"""


def _wheel_joint_xml(name: str) -> str:
    return f"""<joint name="wheel_{name}_joint" type="revolute">
  <parent>base</parent>
  <child>wheel_{name}_link</child>
  <axis>
    <xyz>-1 0 0</xyz>
    <limit>
      <lower>-1e16</lower>
      <upper>1e16</upper>
    </limit>
  </axis>
</joint>"""


def _jaw_joint_xml(side_name: str, axis_y: float) -> str:
    return f"""<joint name="jaw_{side_name}_joint" type="prismatic">
  <parent>base</parent>
  <child>jaw_{side_name}</child>
  <axis>
    <xyz>0 {_num(axis_y)} 0</xyz>
    <limit>
      <lower>0</lower>
      <upper>{_num(JAW_TRAVEL_M)}</upper>
      <effort>{_num(JAW_FORCE_LIMIT_N)}</effort>
      <velocity>{_num(JAW_MAX_SPEED_MPS)}</velocity>
    </limit>
  </axis>
</joint>"""


def _wheel_plugin_xml(name: str) -> str:
    return f"""<plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
  <joint_name>wheel_{name}_joint</joint_name>
  <topic>/rescue/wheel/{name}</topic>
</plugin>"""


def _jaw_plugin_xml(side: str) -> str:
    return f"""<plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
  <joint_name>jaw_{side}_joint</joint_name>
  <topic>/rescue/jaw/{side}</topic>
  <initial_position>0</initial_position>
  <p_gain>{_num(JAW_P_GAIN)}</p_gain>
  <i_gain>0</i_gain>
  <d_gain>{_num(JAW_D_GAIN)}</d_gain>
  <i_max>0</i_max>
  <i_min>0</i_min>
  <cmd_max>{_num(JAW_FORCE_LIMIT_N)}</cmd_max>
  <cmd_min>{_num(-JAW_FORCE_LIMIT_N)}</cmd_min>
</plugin>"""


def robot_sdf(start_pose: tuple[float, float, float], camera_sdf: str) -> str:
    """返回完整 <model name="rescue">；camera_sdf 原样嵌入 base link。"""
    x, y, yaw = (float(value) for value in start_pose)
    blocks = [_base_link_xml(camera_sdf)]
    blocks.extend(_wheel_link_xml(name, angle) for name, angle in zip(WHEEL_NAMES, WHEEL_ANGLES_RAD))
    blocks.append(_jaw_link_xml('jaw_left', 1.0))
    blocks.append(_jaw_link_xml('jaw_right', -1.0))
    blocks.extend(_wheel_joint_xml(name) for name in WHEEL_NAMES)
    blocks.append(_jaw_joint_xml('left', -1.0))
    blocks.append(_jaw_joint_xml('right', 1.0))
    blocks.extend(_wheel_plugin_xml(name) for name in WHEEL_NAMES)
    blocks.append(_jaw_plugin_xml('left'))
    blocks.append(_jaw_plugin_xml('right'))
    body = '\n'.join(_indent(block, 2) for block in blocks)
    return f"""<model name="rescue">
  <pose>{_num(x)} {_num(y)} 0 0 0 {_num(yaw)}</pose>
  <static>false</static>
  <self_collide>false</self_collide>
{body}
</model>"""
