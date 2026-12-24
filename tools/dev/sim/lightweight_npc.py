#!/usr/bin/env python3
"""Ultra-lightweight RoboMaster opponent SDF generator for multi-car Ignition Gazebo 6 testing.

Replaces heavy ~250k-triangle multi-link/sensor `simulation_robot` NPCs with:
  - Low-CoM smooth cylinder bumper collision (prevents tipping & box-corner snagging)
  - Primitive-only silhouette (< 200 triangles, cast_shadows=false) visible to dual Mid-360s
  - Force-bounded `MecanumDrive2` plugin (same 100-200 N PID wrench as real hero/standard bots;
    publishes world odometry on `/<name>/odometry` and consumes `/<name>/cmd_vel`)
  - 4 tiny zero-collision, zero-visual dummy wheel links to satisfy `MecanumDrive2::Configure`
  - Zero LiDAR/IMU sensors, zero JointStatePublisher, zero LightBarController, zero Shooter
"""

from __future__ import annotations

from pathlib import Path


def npc_cmd_topic(model_name: str) -> str:
    return f"/{model_name}/cmd_vel"


def npc_odom_topic(model_name: str) -> str:
    return f"/{model_name}/odometry"


def build_lightweight_npc_sdf(
    model_name: str,
    color: str = "blue",
    role: str = "standard",
) -> str:
    """Return SDF XML string for a lightweight RoboMaster opponent robot.

    Note: origin of `chassis` sits at the vertical center of the collision cylinder, so spawn at
    `z = floor_z + box_h / 2 + 0.01` (0.17 m on z=0.0 floor for standard/sentry, 0.19 m for hero).
    """
    is_hero = role.lower() == "hero"
    box_w = 0.56 if is_hero else 0.50
    radius = 0.285 if is_hero else 0.255
    box_h = 0.36 if is_hero else 0.32
    mass = 18.0 if is_hero else 13.0
    ixx = iyy = round(mass * (3.0 * radius * radius + box_h * box_h) / 12.0, 4)
    izz = round(0.5 * mass * radius * radius, 4)

    body_w = box_w - 0.04
    body_h = 0.14
    body_z = -0.5 * box_h + 0.05 + 0.5 * body_h
    wheel_off = 0.5 * box_w - 0.06
    wheel_z = -0.5 * box_h + 0.075
    turret_z = -0.5 * box_h + 0.255
    armor_off = 0.5 * box_w - 0.015
    armor_z = body_z

    if color.lower() == "red":
        armor_rgb = "0.95 0.14 0.18"
        chassis_rgb = "0.35 0.14 0.16"
    else:
        armor_rgb = "0.10 0.45 0.98"
        chassis_rgb = "0.14 0.20 0.34"

    dummy_wheels = []
    for jprefix, wx, wy in (
        ("front_left", wheel_off, wheel_off),
        ("front_right", wheel_off, -wheel_off),
        ("rear_left", -wheel_off, wheel_off),
        ("rear_right", -wheel_off, -wheel_off),
    ):
        dummy_wheels.append(f"""
    <joint name="{jprefix}_wheel_joint" type="revolute">
      <pose relative_to="chassis">{wx:.4f} {wy:.4f} {wheel_z:.4f} 0 0 0</pose>
      <parent>chassis</parent>
      <child>{jprefix}_wheel</child>
      <axis>
        <xyz>0 1 0</xyz>
        <limit>
          <lower>-1.79769e+308</lower>
          <upper>1.79769e+308</upper>
          <effort>1.0</effort>
          <velocity>100.0</velocity>
        </limit>
      </axis>
    </joint>
    <link name="{jprefix}_wheel">
      <pose relative_to="{jprefix}_wheel_joint">0 0 0 0 0 0</pose>
      <inertial>
        <mass>0.05</mass>
        <inertia>
          <ixx>0.0002</ixx><iyy>0.0002</iyy><izz>0.0002</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
    </link>""")
    dummy_wheels_xml = "".join(dummy_wheels)

    return f"""<?xml version="1.0"?>
<sdf version="1.8">
  <model name="{model_name}">
    <static>false</static>
    <link name="chassis">
      <inertial>
        <pose>0 0 -0.10 0 0 0</pose>
        <mass>{mass:.2f}</mass>
        <inertia>
          <ixx>{ixx}</ixx><iyy>{iyy}</iyy><izz>{izz}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <collision name="chassis_col">
        <pose>0 0 0.025 0 0 0</pose>
        <geometry>
          <cylinder><radius>{radius:.3f}</radius><length>{box_h - 0.05:.3f}</length></cylinder>
        </geometry>
        <surface>
          <friction>
            <ode><mu>0.04</mu><mu2>0.04</mu2></ode>
          </friction>
        </surface>
      </collision>
      <collision name="wheel_col_fl">
        <pose>{wheel_off:.4f} {wheel_off:.4f} {wheel_z:.4f} 0 0 0</pose>
        <geometry><sphere><radius>0.073</radius></sphere></geometry>
        <surface><friction><ode><mu>0.04</mu><mu2>0.04</mu2></ode></friction></surface>
      </collision>
      <collision name="wheel_col_fr">
        <pose>{wheel_off:.4f} {-wheel_off:.4f} {wheel_z:.4f} 0 0 0</pose>
        <geometry><sphere><radius>0.073</radius></sphere></geometry>
        <surface><friction><ode><mu>0.04</mu><mu2>0.04</mu2></ode></friction></surface>
      </collision>
      <collision name="wheel_col_rl">
        <pose>{-wheel_off:.4f} {wheel_off:.4f} {wheel_z:.4f} 0 0 0</pose>
        <geometry><sphere><radius>0.073</radius></sphere></geometry>
        <surface><friction><ode><mu>0.04</mu><mu2>0.04</mu2></ode></friction></surface>
      </collision>
      <collision name="wheel_col_rr">
        <pose>{-wheel_off:.4f} {-wheel_off:.4f} {wheel_z:.4f} 0 0 0</pose>
        <geometry><sphere><radius>0.073</radius></sphere></geometry>
        <surface><friction><ode><mu>0.04</mu><mu2>0.04</mu2></ode></friction></surface>
      </collision>

      <visual name="chassis_body">
        <cast_shadows>false</cast_shadows>
        <pose>0 0 {body_z:.4f} 0 0 0</pose>
        <geometry><box><size>{body_w:.3f} {body_w:.3f} {body_h:.3f}</size></box></geometry>
        <material>
          <ambient>{chassis_rgb} 1</ambient>
          <diffuse>{chassis_rgb} 1</diffuse>
          <specular>0.15 0.15 0.18 1</specular>
        </material>
      </visual>

      <visual name="wheel_fl">
        <cast_shadows>false</cast_shadows>
        <pose>{wheel_off:.4f} {wheel_off:.4f} {wheel_z:.4f} 1.5708 0 0</pose>
        <geometry><cylinder><radius>0.073</radius><length>0.055</length></cylinder></geometry>
        <material><ambient>0.10 0.10 0.12 1</ambient><diffuse>0.15 0.15 0.18 1</diffuse></material>
      </visual>
      <visual name="wheel_fr">
        <cast_shadows>false</cast_shadows>
        <pose>{wheel_off:.4f} {-wheel_off:.4f} {wheel_z:.4f} 1.5708 0 0</pose>
        <geometry><cylinder><radius>0.073</radius><length>0.055</length></cylinder></geometry>
        <material><ambient>0.10 0.10 0.12 1</ambient><diffuse>0.15 0.15 0.18 1</diffuse></material>
      </visual>
      <visual name="wheel_rl">
        <cast_shadows>false</cast_shadows>
        <pose>{-wheel_off:.4f} {wheel_off:.4f} {wheel_z:.4f} 1.5708 0 0</pose>
        <geometry><cylinder><radius>0.073</radius><length>0.055</length></cylinder></geometry>
        <material><ambient>0.10 0.10 0.12 1</ambient><diffuse>0.15 0.15 0.18 1</diffuse></material>
      </visual>
      <visual name="wheel_rr">
        <cast_shadows>false</cast_shadows>
        <pose>{-wheel_off:.4f} {-wheel_off:.4f} {wheel_z:.4f} 1.5708 0 0</pose>
        <geometry><cylinder><radius>0.073</radius><length>0.055</length></cylinder></geometry>
        <material><ambient>0.10 0.10 0.12 1</ambient><diffuse>0.15 0.15 0.18 1</diffuse></material>
      </visual>

      <visual name="armor_px">
        <cast_shadows>false</cast_shadows>
        <pose>{armor_off:.4f} 0 {armor_z:.4f} 0 0 0</pose>
        <geometry><box><size>0.024 0.160 0.115</size></box></geometry>
        <material>
          <ambient>{armor_rgb} 1</ambient><diffuse>{armor_rgb} 1</diffuse>
          <emissive>{armor_rgb} 1</emissive>
        </material>
      </visual>
      <visual name="armor_nx">
        <cast_shadows>false</cast_shadows>
        <pose>{-armor_off:.4f} 0 {armor_z:.4f} 0 0 0</pose>
        <geometry><box><size>0.024 0.160 0.115</size></box></geometry>
        <material>
          <ambient>{armor_rgb} 1</ambient><diffuse>{armor_rgb} 1</diffuse>
          <emissive>{armor_rgb} 1</emissive>
        </material>
      </visual>
      <visual name="armor_py">
        <cast_shadows>false</cast_shadows>
        <pose>0 {armor_off:.4f} {armor_z:.4f} 0 0 0</pose>
        <geometry><box><size>0.160 0.024 0.115</size></box></geometry>
        <material>
          <ambient>{armor_rgb} 1</ambient><diffuse>{armor_rgb} 1</diffuse>
          <emissive>{armor_rgb} 1</emissive>
        </material>
      </visual>
      <visual name="armor_ny">
        <cast_shadows>false</cast_shadows>
        <pose>0 {-armor_off:.4f} {armor_z:.4f} 0 0 0</pose>
        <geometry><box><size>0.160 0.024 0.115</size></box></geometry>
        <material>
          <ambient>{armor_rgb} 1</ambient><diffuse>{armor_rgb} 1</diffuse>
          <emissive>{armor_rgb} 1</emissive>
        </material>
      </visual>

      <visual name="turret">
        <cast_shadows>false</cast_shadows>
        <pose>0 0 {turret_z:.4f} 0 0 0</pose>
        <geometry><cylinder><radius>0.125</radius><length>0.130</length></cylinder></geometry>
        <material><ambient>0.22 0.24 0.28 1</ambient><diffuse>0.32 0.35 0.40 1</diffuse></material>
      </visual>
      <visual name="barrel">
        <cast_shadows>false</cast_shadows>
        <pose>0.165 0 {turret_z + 0.015:.4f} 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.018</radius><length>0.200</length></cylinder></geometry>
        <material><ambient>0.12 0.12 0.14 1</ambient><diffuse>0.20 0.20 0.22 1</diffuse></material>
      </visual>
    </link>
{dummy_wheels_xml}
    <plugin filename="MecanumDrive2" name="ignition::gazebo::systems::MecanumDrive2">
      <chassis_link>chassis</chassis_link>
      <front_left_joint>front_left_wheel_joint</front_left_joint>
      <front_right_joint>front_right_wheel_joint</front_right_joint>
      <rear_left_joint>rear_left_wheel_joint</rear_left_joint>
      <rear_right_joint>rear_right_wheel_joint</rear_right_joint>
    </plugin>
  </model>
</sdf>
"""


def write_lightweight_npc_sdf(
    out_path: str | Path,
    model_name: str,
    color: str = "blue",
    role: str = "standard",
) -> Path:
    path = Path(out_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(build_lightweight_npc_sdf(model_name, color=color, role=role), encoding="utf-8")
    return path


def npc_spawn_z(floor_z: float = 0.0, role: str = "standard") -> float:
    box_h = 0.36 if role.lower() == "hero" else 0.32
    return floor_z + 0.5 * box_h + 0.01
