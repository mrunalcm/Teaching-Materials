"""
Experiment 4 - Part H helper: turn an occupancy grid + planned waypoints into
  (1) a Gazebo Fortress world (one box per obstacle cell + a small differential-drive robot), and
  (2) a JSON file with the waypoints for expt4_gazebo_follower.py.

Map convention: grid[row, col] == 1 is free, 0 is an obstacle.
World convention: x = col * cell_size, y = -row * cell_size  (the map is viewed from above, row 0 at the top).
"""
import json
import math

PLUGINS = """
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
"""

SUN_GROUND = """
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material><ambient>0.85 0.85 0.85 1</ambient><diffuse>0.85 0.85 0.85 1</diffuse></material></visual>
      </link>
    </model>
"""


def _mat(r, g, b):
    return f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>"


def _robot(x, y, yaw):
    """Small two-wheel robot (0.5 m long) with DiffDrive. Odometry is published on /odom."""
    return f"""
    <model name="planner_bot" canonical_link="chassis">
      <pose relative_to="world">{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose>
      <link name="chassis">
        <pose relative_to="__model__">0 0 0.1 0 0 0</pose>
        <inertial><mass>2.0</mass><inertia><ixx>0.0167</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.0433</iyy><iyz>0</iyz><izz>0.0567</izz></inertia></inertial>
        <visual name="visual"><geometry><box><size>0.5 0.3 0.1</size></box></geometry>{_mat(0.1, 0.3, 0.9)}</visual>
        <collision name="collision"><geometry><box><size>0.5 0.3 0.1</size></box></geometry></collision>
      </link>
      <link name="left_wheel">
        <pose relative_to="chassis">-0.125 0.175 0 -1.5707 0 0</pose>
        <inertial><mass>0.2</mass><inertia><ixx>0.00054</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.00054</iyy><iyz>0</iyz><izz>0.001</izz></inertia></inertial>
        <visual name="visual"><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry>{_mat(0.1, 0.1, 0.1)}</visual>
        <collision name="collision"><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry></collision>
      </link>
      <link name="right_wheel">
        <pose relative_to="chassis">-0.125 -0.175 0 -1.5707 0 0</pose>
        <inertial><mass>0.2</mass><inertia><ixx>0.00054</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.00054</iyy><iyz>0</iyz><izz>0.001</izz></inertia></inertial>
        <visual name="visual"><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry>{_mat(0.1, 0.1, 0.1)}</visual>
        <collision name="collision"><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry></collision>
      </link>
      <frame name="caster_frame" attached_to="chassis"><pose>0.2 0 -0.05 0 0 0</pose></frame>
      <link name="caster">
        <pose relative_to="caster_frame"/>
        <inertial><mass>0.05</mass><inertia><ixx>0.00005</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.00005</iyy><iyz>0</iyz><izz>0.00005</izz></inertia></inertial>
        <visual name="visual"><geometry><sphere><radius>0.05</radius></sphere></geometry>{_mat(0.3, 0.3, 0.3)}</visual>
        <collision name="collision"><geometry><sphere><radius>0.05</radius></sphere></geometry>
          <surface><friction><ode><mu>0.01</mu><mu2>0.01</mu2></ode></friction></surface></collision>
      </link>
      <joint name="left_wheel_joint" type="revolute">
        <pose relative_to="left_wheel"/><parent>chassis</parent><child>left_wheel</child>
        <axis><xyz expressed_in="__model__">0 1 0</xyz><limit><lower>-1.79769e+308</lower><upper>1.79769e+308</upper></limit></axis>
      </joint>
      <joint name="right_wheel_joint" type="revolute">
        <pose relative_to="right_wheel"/><parent>chassis</parent><child>right_wheel</child>
        <axis><xyz expressed_in="__model__">0 1 0</xyz><limit><lower>-1.79769e+308</lower><upper>1.79769e+308</upper></limit></axis>
      </joint>
      <joint name="caster_joint" type="ball"><parent>chassis</parent><child>caster</child></joint>
      <plugin filename="ignition-gazebo-diff-drive-system" name="ignition::gazebo::systems::DiffDrive">
        <left_joint>left_wheel_joint</left_joint>
        <right_joint>right_wheel_joint</right_joint>
        <wheel_separation>0.35</wheel_separation>
        <wheel_radius>0.1</wheel_radius>
        <odom_publish_frequency>20</odom_publish_frequency>
        <topic>/cmd_vel</topic>
        <odom_topic>/odom</odom_topic>
      </plugin>
    </model>
"""


def cell_to_world(rc, cell_size):
    r, c = rc
    return c * cell_size, -r * cell_size


def export_world(grid, start, waypoints, sdf_path="expt4_grid_world.sdf", json_path="expt4_waypoints.json",
                 cell_size=1.0, wall_height=0.5):
    rows, cols = grid.shape
    links = []
    for r in range(rows):
        for c in range(cols):
            if grid[r, c] == 0:
                x, y = cell_to_world((r, c), cell_size)
                s = cell_size
                links.append(
                    f'      <link name="cell_{r}_{c}"><pose>{x:.3f} {y:.3f} {wall_height / 2:.3f} 0 0 0</pose>'
                    f'<collision name="c"><geometry><box><size>{s} {s} {wall_height}</size></box></geometry></collision>'
                    f'<visual name="v"><geometry><box><size>{s} {s} {wall_height}</size></box></geometry>{_mat(0.2, 0.25, 0.33)}</visual></link>')
    obstacles = '    <model name="obstacles">\n      <static>true</static>\n' + "\n".join(links) + "\n    </model>\n"

    wp_world = [cell_to_world(w, cell_size) for w in waypoints]
    x0, y0 = cell_to_world(start, cell_size)
    yaw0 = math.atan2(wp_world[1][1] - y0, wp_world[1][0] - x0) if len(wp_world) > 1 else 0.0

    gx, gy = wp_world[-1]
    goal_marker = (f'    <model name="goal_marker"><static>true</static><pose>{gx:.3f} {gy:.3f} 0.01 0 0 0</pose>'
                   f'<link name="l"><visual name="v"><geometry><cylinder><radius>0.3</radius><length>0.02</length>'
                   f'</cylinder></geometry>{_mat(0.96, 0.62, 0.04)}</visual></link></model>\n')

    sdf = ('<?xml version="1.0" ?>\n<!-- Generated by expt4_gazebo_export.py: occupancy grid -> Gazebo Fortress world -->\n'
           '<sdf version="1.8">\n  <world name="grid_world">\n'
           '    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>\n'
           + PLUGINS + SUN_GROUND + obstacles + goal_marker + _robot(x0, y0, yaw0) + "  </world>\n</sdf>\n")
    with open(sdf_path, "w") as f:
        f.write(sdf)

    data = {"cell_size": cell_size,
            "start_pose_world": [x0, y0, yaw0],
            "waypoints_world": [list(map(float, p)) for p in wp_world],
            "waypoints_cells": [list(map(int, w)) for w in waypoints],
            "note": "DiffDrive odometry starts at the robot's spawn pose; the follower converts world -> odom frame."}
    with open(json_path, "w") as f:
        json.dump(data, f, indent=2)
    print(f"wrote {sdf_path} ({len(links)} obstacle boxes, robot at x={x0:.1f}, y={y0:.1f}, yaw={math.degrees(yaw0):.0f} deg)")
    print(f"wrote {json_path} ({len(waypoints)} waypoints)")
