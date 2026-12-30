"""
Experiment 2 - one launch file that starts everything for Tasks 3-5 (ROS 2 Humble + Gazebo Fortress):
  1. Gazebo with expt2_sensor_world.sdf (running, not paused)
  2. ros_gz_bridge for /lidar, /imu and /cmd_vel
  3. the lidar obstacle-avoidance node

Run from this folder:
    source /opt/ros/humble/setup.bash
    ros2 launch expt2_bringup.launch.py
"""
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    world = os.path.join(HERE, "expt2_sensor_world.sdf")
    avoider = os.path.join(HERE, "expt2_lidar_avoider.py")

    gazebo = ExecuteProcess(cmd=["ign", "gazebo", "-r", world], output="screen")

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/lidar@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan",
            "/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU",
            "/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
        ],
        output="screen",
    )

    avoid = ExecuteProcess(cmd=["python3", avoider], output="screen")

    return LaunchDescription([gazebo, bridge, avoid])
