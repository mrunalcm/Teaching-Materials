#!/usr/bin/env python3
"""
Experiment 4 - Part H: drive the Gazebo robot along the waypoints planned in the notebook (A* or any planner).

Needs ROS 2 Humble + Gazebo Fortress and the bridge:
    ign gazebo -r expt4_grid_world.sdf
    ros2 run ros_gz_bridge parameter_bridge /cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist \
                                            /odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry
    python3 expt4_gazebo_follower.py expt4_waypoints.json

The same heading controller as the notebook's unicycle simulation is used:
    w = k_w * wrap(theta_d - theta),   v = v_max * max(0, cos(theta_d - theta))
"""
import json
import math
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

V_MAX, K_W, W_MAX, TOL = 0.4, 2.0, 1.2, 0.25  # m/s, 1/s, rad/s, m


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WaypointFollower(Node):
    def __init__(self, json_path):
        super().__init__("waypoint_follower")
        data = json.load(open(json_path))
        x0, y0, yaw0 = data["start_pose_world"]
        c, s = math.cos(-yaw0), math.sin(-yaw0)
        # DiffDrive odometry is expressed in a frame located at the spawn pose -> convert world waypoints into it
        self.targets = [((wx - x0) * c - (wy - y0) * s, (wx - x0) * s + (wy - y0) * c)
                        for wx, wy in data["waypoints_world"]][1:]
        self.i = 0
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.get_logger().info(f"Loaded {len(self.targets)} waypoints from {json_path}")

    def on_odom(self, msg):
        cmd = Twist()
        if self.i >= len(self.targets):
            self.pub.publish(cmd)
            return
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        th = yaw_from_quat(msg.pose.pose.orientation)
        tx, ty = self.targets[self.i]
        dist = math.hypot(tx - x, ty - y)
        if dist < TOL:
            self.get_logger().info(f"reached waypoint {self.i + 1}/{len(self.targets)}")
            self.i += 1
            if self.i == len(self.targets):
                self.get_logger().info("GOAL REACHED")
            self.pub.publish(cmd)
            return
        e = wrap(math.atan2(ty - y, tx - x) - th)
        cmd.angular.z = max(-W_MAX, min(W_MAX, K_W * e))
        cmd.linear.x = V_MAX * max(0.0, math.cos(e))
        if self.i == len(self.targets) - 1:
            cmd.linear.x = min(cmd.linear.x, dist)
        self.pub.publish(cmd)


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "expt4_waypoints.json"
    rclpy.init()
    node = WaypointFollower(path)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
