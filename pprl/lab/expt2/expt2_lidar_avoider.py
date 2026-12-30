#!/usr/bin/env python3
"""
Experiment 2 - Task 5: lidar-based obstacle avoidance for the four-wheel robot.

The node reads the robot's 2-D lidar scan and publishes velocity commands:
  * if the free space straight ahead is larger than SAFE_DIST, drive forward;
  * otherwise stop and turn on the spot towards the side (left or right) that has more free space.

Gazebo Fortress topics are brought into ROS 2 by ros_gz_bridge:
    ros2 run ros_gz_bridge parameter_bridge \
        /lidar@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan \
        /cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist \
        /imu@sensor_msgs/msg/Imu[ignition.msgs.IMU

Run (in a second terminal, after `source /opt/ros/humble/setup.bash`):
    python3 expt2_lidar_avoider.py
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

SAFE_DIST = 2.0      # m, free distance needed in front of the robot to keep driving
FRONT_HALF_DEG = 25  # deg, half-width of the "front" sector
V_FWD = 0.6          # m/s
W_TURN = 0.6         # rad/s


class LidarAvoider(Node):
    def __init__(self):
        super().__init__("lidar_avoider")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.sub = self.create_subscription(LaserScan, "/lidar", self.on_scan, 10)
        self.turn_dir = 0.0  # remembered turning direction, avoids left/right chattering
        self.get_logger().info("Lidar avoider started: listening on /lidar, publishing /cmd_vel")

    @staticmethod
    def sector_min(scan, a_from, a_to):
        """Smallest valid range (m) between angles a_from..a_to (rad, robot frame, CCW positive)."""
        best = scan.range_max
        for i, r in enumerate(scan.ranges):
            a = scan.angle_min + i * scan.angle_increment
            if a_from <= a <= a_to:
                if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
                    best = min(best, r)
        return best

    def on_scan(self, scan: LaserScan):
        half = math.radians(FRONT_HALF_DEG)
        front = self.sector_min(scan, -half, half)
        left = self.sector_min(scan, half, scan.angle_max)
        right = self.sector_min(scan, scan.angle_min, -half)

        cmd = Twist()
        if front > SAFE_DIST:
            cmd.linear.x = V_FWD
            self.turn_dir = 0.0
        else:
            if self.turn_dir == 0.0:  # choose a side once per obstacle
                self.turn_dir = 1.0 if left >= right else -1.0
            cmd.angular.z = self.turn_dir * W_TURN
        self.pub.publish(cmd)
        self.get_logger().info(
            f"front={front:4.2f} m  left={left:4.2f} m  right={right:4.2f} m  ->  "
            f"v={cmd.linear.x:.2f} m/s, w={cmd.angular.z:+.2f} rad/s",
            throttle_duration_sec=0.5)


def main():
    rclpy.init()
    node = LidarAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())  # stop the robot on exit
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
