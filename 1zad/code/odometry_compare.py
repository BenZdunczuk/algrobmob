#!/usr/bin/env python3

import csv
import sys
from datetime import datetime

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

from odometry_encoder import EncoderOdometry
from odometry_vel import VelocityOdometry, wheel_velocities, yaw_from_quaternion


class OdometryComparison(Node):
    def __init__(self, robot_nr, csv_path):
        super().__init__("odometry_comparison")
        self.vel = VelocityOdometry()
        self.enc = EncoderOdometry(0.0, 0.0, 0.0)
        self.robot = None

        self.create_subscription(JointState, f"/pioneer{robot_nr}/joint_states", self.callback_joints, 10)
        self.create_subscription(Odometry, f"/pioneer{robot_nr}/odom", self.callback_robot, 10)

        self.file = open(csv_path, "w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(["time", "vel_x", "vel_y", "vel_theta",
                              "enc_x", "enc_y", "enc_theta",
                              "robot_x", "robot_y", "robot_theta"])

    def callback_robot(self, msg: Odometry):
        p = msg.pose.pose.position
        self.robot = (p.x, p.y, yaw_from_quaternion(msg.pose.pose.orientation))

    def callback_joints(self, msg: JointState):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        vel = self.vel.get_pos(*wheel_velocities(msg), t)
        x_mm, y_mm, theta = self.enc.get_pos(msg.position[0], msg.position[1])
        enc = (x_mm / 1000.0, y_mm / 1000.0, theta)
        if self.robot is None:
            return

        row = vel + enc + self.robot
        self.writer.writerow([f"{t:.3f}", *(f"{v:.5f}" for v in row)])
        self.file.flush()
        print(f"{t:.2f} | vel: {vel[0]:7.3f} {vel[1]:7.3f} {vel[2]:7.3f} | "
              f"enc: {enc[0]:7.3f} {enc[1]:7.3f} {enc[2]:7.3f} | "
              f"robot: {self.robot[0]:7.3f} {self.robot[1]:7.3f} {self.robot[2]:7.3f}")


def main():
    if len(sys.argv) < 2:
        sys.exit(f"Użycie: python3 {sys.argv[0]} <numer_robota> [plik.csv]")
    csv_path = sys.argv[2] if len(sys.argv) > 2 else f"odometry_{datetime.now():%Y%m%d_%H%M%S}.csv"

    rclpy.init()
    node = OdometryComparison(sys.argv[1], csv_path)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.file.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
