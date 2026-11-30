#!/usr/bin/env python3
import sys
import math
import rclpy
import numpy as np
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

def yaw_from_quaternion(quaternion):
    """
    Converts quaternion (w in last place) to yaw angle
    quaternion = [x, y, z, w]

    modified from
    https://gist.github.com/salmagro/2e698ad4fbf9dae40244769c5ab74434
    """
    x = quaternion.x
    y = quaternion.y
    z = quaternion.z
    w = quaternion.w

    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = np.arctan2(siny_cosp, cosy_cosp)

    return yaw

VEL_TO_MS = 0.001       # [m -> mm]
WHEEL_DISTANCE = 0.330  # [m]


def wheel_velocities(msg):
    try:
        return (msg.velocity[msg.name.index('left_wheel_joint')],
                msg.velocity[msg.name.index('right_wheel_joint')])
    except ValueError:
        return msg.velocity[0], msg.velocity[1]


class VelocityOdometry:
    def __init__(self, x0=0.0, y0=0.0, theta0=0.0):
        self.x = x0
        self.y = y0
        self.theta = theta0
        self.last_time = None

    def get_pos(self, vel_l, vel_r, t):
        if self.last_time is not None and t > self.last_time:
            dt = t - self.last_time
            v_l = vel_l * VEL_TO_MS
            v_r = vel_r * VEL_TO_MS
            lin_vel = (v_r + v_l) / 2.0
            ang_vel = (v_r - v_l) / WHEEL_DISTANCE

            self.x += lin_vel * math.cos(self.theta) * dt
            self.y += lin_vel * math.sin(self.theta) * dt
            self.theta = math.atan2(math.sin(self.theta + ang_vel * dt),
                                    math.cos(self.theta + ang_vel * dt))
        self.last_time = t
        return self.x, self.y, self.theta


class OdometryVelocityNode(Node):
    def __init__(self, robot_nr):
        super().__init__('wheel_odometry')
        self.odom = VelocityOdometry()
        self.create_subscription(JointState, f"/pioneer{robot_nr}/joint_states", self.callback_joints, 10)
        self.create_subscription(Odometry, f"/pioneer{robot_nr}/odom", self.callback_pioneer_odom, 10)

    def callback_joints(self, msg: JointState):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        x, y, theta = self.odom.get_pos(*wheel_velocities(msg), t)
        print(f"Pozycja x: {x:.3f}, y: {y:.3f}, kąt: {theta:.3f}")

    def callback_pioneer_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        print(f"Odom: x: {p.x:.3f}, y: {p.y:.3f}, kąt: {yaw:.3f}")


def main(args=None):
    if len(sys.argv) < 2:
        sys.stderr.write(f'Użycie: python3 {sys.argv[0]} <numer_robota>\n')
        sys.exit(1)

    rclpy.init(args=args)
    node = OdometryVelocityNode(sys.argv[1])

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
