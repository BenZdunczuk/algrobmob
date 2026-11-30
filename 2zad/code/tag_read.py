#!/usr/bin/env python

# run: python3 subscriber_scan.py 5  (where 5 is robot number)
import sys
import numpy as np

import rclpy
from rclpy.node import Node
from decawave_msgs.msg import AnchorArray,Tag
from nav_msgs.msg import Odometry
from lls_localization import LLS_localization
from levenberg_marquadt import LavenbergMarquadtLocalization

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

def callback_pose(msg):
    print(f"Tag_pose: x: {msg.x}, y: {msg.y}, z: {msg.z}, qf: {msg.qf}")

def callback_pioneer_odom(self, msg: Odometry):
    p = msg.pose.pose.position
    yaw = yaw_from_quaternion(msg.pose.pose.orientation)
    print(f"Odom: x: {p.x:.3f}, y: {p.y:.3f}, kąt: {yaw:.3f}")

def callback_status(msg):
    kotwice = []
    for anchor in msg.anchors:
        kotwica = {"frame_id": anchor.header.frame_id,
                    "x": anchor.x,
                    "y": anchor.y,
                    "z": anchor.z,
                    "distance": anchor.distance,
                    "qf": anchor.qf
                  }
        if(kotwica["qf"] > 0.9):
            kotwice.append(kotwica)
    loc = LavenbergMarquadtLocalization('1419')
    pos = loc.get_position(kotwice)
    print(pos)

def main(args=None):
    if len(sys.argv) < 2:
        sys.stderr.write('Usage: sys.argv[0] \n')
        sys.exit(1)
    rclpy.init()
    nr=sys.argv[1]

    node = Node('listener')

    node.create_subscription(Tag, f"/pioneer{nr}/tag_pose", callback_pose, 10)
    node.create_subscription(Odometry, f"/pioneer{nr}/odom", callback_pioneer_odom, 10)
    node.create_subscription(AnchorArray, f"/pioneer{nr}/tag_status", callback_status, 10)

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
