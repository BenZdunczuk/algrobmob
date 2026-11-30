# import numpy as np
# from nav_msgs.msg import Odometry

#   ...

# def yaw_from_quaternion(quaternion):
#     """
#     Converts quaternion (w in last place) to yaw angle
#     quaternion = [x, y, z, w]

#     modified from
#     https://gist.github.com/salmagro/2e698ad4fbf9dae40244769c5ab74434
#     """
#     x = quaternion.x
#     y = quaternion.y
#     z = quaternion.z
#     w = quaternion.w

#     siny_cosp = 2 * (w * z + x * y)
#     cosy_cosp = 1 - 2 * (y * y + z * z)
#     yaw = np.arctan2(siny_cosp, cosy_cosp)

#     return yaw

# def callback_odom(msg):
#     pos=msg.pose.pose.position
#     print(f"({pos.x},{pos.y},{yaw_from_quaternion(msg.pose.pose.orientation)})")
  
#  ...

  
# def main(args=None):

#      ...
#      node.create_subscription(Odometry, f"/pioneer{nr}/odom", callback_odom, 10)

