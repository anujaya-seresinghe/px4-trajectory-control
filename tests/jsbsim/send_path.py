"""Sends the trajectory JSON on stdin to the mode's ~/trajectory_json topic (runs in the ROS 2 container)."""
import sys
import time

import rclpy
from std_msgs.msg import String

rclpy.init()
node = rclpy.create_node("send_path")
pub = node.create_publisher(String, "/trajectory_mode_fw/trajectory_json", 10)
end = time.time() + 10
while pub.get_subscription_count() == 0:
    if time.time() > end:
        sys.exit("trajectory_mode_fw is not listening")
    time.sleep(0.1)
pub.publish(String(data=sys.stdin.read().strip()))
time.sleep(1.0)
