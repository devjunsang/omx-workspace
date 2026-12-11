"""Publish only simulated feedback and camera images on the isolated report domain."""
import base64
import json
import os
import sys

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState


def main():
    if os.environ.get("ROS_DOMAIN_ID") != "177":
        raise RuntimeError("Isaac report bridge requires ROS domain 177")
    rclpy.init()
    node = rclpy.create_node("omx_isaac_report")
    joints = {side: node.create_publisher(
        JointState, f"/omx/{side}/follower/joint_states", qos_profile_sensor_data
    ) for side in ("left", "right")}
    cameras = {view: node.create_publisher(
        CompressedImage, f"/omx_sim/camera/{view}", qos_profile_sensor_data
    ) for view in ("front", "right", "top")}
    try:
        for line in sys.stdin:
            frame = json.loads(line)
            stamp = node.get_clock().now().to_msg()
            for side, row in frame["joints"].items():
                message = JointState(name=row["names"], position=row["position"], velocity=row["velocity"], effort=row.get("effort", []))
                message.header.stamp = stamp
                joints[side].publish(message)
            for view, image in frame["images"].items():
                message = CompressedImage(format="jpeg", data=base64.b64decode(image))
                message.header.stamp = stamp
                cameras[view].publish(message)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
