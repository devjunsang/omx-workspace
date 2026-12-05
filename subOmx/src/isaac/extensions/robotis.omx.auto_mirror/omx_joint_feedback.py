"""Read-only Jazzy reader for the Isaac Sim OMX extension."""

import json
import math
import signal
import time

TOPICS = {"Leader": "/leader/joint_states", "Follower": "/joint_states"}
JOINTS = tuple(f"joint{i}" for i in range(1, 6)) + ("gripper_joint_1",)


def joint_positions(names, positions):
    samples = dict(zip(names, positions))
    if not all(name in samples and math.isfinite(samples[name]) for name in JOINTS):
        return None
    return {name: samples[name] for name in JOINTS}


def ros_relay():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState

    def publish_to_viewer(role, message):
        positions = joint_positions(message.name, message.position)
        if positions is not None:
            print(json.dumps([role, time.monotonic(), positions], allow_nan=False), flush=True)

    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("omx_isaac_joint_state_reader")
    subscriptions = [
        node.create_subscription(
            JointState, topic, lambda message, role=role: publish_to_viewer(role, message),
            qos_profile_sensor_data,
        )
        for role, topic in TOPICS.items()
    ]
    try:
        while not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    ros_relay()
