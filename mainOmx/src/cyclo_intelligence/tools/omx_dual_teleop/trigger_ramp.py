"""Move the Leader trigger slowly to the official start position.

The official omx_l_leader_ai.launch.py publishes data: [-0.7] to
trigger_position_controller/commands 50 times at 50 Hz. Sent at once, the
trigger and with it the Follower gripper snap open. This script reads the
trigger's measured position from <ns>/joint_states, then publishes a linear ramp
from there to the same -0.7 rad target over --duration seconds and holds the
target for the official 50 messages.

If no measured position arrives within --wait seconds, nothing is published: the
script never commands a jump from an unknown position.
"""
import argparse
import sys
import time

TARGET_RAD = -0.7      # official Leader trigger start command
JOINT = 'gripper_joint_1'
RATE_HZ = 50.0
HOLD_MESSAGES = 50     # same count as the official command


def ramp(start_rad, target_rad, duration_s, rate_hz=RATE_HZ):
    """Positions from start (exclusive) to target (inclusive), evenly spaced."""
    steps = max(1, round(duration_s * rate_hz))
    return [start_rad + (target_rad - start_rad) * i / steps for i in range(1, steps + 1)]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ns', required=True, help='Leader namespace, e.g. /omx/left/leader')
    parser.add_argument('--duration', type=float, default=3.0, help='ramp time in s')
    parser.add_argument('--wait', type=float, default=5.0, help='max wait for joint_states in s')
    args = parser.parse_args(argv)
    if args.duration <= 0:
        parser.error('--duration must be > 0')

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray

    rclpy.init()
    node = rclpy.create_node('trigger_ramp', namespace=args.ns)
    measured = []

    def on_state(msg):
        if JOINT in msg.name and not measured:
            measured.append(msg.position[msg.name.index(JOINT)])

    node.create_subscription(JointState, 'joint_states', on_state, qos_profile_sensor_data)
    pub = node.create_publisher(Float64MultiArray, 'trigger_position_controller/commands', 10)
    deadline = time.monotonic() + args.wait
    while not measured and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not measured:
        node.get_logger().error(f'No {JOINT} in {args.ns}/joint_states within {args.wait}s: '
                                'trigger start command NOT sent')
        node.destroy_node()
        rclpy.shutdown()
        return 1

    start = measured[0]
    node.get_logger().info(f'Trigger ramp {start:+.3f} -> {TARGET_RAD:+.3f} rad over {args.duration}s')
    period = 1.0 / RATE_HZ
    for value in ramp(start, TARGET_RAD, args.duration) + [TARGET_RAD] * HOLD_MESSAGES:
        pub.publish(Float64MultiArray(data=[value]))
        time.sleep(period)
    node.get_logger().info('Trigger ramp done')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
