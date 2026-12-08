#!/usr/bin/env python3
"""Clamp the Follower gripper command into its measured mechanical range.

The Leader trigger at rest commands a gripper position past the Follower's
closed stop (measured 2026-12-07: left -0.183 rad vs. stop +0.002 rad, right
-0.207 rad vs. stop -0.086 rad). The Follower gripper (ID 16, current-based
position mode, Goal Current 600) then pushes against its own stop and trips its
Electrical Shock shutdown. This relay sits between the command source and the
Follower arm_controller and only changes gripper_joint_1 positions; every other
joint and field passes through unchanged. It publishes nothing on its own: if no
command arrives, nothing is sent and the controller holds its last goal.

The limits come from devices.json "gripper_limits_rad" and are UNVERIFIED
hand measurements with a margin; see the README.
"""
import copy
import math

GRIPPER_JOINT = 'gripper_joint_1'


def validate_limits(minimum, maximum):
    """Return (min, max) as floats or raise ValueError; never guess a default."""
    low, high = float(minimum), float(maximum)
    if not (math.isfinite(low) and math.isfinite(high)) or low >= high:
        raise ValueError(f'invalid gripper limits: min={minimum} max={maximum}')
    return low, high


def side_limits(cfg, side):
    """Limits for one arm from a loaded devices.json, refusing missing values."""
    try:
        row = cfg['gripper_limits_rad'][side]
        return validate_limits(row['min'], row['max'])
    except (KeyError, TypeError) as error:
        raise ValueError(f'devices.json has no gripper_limits_rad.{side}.min/max') from error


def clamp_positions(joint_names, positions, low, high):
    """Clamp only the gripper entry. NaN is passed through for the controller to reject."""
    values = list(positions)
    if GRIPPER_JOINT in joint_names:
        index = list(joint_names).index(GRIPPER_JOINT)
        if index < len(values) and not math.isnan(values[index]):
            values[index] = min(max(values[index], low), high)
    return values


def clamp_trajectory(msg, low, high):
    """Copy of a JointTrajectory with every point's gripper position clamped."""
    out = copy.deepcopy(msg)
    for point in out.points:
        point.positions = clamp_positions(out.joint_names, point.positions, low, high)
    return out


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
    from trajectory_msgs.msg import JointTrajectory

    class GripperGuard(Node):
        def __init__(self):
            super().__init__('gripper_guard')
            for name in ('input_topic', 'output_topic'):
                self.declare_parameter(name, '')
            self.declare_parameter('min_rad', float('nan'))
            self.declare_parameter('max_rad', float('nan'))
            source = self.get_parameter('input_topic').value
            target = self.get_parameter('output_topic').value
            if not source or not target or source == target:
                raise ValueError('input_topic and output_topic must be set and differ')
            self.low, self.high = validate_limits(self.get_parameter('min_rad').value,
                                                  self.get_parameter('max_rad').value)
            # Matches the Leader broadcaster and arm_controller (SystemDefaultsQoS: reliable, volatile).
            qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.VOLATILE)
            self.publisher = self.create_publisher(JointTrajectory, target, qos)
            self.create_subscription(JointTrajectory, source, self.forward, qos)
            self.clamped = 0
            self.get_logger().info(f'{source} -> {target}, {GRIPPER_JOINT} in [{self.low}, {self.high}] rad')

        def forward(self, msg):
            out = clamp_trajectory(msg, self.low, self.high)
            if any(a.positions != b.positions for a, b in zip(msg.points, out.points)):
                self.clamped += 1
                if self.clamped == 1 or self.clamped % 1000 == 0:
                    self.get_logger().info(f'gripper command clamped ({self.clamped} messages so far)')
            self.publisher.publish(out)

    rclpy.init()
    node = GripperGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
