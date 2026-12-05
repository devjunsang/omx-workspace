"""Record a plan-only Mock trajectory to a temporary JSON file for USD preview."""
import argparse
import json
import os
from pathlib import Path
import sys
import time

from controller_manager_msgs.srv import ListHardwareComponents
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "moveit"))
from mock_probe import JOINTS, action, call


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if os.getenv("ROS_DOMAIN_ID") != "181" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        parser.error("Expected the separate local Mock session on domain 181")
    rclpy.init()
    node = rclpy.create_node("omx_mock_plan_preview")
    positions = {}
    def read_state(message):
        positions.update(zip(message.name, message.position))
    try:
        mock = call(node, ListHardwareComponents, "/controller_manager/list_hardware_components",
                    ListHardwareComponents.Request())
        if len(mock.component) != 1 or mock.component[0].plugin_name != "mock_components/GenericSystem":
            raise RuntimeError("Expected one Mock hardware component")
        subscription = node.create_subscription(JointState, "/joint_states", read_state, qos_profile_sensor_data)
        deadline = time.monotonic() + 5
        while not all(joint in positions for joint in (*JOINTS, "gripper_joint_1")):
            if time.monotonic() > deadline:
                raise RuntimeError("Waiting for Mock joint state")
            rclpy.spin_once(node, timeout_sec=0.1)
        start = {joint: positions[joint] for joint in JOINTS}
        goal = MoveGroup.Goal()
        goal.request.group_name = "arm"
        goal.request.allowed_planning_time = 4.0
        goal.request.num_planning_attempts = 2
        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1
        goal.request.start_state.is_diff = True
        goal.request.start_state.joint_state.name = list(start)
        goal.request.start_state.joint_state.position = list(start.values())
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=value + (0.14 if name == "joint1" else 0.0),
                            tolerance_above=0.001, tolerance_below=0.001, weight=1.0)
            for name, value in start.items()
        ])]
        goal.planning_options.plan_only = True
        trajectory = action(node, MoveGroup, "/move_action", goal).planned_trajectory.joint_trajectory
        points = [{
            "time_ns": point.time_from_start.sec * 1_000_000_000 + point.time_from_start.nanosec,
            "positions_rad": list(point.positions),
        } for point in trajectory.points]
        if len(points) < 2:
            raise RuntimeError("Planned trajectory has no motion")
        with args.output.open("x", encoding="utf-8") as file:
            json.dump({"joint_names": list(trajectory.joint_names), "points": points,
                       "gripper_rad": positions["gripper_joint_1"]}, file, allow_nan=False)
        print(f"PASS plan-only Mock preview recorded: {len(points)} points")
        node.destroy_subscription(subscription)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
