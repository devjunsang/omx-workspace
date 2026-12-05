"""Smoke test for the isolated OMX Mock ROS graph."""
import argparse
from copy import deepcopy
import math
import time

import rclpy
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (BoundingVolume, CollisionObject, Constraints, JointConstraint,
                             MoveItErrorCodes, PlanningScene, PositionConstraint)
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.srv import ApplyPlanningScene, GetPositionFK, GetPositionIK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

JOINTS = tuple(f"joint{i}" for i in range(1, 6))


def await_result(node, future):
    rclpy.spin_until_future_complete(node, future, timeout_sec=12)
    if not future.done():
        raise TimeoutError("ROS request")
    return future.result()


def call(node, interface, name, request):
    client = node.create_client(interface, name)
    assert client.wait_for_service(timeout_sec=8), name
    return await_result(node, client.call_async(request))


def action(node, interface, name, goal):
    client = ActionClient(node, interface, name)
    assert client.wait_for_server(timeout_sec=8), name
    handle = await_result(node, client.send_goal_async(goal))
    assert handle.accepted, name
    result = await_result(node, handle.get_result_async())
    assert result.result.error_code.val == MoveItErrorCodes.SUCCESS, (name, result)
    return result.result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-cancel", action="store_true")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("omx_mock_smoke_probe")
    positions = {}

    def read_state(msg):
        positions.update(zip(msg.name, msg.position))

    subscription = node.create_subscription(JointState, "/joint_states", read_state, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 8
        while "move_group" not in node.get_node_names() or not all(joint in positions for joint in JOINTS):
            assert time.monotonic() < deadline, "No Mock joint states"
            rclpy.spin_once(node, timeout_sec=0.25)
        nodes = node.get_node_names()
        assert "move_group" in nodes and not any("rviz" in name.lower() for name in nodes), nodes
        print("PASS Mock joint states and move_group, no RViz", flush=True)

        goal = MoveGroup.Goal()
        goal.request.group_name = "arm"
        goal.request.num_planning_attempts = 2
        goal.request.allowed_planning_time = 4.0
        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1
        target = {joint: positions[joint] for joint in JOINTS}
        target["joint1"] += 0.1  # MOCK_ONLY
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=joint, position=value, tolerance_above=0.001,
                            tolerance_below=0.001, weight=1.0)
            for joint, value in target.items()
        ])]
        goal.planning_options.plan_only = True
        planned = action(node, MoveGroup, "/move_action", goal)
        assert planned.planned_trajectory.joint_trajectory.points
        assert abs(positions["joint1"] - target["joint1"]) > 0.05
        print("PASS plan-only returned trajectory without commanding motion", flush=True)

        validity = GetStateValidity.Request(group_name="arm")
        validity.robot_state.joint_state.name = list(target)
        validity.robot_state.joint_state.position = list(target.values())
        validity.robot_state.is_diff = True
        assert call(node, GetStateValidity, "/check_state_validity", validity).valid
        print("PASS Planning Scene state validity for the target", flush=True)

        fk = GetPositionFK.Request()
        fk.header.frame_id = "world"
        fk.fk_link_names = ["end_effector_link"]
        fk.robot_state = validity.robot_state
        pose = call(node, GetPositionFK, "/compute_fk", fk)
        assert pose.error_code.val == MoveItErrorCodes.SUCCESS, pose.error_code
        ik = GetPositionIK.Request()
        ik.ik_request.group_name = "arm"
        ik.ik_request.ik_link_name = "end_effector_link"
        ik.ik_request.pose_stamped = pose.pose_stamped[0]
        ik.ik_request.robot_state = validity.robot_state
        ik.ik_request.avoid_collisions = True
        ik.ik_request.timeout.sec = 1
        solution = call(node, GetPositionIK, "/compute_ik", ik)
        assert solution.error_code.val == MoveItErrorCodes.SUCCESS, solution.error_code
        print("PASS FK and collision-aware IK for a reachable TCP pose", flush=True)

        target_pose = pose.pose_stamped[0]
        region = BoundingVolume(
            primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.002])],
            primitive_poses=[target_pose.pose],
        )
        tcp_goal = MoveGroup.Goal()
        tcp_goal.request = deepcopy(goal.request)
        tcp_goal.request.goal_constraints = [Constraints(position_constraints=[
            PositionConstraint(header=target_pose.header, link_name="end_effector_link",
                               constraint_region=region, weight=1.0),
        ])]
        tcp_goal.planning_options.plan_only = True
        assert action(node, MoveGroup, "/move_action", tcp_goal).planned_trajectory.joint_trajectory.points
        print("PASS TCP position plan in the verified world frame", flush=True)

        execution = ExecuteTrajectory.Goal(trajectory=planned.planned_trajectory)
        action(node, ExecuteTrajectory, "/execute_trajectory", execution)
        assert math.isclose(positions["joint1"], target["joint1"], abs_tol=0.015), positions
        print("PASS separate execute and Mock joint feedback", flush=True)
        obstacle = CollisionObject(
            header=target_pose.header, id="omx_mock_collision",
            primitives=[SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.4, 0.4, 0.4])],
            primitive_poses=[Pose(position=target_pose.pose.position)],
            operation=CollisionObject.ADD,
        )
        obstacle.primitive_poses[0].orientation.w = 1.0
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [obstacle]
        assert call(node, ApplyPlanningScene, "/apply_planning_scene",
                    ApplyPlanningScene.Request(scene=scene)).success
        assert not call(node, GetStateValidity, "/check_state_validity", validity).valid
        print("PASS Planning Scene rejects the same target with an obstacle", flush=True)

        if args.check_cancel:
            scene.world.collision_objects = [
                CollisionObject(id=obstacle.id, operation=CollisionObject.REMOVE),
            ]
            assert call(node, ApplyPlanningScene, "/apply_planning_scene",
                        ApplyPlanningScene.Request(scene=scene)).success
            for constraint in goal.request.goal_constraints[0].joint_constraints:
                if constraint.joint_name == "joint1":
                    constraint.position = target["joint1"] - 0.1
            reverse = action(node, MoveGroup, "/move_action", goal).planned_trajectory
            client = ActionClient(node, ExecuteTrajectory, "/execute_trajectory")
            assert client.wait_for_server(timeout_sec=8)
            handle = await_result(node, client.send_goal_async(ExecuteTrajectory.Goal(trajectory=reverse)))
            assert handle.accepted
            rclpy.spin_once(node, timeout_sec=0.05)
            canceled = await_result(node, handle.cancel_goal_async())
            assert canceled.goals_canceling
            result = await_result(node, handle.get_result_async())
            assert result.status == GoalStatus.STATUS_CANCELED, result
            print("PASS execution cancellation returns canceled", flush=True)

    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
