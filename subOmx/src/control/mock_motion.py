"""ROS transport for the isolated OMX-F Mock only."""
import asyncio
import math
import os
from threading import Lock
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListHardwareComponents
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetStateValidity
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5")
DOMAIN = "181"
MAX_STEP_RAD = 0.20
START_DRIFT_RAD = 0.02
STATE_TIMEOUT_S = 0.75


class MotionError(Exception):
    """Request rejected with a known controller state."""


class MotionUncertain(MotionError):
    """Fault needs a fresh Mock session before moving again."""


async def result(future, timeout):
    deadline = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() >= deadline:
            raise TimeoutError("ROS response timed out")
        await asyncio.sleep(0.02)
    return future.result()


class MockMotion:
    def __init__(self, node):
        if os.getenv("OMX_MONITOR_MOCK") != "1" or os.getenv("ROS_DOMAIN_ID") != DOMAIN:
            raise RuntimeError("Mock control requires the isolated launcher on domain 181")
        self.node = node
        self.lock = Lock()
        self.sample = None
        self.plan_action = ActionClient(node, MoveGroup, "/move_action")
        self.follow = ActionClient(node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.hardware = node.create_client(
            ListHardwareComponents, "/controller_manager/list_hardware_components",
        )
        self.validity = node.create_client(GetStateValidity, "/check_state_validity")
        self.subscription = node.create_subscription(
            JointState, "/joint_states", self.receive, qos_profile_sensor_data,
        )

    def receive(self, message):
        if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
            return
        mapping = dict(zip(message.name, message.position))
        positions = [mapping.get(name, math.nan) for name in JOINTS]
        if not all(map(math.isfinite, positions)):
            return
        velocities = dict(zip(message.name, message.velocity)) if len(message.velocity) == len(message.name) else {}
        stable = all(abs(velocities.get(name, math.inf)) <= 0.02 for name in JOINTS)
        with self.lock:
            self.sample = time.monotonic(), positions, stable

    def snapshot(self):
        with self.lock:
            sample = self.sample
        if sample is None or time.monotonic() - sample[0] > STATE_TIMEOUT_S:
            return None, False
        return sample[1], sample[2]

    async def require_mock(self):
        if not self.hardware.service_is_ready():
            raise MotionError("Mock hardware service unavailable")
        nodes = self.node.get_node_names()
        if nodes.count("controller_manager") != 1 or nodes.count("move_group") != 1:
            raise MotionError("Exactly one Mock controller manager and one move_group are required")
        reply = await result(self.hardware.call_async(ListHardwareComponents.Request()), 2)
        expected = [entry for entry in reply.component if entry.name == "OMXFSystem"]
        if len(reply.component) != 1 or len(expected) != 1:
            raise MotionError("Expected one OMX-F Mock component")
        component = expected[0]
        if component.plugin_name != "mock_components/GenericSystem" or component.state.id != 3:
            raise MotionError("The active OMX-F component is not the Mock driver")

    async def plan(self, target, stop):
        await self.require_mock()
        positions, stable = self.snapshot()
        if positions is None or not stable:
            raise MotionError("Fresh stationary joint feedback is required")
        if any(abs(wanted - current) > MAX_STEP_RAD for wanted, current in zip(target, positions)):
            raise MotionError("Mock command exceeds 0.20 rad from the measured position")
        if not self.plan_action.server_is_ready():
            raise MotionError("MoveIt planning server unavailable")
        goal = MoveGroup.Goal()
        goal.request.group_name = "arm"
        goal.request.start_state.is_diff = True
        goal.request.start_state.joint_state.name = list(JOINTS)
        goal.request.start_state.joint_state.position = positions
        goal.request.num_planning_attempts = 2
        goal.request.allowed_planning_time = 4.0
        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=value, tolerance_above=0.001,
                            tolerance_below=0.001, weight=1.0)
            for name, value in zip(JOINTS, target)
        ])]
        goal.planning_options.plan_only = True
        if stop.is_set():
            return None
        handle = await result(self.plan_action.send_goal_async(goal), 3)
        if not handle.accepted:
            raise MotionError("MoveIt rejected the plan request")
        pending = handle.get_result_async()
        deadline = time.monotonic() + 8
        while not pending.done():
            if stop.is_set():
                try:
                    await result(handle.cancel_goal_async(), 3)
                    await result(pending, 3)
                except TimeoutError as error:
                    raise MotionUncertain("MoveIt did not confirm the end of the planning request") from error
                return None
            if time.monotonic() >= deadline:
                handle.cancel_goal_async()
                raise MotionError("MoveIt planning timed out")
            await asyncio.sleep(0.02)
        answer = pending.result().result
        if answer.error_code.val != MoveItErrorCodes.SUCCESS:
            raise MotionError(f"MoveIt planning failed ({answer.error_code.val})")
        return answer.planned_trajectory.joint_trajectory

    async def validate(self, trajectory, stop):
        names = list(trajectory.joint_names)
        if set(names) != set(JOINTS) or len(names) != len(JOINTS) or not trajectory.points:
            raise MotionError("Unexpected planned joint set or empty trajectory")
        positions, stable = self.snapshot()
        if positions is None or not stable:
            raise MotionError("Fresh stationary joint feedback is required")
        current = dict(zip(JOINTS, positions))
        if len(trajectory.points[0].positions) != len(names) or any(
            abs(current[name] - value) > START_DRIFT_RAD
            for name, value in zip(names, trajectory.points[0].positions)
        ):
            raise MotionError("Joint feedback differs from the planned start")
        if not self.validity.service_is_ready():
            raise MotionError("Planning Scene validation is unavailable")
        last_time = -1
        for point in trajectory.points:
            if stop.is_set():
                return False
            stamp = point.time_from_start.sec * 1_000_000_000 + point.time_from_start.nanosec
            if stamp <= last_time or len(point.positions) != len(names) or not all(map(math.isfinite, point.positions)):
                raise MotionError("Invalid MoveIt waypoint")
            last_time = stamp
            request = GetStateValidity.Request(group_name="arm")
            request.robot_state.is_diff = True
            request.robot_state.joint_state.name = names
            request.robot_state.joint_state.position = point.positions
            reply = await result(self.validity.call_async(request), 2)
            if not reply.valid:
                raise MotionError("A planned waypoint is invalid in the current Planning Scene")
        positions, stable = self.snapshot()
        measured = dict(zip(JOINTS, positions)) if positions is not None else {}
        if positions is None or not stable or any(
            abs(measured[name] - value) > START_DRIFT_RAD
            for name, value in zip(names, trajectory.points[0].positions)
        ):
            raise MotionError("The start state changed during Planning Scene validation")
        return True

    async def execute(self, trajectory, stop):
        await self.require_mock()
        if not await self.validate(trajectory, stop) or stop.is_set():
            return "stopped"
        if not self.follow.server_is_ready():
            raise MotionError("Mock controller Action unavailable")
        try:
            handle = await result(self.follow.send_goal_async(
                FollowJointTrajectory.Goal(trajectory=trajectory)
            ), 3)
        except Exception as error:
            raise MotionUncertain("Could not establish whether the controller accepted the goal") from error
        if not handle.accepted:
            raise MotionError("Mock controller rejected the goal")
        pending = handle.get_result_async()
        last = trajectory.points[-1].time_from_start
        deadline = time.monotonic() + last.sec + last.nanosec / 1e9 + 4
        while not pending.done() and not stop.is_set() and time.monotonic() < deadline:
            await asyncio.sleep(0.02)
        if not pending.done():
            try:
                canceled = await result(handle.cancel_goal_async(), 3)
                answer = await result(pending, 3)
            except Exception as error:
                raise MotionUncertain("Controller cancellation could not be confirmed") from error
            if not canceled.goals_canceling or answer.status != GoalStatus.STATUS_CANCELED:
                raise MotionUncertain("Controller did not confirm cancellation")
            end = time.monotonic() + 2
            while time.monotonic() < end:
                if self.snapshot()[1]:
                    return "stopped"
                await asyncio.sleep(0.03)
            raise MotionUncertain("No fresh stationary feedback after cancellation")
        answer = pending.result()
        if answer.status != GoalStatus.STATUS_SUCCEEDED or answer.result.error_code:
            raise MotionUncertain("Controller ended without a confirmed successful motion")
        return "stopped" if stop.is_set() else "completed"
