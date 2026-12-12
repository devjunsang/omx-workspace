#!/usr/bin/env bash
# OMX-F demo motion (MuJoCo or Gazebo, needs arm_controller + gripper_controller running)
arm(){ ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: [$1], time_from_start: {sec: 2}}]}}" | grep -E "status"; }
grip(){ ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand \
  "{command: {position: $1, max_effort: 1.0}}" | grep -E "status"; }
arm "0.8, -0.3, 0.4, 0.6, 0.0"; grip 1.0; grip 0.0
arm "-0.8, 0.2, 0.2, 0.5, 1.2"; grip 0.8
arm "0, 0, 0, 0, 0"; grip 0.0
