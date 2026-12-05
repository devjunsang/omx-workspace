"""TEST ONLY: the official omx_l_leader_ai.launch.py, unchanged, with its
command output moved from /leader/joint_trajectory to
/leader/raw_joint_trajectory so that smoother.py can sit between the Leader
and the Follower. Same remap pattern as subOmx/src/teleop/teleop.launch.py.

The serial port comes from OMX_LEADER_PORT in the container environment,
exactly as with the official launch.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap


def generate_launch_description():
    leader = os.path.join(
        get_package_share_directory('open_manipulator_bringup'),
        'launch', 'omx_l_leader_ai.launch.py')
    return LaunchDescription([
        GroupAction([
            SetRemap('/leader/joint_trajectory', '/leader/raw_joint_trajectory'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(leader)),
        ], scoped=True),
    ])
