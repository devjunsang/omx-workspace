"""Use the official OMX MoveIt configuration with execution disabled."""
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    official = PathJoinSubstitution([
        FindPackageShare("open_manipulator_moveit_config"), "launch", "omx_f_moveit.launch.py",
    ])
    return LaunchDescription([
        GroupAction([
            SetParameter(name="allow_trajectory_execution", value=False),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(official),
                launch_arguments={"start_rviz": "false", "use_sim": "false"}.items(),
            ),
        ]),
    ])
