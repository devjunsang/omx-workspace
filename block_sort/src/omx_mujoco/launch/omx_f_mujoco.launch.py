"""OMX-F in MuJoCo with the same controllers as the Gazebo bringup.

ros2 launch omx_mujoco omx_f_mujoco.launch.py [headless:=true]

Controllers: joint_state_broadcaster, arm_controller (JointTrajectoryController,
joint1-5), gripper_controller (GripperActionController, gripper_joint_1).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _setup(context):
    headless = LaunchConfiguration('headless').perform(context)
    xacro_file = os.path.join(
        get_package_share_directory('omx_mujoco'), 'urdf', 'omx_f_mujoco.urdf.xacro')
    robot_desc = xacro.process_file(
        xacro_file, mappings={'headless': headless}).toprettyxml(indent='  ')
    controllers = os.path.join(
        get_package_share_directory('open_manipulator_bringup'),
        'config', 'omx_f', 'hardware_controller_manager.yaml')

    desc = {'robot_description': robot_desc}
    sim_time = {'use_sim_time': True}

    control_node = Node(
        package='mujoco_ros2_control',
        executable='ros2_control_node',
        output='screen',
        parameters=[desc, sim_time, controllers],
    )
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[desc, sim_time],
    )

    def spawner(name):
        return Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=[name, '--controller-manager', '/controller_manager'],
            parameters=[sim_time],
        )

    jsb = spawner('joint_state_broadcaster')
    return [
        control_node,
        rsp,
        jsb,
        RegisterEventHandler(OnProcessExit(
            target_action=jsb,
            on_exit=[spawner('arm_controller'), spawner('gripper_controller')])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = no MuJoCo window'),
        OpaqueFunction(function=_setup),
    ])
