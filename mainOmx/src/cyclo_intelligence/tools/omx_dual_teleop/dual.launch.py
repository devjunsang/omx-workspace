"""Isolated OMX teleoperation using the installed xacro and controller plugins.

No initial-pose executor, no Leader trigger command. Hardware mode still enables
controllers and can move: launch only after physical identification and consent.

leader:=false starts the Follower alone for policy inference. Commands are then
taken from its own /omx/<side>/follower/arm_controller/joint_trajectory and no
Leader topic can drive it. In both modes the arm_controller itself listens on
/omx/<side>/follower/guarded_joint_trajectory, fed only by gripper_guard.py.
"""
import json
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
from gripper_guard import side_limits  # noqa: E402


def setup(context):
    side = LaunchConfiguration('side').perform(context)
    if side not in ('left', 'right'):
        raise ValueError('side must be left or right')
    mock = LaunchConfiguration('mock').perform(context).lower() == 'true'
    with_leader = LaunchConfiguration('leader').perform(context).lower() == 'true'
    cfg = json.loads((ROOT / 'devices.json').read_text())
    if not mock and not cfg['mapping_confirmed']:
        raise ValueError('Physical L/R mapping has not been confirmed')
    bringup = Path(get_package_share_directory('open_manipulator_bringup'))
    description = Path(get_package_share_directory('open_manipulator_description'))
    actions = []
    roles = [('leader', 'omx_l', 'omx_l_leader_ai'), ('follower', 'omx_f', 'omx_f_follower_ai')]
    for role, model, config in (roles if with_leader else roles[1:]):
        ns = f'/omx/{side}/{role}'
        port = f"/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_{cfg['pairs'][side][role]}-if00"
        urdf = xacro.process_file(str(description / 'urdf' / model / f'{model}.urdf.xacro'),
                                  mappings={'port_name': port, 'use_mock_hardware': str(mock).lower(),
                                            'use_sim': 'false', 'prefix': ''}).toxml()
        remaps = [('/tf', f'{ns}/tf'), ('/tf_static', f'{ns}/tf_static'),
                  ('/collision_flag', f'/omx/{side}/collision_flag')]
        if role == 'follower':
            # Every Follower command goes through gripper_guard.py, which clamps
            # only gripper_joint_1. Teleop: the Leader topic. Follower-only: the
            # policy keeps publishing on arm_controller/joint_trajectory.
            low, high = side_limits(cfg, side)
            guarded = f'{ns}/guarded_joint_trajectory'
            source = (f'/omx/{side}/leader/joint_trajectory' if with_leader else
                      f'{ns}/arm_controller/joint_trajectory')
            remaps += [('arm_controller/joint_trajectory', guarded)]
            # Staged files are not executable, so run the script through python3.
            actions.append(Node(executable='python3', arguments=['-B', str(ROOT / 'gripper_guard.py')],
                                namespace=ns,
                                name='gripper_guard', output='screen',
                                parameters=[{'input_topic': source, 'output_topic': guarded,
                                             'min_rad': low, 'max_rad': high}]))
        actions += [Node(package='controller_manager', executable='ros2_control_node',
                         namespace=ns, parameters=[{'robot_description': urdf},
                         str(bringup / 'config' / config / 'hardware_controller_manager.yaml')],
                         remappings=remaps, output='screen'),
                    Node(package='robot_state_publisher', executable='robot_state_publisher',
                         namespace=ns, parameters=[{'robot_description': urdf,
                         'frame_prefix': f'omx_{side}_{role}_'}], remappings=remaps[:2], output='screen')]
        controllers = (['joint_state_broadcaster', 'trigger_position_controller',
                        'joint_trajectory_command_broadcaster'] if role == 'leader' else
                       ['joint_state_broadcaster', 'arm_controller'])
        actions.append(Node(package='controller_manager', executable='spawner', namespace=ns,
                            arguments=[*controllers, '-c', f'{ns}/controller_manager',
                                       '--controller-manager-timeout', '30'], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('side', default_value='left'),
                              DeclareLaunchArgument('mock', default_value='true'),
                              DeclareLaunchArgument('leader', default_value='true'),
                              OpaqueFunction(function=setup)])
