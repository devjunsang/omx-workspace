"""Isolated OMX teleoperation using the installed xacro and controller plugins.

No initial-pose executor, no Leader trigger command. Hardware mode still enables
controllers and can move: launch only after physical identification and consent.
"""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


ROOT = Path(__file__).resolve().parent


def setup(context):
    side = LaunchConfiguration('side').perform(context)
    if side not in ('left', 'right'):
        raise ValueError('side must be left or right')
    mock = LaunchConfiguration('mock').perform(context).lower() == 'true'
    cfg = json.loads((ROOT / 'devices.json').read_text())
    if not mock and not cfg['mapping_confirmed']:
        raise ValueError('Physical L/R mapping has not been confirmed')
    bringup = Path(get_package_share_directory('open_manipulator_bringup'))
    description = Path(get_package_share_directory('open_manipulator_description'))
    actions = []
    for role, model, config in [('leader', 'omx_l', 'omx_l_leader_ai'),
                                ('follower', 'omx_f', 'omx_f_follower_ai')]:
        ns = f'/omx/{side}/{role}'
        port = f"/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_{cfg['pairs'][side][role]}-if00"
        urdf = xacro.process_file(str(description / 'urdf' / model / f'{model}.urdf.xacro'),
                                  mappings={'port_name': port, 'use_mock_hardware': str(mock).lower(),
                                            'use_sim': 'false', 'prefix': ''}).toxml()
        remaps = [('/tf', f'{ns}/tf'), ('/tf_static', f'{ns}/tf_static'),
                  ('/collision_flag', f'/omx/{side}/collision_flag')]
        if role == 'follower':
            remaps += [('arm_controller/joint_trajectory', f'/omx/{side}/leader/joint_trajectory')]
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
                              OpaqueFunction(function=setup)])
