"""Isolated OMX teleoperation using the installed xacro and controller plugins.

No initial-pose executor. Each Leader gets the official trigger rest command
(-0.7 rad, as omx_l_leader_ai.launch.py), so both grippers rest open the same way.
Hardware mode still enables
controllers and can move: launch only after physical identification and consent.

leader:=false starts the Follower alone for policy inference. Its arm_controller
then listens on its own /omx/<side>/follower/arm_controller/joint_trajectory and
no Leader topic can drive it.
"""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


ROOT = Path(__file__).resolve().parent
# Leader trigger rest position from the official omx_l_leader_ai.launch.py:
# released, the trigger returns here and the Follower gripper opens (~+0.7 rad).
LEADER_TRIGGER_REST = -0.7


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
        if role == 'follower' and with_leader:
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
        spawner = Node(package='controller_manager', executable='spawner', namespace=ns,
                       arguments=[*controllers, '-c', f'{ns}/controller_manager',
                                  '--controller-manager-timeout', '30'], output='screen')
        actions.append(spawner)
        if role == 'leader':
            # Same command and rate as the official Leader launch, after its controllers load.
            trigger_rest = ExecuteProcess(
                name=f'trigger_rest_{side}',
                cmd=['ros2', 'topic', 'pub', '-r', '50', '-t', '50', '-p', '50',
                     f'{ns}/trigger_position_controller/commands',
                     'std_msgs/msg/Float64MultiArray', f'data: [{LEADER_TRIGGER_REST}]'],
                output='screen')
            actions.append(RegisterEventHandler(
                OnProcessExit(target_action=spawner, on_exit=[trigger_rest])))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('side', default_value='left'),
                              DeclareLaunchArgument('mock', default_value='true'),
                              DeclareLaunchArgument('leader', default_value='true'),
                              OpaqueFunction(function=setup)])
