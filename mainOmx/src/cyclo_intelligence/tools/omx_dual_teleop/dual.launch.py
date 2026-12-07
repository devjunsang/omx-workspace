"""Isolated OMX teleoperation using the installed xacro and controller plugins.

No initial-pose executor. After the spawner exits, the Leader trigger is moved
to the official omx_l_leader_ai.launch.py start target (-0.7) on this set's
namespaced trigger_position_controller, by trigger_ramp.py: a linear ramp from the
measured position over trigger_ramp_s seconds (default 6), then 50 messages at the
target. Without it the trigger rests at its closed end and the Follower gripper is
commanded past its closed stop. Hardware mode still enables controllers and can move: launch
only after physical identification and consent.

smooth:=true (default) puts smoother.py (copy of scripts/motion_smoothing/smoother.py)
between the Leader and the Follower: the Follower starts from its measured position,
moves to the Leader pose (gripper included) at smooth_sync_vel, then follows with
velocity/acceleration limits on its own /omx/<side>/smoother/joint_trajectory. The
limits are UNVERIFIED test values chosen low to keep motor current down. Cyclo still
records the raw /omx/<side>/leader/joint_trajectory as action. smooth:=false restores
the direct Leader -> Follower remap (no speed limit).

leader:=false starts the Follower alone for policy inference. Its arm_controller
then listens on its own /omx/<side>/follower/arm_controller/joint_trajectory and
no Leader topic can drive it.
"""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


ROOT = Path(__file__).resolve().parent


def setup(context):
    side = LaunchConfiguration('side').perform(context)
    if side not in ('left', 'right'):
        raise ValueError('side must be left or right')
    mock = LaunchConfiguration('mock').perform(context).lower() == 'true'
    with_leader = LaunchConfiguration('leader').perform(context).lower() == 'true'
    smooth = with_leader and LaunchConfiguration('smooth').perform(context).lower() == 'true'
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
            source = f'/omx/{side}/smoother/joint_trajectory' if smooth else f'/omx/{side}/leader/joint_trajectory'
            remaps += [('arm_controller/joint_trajectory', source)]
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
            # Official Leader trigger start target (-0.7, omx_l_leader_ai.launch.py), namespaced,
            # reached by a slow ramp from the measured position instead of one jump.
            trigger = ExecuteProcess(name='trigger_ramp', output='screen', cmd=[
                'python3', str(ROOT / 'trigger_ramp.py'), '--ns', ns,
                '--duration', LaunchConfiguration('trigger_ramp_s').perform(context)])
            actions.append(RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=[trigger])))
    if smooth:
        actions.append(smoother_process(side, context))
    return actions


SMOOTH_PARAMS = {  # launch argument -> smoother.py parameter; UNVERIFIED test values
    'smooth_sync_vel': ('sync_vel_rad_s', '0.2'),
    'smooth_max_vel': ('max_vel_rad_s', '1.0'),
    'smooth_max_acc': ('max_acc_rad_s2', '3.0'),
    'smooth_gripper_vel': ('gripper_max_vel_rad_s', '1.0'),
    'smooth_gripper_acc': ('gripper_max_acc_rad_s2', '5.0'),
}


def smoother_process(side, context):
    params = []
    for arg, (name, _) in SMOOTH_PARAMS.items():
        value = float(LaunchConfiguration(arg).perform(context))
        if not value > 0:
            raise ValueError(f'{arg} must be > 0')
        params += ['-p', f'{name}:={value}']
    return ExecuteProcess(name='smoother', output='screen', cmd=[
        'python3', str(ROOT / 'smoother.py'), '--ros-args', '-r', f'__ns:=/omx/{side}',
        '-r', f'/leader/raw_joint_trajectory:=/omx/{side}/leader/joint_trajectory',
        '-r', f'/leader/joint_trajectory:=/omx/{side}/smoother/joint_trajectory',
        '-r', f'/joint_states:=/omx/{side}/follower/joint_states', *params])


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('side', default_value='left'),
                              DeclareLaunchArgument('mock', default_value='true'),
                              DeclareLaunchArgument('leader', default_value='true'),
                              DeclareLaunchArgument('trigger_ramp_s', default_value='6.0'),
                              DeclareLaunchArgument('smooth', default_value='true'),
                              *[DeclareLaunchArgument(arg, default_value=default)
                                for arg, (_, default) in SMOOTH_PARAMS.items()],
                              OpaqueFunction(function=setup)])
