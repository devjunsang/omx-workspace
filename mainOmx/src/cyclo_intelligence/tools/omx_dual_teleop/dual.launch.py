"""Isolated OMX teleoperation using the installed xacro and controller plugins.

No initial-pose executor. After the spawner exits, the Leader trigger is moved
to the official omx_l_leader_ai.launch.py start target (-0.7) on this set's
namespaced trigger_position_controller, by trigger_ramp.py: a linear ramp from the
measured position over trigger_ramp_s seconds (default 6), then 50 messages at the
target. Without it the trigger rests at its closed end and the Follower gripper is
commanded past its closed stop. Hardware mode still enables controllers and can move: launch
only after physical identification and consent.

smooth:=true (default false since 2026-12-07, README) puts smoother.py (copy of scripts/motion_smoothing/smoother.py)
between the Leader and the Follower: the Follower starts from its measured position and
moves to the Leader pose (gripper included) at smooth_sync_vel (slow first connection),
then follows on its own /omx/<side>/smoother/joint_trajectory at smooth_track_ratio
(default 1.0) of the Follower motors' own position profile, which the motors apply on the
direct path too (track_limits.py: 1.199 rad/s, 9.363 rad/s^2 with the official profile),
with smooth_filter_tau (default 0: no added lag). The stale-data and jam stops stay. Cyclo still
records the raw /omx/<side>/leader/joint_trajectory as action. smooth:=false restores
the direct Leader -> Follower remap (no speed limit).
With leader:=false, smooth:=true puts the same smoother between the policy topic
(<ns>/arm_controller/joint_trajectory) and gripper_guard, with resume_on_stale:=true:
a paused policy returns it to WAIT and the next run starts with a slow SYNC again
(omx.py start followers --smooth; values in session.py FOLLOWER_SMOOTH).

With leader:=false smooth:=true, assist:=true puts assist.py in front of the smoother:
policy -> assist -> smoother -> gripper_guard (omx.py start followers --smooth --assist).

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
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
from gripper_guard import side_limits  # noqa: E402
from track_limits import track_limits  # noqa: E402  (staged next to this file)


def setup(context):
    side = LaunchConfiguration('side').perform(context)
    if side not in ('left', 'right'):
        raise ValueError('side must be left or right')
    mock = LaunchConfiguration('mock').perform(context).lower() == 'true'
    with_leader = LaunchConfiguration('leader').perform(context).lower() == 'true'
    smooth = LaunchConfiguration('smooth').perform(context).lower() == 'true'
    assist = LaunchConfiguration('assist').perform(context).lower() == 'true'
    if assist and (with_leader or not smooth):
        raise ValueError('assist:=true needs leader:=false smooth:=true')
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
            # only gripper_joint_1. Teleop: the Leader topic, or the smoother output
            # with smooth:=true. Follower-only: the policy keeps publishing on
            # arm_controller/joint_trajectory.
            low, high = side_limits(cfg, side)
            guarded = f'{ns}/guarded_joint_trajectory'
            if with_leader:
                source = (f'/omx/{side}/smoother/joint_trajectory' if smooth else
                          f'/omx/{side}/leader/joint_trajectory')
            else:
                # Follower-only + smooth:=true: policy -> smoother -> gripper_guard.
                source = (f'/omx/{side}/smoother/joint_trajectory' if smooth else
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
        if role == 'follower':
            follower_urdf = urdf
    if smooth:
        actions.append(smoother_process(side, context, follower_urdf, with_leader, assist))
    if assist:
        actions.append(Node(executable='python3', arguments=['-B', str(ROOT / 'assist.py')],
                            namespace=f'/omx/{side}', name='assist', output='screen',
                            parameters=[{'side': side, 'robot_description': follower_urdf,
                                         'input_topic': f'/omx/{side}/follower/arm_controller/joint_trajectory',
                                         'output_topic': f'/omx/{side}/assist/joint_trajectory'}]))
    return actions


def smoother_process(side, context, follower_urdf, with_leader=True, assist=False):
    sync = float(LaunchConfiguration('smooth_sync_vel').perform(context))
    if not sync > 0:
        raise ValueError('smooth_sync_vel must be > 0')
    velocity, acceleration = track_limits(
        follower_urdf, float(LaunchConfiguration('smooth_track_ratio').perform(context)))
    tau = float(LaunchConfiguration('smooth_filter_tau').perform(context))
    if tau < 0:
        raise ValueError('smooth_filter_tau must be >= 0')
    values = {'sync_vel_rad_s': sync, 'max_vel_rad_s': velocity, 'max_acc_rad_s2': acceleration,
              'gripper_max_vel_rad_s': velocity, 'gripper_max_acc_rad_s2': acceleration,
              'filter_tau_s': tau, 'output_tau_s': tau}
    params = [arg for name, value in values.items() for arg in ('-p', f'{name}:={value:.4f}')]
    # Teleop: the Leader topic. Follower-only: the policy's command topic (Cyclo
    # publishes on <ns>/arm_controller/joint_trajectory; the controller itself
    # listens on guarded_joint_trajectory). The policy pauses between runs, so
    # stale input returns the smoother to WAIT and the next run starts with a
    # slow SYNC from the measured pose.
    source = (f'/omx/{side}/leader/joint_trajectory' if with_leader else
              f'/omx/{side}/assist/joint_trajectory' if assist else
              f'/omx/{side}/follower/arm_controller/joint_trajectory')
    params += ['-p', f'resume_on_stale:={str(not with_leader).lower()}']
    return ExecuteProcess(name='smoother', output='screen', cmd=[
        'python3', str(ROOT / 'smoother.py'), '--ros-args', '-r', f'__ns:=/omx/{side}',
        '-r', f'/leader/raw_joint_trajectory:={source}',
        '-r', f'/leader/joint_trajectory:=/omx/{side}/smoother/joint_trajectory',
        '-r', f'/joint_states:=/omx/{side}/follower/joint_states', *params])


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('side', default_value='left'),
                              DeclareLaunchArgument('mock', default_value='true'),
                              DeclareLaunchArgument('leader', default_value='true'),
                              DeclareLaunchArgument('trigger_ramp_s', default_value='6.0'),
                              DeclareLaunchArgument('smooth', default_value='false'),
                              DeclareLaunchArgument('assist', default_value='false'),
                              DeclareLaunchArgument('smooth_sync_vel', default_value='0.2'),
                              DeclareLaunchArgument('smooth_track_ratio', default_value='1.0'),
                              DeclareLaunchArgument('smooth_filter_tau', default_value='0.0'),
                              OpaqueFunction(function=setup)])
