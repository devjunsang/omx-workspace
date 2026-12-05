"""
실제 리더(OMX-L) 2대만 구동 — 팔로워는 MuJoCo 시뮬이 대신한다.

이름 규칙은 팀 양팔 구성(mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop)과 같다:
  /omx/<side>/leader/controller_manager
  /omx/<side>/leader/joint_trajectory, /omx/<side>/leader/joint_states
  TF 는 /omx/<side>/leader/tf(_static), frame_prefix omx_<side>_leader_
그쪽과 같이 리더 그리퍼(트리거) 자동 -0.7 명령은 넣지 않는다.

  ros2 launch omx_assembly_sim leaders.launch.py \
      port_left:=/dev/serial/by-id/... port_right:=/dev/serial/by-id/...
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def setup(context):
    mock = LaunchConfiguration('use_mock_hardware').perform(context).lower() == 'true'
    desc = get_package_share_directory('open_manipulator_description')
    cm_config = os.path.join(get_package_share_directory('open_manipulator_bringup'),
                             'config', 'omx_l_leader_ai', 'hardware_controller_manager.yaml')
    actions = []
    for side in ('left', 'right'):
        ns = f'/omx/{side}/leader'
        port = '/dev/null' if mock else LaunchConfiguration(f'port_{side}').perform(context)
        mappings = {'port_name': port, 'use_mock_hardware': str(mock).lower(),
                    'use_sim': 'false', 'prefix': ''}
        urdf = xacro.process_file(os.path.join(desc, 'urdf', 'omx_l', 'omx_l.urdf.xacro'),
                                  mappings=mappings).toxml()
        remaps = [('/tf', f'{ns}/tf'), ('/tf_static', f'{ns}/tf_static')]
        actions += [
            Node(package='controller_manager', executable='ros2_control_node', namespace=ns,
                 parameters=[{'robot_description': urdf}, cm_config], remappings=remaps,
                 output='both'),
            Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns,
                 parameters=[{'robot_description': urdf, 'frame_prefix': f'omx_{side}_leader_'}],
                 remappings=remaps, output='both'),
            Node(package='controller_manager', executable='spawner', namespace=ns,
                 arguments=['joint_state_broadcaster', 'trigger_position_controller',
                            'joint_trajectory_command_broadcaster',
                            '-c', f'{ns}/controller_manager',
                            '--controller-manager-timeout', '30'],
                 output='screen'),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port_left', default_value='',
                              description='왼쪽 리더 포트 (/dev/serial/by-id/...)'),
        DeclareLaunchArgument('port_right', default_value='',
                              description='오른쪽 리더 포트 (/dev/serial/by-id/...)'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='true 면 하드웨어 없이 가짜 리더 (배선/토픽 점검용)'),
        OpaqueFunction(function=setup),
    ])
