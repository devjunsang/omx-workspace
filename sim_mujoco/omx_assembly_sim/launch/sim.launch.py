"""
MuJoCo 공중조립 시뮬 (팔로워 2대) + UI, 옵션으로 실제 리더 2대까지.

보통은 sim_mujoco/start_sim.sh 로 실행한다.

시뮬 + 리더 2대 (리더를 손으로 움직이면 시뮬 팔로워가 따라옴)::

    ros2 launch omx_assembly_sim sim.launch.py \
        port_left:=/dev/serial/by-id/... port_right:=/dev/serial/by-id/...

리더 없이 시뮬만 (UI 버튼으로 조작)::

    ros2 launch omx_assembly_sim sim.launch.py leaders:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('omx_assembly_sim')
    return LaunchDescription([
        DeclareLaunchArgument('leaders', default_value='true',
                              description='실제 리더 2대도 띄울지'),
        DeclareLaunchArgument('port_left', default_value=''),
        DeclareLaunchArgument('port_right', default_value=''),
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='리더 하드웨어 없이 점검'),
        DeclareLaunchArgument('task', default_value='1',
                              description='조립 부품 종류 (지금은 1: 수직 끼움)'),
        DeclareLaunchArgument('publish_images', default_value='true',
                              description='카메라 영상 ROS 토픽 발행'),
        Node(package='omx_assembly_sim', executable='sim', output='screen',
             parameters=[{'task': LaunchConfiguration('task'),
                          'publish_images': LaunchConfiguration('publish_images')}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'leaders.launch.py')),
            launch_arguments={
                'port_left': LaunchConfiguration('port_left'),
                'port_right': LaunchConfiguration('port_right'),
                'use_mock_hardware': LaunchConfiguration('use_mock_hardware'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('leaders'))),
    ])
