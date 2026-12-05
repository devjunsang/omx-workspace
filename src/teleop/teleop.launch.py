import os
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap
from ament_index_python.packages import get_package_share_directory

P = '/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_%s-if00'
L = P % os.environ.get('OMX_LEADER_SERIAL', '')
F = P % os.environ.get('OMX_FOLLOWER_SERIAL', '')

def generate_launch_description():
    mock = os.environ.get('OMX_MOCK') == '1'
    d = os.path.join(get_package_share_directory('open_manipulator_bringup'), 'launch')
    def inc(f, port, **kw):
        a = {'port_name': '/dev/null' if mock else port, 'use_mock_hardware': str(mock).lower(), **kw}
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(d, f)), launch_arguments=a.items())
    return LaunchDescription([
        # Leader output goes to a raw topic; only safe_relay feeds the follower.
        GroupAction([SetRemap('/leader/joint_trajectory', '/leader/raw_joint_trajectory'),
                     inc('omx_l_leader_ai.launch.py', L, ros2_control_type='omx_l')], scoped=True),
        # Unscoped: its exit handlers read launch configurations later.
        inc('omx_f_follower_ai.launch.py', F, init_position='false', start_rviz='false', ros2_control_type='omx_f'),
    ])
