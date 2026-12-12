"""실제 팔로워 (OMX-F) — ROBOTIS omx_f_follower_ai.launch.py를 그대로 쓰되 명령 토픽만 바꿈.

원본은 arm_controller 입력을 /leader/joint_trajectory에 바로 연결해서 리더를 켜면 팔로워가 즉시 따라간다.
여기서는 /follower/joint_trajectory로 받게 해서 사이에 우리 프로그램이 들어간다:
  - real_view.py: 리더 명령 → 속도 제한 → 팔로워 (녹화 화면에서 속도 조절·따라가기 끄기)
  - policy_run.py: 정책 명령 → 팔로워 (리더를 켜 둔 채로도 충돌 없음)
→ 이 프로그램들이 꺼져 있으면 팔로워는 아무 명령도 받지 않고 제자리 유지.

실행 (~/omx_ws 원본은 수정하지 않음):
  ros2 launch ~/omx_color_sort_ws/src/omx_block_sort/launch/follower.launch.py port_name:=/dev/ttyACM1

telemetry:=true (기본): 모터 부하·전류도 /dynamic_joint_states로 내보냄 (녹화 엑셀용).
  config/omx_f_telemetry.ros2_control.xacro = ROBOTIS omx_f.ros2_control.xacro + 팀 패치
  (omx_team_ws subOmx/src/hardware/follower-present-{load,current}.patch):
    ID11–13(XL430) Present Load, ID14–16(XL330) Present Current·Input Voltage·Temperature 읽기만 추가.
  원본 xacro는 ros2_control_type 인자로 파일을 고르므로, 이 복사본까지의 상대 경로를 넘긴다.
  telemetry:=false 면 원본 그대로.
"""
import os
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import SetRemap
from launch_ros.substitutions import FindPackageShare


TELEMETRY_XACRO = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config',
                               'omx_f_telemetry.ros2_control.xacro')


def _include(context):
    args = {'port_name': LaunchConfiguration('port_name')}
    if LaunchConfiguration('telemetry').perform(context).lower() in ('1', 'true', 'yes'):
        rc_dir = os.path.join(get_package_share_directory('open_manipulator_description'), 'ros2_control')
        target = os.path.realpath(TELEMETRY_XACRO)[:-len('.ros2_control.xacro')]
        args['ros2_control_type'] = os.path.relpath(target, rc_dir)
        print(f'[follower] telemetry 설정: {target}.ros2_control.xacro', flush=True)
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('open_manipulator_bringup'), 'launch', 'omx_f_follower_ai.launch.py'])),
        launch_arguments=args.items())]


def generate_launch_description():
    # 전역 remap이 노드 자체 remap보다 먼저 적용됨 (첫 번째로 맞는 규칙 사용)
    return LaunchDescription([
        DeclareLaunchArgument('port_name', default_value='/dev/ttyACM1'),
        DeclareLaunchArgument('telemetry', default_value='true', description='모터 부하·전류 읽기 (팀 패치 복사본)'),
        # GroupAction으로 감싸면 원본이 나중에(이벤트 핸들러에서) 읽는 init_position 설정이 범위 밖이 되어 종료됨
        #  → 최상위에 둠 (이 launch 파일 전체에 remap 적용)
        SetRemap(src='/arm_controller/joint_trajectory', dst='/follower/joint_trajectory'),
        OpaqueFunction(function=_include),
    ])
