#!/bin/bash
# MuJoCo 공중조립 시뮬 (팔로워 2대) + 실제 리더 2대 원격조작.
#   OMX_ARMED=1 sim_mujoco/start_sim.sh     실제 리더 2대 + 시뮬 (실물 모터가 켜지므로 확인 후 OMX_ARMED=1)
#   OMX_MOCK=1 sim_mujoco/start_sim.sh      리더 하드웨어 없이 가짜 리더 (배선/토픽 점검)
#   OMX_SIM_ONLY=1 sim_mujoco/start_sim.sh  리더 없이 시뮬만 (UI 버튼으로 조작)
# 리더 시리얼: 팀 양팔 설정 devices.json 의 pairs.<side>.leader 를 읽음 (mapping_confirmed 일 때만).
#   다른 리더를 쓰려면 sim_mujoco/config.env 에 OMX_LEADER_LEFT/RIGHT_SERIAL (config.example.env 참고)
# 실물 양팔 세트(ROS_DOMAIN_ID 30)와 토픽 이름이 같으므로 시뮬은 다른 도메인(기본 42)에서만 돈다.
# 처음 실행하면 sim_mujoco 안에 빌드합니다 (build/ install/ log/ 는 git 무시).
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEVICES="$HERE/../mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/devices.json"
[ -f "$HERE/config.env" ] && . "$HERE/config.env"
OMX_WS="${OMX_WS:-$HOME/omx_ws}"
if [ "${OMX_DOMAIN:-42}" = 30 ]; then
  echo "ROS_DOMAIN_ID 30 은 실물 양팔 세트용입니다. 시뮬은 다른 OMX_DOMAIN 으로 실행하세요."; exit 1; fi
if [ "$OMX_MOCK" != 1 ] && [ "$OMX_SIM_ONLY" != 1 ] && { [ -z "$OMX_LEADER_LEFT_SERIAL" ] || [ -z "$OMX_LEADER_RIGHT_SERIAL" ]; }; then
  read -r L R < <(/usr/bin/python3 - "$DEVICES" <<'PY' 2>/dev/null
import json, sys
c = json.load(open(sys.argv[1]))
assert c['mapping_confirmed']
print(c['pairs']['left']['leader'], c['pairs']['right']['leader'])
PY
)
  OMX_LEADER_LEFT_SERIAL="${OMX_LEADER_LEFT_SERIAL:-$L}"; OMX_LEADER_RIGHT_SERIAL="${OMX_LEADER_RIGHT_SERIAL:-$R}"
  if [ -z "$OMX_LEADER_LEFT_SERIAL" ] || [ -z "$OMX_LEADER_RIGHT_SERIAL" ]; then
    echo "리더 시리얼을 못 찾았습니다: $DEVICES (mapping_confirmed) 또는 sim_mujoco/config.env 확인"; exit 1; fi
  if [ "$OMX_ARMED" != 1 ]; then
    echo "실제 리더 2대의 ros2_control 을 켭니다 (리더 그리퍼 트리거 모터 위치 제어 포함)."
    echo "리더 주변을 비우고, 실물 양팔 세트(omx.py start)가 꺼져 있는지 확인한 뒤:"
    echo "  OMX_ARMED=1 sim_mujoco/start_sim.sh"
    echo "하드웨어 없이 점검: OMX_MOCK=1 sim_mujoco/start_sim.sh"; exit 2; fi
fi
if [ -z "$OMX_CLEAN" ]; then
  exec env -i HOME="$HOME" USER="$USER" TERM="$TERM" PATH=/usr/bin:/bin LANG=C.UTF-8 PYTHONUTF8=1 \
    DISPLAY="$DISPLAY" XAUTHORITY="$XAUTHORITY" XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" WAYLAND_DISPLAY="$WAYLAND_DISPLAY" \
    OMX_CLEAN=1 OMX_MOCK="$OMX_MOCK" OMX_SIM_ONLY="$OMX_SIM_ONLY" OMX_SIM_TASK="$OMX_SIM_TASK" \
    ROS_DOMAIN_ID="${OMX_DOMAIN:-42}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OMX_WS="$OMX_WS" \
    OMX_LEADER_LEFT_SERIAL="$OMX_LEADER_LEFT_SERIAL" OMX_LEADER_RIGHT_SERIAL="$OMX_LEADER_RIGHT_SERIAL" \
    bash "$HERE/start_sim.sh"
fi
source /opt/ros/jazzy/setup.bash; source "$OMX_WS/install/local_setup.bash" || { echo "$OMX_WS 빌드 먼저 (subOmx/src/setup/build.sh)"; exit 1; }
/usr/bin/python3 -c 'import mujoco, PyQt5' 2>/dev/null || { echo "필요: pip install --user mujoco PyQt5"; exit 1; }
cd "$HERE" || exit 1
if [ ! -f install/omx_assembly_sim/share/omx_assembly_sim/package.xml ]; then
  echo "시뮬 패키지 빌드 중..."
  colcon build --symlink-install --base-paths omx_assembly_sim > build.log 2>&1 || { tail -20 build.log; exit 1; }
fi
source install/local_setup.bash

P='/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_%s-if00'
args=("task:=${OMX_SIM_TASK:-1}")
if [ "$OMX_SIM_ONLY" = 1 ]; then
  args+=(leaders:=false)
elif [ "$OMX_MOCK" = 1 ]; then
  args+=(use_mock_hardware:=true port_left:=/dev/null port_right:=/dev/null)
else
  L=$(printf "$P" "$OMX_LEADER_LEFT_SERIAL"); R=$(printf "$P" "$OMX_LEADER_RIGHT_SERIAL")
  for d in "$L" "$R"; do
    [ -e "$d" ] || { echo "$d 없음: USB/전원 확인"; exit 1; }
    fuser -s "$d" && { echo "$d 사용 중 (teleop 등 다른 프로그램 종료)"; exit 1; }
  done
  args+=(port_left:="$L" port_right:="$R")
fi
echo "시뮬 시작 (ROS_DOMAIN_ID=$ROS_DOMAIN_ID). 팔은 '버튼 조작'으로 시작합니다. 리더로 조작하려면 리더를 안전한 자세로 둔 뒤 [양팔 리더 추종]."
exec ros2 launch omx_assembly_sim sim.launch.py "${args[@]}"
