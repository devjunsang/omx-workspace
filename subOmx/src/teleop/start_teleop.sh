#!/bin/bash
# Real robots by default; OMX_MOCK=1 runs without hardware.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; DOCS="$(dirname "$HERE")"
[ -f "$DOCS/config.env" ] && . "$DOCS/config.env"
OMX_WS="${OMX_WS:-$HOME/omx_ws}"
if [ "$OMX_MOCK" != 1 ] && { [ -z "$OMX_LEADER_SERIAL" ] || [ -z "$OMX_FOLLOWER_SERIAL" ]; }; then echo "config.env에 시리얼을 먼저 적으세요 (config.example.env 참고)"; exit 1; fi
if [ -z "$OMX_CLEAN" ]; then
  exec env -i HOME="$HOME" USER="$USER" TERM="$TERM" PATH=/usr/bin:/bin LANG=C.UTF-8 PYTHONUTF8=1 \
    OMX_CLEAN=1 OMX_MOCK="$OMX_MOCK" ROS_DOMAIN_ID="${OMX_DOMAIN:-42}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    OMX_WS="$OMX_WS" OMX_LEADER_SERIAL="$OMX_LEADER_SERIAL" OMX_FOLLOWER_SERIAL="$OMX_FOLLOWER_SERIAL" bash "$HERE/start_teleop.sh"
fi
cd "$OMX_WS" || exit 1; source /opt/ros/jazzy/setup.bash; source install/local_setup.bash
if [ "$OMX_MOCK" != 1 ]; then
  for d in /dev/ttyACM*; do fuser -s "$d" && { echo "$d 사용 중"; exit 1; }; done
  out=$(timeout 60 /usr/bin/python3 "$DOCS/tools/ping_omx.py")
  a=$(echo "$out" | grep -A20 "$OMX_LEADER_SERIAL" | grep -m1 '=>'); b=$(echo "$out" | grep -A20 "$OMX_FOLLOWER_SERIAL" | grep -m1 '=>')
  [[ $a == *LEADER* && $b == *FOLLOWER* ]] || { echo "$out"; echo "로봇 확인 실패: 전원/USB 확인"; exit 1; }
fi
setsid ros2 launch "$HERE/teleop.launch.py" > "$HERE/launch.log" 2>&1 < /dev/null &
P=$!
cleanup(){ kill -INT -- -$P 2>/dev/null; for i in {1..50}; do kill -0 -- -$P 2>/dev/null || return; sleep .2; done; kill -TERM -- -$P 2>/dev/null; sleep 1; kill -KILL -- -$P 2>/dev/null; }
trap cleanup EXIT; trap 'exit 130' INT TERM
echo "컨트롤러 시작 중..."
ok=0; for i in {1..20}; do sleep 1.5; timeout 8 ros2 control list_controllers 2>/dev/null | grep -qE 'arm_controller.* active' && timeout 8 ros2 control list_controllers -c /leader/controller_manager 2>/dev/null | grep -qE 'command_broadcaster.* active' && { ok=1; break; }; kill -0 $P || break; done
[ $ok = 1 ] || { echo "시작 실패:"; tail -20 "$HERE/launch.log"; exit 1; }
/usr/bin/python3 "$HERE/safe_relay.py"
