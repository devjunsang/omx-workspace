#!/usr/bin/env bash
# Start the whole mainOmx stack in order, skipping parts that are already running:
#   1. open_manipulator container
#   2. Follower launch (omx_f_follower_ai) and wait for arm_controller
#   3. Leader launch (omx_l_leader_ai), only after the operator confirms
#      (--smooth: Leader through scripts/motion_smoothing/smoother.py instead)
#   4. Cyclo Intelligence (web UI)
#   5. Optional: cyclo_sync.sh, LeRobot worker
#
#   scripts/start_mainomx.sh             # robot + Cyclo UI
#   scripts/start_mainomx.sh --all       # robot + Cyclo UI + cyclo_sync.sh + LeRobot worker
#   scripts/start_mainomx.sh --setup --all  # run scripts/setup_mainomx.sh first (new PC: build + run)
#   scripts/start_mainomx.sh --sync      # also register repo robot configs in Cyclo
#   scripts/start_mainomx.sh --lerobot   # also start the LeRobot worker (training/inference only)
#   scripts/start_mainomx.sh --no-leader # Follower only (no motion commands)
#   scripts/start_mainomx.sh --smooth    # Leader -> smoother -> Follower (speed/accel limited, slow first sync)
#
# Only calls the existing mainOmx scripts and official launch files; it changes
# no settings. Prerequisite: scripts/setup_mainomx.sh (or --setup) and the ports in mainOmx/.env.
#
# SAFETY: once the Leader starts, the official Follower controller follows
# /leader/joint_trajectory with no speed limit and no Control Manager
# (AGENTS.md section 8). The Leader therefore never starts without confirmation.
# --smooth limits speed/acceleration with UNVERIFIED test values and changes
# what Cyclo records as action (the smoothed command); see
# Docs/devjunsang/MOTION_SMOOTHING_REPORT.html.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${ROOT}/mainOmx/scripts/lib.sh"

SYNC=0
LEROBOT=0
LEADER=1
ASSUME_YES=0
SETUP=0
SMOOTH=0
for arg in "$@"; do
    case "$arg" in
        --all) SYNC=1; LEROBOT=1 ;;
        --setup) SETUP=1 ;;
        --smooth) SMOOTH=1 ;;
        --sync) SYNC=1 ;;
        --lerobot) LEROBOT=1 ;;
        --no-leader) LEADER=0 ;;
        --yes) ASSUME_YES=1 ;;
        -h|--help) sed -n '2,26p' "$0"; exit 0 ;;
        *) omx_die "알 수 없는 옵션: $arg (--help 참고)" ;;
    esac
done

OM_CONTAINER=open_manipulator
CYCLO_CONTAINER=cyclo_intelligence
ROS_SETUP='source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash'

running() { docker ps --format '{{.Names}}' | grep -qx "$1"; }
launch_running() { docker exec "$OM_CONTAINER" pgrep -f "$1" >/dev/null 2>&1; }

# Wait up to $3 seconds for pattern $2 to appear in container log $1.
wait_log() {
    local log="$1" pattern="$2" limit="$3" i
    for ((i = 0; i < limit; i++)); do
        docker exec "$OM_CONTAINER" grep -q "$pattern" "$log" 2>/dev/null && return 0
        sleep 1
    done
    return 1
}

start_launch() {  # <launch file> <log>
    docker exec "$OM_CONTAINER" rm -f "$2"
    docker exec -d "$OM_CONTAINER" bash -c "${ROS_SETUP}; exec ros2 launch open_manipulator_bringup $1 > $2 2>&1"
}

# 0. Setup (optional), settings and devices ------------------------------------
if [ "$SETUP" = 1 ]; then
    omx_log "setup_mainomx.sh: 설치·빌드 먼저 실행"
    if [ "$LEROBOT" = 1 ]; then "${ROOT}/scripts/setup_mainomx.sh"
    else "${ROOT}/scripts/setup_mainomx.sh" --no-lerobot; fi
fi
[ -f "${MAINOMX_DIR}/.env" ] || omx_die "mainOmx/.env가 없습니다 (README의 mainOmx 시작 1단계 참고)"
omx_load_env
[ -n "${OMX_FOLLOWER_PORT:-}" ] && [ -n "${OMX_LEADER_PORT:-}" ] \
    || omx_die "mainOmx/.env에 OMX_FOLLOWER_PORT와 OMX_LEADER_PORT를 적으세요"
[ -e "$OMX_FOLLOWER_PORT" ] || omx_die "Follower 포트가 없습니다: ${OMX_FOLLOWER_PORT} (USB·전원 확인)"
if [ "$LEADER" = 1 ]; then
    [ -e "$OMX_LEADER_PORT" ] || omx_die "Leader 포트가 없습니다: ${OMX_LEADER_PORT} (USB·전원 확인)"
fi

# 1. OpenManipulator container ------------------------------------------------
if running "$OM_CONTAINER"; then
    omx_log "${OM_CONTAINER}: already running"
else
    omx_log "${OM_CONTAINER}: starting"
    # Same compose call as open_manipulator.sh start, without its U2D2 (FTDI)
    # udev step, which needs sudo and does not apply to OpenRB-150 (ttyACM).
    docker compose -f "${OM_DIR}/docker/docker-compose.yml" up -d
fi

# 2. Follower -----------------------------------------------------------------
if launch_running omx_f_follower_ai.launch.py; then
    omx_log "Follower: already running"
else
    omx_log "Follower: starting (torque on, holds current pose)"
    start_launch omx_f_follower_ai.launch.py /tmp/follower.log
    wait_log /tmp/follower.log "activated arm_controller" 30 || {
        docker exec "$OM_CONTAINER" tail -20 /tmp/follower.log >&2 || true
        omx_die "Follower가 준비되지 않았습니다 (위 로그 확인)"
    }
    omx_log "Follower: arm_controller active"
fi

# 3. Leader -------------------------------------------------------------------
if [ "$LEADER" = 0 ]; then
    omx_log "Leader: skipped (--no-leader)"
elif [ "$SMOOTH" = 0 ] && launch_running leader_raw.launch.py; then
    omx_log "Leader: smoothing Leader is running (to switch: scripts/motion_smoothing/test_smoothing.sh stop)"
elif [ "$SMOOTH" = 1 ] && launch_running omx_smoothing/smoother.py; then
    omx_log "Leader: smoothing already running"
elif [ "$SMOOTH" = 1 ] && launch_running omx_l_leader_ai.launch.py; then
    omx_die "공식 Leader가 실행 중입니다. Follower를 받친 뒤 scripts/stop_mainomx.sh로 끄고 다시 --smooth로 실행하세요"
elif [ "$SMOOTH" = 0 ] && launch_running omx_l_leader_ai.launch.py; then
    omx_log "Leader: already running"
elif [ "$SMOOTH" = 1 ]; then
    omx_log "Leader: starting with motion smoothing (Follower moves to the Leader pose at 0.3 rad/s first)"
    if [ "$ASSUME_YES" = 1 ] || [ ! -t 0 ]; then
        [ "$ASSUME_YES" = 1 ] || omx_die "확인을 받을 터미널이 없습니다. 터미널에서 직접 실행하거나 --yes를 붙이세요"
        "${ROOT}/scripts/motion_smoothing/test_smoothing.sh" start --yes </dev/null
    else
        "${ROOT}/scripts/motion_smoothing/test_smoothing.sh" start
    fi
else
    cat <<'EOF'

  !! Leader를 켜면 Follower가 Leader 자세로 바로, 속도 제한 없이 움직입니다.
     - 두 팔을 비슷한 자세로 두세요
     - Follower 주변을 비우고, 전원을 바로 끌 수 있게 준비하세요

EOF
    if [ "$ASSUME_YES" = 1 ]; then
        omx_log "Leader: --yes given, starting without a prompt"
    elif [ -t 0 ]; then
        read -r -p "Enter: Leader 시작 / q+Enter: 건너뛰기 > " answer
        if [ "${answer:-}" = q ]; then LEADER=0; fi
    else
        omx_die "확인을 받을 터미널이 없습니다. 터미널에서 직접 실행하거나 --yes를 붙이세요"
    fi
    if [ "$LEADER" = 1 ]; then
        start_launch omx_l_leader_ai.launch.py /tmp/leader.log
        wait_log /tmp/leader.log "activated joint_trajectory_command_broadcaster" 30 || {
            docker exec "$OM_CONTAINER" tail -20 /tmp/leader.log >&2 || true
            omx_die "Leader가 준비되지 않았습니다 (위 로그 확인). Follower는 켜진 상태입니다."
        }
        omx_log "Leader: active, Follower is following"
    else
        omx_log "Leader: skipped"
    fi
fi

# 4. Cyclo Intelligence -------------------------------------------------------
if running "$CYCLO_CONTAINER"; then
    omx_log "${CYCLO_CONTAINER}: already running"
else
    omx_log "${CYCLO_CONTAINER}: starting"
    "${MAINOMX_DIR}/scripts/cyclo.sh" start </dev/null
fi
for ((i = 0; i < 90; i++)); do
    docker ps --format '{{.Names}} {{.Status}}' | grep -q "^${CYCLO_CONTAINER} .*(healthy)" && break
    sleep 2
done
docker ps --format '{{.Names}} {{.Status}}' | grep -q "^${CYCLO_CONTAINER} .*(healthy)" \
    || omx_warn "${CYCLO_CONTAINER} is not healthy yet; check: mainOmx/scripts/cyclo.sh status"

# 5. Optional -----------------------------------------------------------------
if [ "$SYNC" = 1 ]; then
    omx_log "cyclo_sync.sh: registering repo robot configs"
    "${MAINOMX_DIR}/scripts/cyclo_sync.sh"
fi
if [ "$LEROBOT" = 1 ]; then
    if running lerobot_server; then
        omx_log "lerobot_server: already running"
    else
        omx_log "lerobot_server: starting (builds the image on first use, takes a long time)"
        "${MAINOMX_DIR}/scripts/cyclo.sh" start-lerobot </dev/null
    fi
fi

cat <<EOF

[omx] mainOmx 실행 완료
  Cyclo 웹 UI : http://localhost:${CYCLO_UI_PORT:-7080}
  컨테이너    : $(docker ps --format '{{.Names}}' | grep -E "^(${OM_CONTAINER}|${CYCLO_CONTAINER}|lerobot_server)$" | tr '\n' ' ')
  종료        : scripts/stop_mainomx.sh   (Follower를 먼저 받치세요)
EOF
