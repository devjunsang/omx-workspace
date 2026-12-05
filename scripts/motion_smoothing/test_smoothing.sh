#!/usr/bin/env bash
# TEST ONLY: put smoother.py between the OMX Leader and Follower on the
# running open_manipulator container, without changing any mainOmx file.
#
#   scripts/motion_smoothing/test_smoothing.sh start [name:=value ...]   # e.g. max_vel_rad_s:=1.0
#   scripts/motion_smoothing/test_smoothing.sh stop      # stop smoother + test Leader (Follower holds)
#   scripts/motion_smoothing/test_smoothing.sh status
#   add --yes to skip the confirmation prompt
#
# start: stops the official Leader launch, starts it again through
# leader_raw.launch.py (output -> /leader/raw_joint_trajectory), then starts
# smoother.py (-> /leader/joint_trajectory -> Follower arm_controller).
# Each run writes a CSV (raw / command / follower) to
#   mainOmx/data/open_manipulator/workspace/motion_smoothing/
# Back to the official setup: stop, then scripts/start_mainomx.sh.
#
# Do not record Cyclo datasets or run inference during the test: Cyclo records
# /leader/joint_trajectory, which now carries the smoothed command.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${HERE}/../../mainOmx/scripts/lib.sh"

C=open_manipulator
DST=/tmp/omx_smoothing
ROS_SETUP='source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash'
OFFICIAL_LEADER=omx_l_leader_ai.launch.py
TEST_LEADER=leader_raw.launch.py
SMOOTHER=smoother.py

cmd="${1:-}"; [ $# -gt 0 ] && shift
ASSUME_YES=0
PARAMS=()
for arg in "$@"; do
    case "$arg" in
        --yes) ASSUME_YES=1 ;;
        *:=*) PARAMS+=(-p "$arg") ;;
        *) omx_die "알 수 없는 인자: $arg (--help 참고)" ;;
    esac
done

running() { docker ps --format '{{.Names}}' | grep -qx "$C"; }
proc() { docker exec "$C" pgrep -f "$1" >/dev/null 2>&1; }

stop_proc() {  # <pattern> <name>
    proc "$1" || { omx_log "$2: not running"; return 0; }
    omx_log "$2: stopping"
    docker exec "$C" pkill -INT -f "$1" || true
    for ((i = 0; i < 10; i++)); do proc "$1" || { omx_log "$2: stopped"; return 0; }; sleep 1; done
    docker exec "$C" pkill -TERM -f "$1" || true
    omx_warn "$2: sent SIGTERM after 10 s"
}

wait_log() {  # <log> <pattern> <seconds>
    for ((i = 0; i < $3; i++)); do
        docker exec "$C" grep -q "$2" "$1" 2>/dev/null && return 0
        sleep 1
    done
    return 1
}

do_status() {
    running || { omx_log "$C: not running"; return 0; }
    for p in "$OFFICIAL_LEADER" "$TEST_LEADER" "$SMOOTHER" omx_f_follower_ai.launch.py; do
        proc "$p" && echo "  [ON]  $p" || echo "  [--]  $p"
    done
    docker exec "$C" tail -5 "${DST}/smoother.log" 2>/dev/null || true
}

do_stop() {
    running || omx_die "$C 컨테이너가 실행 중이 아닙니다"
    stop_proc "$SMOOTHER" smoother
    stop_proc "$TEST_LEADER" "test Leader"
    omx_log "Follower는 마지막 명령 자세를 유지합니다. 공식 구성으로 돌아가기: scripts/start_mainomx.sh"
}

do_start() {
    running || omx_die "$C 컨테이너가 실행 중이 아닙니다 (scripts/start_mainomx.sh --no-leader)"
    proc omx_f_follower_ai.launch.py || omx_die "Follower launch가 꺼져 있습니다 (scripts/start_mainomx.sh --no-leader)"
    proc "$SMOOTHER" && omx_die "smoother가 이미 실행 중입니다 (status / stop)"

    cat <<'EOF'

  !! 시험 버전 모션 스무딩을 시작합니다.
     - 공식 Leader launch를 끄고, 출력만 바꾼 시험용 Leader와 smoother를 켭니다
     - smoother가 켜지면 Follower가 Leader 자세로 천천히(0.3 rad/s) 이동한 뒤 따라갑니다
     - 제한값은 실물 검증 전(UNVERIFIED)입니다. Follower 주변을 비우고 전원을 바로 끌 수 있게 준비하세요
     - 시험 중에는 Cyclo 녹화·추론을 하지 마세요

EOF
    if [ "$ASSUME_YES" != 1 ]; then
        [ -t 0 ] || omx_die "확인을 받을 터미널이 없습니다. 터미널에서 직접 실행하거나 --yes를 붙이세요"
        read -r -p "Enter: 시작 / Ctrl+C: 취소 > " _
    fi

    stop_proc "$OFFICIAL_LEADER" "official Leader"
    docker exec "$C" mkdir -p "$DST" /workspace/motion_smoothing
    docker cp -q "${HERE}/${TEST_LEADER}" "${C}:${DST}/${TEST_LEADER}"
    docker cp -q "${HERE}/${SMOOTHER}" "${C}:${DST}/${SMOOTHER}"

    if proc "$TEST_LEADER"; then
        omx_log "test Leader: already running"
    else
        omx_log "test Leader: starting (output -> /leader/raw_joint_trajectory)"
        docker exec "$C" rm -f "${DST}/leader.log"
        docker exec -d "$C" bash -c "${ROS_SETUP}; exec ros2 launch ${DST}/${TEST_LEADER} > ${DST}/leader.log 2>&1"
        wait_log "${DST}/leader.log" "activated joint_trajectory_command_broadcaster" 30 || {
            docker exec "$C" tail -20 "${DST}/leader.log" >&2 || true
            omx_die "test Leader가 준비되지 않았습니다 (위 로그 확인)"
        }
    fi

    csv="/workspace/motion_smoothing/smoothing_$(date -u +%Y%m%dT%H%M%SZ).csv"
    omx_log "smoother: starting (CSV ${csv#/workspace/})"
    docker exec "$C" rm -f "${DST}/smoother.log"
    docker exec -d "$C" bash -c "${ROS_SETUP}; exec python3 -u ${DST}/${SMOOTHER} --ros-args -p csv_path:=${csv} ${PARAMS[*]:-} > ${DST}/smoother.log 2>&1"
    if wait_log "${DST}/smoother.log" "SYNC\|STOPPED\|Traceback" 15; then
        docker exec "$C" cat "${DST}/smoother.log"
    else
        docker exec "$C" cat "${DST}/smoother.log" || true
        omx_warn "smoother가 아직 Leader/Follower 데이터를 받지 못했습니다 (status로 확인)"
    fi
    docker exec "$C" grep -q STOPPED "${DST}/smoother.log" && omx_die "smoother가 시작하지 않았습니다 (위 로그 확인)"
    omx_log "확인: scripts/motion_smoothing/test_smoothing.sh status / 종료: ... stop"
}

case "$cmd" in
    start) do_start ;;
    stop) do_stop ;;
    status) do_status ;;
    -h|--help|"") sed -n '2,19p' "$0" ;;
    *) omx_die "알 수 없는 명령: $cmd (--help 참고)" ;;
esac
