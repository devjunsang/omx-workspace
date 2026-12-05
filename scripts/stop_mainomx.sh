#!/usr/bin/env bash
# Stop the mainOmx robot launches and, with --all, the containers.
#
#   scripts/stop_mainomx.sh         # stop the Leader (smoothing too) then Follower launches (containers keep running)
#   scripts/stop_mainomx.sh --all   # also stop lerobot_server, cyclo_intelligence, open_manipulator
#   scripts/stop_mainomx.sh --yes   # no confirmation prompt
#
# SAFETY: stopping the Follower releases its torque, so the arm can fall.
# Support the Follower by hand before running this.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${ROOT}/mainOmx/scripts/lib.sh"

ALL=0
ASSUME_YES=0
for arg in "$@"; do
    case "$arg" in
        --all) ALL=1 ;;
        --yes) ASSUME_YES=1 ;;
        -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
        *) omx_die "알 수 없는 옵션: $arg (--help 참고)" ;;
    esac
done

OM_CONTAINER=open_manipulator
running() { docker ps --format '{{.Names}}' | grep -qx "$1"; }

if running "$OM_CONTAINER" && docker exec "$OM_CONTAINER" pgrep -f omx_f_follower_ai.launch.py >/dev/null 2>&1; then
    echo
    echo "  !! Follower를 끄면 토크가 풀려 팔이 떨어질 수 있습니다. 손으로 받치세요."
    echo
    if [ "$ASSUME_YES" != 1 ]; then
        [ -t 0 ] || omx_die "확인을 받을 터미널이 없습니다. 터미널에서 직접 실행하거나 --yes를 붙이세요"
        read -r -p "Follower를 받쳤으면 Enter (취소: Ctrl+C) > " _
    fi
fi

# Send SIGINT like Ctrl+C, wait up to 10 s, then fall back to SIGTERM.
stop_launch() {  # <launch file> <name>
    running "$OM_CONTAINER" || return 0
    docker exec "$OM_CONTAINER" pgrep -f "$1" >/dev/null 2>&1 || { omx_log "$2: not running"; return 0; }
    omx_log "$2: stopping"
    docker exec "$OM_CONTAINER" pkill -INT -f "$1" || true
    for ((i = 0; i < 10; i++)); do
        docker exec "$OM_CONTAINER" pgrep -f "$1" >/dev/null 2>&1 || { omx_log "$2: stopped"; return 0; }
        sleep 1
    done
    docker exec "$OM_CONTAINER" pkill -TERM -f "$1" || true
    omx_warn "$2: sent SIGTERM after 10 s"
}

# Smoothing Leader first (smoother + leader_raw.launch.py), if it runs.
if running "$OM_CONTAINER" && docker exec "$OM_CONTAINER" pgrep -f 'omx_smoothing/smoother.py|leader_raw.launch.py' >/dev/null 2>&1; then
    "${ROOT}/scripts/motion_smoothing/test_smoothing.sh" stop
fi
stop_launch omx_l_leader_ai.launch.py Leader
stop_launch omx_f_follower_ai.launch.py Follower

if [ "$ALL" = 1 ]; then
    for c in lerobot_server cyclo_intelligence "$OM_CONTAINER"; do
        if running "$c"; then omx_log "$c: stopping"; docker stop "$c" >/dev/null; else omx_log "$c: not running"; fi
    done
    omx_log "컨테이너는 restart: always라 재부팅하면 다시 켜집니다 (로봇 launch는 켜지지 않음)"
fi
omx_log "done"
