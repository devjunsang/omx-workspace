#!/usr/bin/env bash
# MOCK_ONLY: run smoother.py against a mock Follower and a synthetic Leader
# inside the open_manipulator container, on an isolated ROS domain (default 87,
# localhost only). No serial port and no real robot is used.
#
#   scripts/motion_smoothing/mock_test.sh [name:=value ...]
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${HERE}/../../mainOmx/scripts/lib.sh"
C=open_manipulator
DST=/tmp/omx_smoothing_mock
DOMAIN="${MOCK_DOMAIN:-87}"
PARAMS=()
for arg in "$@"; do
    case "$arg" in *:=*) PARAMS+=(-p "$arg") ;; *) omx_die "알 수 없는 인자: $arg" ;; esac
done
docker ps --format '{{.Names}}' | grep -qx "$C" || omx_die "$C 컨테이너가 실행 중이 아닙니다"

ENV="export ROS_DOMAIN_ID=${DOMAIN} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash"
docker exec "$C" bash -c "rm -rf ${DST}; mkdir -p ${DST}"
for f in smoother.py fake_leader.py analyze_csv.py; do docker cp -q "${HERE}/${f}" "${C}:${DST}/${f}"; done

cleanup() {
    docker exec "$C" bash -c "pkill -INT -f '${DST}/' ; pkill -INT -f 'omx_f_follower_ai.launch.py use_mock_hardware:=true'" 2>/dev/null || true
}
trap cleanup EXIT

omx_log "mock Follower (domain ${DOMAIN}, use_mock_hardware, port /dev/null)"
docker exec -d "$C" bash -c "${ENV}; exec ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py use_mock_hardware:=true port_name:=/dev/null init_position:=false > ${DST}/follower.log 2>&1"
for ((i = 0; i < 30; i++)); do
    docker exec "$C" grep -q "activated arm_controller" "${DST}/follower.log" 2>/dev/null && break; sleep 1
done
docker exec "$C" grep -q "activated arm_controller" "${DST}/follower.log" \
    || { docker exec "$C" tail -20 "${DST}/follower.log"; omx_die "mock Follower 시작 실패"; }

omx_log "smoother + fake Leader (15 s)"
docker exec -d "$C" bash -c "${ENV}; exec python3 -u ${DST}/smoother.py --ros-args -p csv_path:=${DST}/mock.csv ${PARAMS[*]:-} > ${DST}/smoother.log 2>&1"
sleep 2
docker exec "$C" bash -c "${ENV}; timeout 30 python3 ${DST}/fake_leader.py"
sleep 1
docker exec "$C" cat "${DST}/smoother.log"
docker exec "$C" python3 "${DST}/analyze_csv.py" "${DST}/mock.csv"
