#!/usr/bin/env bash
# Launch only virtual hardware in a dedicated local ROS domain.
set -eo pipefail
directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "${OMX_WS:-$HOME/omx_ws}/install/local_setup.bash"
if [[ -n "${OMX_MOVEIT_OVERLAY:-}" ]]; then
    source "$OMX_MOVEIT_OVERLAY/install/local_setup.bash"
fi
export ROS_DOMAIN_ID=178 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
log_dir="$(mktemp -d "${TMPDIR:-/tmp}/omx-moveit-mock.XXXXXXXX")"
export ROS_LOG_DIR="$log_dir"
printf 'Mock logs: %s\n' "$log_dir"
mock_pid=
moveit_pid=
cleanup() {
    for pid in "$moveit_pid" "$mock_pid"; do
        if [[ -n "$pid" ]]; then kill -TERM "$pid" 2>/dev/null || true; fi
    done
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
if [[ -n "$(timeout 8s ros2 node list --no-daemon --spin-time 2)" ]]; then
    printf '%s\n' 'Mock ROS domain 178 is in use.' >&2
    exit 1
fi
ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py \
    use_mock_hardware:=true init_position:=false port_name:=/dev/null >"$log_dir/mock.log" 2>&1 &
mock_pid=$!
ros2 launch open_manipulator_moveit_config omx_f_moveit.launch.py \
    start_rviz:=false use_sim:=false >"$log_dir/moveit.log" 2>&1 &
moveit_pid=$!
for ((attempt=0; attempt<25; attempt++)); do
    kill -0 "$mock_pid" "$moveit_pid" || exit 1
    if grep -q 'You can start planning now' "$log_dir/moveit.log" &&
        grep -q 'Configured and activated joint_state_broadcaster' "$log_dir/mock.log"; then
        break
    fi
    sleep 1
done
grep -q 'You can start planning now' "$log_dir/moveit.log"
grep -q 'Configured and activated joint_state_broadcaster' "$log_dir/mock.log"
/usr/bin/python3 "$directory/mock_probe.py" "$@"
