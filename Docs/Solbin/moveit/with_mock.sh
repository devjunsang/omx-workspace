#!/usr/bin/env bash
# Run a local command alongside an isolated OMX Mock and headless MoveIt.
set -eo pipefail
if (( $# == 0 )); then
    printf 'Usage: %s command [args...]\n' "$0" >&2
    exit 2
fi
source /opt/ros/jazzy/setup.bash
source "${OMX_WS:-$HOME/omx_ws}/install/local_setup.bash"
if [[ -n "${OMX_MOVEIT_OVERLAY:-}" ]]; then
    source "$OMX_MOVEIT_OVERLAY/install/local_setup.bash"
fi
export ROS_DOMAIN_ID="${OMX_MOCK_DOMAIN:-178}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
case "$ROS_DOMAIN_ID" in
    178|181) ;;
    *) printf '%s\n' 'Only the approved local Mock domains 178 and 181 are supported.' >&2; exit 2 ;;
esac
log_dir="$(mktemp -d "${TMPDIR:-/tmp}/omx-moveit-mock.XXXXXXXX")"
export ROS_LOG_DIR="$log_dir"
printf 'Mock logs: %s\n' "$log_dir"
mock_pid=
moveit_pid=
command_pid=
signal_jobs() {
    local signal="$1" pid
    for pid in "$command_pid" "$moveit_pid" "$mock_pid"; do
        if [[ -n "$pid" ]]; then
            kill "-$signal" -- "-$pid" 2>/dev/null ||
                kill "-$signal" "$pid" 2>/dev/null || true
        fi
    done
}
jobs_running() {
    local pid
    for pid in "$command_pid" "$moveit_pid" "$mock_pid"; do
        if [[ -n "$pid" ]] && kill -0 -- "-$pid" 2>/dev/null; then return 0; fi
    done
    return 1
}
wait_for_jobs() {
    local attempt
    for ((attempt=0; attempt<30; attempt++)); do
        jobs_running || return 0
        sleep 0.2
    done
    return 1
}
cleanup() {
    signal_jobs INT
    if ! wait_for_jobs; then
        signal_jobs TERM
        if ! wait_for_jobs; then
            printf '%s\n' 'Force-stopping only the remaining processes launched by this Mock session.' >&2
            signal_jobs KILL
        fi
    fi
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
discovered="$(timeout 8s ros2 node list --no-daemon --spin-time 2)"
if [[ -n "$discovered" ]]; then
    printf 'Mock ROS domain %s is in use.\n' "$ROS_DOMAIN_ID" >&2
    exit 1
fi
setsid ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py \
    use_mock_hardware:=true init_position:=false port_name:=/dev/null >"$log_dir/mock.log" 2>&1 &
mock_pid=$!
setsid ros2 launch open_manipulator_moveit_config omx_f_moveit.launch.py \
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
export OMX_MONITOR_MOCK=1
setsid "$@" &
command_pid=$!
wait -n -p completed "$mock_pid" "$moveit_pid" "$command_pid"
if [[ "$completed" != "$command_pid" ]]; then
    printf 'OMX Mock or MoveIt exited before the command finished. Logs: %s\n' "$log_dir" >&2
    exit 1
fi
