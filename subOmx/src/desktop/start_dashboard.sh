#!/usr/bin/env bash
# Start the read-only desktop dashboard after OMX bringup in the same ROS domain.
set -eo pipefail

directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
desktop_logs="${1:?Expected session log directory}"
if (( $# > 1 )); then
    printf '%s\n' 'Expected only the session log directory.' >&2
    exit 2
fi
if [[ "${ROS_DOMAIN_ID:-}" != 173 && "${ROS_DOMAIN_ID:-}" != 176 && "${ROS_DOMAIN_ID:-}" != 177 ]]; then
    printf '%s\n' 'Expected the existing OMX desktop ROS domain.' >&2
    exit 2
fi
preferred_port="${OMX_DASHBOARD_PORT:-8766}"
port_file="$desktop_logs/dashboard-port"
report_library="${OMX_REPORT_LIBRARY:-$(dirname -- "$directory")/보고서}"
isaac_args=()
if [[ -n "${OMX_ISAAC_LAUNCHER:-}" && -z "${OMX_SINGLE_ROLE:-}" ]]; then
    isaac_args=(--isaac-launcher "$OMX_ISAAC_LAUNCHER" --isaac-logs "$desktop_logs")
fi
export OMX_MONITOR_DESKTOP=1
moveit_pid=
server_pid=
dashboard_supervisor_pid="$BASHPID"

start_session_child() {
    local role="$1"
    shift
    if [[ -n "${OMX_PROCESS_GUARD:-}" && -n "${OMX_MANAGED_SESSION:-}" ]]; then
        exec /usr/bin/python3 "$OMX_PROCESS_GUARD" "$dashboard_supervisor_pid" "$role" "$@"
    fi
    exec setsid "$@"
}

cleanup() {
    local pid attempt
    for pid in "$server_pid" "$moveit_pid"; do
        if [[ -n "$pid" ]]; then kill -INT -- "-$pid" 2>/dev/null || true; fi
    done
    # Keep the recorder alive for the finished CSV to Excel conversion.
    if [[ -n "$moveit_pid" ]]; then
        for ((attempt=0; attempt<25; attempt++)); do
            kill -0 -- "-$moveit_pid" 2>/dev/null || break
            sleep .2
        done
        if kill -0 -- "-$moveit_pid" 2>/dev/null; then
            kill -TERM -- "-$moveit_pid" 2>/dev/null || true
            for ((attempt=0; attempt<25; attempt++)); do
                kill -0 -- "-$moveit_pid" 2>/dev/null || break
                sleep .2
            done
            if kill -0 -- "-$moveit_pid" 2>/dev/null; then
                # This is the planning-only process group started by this script.
                kill -KILL -- "-$moveit_pid" 2>/dev/null || true
            fi
        fi
    fi
    if [[ -n "$moveit_pid" ]]; then wait "$moveit_pid" || true; fi
    if [[ -z "$moveit_pid" ]] || ! kill -0 -- "-$moveit_pid" 2>/dev/null; then
        touch "$desktop_logs/moveit-stopped"
    fi
    if [[ -n "$server_pid" ]]; then wait "$server_pid" || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

start_session_child moveit ros2 launch "$directory/planning_only.launch.py" >"$desktop_logs/moveit.log" 2>&1 &
moveit_pid=$!
for ((attempt=0; attempt<35; attempt++)); do
    kill -0 "$moveit_pid" || exit 1
    if grep -q 'You can start planning now' "$desktop_logs/moveit.log"; then break; fi
    sleep 1
done
grep -q 'You can start planning now' "$desktop_logs/moveit.log"
# Abort before opening the dashboard if upstream launch does not honor the override.
value="$(timeout 10s ros2 param get /move_group allow_trajectory_execution)"
if [[ "$value" != 'Boolean value is: False' ]]; then
    printf 'MoveIt startup did not confirm execution is disabled: %s\n' "$value" >&2
    exit 1
fi
if [[ "$ROS_DOMAIN_ID" == 176 ]]; then
    export OMX_MONITOR_MOCK=1
    mock_args=(--mock-cameras)
else
    unset OMX_MONITOR_MOCK OMX_DOMAIN
    mock_args=()
fi
start_session_child monitor "$directory/../monitor/start_monitor.sh" --port "$preferred_port" --port-file "$port_file" "${mock_args[@]}" "${isaac_args[@]}" \
    --shutdown-file "$desktop_logs/shutdown.requested" \
    --session-record-dir "${OMX_SESSION_RECORD_DIR:-$report_library/원본 기록}" \
    --report-library "$report_library" \
    --record-dir "$desktop_logs/raw/telemetry" --report-dir "$desktop_logs/reports" &
server_pid=$!

for ((attempt=0; attempt<40; attempt++)); do
    kill -0 "$server_pid" "$moveit_pid" || exit 1
    port=""
    if [[ -r "$port_file" ]]; then read -r port < "$port_file"; fi
    if [[ "$port" =~ ^[0-9]+$ ]] && /usr/bin/python3 - "$port" <<'PY'
import json
import sys
from urllib.error import URLError
from urllib.request import urlopen
try:
    with urlopen(f"http://127.0.0.1:{int(sys.argv[1])}/api/status", timeout=0.5) as reply:
        state = json.load(reply)
except (URLError, ValueError, OSError):
    sys.exit(1)
sys.exit(state.get("moveit", {}).get("state") != "ready")
PY
    then
        dashboard_url="http://127.0.0.1:$port/?view=desktop-v2"
        printf '%s\n' "$dashboard_url" > "$desktop_logs/dashboard-url"
        printf 'OMX UI: %s\n' "$dashboard_url"
        if [[ "${OMX_OPEN_BROWSER:-1}" == 1 ]]; then
            xdg-open "$dashboard_url" >/dev/null 2>&1 || true
        fi
        wait -n "$server_pid" "$moveit_pid"
        exit $?
    fi
    sleep .5
done
printf '%s\n' 'OMX dashboard or MoveIt did not become ready.' >&2
exit 1
