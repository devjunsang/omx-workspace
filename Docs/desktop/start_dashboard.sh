#!/usr/bin/env bash
# Start the read-only desktop dashboard after OMX bringup in the same ROS domain.
set -eo pipefail

directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
desktop_logs="${1:?Expected session log directory}"
if (( $# > 1 )); then
    printf '%s\n' 'Expected only the session log directory.' >&2
    exit 2
fi
if [[ "${ROS_DOMAIN_ID:-}" != 173 && "${ROS_DOMAIN_ID:-}" != 176 ]]; then
    printf '%s\n' 'Expected the existing OMX desktop ROS domain.' >&2
    exit 2
fi
port="${OMX_DASHBOARD_PORT:-8766}"
export OMX_MONITOR_DESKTOP=1
moveit_pid=
server_pid=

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
        fi
    fi
    if [[ -n "$server_pid" ]]; then wait "$server_pid" || true; fi
    if [[ -n "$moveit_pid" ]]; then wait "$moveit_pid" || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

setsid ros2 launch "$directory/planning_only.launch.py" >"$desktop_logs/moveit.log" 2>&1 &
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
setsid "$directory/../monitor/start_monitor.sh" --port "$port" "${mock_args[@]}" \
    --record-dir "$desktop_logs/raw/telemetry" --report-dir "$desktop_logs/reports" &
server_pid=$!

for ((attempt=0; attempt<40; attempt++)); do
    kill -0 "$server_pid" "$moveit_pid" || exit 1
    if /usr/bin/python3 - "$port" <<'PY'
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
        printf 'OMX UI: http://127.0.0.1:%s/\n' "$port"
        if [[ "${OMX_OPEN_BROWSER:-1}" == 1 ]]; then
            xdg-open "http://127.0.0.1:$port/" >/dev/null 2>&1 || true
        fi
        wait -n "$server_pid" "$moveit_pid"
        exit $?
    fi
    sleep .5
done
printf '%s\n' 'OMX dashboard or MoveIt did not become ready.' >&2
exit 1
