#!/usr/bin/env bash
set -eo pipefail
directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -f "$directory/../config.env" && "${OMX_MONITOR_MOCK:-}" != "1" ]]; then
    source "$directory/../config.env"
fi
export OMX_CAMERAS
source /opt/ros/jazzy/setup.bash
if [[ "${OMX_MONITOR_MOCK:-}" != "1" && "${OMX_MONITOR_DESKTOP:-}" != "1" ]]; then
    export ROS_DOMAIN_ID="${OMX_DOMAIN:-${ROS_DOMAIN_ID:-42}}"
fi
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OMX_MONITOR_DEFAULT_RECORDING=1
exec "${OMX_MONITOR_PYTHON:-$directory/.venv/bin/python}" "$directory/monitor.py" "$@"
