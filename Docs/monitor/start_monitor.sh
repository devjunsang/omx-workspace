#!/usr/bin/env bash
set -eo pipefail
directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${OMX_DOMAIN:-${ROS_DOMAIN_ID:-42}}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec "${OMX_MONITOR_PYTHON:-$directory/.venv/bin/python}" "$directory/monitor.py" "$@"
