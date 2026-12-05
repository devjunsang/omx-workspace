#!/usr/bin/env bash
# Runs the monitor, MoveIt and the official Follower on Mock hardware.
set -eo pipefail
directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$directory/../moveit/with_mock.sh" "$directory/start_monitor.sh" --mock-cameras "$@"
