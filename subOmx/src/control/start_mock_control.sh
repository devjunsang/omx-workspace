#!/usr/bin/env bash
set -eo pipefail
directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export OMX_MOCK_DOMAIN=181
exec "$directory/../moveit/with_mock.sh" \
    "${OMX_MONITOR_PYTHON:-$directory/../monitor/.venv/bin/python}" "$directory/mock_control.py"
