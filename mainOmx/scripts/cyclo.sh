#!/usr/bin/env bash
# Cyclo Intelligence wrapper: loads mainOmx/.env and runs the upstream helper
# (mainOmx/src/cyclo_intelligence/docker/container.sh) from this repo.
#
#   mainOmx/scripts/cyclo.sh start            # main container (UI, orchestrator, cyclo_data)
#   mainOmx/scripts/cyclo.sh start-lerobot    # LeRobot policy worker (ACT train / inference)
#   mainOmx/scripts/cyclo.sh enter | logs | stop | help
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"
omx_load_env
[ -e "${CYCLO_DIR}/docker/workspace" ] || omx_die "run mainOmx/scripts/setup.sh first"
[ -f "${CYCLO_DIR}/cyclo_brain/sdk/zenoh_ros2_sdk/pyproject.toml" ] \
    || [ -n "$(ls -A "${CYCLO_DIR}/cyclo_brain/sdk/zenoh_ros2_sdk" 2>/dev/null)" ] \
    || omx_die "zenoh_ros2_sdk submodule is empty; run mainOmx/scripts/setup.sh"
exec "${CYCLO_DIR}/docker/container.sh" "$@"
