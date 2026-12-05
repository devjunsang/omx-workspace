#!/usr/bin/env bash
# OpenManipulator container wrapper: loads mainOmx/.env and runs the upstream
# helper (mainOmx/src/open_manipulator/docker/container.sh) from this repo.
#
#   mainOmx/scripts/open_manipulator.sh start | enter | stop | help
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"
omx_load_env
[ -L "${OM_DIR}/docker/workspace" ] || [ -d "${OM_DIR}/docker/workspace" ] \
    || omx_die "run mainOmx/scripts/setup.sh first"
exec "${OM_DIR}/docker/container.sh" "$@"
