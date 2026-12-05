#!/usr/bin/env bash
# Sync the running cyclo_intelligence container with this repo's source.
# Run it after the container is created or re-created (docker compose up,
# container.sh start). A plain `docker stop` / `docker start` keeps both
# results, so it is not needed then.
#
#   mainOmx/scripts/cyclo_sync.sh              # colcon build + UI copy + restart Cyclo service
#   mainOmx/scripts/cyclo_sync.sh --no-restart # build + UI copy only
#
# Why: the image's ROS install was built from upstream sources. Existing files
# are symlinked to the mounted source, but files added by us (for example
# shared/robot_configs/omx_dual_config.yaml) are only registered by a colcon
# build inside the container. The UI build is copied in for the same reason.
# Neither step enables motors; restarting the Cyclo service only restarts
# the orchestrator/UI backend.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"

CONTAINER="${CYCLO_CONTAINER:-cyclo_intelligence}"
RESTART=1
[ "${1:-}" = "--no-restart" ] && RESTART=0

docker ps --format '{{.Names}}' | grep -qx "$CONTAINER" || omx_die "container ${CONTAINER} is not running"

omx_log "colcon build (same package set as the image's 'cb' alias)"
docker exec "$CONTAINER" bash -c '
set -e
source /opt/ros/jazzy/setup.bash
cd /root/ros2_ws
colcon build --symlink-install \
  --paths src/cyclo_intelligence/orchestrator src/cyclo_intelligence/cyclo_data \
          src/cyclo_intelligence/cyclo_data/recorder/rosbag_recorder src/robotis_interfaces \
          src/cyclo_intelligence/interfaces src/cyclo_intelligence/shared \
  --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -3
echo "robot configs: $(cd install/shared/share/shared/robot_configs && ls *_config.yaml | sed "s/_config.yaml//" | tr "\n" " ")"
'

"${MAINOMX_DIR}/scripts/cyclo_ui.sh" copy

if [ "$RESTART" = 1 ]; then
    if docker exec "$CONTAINER" sh -c '/command/s6-svstat /run/service/cyclo_intelligence | grep -q "^up"'; then
        omx_log "restarting Cyclo service so it reloads robot configs"
        docker exec "$CONTAINER" /command/s6-rc -d change cyclo_intelligence
        docker exec "$CONTAINER" /command/s6-rc -u change cyclo_intelligence
    else
        omx_log "Cyclo service is down; start it with: docker exec ${CONTAINER} /command/s6-rc -u change cyclo_intelligence"
    fi
fi
omx_log "done"
