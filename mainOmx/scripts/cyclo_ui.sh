#!/usr/bin/env bash
# Build the Cyclo web UI from this repo and serve it from the running
# cyclo_intelligence container.
#
#   mainOmx/scripts/cyclo_ui.sh build    # npm ci + npm run build (inside the Cyclo image's Node)
#   mainOmx/scripts/cyclo_ui.sh deploy   # build, then copy into the running container's nginx root
#   mainOmx/scripts/cyclo_ui.sh copy     # copy an existing build without rebuilding
#   mainOmx/scripts/cyclo_ui.sh test     # run the UI unit tests (CI mode)
#
# Why: the released image (robotis/cyclo-intelligence:1.5.1) ships the stock UI.
# Our UI changes (camera settings, dual OMX view, replay fixes) must be built
# from source and copied in. The copy lives in the container layer, so run
# `deploy` again after the container is re-created. Rebuilding the image
# (docker/Dockerfile.amd64) also bakes the UI in permanently.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"
omx_load_env

UI_DIR="${CYCLO_DIR}/orchestrator/ui"
CONTAINER="${CYCLO_CONTAINER:-cyclo_intelligence}"
IMAGE="${CYCLO_UI_BUILD_IMAGE:-robotis/cyclo-intelligence:1.5.1}"

run_node() {
    docker run --rm --network host \
        --user "$(id -u):$(id -g)" -e HOME=/tmp -e CI=true \
        -v "${UI_DIR}:/ui" -w /ui \
        --entrypoint bash "$IMAGE" -c "$1"
}

build() {
    omx_log "building UI in ${UI_DIR} with Node from ${IMAGE}"
    if [ -d "${UI_DIR}/node_modules" ]; then
        run_node 'npm run build'
    else
        run_node 'npm ci --legacy-peer-deps && npm run build'
    fi
}

copy() {
    [ -f "${UI_DIR}/build/index.html" ] || omx_die "no build found; run: $0 build"
    docker ps --format '{{.Names}}' | grep -qx "$CONTAINER" \
        || omx_die "container ${CONTAINER} is not running"
    # cyclo-config.js is generated at runtime by the nginx s6 service: keep it.
    tar -C "${UI_DIR}/build" --exclude=./cyclo-config.js -cf - . \
        | docker cp - "${CONTAINER}:/usr/share/nginx/html"
    omx_log "UI copied into ${CONTAINER} ($(grep -o 'main\.[0-9a-f]*\.js' "${UI_DIR}/build/index.html"))"
}

case "${1:-}" in
    build) build ;;
    copy) copy ;;
    deploy) build; copy ;;
    test)
        [ -d "${UI_DIR}/node_modules" ] || run_node 'npm ci --legacy-peer-deps'
        run_node 'npx react-scripts test --watchAll=false'
        ;;
    *) sed -n '2,15p' "$0"; exit 1 ;;
esac
