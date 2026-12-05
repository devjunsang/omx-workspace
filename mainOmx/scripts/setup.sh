#!/usr/bin/env bash
# First-time / repeatable setup of the mainOmx environment on any PC.
#
#   mainOmx/scripts/setup.sh                  # LeRobot + Zenoh SDK submodules, data dirs, Zenoh cache
#   mainOmx/scripts/setup.sh --all-policies   # also GR00T / RLDX / LingBot-VLA / ABot sources
#   mainOmx/scripts/setup.sh --skip-zenoh-cache
#
# Idempotent. Never deletes data and never starts or stops containers.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"

ALL_POLICIES=0
ZENOH_CACHE=1
for arg in "$@"; do
    case "$arg" in
        --all-policies) ALL_POLICIES=1 ;;
        --skip-zenoh-cache) ZENOH_CACHE=0 ;;
        -h|--help) sed -n '2,8p' "$0"; exit 0 ;;
        *) omx_die "unknown option: $arg" ;;
    esac
done

# 1. Prerequisites -----------------------------------------------------------
for cmd in git docker; do
    command -v "$cmd" >/dev/null || omx_die "$cmd is required"
done
docker compose version >/dev/null 2>&1 || omx_die "docker compose plugin is required"
if command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null 2>&1; then
    omx_log "GPU: $(nvidia-smi --query-gpu=name --format=csv,noheader | head -1)"
else
    omx_warn "no NVIDIA GPU detected; policy workers (LeRobot ACT training/inference) need one"
fi

# 2. Per-PC settings ---------------------------------------------------------
if [ ! -f "${MAINOMX_DIR}/.env" ]; then
    cp "${MAINOMX_DIR}/.env.example" "${MAINOMX_DIR}/.env"
    omx_log "created mainOmx/.env from .env.example (edit serial ports for this PC)"
fi
omx_load_env

# 3. Submodules (only those Cyclo's OMX workflow needs, unless --all-policies)
cd "$OMX_ROOT"
SUBS=(
    "mainOmx/src/cyclo_intelligence/cyclo_brain/sdk/zenoh_ros2_sdk"
    "mainOmx/src/cyclo_intelligence/cyclo_brain/policy/lerobot/lerobot"
)
if [ "$ALL_POLICIES" = 1 ]; then
    SUBS+=(
        "mainOmx/src/cyclo_intelligence/cyclo_brain/policy/groot/Isaac-GR00T"
        "mainOmx/src/cyclo_intelligence/cyclo_brain/policy/rldx/RLDX-1"
        "mainOmx/src/cyclo_intelligence/cyclo_brain/policy/lingbot_vla/lingbot-vla-v2"
        "mainOmx/src/cyclo_intelligence/cyclo_brain/policy/abot/ABot-Manipulation"
    )
fi
omx_log "initializing submodules at the recorded commits"
git submodule update --init -- "${SUBS[@]}"

# 4. Runtime data directories (outside Git) ----------------------------------
omx_log "data directory: ${OMX_DATA_DIR}"
while IFS='|' read -r link target; do
    mkdir -p "$target"
    rel_link="${link#"${OMX_ROOT}/"}"
    if [ -L "$link" ]; then
        current="$(readlink -f "$link" || true)"
        if [ "$current" != "$(readlink -f "$target")" ]; then
            omx_warn "${rel_link} -> ${current} (not ${target}); left unchanged"
        fi
    elif [ -e "$link" ]; then
        if [ -z "$(ls -A "$link" 2>/dev/null)" ]; then
            rmdir "$link" && ln -s "$target" "$link"
            omx_log "linked ${rel_link} -> ${target}"
        else
            omx_warn "${rel_link} is a non-empty directory; left unchanged (move it into ${target} to use OMX_DATA_DIR)"
        fi
    else
        ln -s "$target" "$link"
        omx_log "linked ${rel_link} -> ${target}"
    fi
done < <(omx_data_links)
mkdir -p "${OMX_DATA_DIR}/cyclo/workspace/"{rosbag2,lerobot,model,dataset}

# 5. Zenoh message-definition cache (upstream script; uses alpine/git) ------
if [ "$ZENOH_CACHE" = 1 ]; then
    if [ -d "${OMX_DATA_DIR}/cyclo/zenoh_cache/common_interfaces/.git" ] \
        && [ -d "${OMX_DATA_DIR}/cyclo/zenoh_cache/rcl_interfaces/.git" ]; then
        omx_log "Zenoh cache present"
    else
        omx_log "populating Zenoh cache (network: github.com/ros2)"
        "${CYCLO_DIR}/docker/scripts/init_zenoh_cache.sh"
    fi
fi

# 6. Agent socket dirs used by the compose files ----------------------------
for d in /var/run/robotis/agent_sockets/open_manipulator /var/run/robotis/agent_sockets/cyclo_intelligence; do
    [ -d "$d" ] || mkdir -p "$d" 2>/dev/null || sudo mkdir -p "$d" || omx_warn "could not create $d"
done

cat <<EOF

[omx] setup complete. Next:
  mainOmx/scripts/check.sh                      # static checks (no containers started)
  mainOmx/scripts/open_manipulator.sh start     # OpenManipulator container
  mainOmx/scripts/cyclo.sh start                # Cyclo Intelligence (UI http://localhost:\${CYCLO_UI_PORT:-7080})
  mainOmx/scripts/cyclo_ui.sh deploy            # serve this repo's UI changes in the running container
EOF
