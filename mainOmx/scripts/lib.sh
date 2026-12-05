# shellcheck shell=bash
# Common helpers for mainOmx scripts. Source this file; do not execute it.
#
# Every path is derived from this file's location, so the repository can be
# cloned anywhere (no user name or home directory is hard-coded).

MAINOMX_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OMX_ROOT="$(cd "${MAINOMX_DIR}/.." && pwd)"
OM_DIR="${MAINOMX_DIR}/src/open_manipulator"
CYCLO_DIR="${MAINOMX_DIR}/src/cyclo_intelligence"

omx_log()  { printf '[omx] %s\n' "$*"; }
omx_warn() { printf '[omx] WARN: %s\n' "$*" >&2; }
omx_die()  { printf '[omx] ERROR: %s\n' "$*" >&2; exit 1; }

# Load mainOmx/.env (per-PC settings, gitignored). Variables already set in the
# calling shell win, so one-off overrides like `OMX_LEADER_PORT=... ./x.sh` work.
omx_load_env() {
    local env_file="${MAINOMX_DIR}/.env"
    if [ -f "$env_file" ]; then
        local line key
        while IFS= read -r line || [ -n "$line" ]; do
            line="${line%%#*}"
            line="${line#"${line%%[![:space:]]*}"}"
            line="${line%"${line##*[![:space:]]}"}"
            [ -z "$line" ] && continue
            key="${line%%=*}"
            [[ "$key" =~ ^[A-Za-z_][A-Za-z0-9_]*$ ]] || continue
            if [ -z "${!key+x}" ]; then
                export "$line"
            fi
        done < "$env_file"
    fi
    : "${OMX_DATA_DIR:=${MAINOMX_DIR}/data}"
    case "$OMX_DATA_DIR" in
        /*) ;;
        *) OMX_DATA_DIR="${MAINOMX_DIR}/${OMX_DATA_DIR}" ;;
    esac
    export OMX_DATA_DIR
}

# Runtime data locations (outside Git). docker/<name> inside each package is a
# symlink to these, which the upstream container.sh scripts already support.
omx_data_links() {
    printf '%s\n' \
        "${CYCLO_DIR}/docker/workspace|${OMX_DATA_DIR}/cyclo/workspace" \
        "${CYCLO_DIR}/docker/huggingface|${OMX_DATA_DIR}/cyclo/huggingface" \
        "${CYCLO_DIR}/docker/zenoh_cache|${OMX_DATA_DIR}/cyclo/zenoh_cache" \
        "${OM_DIR}/docker/workspace|${OMX_DATA_DIR}/open_manipulator/workspace"
}

omx_arch() {
    case "$(uname -m)" in
        aarch64|arm64) echo arm64 ;;
        *) echo amd64 ;;
    esac
}
