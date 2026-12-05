#!/usr/bin/env bash
# Static checks for the mainOmx environment. Starts no containers and touches
# no hardware.
#
#   mainOmx/scripts/check.sh
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"
omx_load_env
export ARCH="${ARCH:-$(omx_arch)}"

fail=0
ok()   { printf '  [OK]   %s\n' "$*"; }
bad()  { printf '  [FAIL] %s\n' "$*"; fail=1; }
warn() { printf '  [WARN] %s\n' "$*"; }

echo "== Git / submodules"
cd "$OMX_ROOT"
while IFS= read -r line; do
    state="${line:0:1}"; path="$(awk '{print $2}' <<<"${line:1}")"
    case "$path" in
        */lerobot/lerobot|*/sdk/zenoh_ros2_sdk)
            [ "$state" = " " ] && ok "$path" || bad "$path not at recorded commit (state '${state}')" ;;
        *) [ "$state" = "-" ] && ok "$path (optional, not initialized)" || ok "$path" ;;
    esac
done < <(git submodule status)

echo "== Runtime data links (OMX_DATA_DIR=${OMX_DATA_DIR})"
while IFS='|' read -r link target; do
    rel="${link#"${OMX_ROOT}/"}"
    if [ -L "$link" ] && [ -d "$link" ]; then ok "$rel -> $(readlink -f "$link")"
    elif [ -d "$link" ]; then warn "$rel is a plain directory (works, but not under OMX_DATA_DIR)"
    else bad "$rel missing (run setup.sh)"; fi
    if git check-ignore -q "$rel"; then :; else bad "$rel is not gitignored"; fi
done < <(omx_data_links)

echo "== Docker Compose (ARCH=${ARCH})"
check_compose() {
    local name="$1"; shift
    local out
    if ! out="$(docker compose "$@" config --format json 2>&1)"; then
        bad "$name: compose config failed: ${out}"; return
    fi
    ok "$name: compose config valid"
    local legacy
    legacy="$(python3 -c '
import json, os, sys
root = os.path.realpath(sys.argv[1])
cfg = json.load(sys.stdin)
for svc, s in cfg["services"].items():
    for v in s.get("volumes", []):
        src = v.get("source", "")
        if v.get("type") == "bind" and src.startswith(os.path.expanduser("~") + "/") \
                and not os.path.realpath(src).startswith(root):
            print(f"{svc}: {src}")
' "$OMX_ROOT" <<<"$out")"
    if [ -n "$legacy" ]; then bad "$name: bind mounts outside omx-workspace/OMX_DATA_DIR:"; echo "$legacy" | sed 's/^/         /'
    else ok "$name: all home-directory bind mounts resolve inside omx-workspace or OMX_DATA_DIR"; fi
}
check_compose open_manipulator -f "${OM_DIR}/docker/docker-compose.yml"
check_compose cyclo_intelligence -f "${CYCLO_DIR}/docker/docker-compose.yml" -f "${CYCLO_DIR}/docker/docker-compose.override.yml"

echo "== Images (reused, not rebuilt)"
for img in robotis/open-manipulator:5.1.4 robotis/cyclo-intelligence:1.5.1 "robotis/lerobot-zenoh:1.4.2-${ARCH}"; do
    docker image inspect "$img" >/dev/null 2>&1 && ok "$img present" || warn "$img not present (pull or build)"
done

echo "== Running containers and their source"
for c in open_manipulator cyclo_intelligence lerobot_server; do
    src="$(docker inspect -f '{{index .Config.Labels "com.docker.compose.project.working_dir"}}' "$c" 2>/dev/null || true)"
    [ -z "$src" ] && { echo "  [--]   $c not present"; continue; }
    case "$(readlink -f "$src")" in
        "$(readlink -f "$OMX_ROOT")"/*) ok "$c from ${src}" ;;
        *) warn "$c still runs from legacy path ${src}" ;;
    esac
done

echo "== Secrets / large files tracked under mainOmx"
big="$(git ls-files -z mainOmx | xargs -0 -I{} sh -c 'test -f "{}" && s=$(stat -c %s "{}") && [ "$s" -gt 20000000 ] && echo "{} $s"' 2>/dev/null)"
[ -z "$big" ] && ok "no tracked file > 20 MB" || warn "tracked files > 20 MB:\n$big"
if git grep -nIE '(hf_[A-Za-z0-9]{30,}|ghp_[A-Za-z0-9]{30,}|-----BEGIN (RSA|OPENSSH) PRIVATE KEY)' -- mainOmx >/dev/null; then
    bad "possible secret committed under mainOmx (git grep for hf_/ghp_/PRIVATE KEY)"
else ok "no token-like strings tracked under mainOmx"; fi

echo
[ "$fail" = 0 ] && echo "[omx] check passed" || echo "[omx] check FAILED"
exit "$fail"
