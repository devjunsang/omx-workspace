#!/usr/bin/env bash
# Move runtime data from the legacy standalone checkouts into OMX_DATA_DIR.
#
#   mainOmx/scripts/migrate_data.sh                        # dry run (default): report only
#   mainOmx/scripts/migrate_data.sh --apply                # move data, leave rollback symlinks
#   LEGACY_CYCLO=/path/to/cyclo_intelligence LEGACY_OM=/path/to/open_manipulator \
#       mainOmx/scripts/migrate_data.sh
#
# Safety:
#   * Refuses to run while any container mounts a legacy data path.
#   * Uses rename (mv) only, on the same filesystem: no copy, no extra disk use.
#     Cross-filesystem moves are refused; copy those manually and verify.
#   * Refuses if a target already contains files.
#   * Leaves a symlink at every old location pointing to the new one, so the
#     legacy compose files still find the data (rollback path).
#   * Runs mv as root inside a throw-away container because containers created
#     these files as root. Nothing is deleted.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"
omx_load_env

APPLY=0
[ "${1:-}" = "--apply" ] && APPLY=1
LEGACY_CYCLO="${LEGACY_CYCLO:-${HOME}/cyclo_intelligence}"
LEGACY_OM="${LEGACY_OM:-${HOME}/open_manipulator}"
HELPER_IMAGE="${OMX_HELPER_IMAGE:-robotis/open-manipulator:5.1.4}"

PAIRS=(
    "${LEGACY_CYCLO}/docker/workspace|${OMX_DATA_DIR}/cyclo/workspace"
    "${LEGACY_CYCLO}/docker/huggingface|${OMX_DATA_DIR}/cyclo/huggingface"
    "${LEGACY_CYCLO}/docker/zenoh_cache|${OMX_DATA_DIR}/cyclo/zenoh_cache"
    "${LEGACY_OM}/docker/workspace|${OMX_DATA_DIR}/open_manipulator/workspace"
)

blocking=()
for c in $(docker ps -q); do
    name="$(docker inspect -f '{{.Name}}' "$c")"
    srcs="$(docker inspect -f '{{range .Mounts}}{{.Source}}{{"\n"}}{{end}}' "$c")"
    for pair in "${PAIRS[@]}"; do
        src="${pair%%|*}"
        if grep -qxF "$src" <<<"$srcs"; then blocking+=("${name#/} mounts ${src}"); fi
    done
done

status=0
for pair in "${PAIRS[@]}"; do
    src="${pair%%|*}"; dst="${pair##*|}"
    if [ -L "$src" ]; then
        omx_log "skip  ${src} (already a symlink -> $(readlink "$src"))"; continue
    fi
    if [ ! -d "$src" ]; then
        omx_log "skip  ${src} (absent)"; continue
    fi
    size="$(du -sh "$src" 2>/dev/null | cut -f1 || echo '?')"
    mkdir -p "$(dirname "$dst")"
    # "Empty" = no files or links (placeholder directories from setup.sh are fine).
    if [ -e "$dst" ] && [ -n "$(find "$dst" \( -type f -o -type l \) -print -quit 2>/dev/null)" ]; then
        omx_warn "target not empty: ${dst} (merge manually)"; status=1; continue
    fi
    if [ "$(stat -c %d "$src")" != "$(stat -c %d "$(dirname "$dst")")" ]; then
        omx_warn "${src} and ${dst} are on different filesystems; copy manually"; status=1; continue
    fi
    omx_log "move  ${src} (${size}) -> ${dst}"
done

if [ "${#blocking[@]}" -gt 0 ]; then
    omx_warn "containers still use legacy data paths:"
    printf '         %s\n' "${blocking[@]}" >&2
    [ "$APPLY" = 1 ] && omx_die "stop those containers first"
fi
[ "$APPLY" = 1 ] || { omx_log "dry run only. Re-run with --apply to move."; exit "$status"; }
[ "$status" = 0 ] || omx_die "resolve the warnings above first"

for pair in "${PAIRS[@]}"; do
    src="${pair%%|*}"; dst="${pair##*|}"
    [ -d "$src" ] && [ ! -L "$src" ] || continue
    if [ -d "$dst" ]; then   # file-less placeholder tree (may be root-owned)
        docker run --rm --network none --entrypoint find -v "$(dirname "$dst"):/p" "$HELPER_IMAGE" \
            "/p/$(basename "$dst")" -depth -type d -empty -delete
        [ ! -e "$dst" ] || omx_die "could not clear placeholder ${dst}"
    fi
    # One bind mount of the common ancestor keeps this a same-mount rename(2).
    # Two separate mounts would make mv fall back to copy+delete (EXDEV).
    common="$(python3 -c 'import os,sys; print(os.path.commonpath(sys.argv[1:]))' "$src" "$dst")"
    rel_src="${src#"${common}/"}"; rel_dst="${dst#"${common}/"}"
    docker run --rm --network none --entrypoint python3 \
        -v "${common}:/m" "$HELPER_IMAGE" \
        -c 'import os,sys; os.rename(sys.argv[1], sys.argv[2])' "/m/${rel_src}" "/m/${rel_dst}"
    ln -s "$dst" "$src"
    omx_log "moved ${src} -> ${dst} (rollback symlink left at old path)"
done
