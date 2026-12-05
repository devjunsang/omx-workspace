#!/usr/bin/env bash
# Run only the local read-only Isaac scene on the already running OMX domain.
set -e
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
case "${ROS_DOMAIN_ID:-}" in
    173|176) ;;
    *) printf '%s\n' 'OMX desktop ROS domain is unavailable.' >&2; exit 2 ;;
esac
isaac_app="${OMX_ISAAC_APP:-$HOME/isaacsim/isaac-sim.sh}"
export OMX_ASSET_DIR="${OMX_ASSET_DIR:-$HOME/ROBOTIS_OMX}"
export OMX_MIRROR_MODULE="$workspace/../isaac/omx_live_mirror.py"
if ! [[ -x "$isaac_app" && -r "$OMX_ASSET_DIR/OMX_IsaacSim.usdc" &&
        -r "$OMX_MIRROR_MODULE" && -r "$workspace/open_omx_urdf.py" ]]; then
    printf '%s\n' 'Isaac Sim, the OMX scene, or the relay is unavailable.' >&2
    exit 1
fi
exec env -u LD_LIBRARY_PATH -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
    -u CMAKE_PREFIX_PATH -u ROS_DISTRO -u ROS_VERSION -u ROS_PYTHON_VERSION \
    OMX_MIRROR_ROS_DOMAIN="$ROS_DOMAIN_ID" "$isaac_app" --/isaac/startup/create_new_stage=false \
    --ext-folder "$workspace/../isaac/extensions" --enable robotis.omx.auto_mirror \
    --/exts/robotis.omx.auto_mirror/openStage=true --exec "$workspace/open_omx_urdf.py"
