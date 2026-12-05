# Source this file from Bash to initialize the ROS workspace.
omx_runtime_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -r "$omx_runtime_dir/../config.env" ]]; then
    source "$omx_runtime_dir/../config.env" || return 1
fi
source /opt/ros/jazzy/setup.bash || return 1
source "${OMX_WS:-$HOME/omx_ws}/install/local_setup.bash" || return 1
if [[ -n "${OMX_MOVEIT_OVERLAY:-}" ]]; then
    source "$OMX_MOVEIT_OVERLAY/install/local_setup.bash" || return 1
fi
export ROS_HOME="${ROS_HOME:-$omx_runtime_dir/.ros}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$omx_runtime_dir/log/ros}"
unset omx_runtime_dir
