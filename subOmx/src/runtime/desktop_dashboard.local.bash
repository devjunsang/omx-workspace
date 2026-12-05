# Paths are relative to this code bundle or supplied by the local environment.
omx_package_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export OMX_DASHBOARD_RUNNER="$omx_package_root/desktop/start_dashboard.sh"
export OMX_MONITOR_PYTHON="${OMX_MONITOR_PYTHON:-$omx_package_root/monitor/.venv/bin/python}"
unset omx_package_root
