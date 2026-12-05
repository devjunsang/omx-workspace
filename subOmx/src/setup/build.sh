#!/bin/bash
# Build in a clean environment so other workspaces do not leak in.
cd "${OMX_WS:-$HOME/omx_ws}" || exit 1
env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 MAKEFLAGS=-j4 bash -c '
  source /opt/ros/jazzy/setup.bash
  colcon build --symlink-install --parallel-workers 2 --continue-on-error'
