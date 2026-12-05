#!/bin/bash
# Fetch ROBOTIS sources at the versions this setup was built with.
set -e
WS="${OMX_WS:-$HOME/omx_ws}"; mkdir -p "$WS/src"; cd "$WS/src"
get(){ [ -d "$1" ] && { echo "skip $1"; return; }; git clone -b jazzy "https://github.com/ROBOTIS-GIT/$1.git"; git -C "$1" checkout -q "$2"; }
get open_manipulator 17efe42bd1df178fa44d49c43250fc4304343dbb
get DynamixelSDK 516ae8632c593d7c84afd2bdee2a2fac965305cc
get dynamixel_hardware_interface 561376033c018b4248917cb65aaacf511193980f
get robotis_interfaces 7a5670cb3fb3f42b479a1fbf17c1e767b43db067
get cyclo_control ed05609a548684dcdcf7aca174f53e10180df093
