#!/bin/bash
# Root part only: OpenRB-150 udev rule + apt deps. Aborts on any upgrade/removal.
set -e
export DEBIAN_FRONTEND=noninteractive LC_ALL=C
cat > /etc/udev/rules.d/60-omx-openrb.rules <<'R'
SUBSYSTEM=="tty", ATTRS{idVendor}=="2f5d", ATTRS{idProduct}=="2202", MODE="0660", GROUP="dialout", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"
R
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty --action=add
udevadm settle
echo UDEV_DONE
apt-get update || echo UPDATE_HAD_ERRORS
P="ros-jazzy-dynamixel-interfaces ros-jazzy-pinocchio python3-nlopt ros-jazzy-realsense2-description ros-jazzy-warehouse-ros-sqlite ros-jazzy-ament-cmake-vendor-package"
sim=$(apt-get -s install --no-install-recommends $P)
echo "$sim" | grep -E '^(Inst|Remv)|upgraded'
if echo "$sim" | grep -qE '^Remv|^Inst [^ ]+ \['; then echo ABORT_WOULD_CHANGE_EXISTING; exit 3; fi
apt-get install -y --no-install-recommends --no-remove $P
echo SYSTEM_DONE
