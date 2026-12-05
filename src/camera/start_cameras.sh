#!/bin/bash
# Opens the camera window once; reports problems as a desktop notification.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[ -f "$HERE/../config.env" ] && . "$HERE/../config.env"
export OMX_CAMERAS
msg(){ notify-send -i camera-web "OMX 카메라" "$1" 2>/dev/null; echo "$1"; }
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/omx_cameras.lock"
if ! flock -n 9 || pgrep -f '^/usr/bin/python3 .*view_cameras\.py' >/dev/null; then msg "이미 실행 중입니다."; exit 0; fi
/usr/bin/python3 "$HERE/view_cameras.py" "$@" 9>&- || { msg "실행 실패: config.env의 OMX_CAMERAS와 연결을 확인하세요."; exit 1; }
