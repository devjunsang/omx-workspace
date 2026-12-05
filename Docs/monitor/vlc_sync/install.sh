#!/usr/bin/env bash
set -euo pipefail
directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
data_directory="${XDG_DATA_HOME:-$HOME/.local/share}"
application_dir="$data_directory/applications"
install_dir="$data_directory/omx-vlc-sync"
command -v vlc >/dev/null
command -v xdg-mime >/dev/null
install -d "$application_dir" "$install_dir"
install -m 0755 "$directory/open-video.sh" "$install_dir/open-video.sh"
install -m 0644 "$directory/sync.py" "$install_dir/sync.py"
cat > "$application_dir/omx-vlc-sync.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=OMX 영상·Calc 동기화 (VLC)
Exec="$install_dir/open-video.sh" %f
MimeType=video/mp4;
Terminal=false
NoDisplay=true
EOF
if command -v update-desktop-database >/dev/null; then
    update-desktop-database "$application_dir"
fi
xdg-mime default omx-vlc-sync.desktop video/mp4
