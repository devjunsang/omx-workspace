#!/usr/bin/env python3
"""Install the Sub_OMX shortcut and video cleanup timer for this user."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess

SOURCE = Path(__file__).resolve().parents[1]
SERVICE = "sub-omx-video-retention"


def desktop_folder():
    lookup = shutil.which("xdg-user-dir")
    if lookup:
        result = subprocess.run([lookup, "DESKTOP"], capture_output=True, text=True, check=False)
        if result.returncode == 0 and result.stdout.strip():
            return Path(result.stdout.strip())
    return Path.home() / "Desktop"


def write_config(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding="utf-8")


def quoted_path(path):
    return '"' + str(path).replace("\\", "\\\\").replace('"', '\\"').replace("%", "%%") + '"'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--desktop-dir", type=Path, default=desktop_folder())
    parser.add_argument("--no-timer", action="store_true")
    parser.add_argument("--launcher", type=Path, default=SOURCE / "runtime/run_omx.bash")
    args = parser.parse_args()
    entry_point = args.launcher.expanduser().resolve(strict=True)
    if not entry_point.is_file():
        parser.error("--launcher must be a file")
    launcher = args.desktop_dir / "Sub_OMX.desktop"
    write_config(launcher, f"""[Desktop Entry]
Type=Application
Version=1.0
Name=Sub_OMX
Comment=Open the Sub_OMX robot dashboard
Exec=/bin/bash {quoted_path(entry_point)} --desktop
Icon=utilities-terminal
Terminal=true
""")
    launcher.chmod(0o755)
    print(launcher)
    if args.no_timer:
        return
    units = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "systemd/user"
    write_config(units / f"{SERVICE}.service", f"""[Unit]
Description=Expire Sub_OMX recorded videos

[Service]
Type=oneshot
ExecStart=/usr/bin/python3 {quoted_path(SOURCE / "monitor/video_retention.py")}
""")
    write_config(units / f"{SERVICE}.timer", f"""[Unit]
Description=Check Sub_OMX video retention

[Timer]
OnCalendar=*:0/5
Persistent=true

[Install]
WantedBy=timers.target
""")
    if not shutil.which("systemctl") or any(
        subprocess.run(["systemctl", "--user", *command], check=False).returncode
        for command in (("daemon-reload",), ("enable", "--now", f"{SERVICE}.timer"))
    ):
        print("사용자 타이머를 켜지 못했습니다. OMX 실행 중과 다음 실행 시 자동 정리됩니다.")
    else:
        print("Sub_OMX 사용자 영상 정리 타이머가 켜졌습니다.")


if __name__ == "__main__":
    main()
