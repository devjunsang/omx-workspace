#!/usr/bin/env bash
set -euo pipefail
directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
for office_python in /opt/libreoffice*/program/python; do
    if [[ -x "$office_python" ]]; then
        exec "$office_python" "$directory/sync.py" "$@"
    fi
done
exec vlc "$@"
