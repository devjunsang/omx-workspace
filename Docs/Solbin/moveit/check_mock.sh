#!/usr/bin/env bash
set -eo pipefail
directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$directory/with_mock.sh" /usr/bin/python3 "$directory/mock_probe.py" "$@"
