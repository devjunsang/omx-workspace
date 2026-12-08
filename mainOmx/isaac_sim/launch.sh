#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
exec "$HOME/isaacsim/isaac-sim.sh" --/isaac/startup/create_new_stage=false --exec "$PWD/open_scene.py"
