#!/usr/bin/env bash
set -euo pipefail
umask 077
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source_dir="$script_dir/../../mainOmx/src/cyclo_intelligence/cyclo_brain/policy/lerobot/lerobot"
revision=83405ab5059297d34faff105bd95690c75953a1a
image_ref=${1:?Usage: bash build_image.sh REGISTRY/NAMESPACE/IMAGE:TAG [--push]}
shift
if (( $# > 1 )) || [[ $# == 1 && $1 != --push ]]; then
    exit 2
fi
context=$(mktemp -d)
trap 'rm -rf -- "$context"' EXIT
git -C "$source_dir" archive --format=tar --prefix=lerobot/ "$revision" \
    src setup.py pyproject.toml uv.lock README.md MANIFEST.in | tar -xf - -C "$context"
cp "$script_dir"/{Dockerfile,bootstrap.sh,job.sh,worker.py,task_3.json,task_7.json} "$context/"
mkdir "$context/evidence"
cp "$script_dir/evidence/a6000_environment.json" "$context/evidence/"

output=(--load)
if [[ ${1:-} == --push ]]; then
    output=(--push)
fi
docker buildx build --platform linux/amd64 --tag "$image_ref" "${output[@]}" "$context"
