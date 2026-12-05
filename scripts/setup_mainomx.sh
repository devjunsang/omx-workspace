#!/usr/bin/env bash
# Prepare everything mainOmx needs on this PC, in one run:
#   1. Check host prerequisites (git, docker, compose, buildx, NVIDIA runtime, disk)
#   2. mainOmx/scripts/setup.sh (.env, submodules, data links, Zenoh cache)
#   3. Check the serial ports in mainOmx/.env (reported only, never written)
#   4. Pull the published images (open-manipulator, cyclo-intelligence)
#   5. Build the LeRobot worker image from local source
#   6. mainOmx/scripts/check.sh (static checks)
#
#   scripts/setup_mainomx.sh                    # everything above
#   scripts/setup_mainomx.sh --no-lerobot       # skip the worker build (about 1 hour, ~50 GB)
#   scripts/setup_mainomx.sh --rebuild-lerobot  # rebuild the worker even if the image exists
#   scripts/setup_mainomx.sh --all-policies     # also fetch GR00T/RLDX/LingBot/ABot sources (no build)
#
# Idempotent: finished steps are skipped. Starts no containers, moves no motor
# and does not install system packages (see README section 0 for those).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${ROOT}/mainOmx/scripts/lib.sh"

LEROBOT=1
REBUILD=0
SETUP_ARGS=()
for arg in "$@"; do
    case "$arg" in
        --no-lerobot) LEROBOT=0 ;;
        --rebuild-lerobot) REBUILD=1 ;;
        --all-policies) SETUP_ARGS+=(--all-policies) ;;
        -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
        *) omx_die "알 수 없는 옵션: $arg (--help 참고)" ;;
    esac
done

step() { printf '\n[omx] ===== %s\n' "$*"; }

OM_COMPOSE=(docker compose -f "${OM_DIR}/docker/docker-compose.yml")
CYCLO_COMPOSE=(docker compose -f "${CYCLO_DIR}/docker/docker-compose.yml")
[ -f "${CYCLO_DIR}/docker/docker-compose.override.yml" ] \
    && CYCLO_COMPOSE+=(-f "${CYCLO_DIR}/docker/docker-compose.override.yml")

# Image name of one compose service, read from the compose files (no hard-coded tags).
service_image() {  # <compose array name> <service>
    local -n compose="$1"
    "${compose[@]}" config --format json \
        | python3 -c 'import json, sys; print(json.load(sys.stdin)["services"][sys.argv[1]]["image"])' "$2"
}
have_image() { docker image inspect "$1" >/dev/null 2>&1; }

# 1. Host prerequisites ---------------------------------------------------------
step "1/6 사전 점검"
for cmd in git docker python3; do
    command -v "$cmd" >/dev/null || omx_die "${cmd}가 필요합니다"
done
docker info >/dev/null 2>&1 \
    || omx_die "docker를 sudo 없이 쓸 수 없습니다 (sudo usermod -aG docker \$USER 후 다시 로그인)"
docker compose version >/dev/null 2>&1 || omx_die "docker compose 플러그인이 필요합니다"
docker buildx version >/dev/null 2>&1 || omx_die "docker buildx 플러그인이 필요합니다"
export ARCH="${ARCH:-$(omx_arch)}"
omx_log "ARCH=${ARCH}"

GPU_OK=1
if ! command -v nvidia-smi >/dev/null || ! nvidia-smi -L >/dev/null 2>&1; then
    GPU_OK=0
    omx_warn "NVIDIA GPU가 보이지 않습니다. LeRobot 워커(학습·추론)는 GPU가 필요합니다"
elif ! docker info 2>/dev/null | grep -qi 'runtimes:.*nvidia'; then
    GPU_OK=0
    omx_warn "docker에 nvidia 런타임이 없습니다 (README의 0단계: NVIDIA Container Toolkit)"
else
    omx_log "GPU: $(nvidia-smi --query-gpu=name --format=csv,noheader | head -1), docker nvidia 런타임 있음"
fi

# Rough peak need: images ~50 GB, worker image ~47 GB, worker build cache ~48 GB.
free_gb="$(df -BG --output=avail "$(docker info -f '{{.DockerRootDir}}' 2>/dev/null || echo /)" 2>/dev/null \
    | tail -1 | tr -dc '0-9')"
if [ -n "$free_gb" ]; then
    need=60
    [ "$LEROBOT" = 1 ] && need=150
    if [ "$free_gb" -lt "$need" ]; then
        omx_warn "docker 디스크 여유 ${free_gb} GB. 빠진 이미지를 받고 빌드하려면 최대 약 ${need} GB가 필요합니다"
    else
        omx_log "docker 디스크 여유 ${free_gb} GB"
    fi
fi

# 2. Repository setup -----------------------------------------------------------
step "2/6 저장소 설정 (mainOmx/scripts/setup.sh)"
"${MAINOMX_DIR}/scripts/setup.sh" "${SETUP_ARGS[@]}"
omx_load_env

# 3. Serial ports (report only) ---------------------------------------------------
step "3/6 OpenRB-150 포트 (mainOmx/.env)"
PORTS_OK=1
for var in OMX_FOLLOWER_PORT OMX_LEADER_PORT; do
    val="${!var:-}"
    if [ -z "$val" ]; then
        omx_warn "${var}가 비어 있습니다"; PORTS_OK=0
    elif [ -e "$val" ]; then
        omx_log "${var}=${val} (연결됨)"
    else
        omx_warn "${var}=${val} 장치가 없습니다 (USB·전원 확인)"; PORTS_OK=0
    fi
done
if [ "$PORTS_OK" = 0 ]; then
    omx_log "연결된 보드:"
    ls -1 /dev/serial/by-id/ 2>/dev/null | sed 's#^#         /dev/serial/by-id/#' || echo "         (없음)"
    omx_log "Leader/Follower 구분은 README 1단계(모터 ID 확인)를 따르고, mainOmx/.env에 직접 적으세요"
fi

# 4. Published images -------------------------------------------------------------
step "4/6 공식 이미지 받기"
OM_IMAGE="$(service_image OM_COMPOSE open_manipulator)"
CYCLO_IMAGE="$(service_image CYCLO_COMPOSE cyclo_intelligence)"
if have_image "$OM_IMAGE"; then
    omx_log "${OM_IMAGE}: 이미 있음"
else
    omx_log "${OM_IMAGE}: 받는 중 (약 8 GB)"
    "${OM_COMPOSE[@]}" pull open_manipulator
fi
if have_image "$CYCLO_IMAGE"; then
    omx_log "${CYCLO_IMAGE}: 이미 있음"
else
    omx_log "${CYCLO_IMAGE}: 받는 중 (약 41 GB)"
    "${CYCLO_COMPOSE[@]}" pull cyclo_intelligence
fi

# 5. LeRobot worker image ---------------------------------------------------------
step "5/6 LeRobot 워커 이미지"
LEROBOT_IMAGE="$(service_image CYCLO_COMPOSE lerobot)"
if [ "$LEROBOT" = 0 ]; then
    omx_log "건너뜀 (--no-lerobot)"
elif have_image "$LEROBOT_IMAGE" && [ "$REBUILD" = 0 ]; then
    omx_log "${LEROBOT_IMAGE}: 이미 있음 (다시 빌드: --rebuild-lerobot)"
else
    [ "$GPU_OK" = 1 ] || omx_warn "GPU 준비가 안 됐지만 이미지 빌드는 진행합니다 (실행할 때 GPU 필요)"
    omx_log "${LEROBOT_IMAGE}: 로컬 소스로 빌드합니다 (약 1시간, GPU_ARCH=${GPU_ARCH:-default})"
    "${MAINOMX_DIR}/scripts/cyclo.sh" build-policy lerobot </dev/null
fi

# 6. Static checks ----------------------------------------------------------------
step "6/6 정적 점검 (mainOmx/scripts/check.sh)"
check_status=0
"${MAINOMX_DIR}/scripts/check.sh" || check_status=$?

echo
if [ "$check_status" != 0 ]; then
    omx_die "점검 실패 항목이 있습니다 (위의 [FAIL] 확인)"
fi
if [ "$PORTS_OK" = 0 ]; then
    omx_warn "설치는 끝났지만 mainOmx/.env의 포트를 적어야 로봇을 켤 수 있습니다"
fi
cat <<'EOF'
[omx] 설치 완료. 실행:
  scripts/start_mainomx.sh          # 로봇 + Cyclo 웹 UI
  scripts/start_mainomx.sh --all    # + 로봇 설정 등록 + LeRobot 워커
EOF
