# omx-workspace

ROBOTIS OMX Leader–Follower 원격 조작, 데이터 녹화, AI 학습 환경 (Ubuntu 24.04, ROS 2 Jazzy)

- **mainOmx**: ROBOTIS 공식 컨테이너(OpenManipulator + Cyclo Intelligence 웹 UI + LeRobot 워커)
- **subOmx**: 호스트에 직접 빌드하는 teleop·카메라·모니터·MoveIt 시험 코드

## 폴더 구조

```
omx-workspace/
├── scripts/        setup_mainomx.sh (설치·빌드), start/stop_mainomx.sh (실행·종료), motion_smoothing/ (모션 스무딩)
├── mainOmx/        공식 패키지 기반 컨테이너 환경
│   ├── .env.example    PC별 설정 예시 (.env로 복사)
│   ├── scripts/        setup·check·컨테이너 래퍼 (lib.sh는 공용 함수)
│   └── src/            open_manipulator, cyclo_intelligence (git subtree)
├── subOmx/src/     setup, teleop, camera, tools, moveit, runtime, desktop, monitor, control, isaac, hardware
├── block_sort/     색 블럭 분류 (MuJoCo 시뮬 + ACT 실물), [block_sort/README.md](block_sort/README.md)
└── Docs/<작성자>/  문서
```

## mainOmx 시작

모든 명령은 저장소 루트에서 실행합니다.

### 처음 한 번

1. **GPU 컨테이너 준비**: `docker info | grep -i runtimes`에 `nvidia`가 없으면 NVIDIA Container Toolkit을 설치합니다([수동 실행 절차 0단계](Docs/devjunsang/MAINOMX_MANUAL.md)).
2. **포트 설정**: `cp mainOmx/.env.example mainOmx/.env` 후 `OMX_LEADER_PORT`, `OMX_FOLLOWER_PORT`에 `/dev/serial/by-id/` 경로를 적습니다. Leader는 모터 ID 1–6, Follower는 11–16이며 `subOmx/src/runtime/check_omx_ports.py`로 구분할 수 있습니다(읽기 전용). RTX 50 계열이면 `GPU_ARCH=blackwell`도 적습니다.
3. **설치·빌드**:
   ```bash
   scripts/setup_mainomx.sh   # 점검 → 서브모듈·데이터 폴더 → 이미지 받기 → LeRobot 워커 빌드 → 정적 점검
   ```
   디스크가 최대 약 150 GB 필요하고 워커 빌드는 약 1시간 걸립니다. 워커가 필요 없으면 `--no-lerobot`.

### 실행과 종료

아래 시작 스크립트는 Leader–Follower 한 세트를 실행합니다. `--all`은 기존 UI 빌드 결과를 사용하므로, 처음 실행하거나 UI 소스 변경을 받은 경우에는 먼저 `mainOmx/scripts/cyclo_ui.sh build`를 실행합니다.

```bash
scripts/start_mainomx.sh --all          # 로봇 + Cyclo UI 복사·설정 등록 + LeRobot 워커
scripts/start_mainomx.sh                # 로봇 + Cyclo 웹 UI만
scripts/start_mainomx.sh --setup --all  # 새 PC: 설치·빌드부터 실행까지 한 번에
scripts/start_mainomx.sh --smooth       # Leader → 모션 스무딩 → Follower (속도·가속도 제한, 시험값)

scripts/stop_mainomx.sh                 # 로봇 launch 종료 (컨테이너 유지)
scripts/stop_mainomx.sh --all           # 컨테이너까지 종료
```

이미 켜져 있는 부분은 건너뜁니다. 다른 옵션은 `--help`, 단계별 수동 실행은 [수동 실행 절차](Docs/devjunsang/MAINOMX_MANUAL.md)를 참고하세요.

`--smooth`는 `mainOmx/` 파일을 바꾸지 않고 Leader와 Follower 사이에 `scripts/motion_smoothing/smoother.py`를 넣습니다. 처음에는 Follower가 0.3 rad/s로 Leader 자세에 맞춘 뒤 따라가고, 속도 1.5 rad/s·가속도 6 rad/s²로 제한합니다(**UNVERIFIED** 시험값). 이때 Cyclo가 녹화하는 action은 스무딩된 명령입니다. 설명과 전/후 비교는 [모션 스무딩 보고서](Docs/devjunsang/MOTION_SMOOTHING_REPORT.html)에 있습니다.

> **주의:** Leader를 켜는 순간 Follower가 Leader 자세로 **속도 제한 없이** 움직입니다. 공식 Follower 컨트롤러가 `/leader/joint_trajectory`를 직접 받아 `AGENTS.md` §8의 안전 계층을 거치지 않기 때문입니다. 스크립트는 Leader를 켜기 전과 종료 전에 확인을 받습니다. 종료하면 토크가 풀리니 Follower를 받치세요.

### 팀원이 `git pull`한 뒤 Cyclo 변경 적용

팀원이 이미 설치·빌드를 마쳤고, 이 체크아웃을 마운트한 Cyclo 컨테이너가 실행 중인 경우입니다. 진행 중인 녹화·추론을 종료한 뒤, 변경 사항이 들어간 브랜치에서 실행합니다.

```bash
git pull --ff-only &&
  mainOmx/scripts/cyclo_ui.sh build &&
  mainOmx/scripts/cyclo_sync.sh
```

`cyclo_sync.sh`는 컨테이너 안에서 ROS 패키지를 빌드해 `omx_dual` 설정을 등록하고 새 웹 UI를 복사합니다. 실행 중인 Cyclo 서비스를 재시작하므로 녹화·재생 백엔드도 변경된 코드를 읽습니다. Cyclo 서비스를 새로 켜야 한다는 메시지가 나오면, 스크립트가 표시한 시작 명령을 실행합니다. `robot configs:` 출력에 `omx_dual`이 있는지 확인하고, 브라우저를 새로고침해 로봇 타입 목록에서도 확인합니다. 기존 Docker 이미지를 사용하며, 로봇 launch를 시작하지 않습니다.

카메라 설정 API(`docker/supervisor_api/app.py`) 변경도 받은 경우 해당 서비스를 다시 시작합니다.

```bash
docker exec cyclo_intelligence /command/s6-rc -d change supervisor_api &&
  docker exec cyclo_intelligence /command/s6-rc -u change supervisor_api
```

OpenManipulator 컨테이너가 실행 중일 때 카메라 설정 도구도 복사합니다.

```bash
python3 mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/omx.py prepare
```

카메라가 연결된 상태에서 Cyclo 화면의 카메라 설정 창을 열어 현재 값을 읽는지 확인합니다. README나 실행용 `.sh`만 변경된 경우에는 `git pull` 후 다음 실행부터 반영됩니다.

### 양팔과 데이터 경로

- **양팔·카메라 4대**는 [양팔 가이드](mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/README.md)의 실행 절차를 따릅니다. 저장소 루트에서 `mainOmx/src/cyclo_intelligence`로 이동한 뒤 가이드의 `tools/omx_dual_teleop/` 명령을 실행합니다. 다른 PC나 USB 포트를 사용하면 가이드의 `devices.json`에서 장치 매핑을 확인합니다.
- 녹화 원본, 변환 데이터셋, 모델은 기본적으로 `mainOmx/data/cyclo/workspace/` 아래 `rosbag2/`, `lerobot/`, `model/`에 저장됩니다. `mainOmx/.env`의 `OMX_DATA_DIR`로 호스트 위치를 바꿀 수 있습니다. 컨테이너에서는 `/workspace`로 보이며, 이 데이터와 모델은 팀에서 별도로 전달받습니다.

### 검증 상태 (2026-12-05, RTX 5070 Ti Laptop)

- Leader→Follower 추종: 관절 1·2·4·5는 오차 0.02 rad 이내, joint3은 0.075 rad 차이(원인 미확인).
- 그리퍼 값 부호가 Leader와 Follower에서 반대입니다. 의도된 변환인지 **UNVERIFIED**.
- Cyclo 로그의 Zenoh 라우터 연결 경고가 녹화·추론에 미치는 영향 **UNVERIFIED**.
- LeRobot 워커는 healthy이고 GPU를 인식합니다(PyTorch 2.11.0+cu128). 실제 학습·추론은 **NOT RUN**, 추론 명령이 로봇까지 전달되는지 **UNVERIFIED**.
- 추가 의존성: NVIDIA Container Toolkit 1.20.2 (Apache-2.0).

## OMX Dual (양팔) — Cyclo 웹 버튼으로 실행

양팔(L/R) 텔레옵과 추론을 Cyclo 웹 UI의 Home 탭 버튼으로 켜고 끕니다.

**처음 한 번 / `git pull` 받은 뒤** (저장소 루트에서)

```bash
mainOmx/scripts/cyclo_sync.sh        # omx_dual 로봇 설정 등록
mainOmx/scripts/cyclo_ui.sh deploy   # 패널이 들어간 UI 빌드·복사 (도커 이미지에는 원래 UI만 있음)
docker restart cyclo_intelligence    # 새 웹 API 적용
python3 mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/omx.py prepare   # 양팔 도구를 컨테이너에 복사
```

컨테이너를 새로 만든 뒤에도 위 명령을 다시 실행합니다. 다른 OpenRB 보드를 쓰면 `omx_dual_teleop/devices.json`의 시리얼 ID를 바꾼 뒤 `prepare`합니다.

**실행**

```bash
# 터미널 1 (먼저)
docker exec -it open_manipulator bash
zenohd
```

```bash
# 터미널 2
docker exec -it cyclo_intelligence bash
cyclo_intelligence
```

http://localhost:7080 → **Home → Robot Type Selection에서 `omx_dual` → Set Robot Type** → 아래 **OMX Dual Control** 패널의 버튼을 사용합니다.

**카메라 번호 지정** (새 PC에서 처음 한 번, 카메라 케이블을 옮겼을 때)

1. 패널에서 카메라를 끈 상태(**Cameras off**)로 **Camera assignment (this PC)** → **Detect cameras**
2. 우리 카메라(Innomaker, SNAP U2)만 미리보기와 함께 나옵니다. 사진을 보고 각각 camera1–4를 고릅니다(쓰지 않는 카메라는 **Not used**).
3. **Save assignment** → 이 PC에만 저장됩니다(`devices.local.json`, git에 올라가지 않음).

녹화할 때와 추론할 때 같은 번호가 같은 카메라여야 합니다. 같은 모델끼리 바꿔 꽂으면 자동으로 알 수 없으니 미리보기로 확인하세요([자세히](mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/README.md#카메라-번호-지정-pc를-바꿨거나-카메라-케이블을-옮겼을-때)).

- 컨테이너 오류가 나면 `docker start open_manipulator cyclo_intelligence`를 먼저 실행합니다.
- ACT 학습·추론에는 `docker start lerobot_server`도 필요합니다(`docker ps`에서 `(healthy)` 확인).
- 실물 팔을 연결한 상태의 패널 동작은 **NOT RUN — 검증 필요**입니다.

버튼 설명, 문제 해결, 터미널 명령으로 제어하는 방법은 [OMX Dual 가이드](mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/README.md)를 참고하세요.

### SmolVLA 학습 (OMX Dual)

1. Cyclo **Data Tools**에서 MCAP 녹화를 **LeRobot v3.0**으로 변환합니다(결과: `<workspace>/lerobot/<폴더>`).
   녹화할 때 **Task Instruction**을 꼭 입력합니다. SmolVLA는 지시문이 필요합니다.
2. `docker start lerobot_server` 후 저장소 루트에서 실행합니다.
   ```bash
   scripts/train_smolvla.sh omx_dual_task3_bimanual            # 기본 batch 16, 20000 step, 백그라운드
   scripts/train_smolvla.sh <폴더> --steps 30000 --batch 16 --name <이름>
   ```
   체크포인트는 `<workspace>/model/lerobot/<이름>`, 로그와 `*.provenance.json`(커밋·데이터셋 해시·이미지)은 그 옆에 저장됩니다.
   중지: `docker exec lerobot_server pkill -INT -f lerobot-train`.

Cyclo 학습 패널에서 정책만 `smolvla`로 고르면 LeRobot 0.6.1 기본값(`load_vlm_weights=false`) 때문에
고정된 VLM 백본이 사전학습 가중치 없이 학습됩니다. 스크립트는 `--policy.load_vlm_weights=true`로
SmolVLM2-500M 백본을 쓰고, 행동 헤드는 OMX Dual 12차원 상태·행동과 카메라 4대에 맞춰 새로 학습합니다.
`lerobot/smolvla_base`는 단일 팔 6차원·카메라 3대 구성이라 그대로 쓰지 않습니다.
확인(2026-12-07, RTX 5070 Ti Laptop 12 GB, 7 에피소드·8462 프레임): batch 8에서 GPU 4.16 GB, 약 2.3 step/s,
20 step 동안 loss 3.52 → 1.84. 기본 batch·step과 실제 작업 성공률, Cyclo 추론 연결은 **UNVERIFIED**입니다.
체크포인트는 컨테이너 root 소유로 저장되므로 지울 때는 `docker exec lerobot_server rm -rf /workspace/model/lerobot/<이름>`을 사용합니다.

## subOmx 시작 (teleop·카메라)

```bash
cd subOmx/src
cp config.example.env config.env   # 시리얼과 카메라 경로 입력
setup/get_sources.sh
sudo bash setup/install_system.sh  # apt 패키지·udev 규칙 설치, 기존 패키지를 바꿔야 하면 중단
rosdep install --from-paths ~/omx_ws/src --ignore-src --rosdistro jazzy -y
setup/build.sh
camera/start_cameras.sh
teleop/start_teleop.sh             # 모터가 켜집니다
```

로봇 없이 시험: `OMX_MOCK=1 OMX_DOMAIN=88 subOmx/src/teleop/start_teleop.sh`

- 종료하면 토크가 풀려 팔이 떨어질 수 있습니다. 일시정지는 비상정지가 아니며, 충돌 감지가 없고 1번 관절과 집게는 사실상 각도 제한이 없습니다.
- 집게 값(`G_*`)은 로봇 한 대에서 측정한 값이니 `subOmx/src/tools/grip_probe.py`로 다시 측정하세요. 속도 5.0 rad/s와 집게 닫힘 -0.10은 실물 검증 전입니다.
- ROBOTIS 소스는 포함하지 않으며 `get_sources.sh`가 공식 저장소에서 받습니다. 공식 제품 저장소가 아닙니다.

## MoveIt 2 Mock 검증

```bash
OMX_WS="$HOME/omx_ws" subOmx/src/moveit/check_mock.sh
```

공식 `open_manipulator_moveit_config`가 빌드된 작업공간이 필요합니다(별도 overlay면 `OMX_MOVEIT_OVERLAY` 지정). ROS 도메인 178에서 RViz 없이 Mock Follower로 관절·TCP 계획, FK·IK, 분리 실행, 장애물 충돌 판정을 확인합니다. `--check-cancel` 시험에서는 `ExecuteTrajectory`가 취소 요청 후에도 궤적을 완료했습니다.

## 로컬 관절 모니터

MoveIt 상태, Leader·Follower 관절값, 카메라를 한 화면에서 봅니다. 조작 녹화와 Excel/MP4 저장은 Cyclo(7080)와 별도로 OMX 모니터에서 제공합니다. 의존성을 설치한 뒤 `subOmx/src/monitor/start_monitor.sh`로 실행하고 `http://127.0.0.1:8765`에서 **레코딩**을 누릅니다. 양팔 설정과 설치 방법은 [모니터 가이드](Docs/Solbin/monitor/README.md)를 참고하세요.

바탕화면 **Sub_OMX** 등록, 녹화, 저장 위치와 영상 보존 기간은 [Sub_OMX 사용자 가이드](subOmx/src/문서/사용자_가이드.md)를 참고하세요.
