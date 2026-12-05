# omx-workspace

ROBOTIS OMX 리더–팔로워 원격 조작과 카메라 설정 (Ubuntu 24.04, ROS 2 Jazzy)

## 폴더 구조

```
omx-workspace/
├── Docs/                 문서 (GitHub 작성자별)
│   ├── devjunsang/       설정 가이드 HTML
│   └── Solbin/           Solbin 작업 설명 (runtime·monitor·control·desktop·isaac)
├── mainOmx/              ROBOTIS 공식 패키지 기반 환경 (컨테이너)
│   ├── .env.example      PC별 설정 예시 (.env로 복사)
│   ├── scripts/
│   │   ├── setup.sh          처음 설치: 서브모듈, 데이터 폴더, Zenoh 캐시
│   │   ├── check.sh          정적 점검 (컨테이너·하드웨어 사용 안 함)
│   │   ├── open_manipulator.sh  OpenManipulator 컨테이너 시작·진입·정지
│   │   ├── cyclo.sh          Cyclo Intelligence 컨테이너 (UI, LeRobot 정책)
│   │   ├── cyclo_ui.sh       Cyclo 웹 UI 빌드·배포
│   │   ├── cyclo_sync.sh     컨테이너를 새로 만든 뒤 수정 사항 반영 (omx_dual 등록, UI 복사)
│   │   ├── migrate_data.sh   기존 체크아웃의 데이터를 OMX_DATA_DIR로 이전
│   │   └── lib.sh            공용 함수 (직접 실행하지 않음)
│   └── src/
│       ├── open_manipulator/    ROBOTIS-GIT/open_manipulator (git subtree)
│       └── cyclo_intelligence/  ROBOTIS-GIT/cyclo_intelligence (git subtree)
└── subOmx/
    └── src/              코드 (기능별)
        ├── config.example.env
        ├── setup/            소스 받기, 시스템 패키지·USB 권한, 빌드
        ├── teleop/           원격 조작 (속도 제한, 데이터 끊김·걸림 감지, 집게 보정)
        ├── camera/           USB 카메라 보기
        ├── tools/            모터 ID ping, 방아쇠 값 측정 (읽기 전용)
        ├── moveit/           MoveIt 2 Mock 실행·검증
        ├── runtime/          데스크톱 실행기, 포트 점검, Isaac Sim 실행
        ├── desktop/          대시보드 실행, RViz 없는 MoveIt, Isaac 장면 배치
        ├── monitor/          웹 모니터 (관절·부하·카메라, 녹화, 보고서)
        ├── control/          Mock 웹 제어 시험
        ├── isaac/            Isaac Sim 미러 확장, 계획 궤적 저장
        └── hardware/         Follower Present Load 패치
```

`mainOmx/src/cyclo_intelligence`의 외부 정책 저장소(LeRobot, GR00T 등)는 루트 `.gitmodules`의 서브모듈입니다. 클론만으로는 받아지지 않으니 `mainOmx/scripts/setup.sh`로 받습니다.

문서는 `Docs/<작성자>/` 아래에 둡니다. `subOmx/src/control/index.html`, `subOmx/src/monitor/index.html`은 코드가 띄우는 웹 화면이라 `subOmx/src/`에 있습니다.

## subOmx 시작 (teleop·카메라)
```bash
cd subOmx/src
cp config.example.env config.env   # 시리얼과 카메라 경로 입력
setup/get_sources.sh
sudo bash setup/install_system.sh  # 기존 패키지를 바꿔야 하면 중단합니다
rosdep install --from-paths ~/omx_ws/src --ignore-src --rosdistro jazzy -y
setup/build.sh
camera/start_cameras.sh
teleop/start_teleop.sh             # 모터가 켜집니다
```
로봇 없이 시험: `OMX_MOCK=1 OMX_DOMAIN=88 subOmx/src/teleop/start_teleop.sh`

## 주의
- 실행하면 모터가 켜지고, **종료하면 토크가 풀려 팔이 떨어질 수 있습니다.** 팔로워를 받치고 전원을 바로 끌 수 있게 준비하세요.
- 일시정지는 비상정지가 아닙니다. 충돌 감지가 없고, 1번 관절과 집게는 사실상 각도 제한이 없습니다.
- 집게 값(`G_*`)은 특정 로봇 한 대에서 측정한 값입니다. `subOmx/src/tools/grip_probe.py`로 다시 측정하세요.
- 속도 5.0 rad/s와 집게 닫힘 -0.10은 작성 시점에 실물 검증 전입니다.
- `setup/install_system.sh`는 apt-get update와 패키지 설치, udev 규칙 추가를 수행합니다.

ROBOTIS 소스는 포함하지 않으며 `get_sources.sh`가 공식 저장소에서 받습니다. 공식 제품 저장소가 아닙니다.

## mainOmx 시작 (OpenManipulator + Cyclo Intelligence)

ROBOTIS 공식 컨테이너로 OMX Leader·Follower를 연결하고 Cyclo Intelligence 웹 UI와 LeRobot 워커를 실행합니다. 모든 명령은 저장소 루트에서 실행합니다.

### 0. 처음 한 번: GPU 컨테이너 준비

LeRobot 워커는 docker의 NVIDIA 런타임이 필요합니다. `docker info | grep -i runtimes`에 `nvidia`가 없으면 설치합니다.

```bash
# NVIDIA Container Toolkit (공식 저장소)
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
  | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -fsSL https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
  | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
  | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt-get update && sudo apt-get install -y nvidia-container-toolkit

# docker에 nvidia 런타임 등록, CDI 장치 정의 생성
sudo nvidia-ctk runtime configure --runtime=docker
sudo nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml
```

`/etc/docker/daemon.json`에 `"live-restore": true`를 추가하고 `sudo systemctl reload docker`를 먼저 실행합니다. 그다음 `sudo systemctl restart docker`를 실행하면, 로봇 컨테이너가 실행 중이어도 꺼지지 않습니다. 확인 명령은 `docker run --rm --gpus all ubuntu:24.04 nvidia-smi -L`입니다.

### 1. 포트 확인과 설정 파일

```bash
ls -l /dev/serial/by-id/      # OpenRB-150 두 개
cp mainOmx/.env.example mainOmx/.env
```

어느 보드가 Leader인지는 모터 ID로 구분합니다(읽기 전용 ping, 토크를 켜지 않음). Leader는 ID 1~6, Follower는 ID 11~16입니다.

```bash
source /opt/ros/jazzy/setup.bash && source ~/omx_ws/install/local_setup.bash
OMX_LEADER_PORT=/dev/serial/by-id/<보드> OMX_FOLLOWER_PORT=/dev/serial/by-id/<보드> \
  python3 subOmx/src/runtime/check_omx_ports.py
```

`mainOmx/.env`에 `OMX_LEADER_PORT`, `OMX_FOLLOWER_PORT`(by-id 경로)를 적습니다. RTX 50 계열 GPU라면 `GPU_ARCH=blackwell`도 적습니다.

### 2. 설치와 점검

```bash
mainOmx/scripts/setup.sh      # 필수 서브모듈(lerobot, zenoh SDK), 데이터 폴더, Zenoh 캐시
mainOmx/scripts/check.sh      # 정적 점검 (컨테이너·하드웨어 사용 안 함)
```

### 3. OpenManipulator 컨테이너와 로봇 연결

```bash
mainOmx/scripts/open_manipulator.sh start
```

`start`는 FTDI(U2D2)용 udev 규칙을 쓰려고 sudo를 요구합니다. OpenRB-150(`ttyACM`)만 쓴다면 아래처럼 compose만 직접 실행해도 됩니다.

```bash
bash -c 'source mainOmx/scripts/lib.sh && omx_load_env && \
  docker compose -f "$OM_DIR/docker/docker-compose.yml" up -d'
```

Follower를 먼저 켜고 컨트롤러가 활성화된 것을 확인한 뒤 Leader를 켭니다.

```bash
docker exec -d open_manipulator bash -c 'source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; \
  exec ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py > /tmp/follower.log 2>&1'
docker exec open_manipulator grep "activated arm_controller" /tmp/follower.log

docker exec -d open_manipulator bash -c 'source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; \
  exec ros2 launch open_manipulator_bringup omx_l_leader_ai.launch.py > /tmp/leader.log 2>&1'
```

> **주의:** Leader를 켜는 순간 Follower가 Leader 자세로 **속도 제한 없이** 움직입니다. 공식 Follower 컨트롤러가 `/leader/joint_trajectory`를 직접 받기 때문입니다. 두 팔을 비슷한 자세로 두고 Follower 주변을 비운 뒤, 전원을 바로 끌 수 있게 준비하세요. 이 경로는 `AGENTS.md` §8의 Control Manager·안전 계층을 거치지 않습니다.

연결 확인:

```bash
docker exec open_manipulator bash -c 'source /opt/ros/jazzy/setup.bash; \
  ros2 topic echo --once /leader/joint_states --field position; ros2 topic echo --once /joint_states --field position'
```

### 4. Cyclo Intelligence

```bash
mainOmx/scripts/cyclo.sh start     # 웹 UI: http://localhost:7080
mainOmx/scripts/cyclo.sh status
```

자동으로 켜지는 서비스는 `nginx`, `supervisor_api`, `s6-agent`뿐입니다. `orchestrator`, `cyclo_data`, `bt_node`는 웹 UI에서 작업을 시작할 때 켜집니다.

#### 4-1. 우리 수정 사항 반영 (UI·`omx_dual`)

이미지(`robotis/cyclo-intelligence:1.5.1`)에는 **원본 UI와 원본 로봇 설정**만 들어 있습니다. 카메라 설정, 양팔 화면, 재생 수정 같은 우리 UI와 로봇 타입 `omx_dual`은 아래 두 명령을 실행해야 나타납니다.

```bash
mainOmx/scripts/cyclo_ui.sh build   # 수정한 UI 빌드 (처음 한 번 npm 설치로 몇 분, 약 700 MB)
mainOmx/scripts/cyclo_sync.sh       # omx_dual 등록 + UI 복사 + Cyclo 서비스 재시작
```

브라우저에서 **Ctrl+Shift+R**로 새로고침한 뒤 로봇 타입에 `omx_dual`이 보이면 정상입니다.

- `docker stop` / `docker start`만 했다면 반영 결과가 유지되니 다시 실행할 필요가 없습니다.
- 컨테이너를 **새로 만든 경우**(`cyclo.sh start`, `docker compose up`)에는 `cyclo_sync.sh`를 다시 실행합니다.
- UI 소스(`orchestrator/ui/src`)를 고쳤다면 `cyclo_ui.sh build` 후 `cyclo_sync.sh`를 실행합니다.
- 두 명령 모두 모터를 켜지 않습니다.

#### 4-2. 양팔(omx_dual) 실행

양팔·카메라 4대 장치 매핑은 `mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/devices.json`에 있습니다. 시리얼 ID는 로봇 보드 기준이라 같은 로봇이면 그대로 쓰지만, 카메라는 **USB 포트 위치(by-path)** 기준이라 PC나 꽂는 포트가 다르면 이 파일을 고쳐야 합니다. 자세한 내용은 같은 폴더의 `README.md`를 참고하세요.

**터미널 1 — 컨테이너 시작 + 양팔 Teleoperation** (양팔 주변을 비우고 안전하게 지지한 상태에서 실행)

```bash
docker start open_manipulator cyclo_intelligence
python3 mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/omx.py prepare
python3 mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/omx.py start both --armed   # 모터가 켜집니다
```

Zenoh Router가 없으면 자동으로 시작됩니다.

**터미널 2 — 카메라 4대**

```bash
python3 mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/omx.py start cameras
```

**터미널 3 — Cyclo Intelligence**

```bash
docker exec cyclo_intelligence /command/s6-rc -u change cyclo_intelligence
```

브라우저에서 http://localhost:7080 접속 → 로봇 타입 **`omx_dual`** 선택.

**종료** (팔이 처질 수 있으니 먼저 안전하게 지지)

```bash
python3 mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/omx.py stop both
python3 mainOmx/src/cyclo_intelligence/tools/omx_dual_teleop/omx.py stop cameras
docker stop open_manipulator cyclo_intelligence
```

한쪽만 끄려면 `stop left`, `stop right`, `stop cameras`, 또는 `docker stop cyclo_intelligence`를 사용합니다.

#### 4-3. 데이터와 모델은 Git에 없음

학습 데이터(MCAP, LeRobot Dataset)와 ACT 모델은 저장소에 포함되지 않습니다. `mainOmx/data/`(기본 위치, `.env`의 `OMX_DATA_DIR`로 변경)에 두며, 컨테이너 안에서는 `/workspace`로 보입니다.

```text
mainOmx/data/cyclo/workspace/
├── rosbag2/   녹화 원본 (MCAP)
├── lerobot/   변환된 LeRobot Dataset
└── model/     학습된 정책 (예: act_strawberry_baseline_v2)
```

다른 PC의 데이터가 필요하면 이 폴더를 직접 복사하거나, 팀 Hugging Face 저장소가 정해지면 그곳에서 받습니다.

### 5. LeRobot 워커 (ACT 학습·추론)

AI 정책을 학습하거나 추론할 때만 필요합니다. 로봇 연결, 원격 조작, 데이터 녹화에는 필요 없습니다.

```bash
mainOmx/scripts/cyclo.sh start-lerobot   # 이미지가 없으면 로컬에서 빌드
docker exec lerobot_server nvidia-smi -L # GPU 확인
```

워커 이미지(`robotis/lerobot-zenoh:1.4.2-amd64`, 약 15.7 GB)는 배포되지 않아 처음 한 번은 로컬에서 빌드합니다. 베이스 이미지(`nvcr.io/nvidia/pytorch:24.12-py3`) 다운로드를 포함해 수십 분이 걸립니다. `GPU_ARCH=blackwell`이면 PyTorch nightly(cu128)를 설치합니다.

### 종료

```bash
# Follower를 손으로 받친 뒤 실행 (토크가 풀려 팔이 떨어질 수 있음)
mainOmx/scripts/open_manipulator.sh stop
mainOmx/scripts/cyclo.sh stop
```

컨테이너는 `restart: always`라서 PC를 재부팅하면 다시 켜집니다. 로봇 launch는 자동으로 다시 켜지지 않습니다.

### 검증 상태 (2026-12-05, RTX 5070 Ti Laptop, Ubuntu 24.04)

- Leader→Follower 추종: 관절 1·2·4·5는 오차 0.02 rad 이내였습니다. joint3은 0.075 rad 차이가 있었습니다(중력에 의한 처짐인지, 측정 순간 움직이던 중이었는지 미확인).
- 그리퍼: Leader와 Follower 값의 부호가 반대입니다. 의도된 변환인지 **UNVERIFIED**입니다.
- Cyclo 로그에 Zenoh 라우터 연결 경고가 있습니다. 녹화·추론 기능에 미치는 영향은 **UNVERIFIED**입니다.
- LeRobot 워커: `lerobot_server`가 healthy 상태이고, 컨테이너 안에서 GPU를 인식합니다(PyTorch 2.11.0+cu128, `sm_120` 포함). 실제 학습·추론은 **NOT RUN**입니다.
- 워커는 `ROS_DOMAIN_ID=30`, `rmw_zenoh_cpp`로 동작하고, `open_manipulator`는 기본 설정입니다. 추론 명령이 로봇까지 전달되는지는 **UNVERIFIED**입니다.
- 추가한 의존성: NVIDIA Container Toolkit 1.20.2 (Apache-2.0, NVIDIA 공식 apt 저장소). LeRobot 워커 GPU 사용에 필요합니다.

## MoveIt 2 Mock 검증

빌드한 OMX 작업공간에 공식 `open_manipulator_moveit_config` 패키지가 있을 때 실행합니다.

```bash
OMX_WS="$HOME/omx_ws" subOmx/src/moveit/check_mock.sh
```

별도 overlay에 MoveIt 설정을 빌드했다면 `OMX_MOVEIT_OVERLAY`에 해당 작업공간을 지정합니다.
스크립트는 로컬 ROS 도메인 178에서 RViz 없이 Mock Follower를 시작합니다.
관절과 TCP 위치 계획, FK·IK, 분리 실행, 장애물 충돌 판정을 확인합니다.
`--check-cancel`은 Mock 실행 취소 재현용입니다. 현재까지 별도 시험에서는
`ExecuteTrajectory`가 취소 요청 후에도 궤적을 완료했습니다.

## 로컬 관절 모니터

MoveIt 응답 상태, Leader·Follower의 관절값, 정면·탑뷰 카메라를 한 화면에서 확인합니다. 하드웨어 없이 실행하는 데모와 CSV 기록은 [모니터 가이드](Docs/Solbin/monitor/README.md)를 참고하세요.
