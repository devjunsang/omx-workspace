# mainOmx 수동 실행 절차

`scripts/setup_mainomx.sh`와 `scripts/start_mainomx.sh`가 대신 해 주는 단계를 하나씩 직접 실행하는 방법입니다. 스크립트가 실패했을 때 원인을 찾는 데 씁니다. README의 "처음 한 번" 준비(GPU, 포트)를 마친 뒤 진행합니다. 모든 명령은 저장소 루트에서 실행합니다.

## 0. GPU 컨테이너 준비 (처음 한 번)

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

## 1. 설치와 점검

```bash
mainOmx/scripts/setup.sh      # 필수 서브모듈(lerobot, zenoh SDK), 데이터 폴더, Zenoh 캐시
mainOmx/scripts/check.sh      # 정적 점검 (컨테이너·하드웨어 사용 안 함)
```

## 2. OpenManipulator 컨테이너와 로봇 연결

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

## 3. Cyclo Intelligence

```bash
mainOmx/scripts/cyclo.sh start     # 웹 UI: http://localhost:7080
mainOmx/scripts/cyclo.sh status
```

자동으로 켜지는 서비스는 `nginx`, `supervisor_api`, `s6-agent`뿐입니다. `orchestrator`, `cyclo_data`, `bt_node`는 웹 UI에서 작업을 시작할 때 켜집니다.

## 4. LeRobot 워커 (ACT 학습·추론)

AI 정책을 학습하거나 추론할 때만 필요합니다. 로봇 연결, 원격 조작, 데이터 녹화에는 필요 없습니다.

```bash
mainOmx/scripts/cyclo.sh start-lerobot   # 이미지가 없으면 로컬에서 빌드
docker exec lerobot_server nvidia-smi -L # GPU 확인
```

워커 이미지(`robotis/lerobot-zenoh:1.4.2-amd64`, 약 47 GB)는 배포되지 않아 처음 한 번은 로컬에서 빌드합니다. 베이스 이미지(`nvcr.io/nvidia/pytorch:24.12-py3`) 다운로드를 포함해 수십 분이 걸립니다. `GPU_ARCH=blackwell`이면 PyTorch nightly(cu128)를 설치합니다.

## 종료

```bash
# Follower를 손으로 받친 뒤 실행 (토크가 풀려 팔이 떨어질 수 있음)
mainOmx/scripts/open_manipulator.sh stop
mainOmx/scripts/cyclo.sh stop
```

컨테이너는 `restart: always`라서 PC를 재부팅하면 다시 켜집니다. 로봇 launch는 자동으로 다시 켜지지 않습니다.

