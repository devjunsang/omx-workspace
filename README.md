# omx-workspace

ROBOTIS OMX 리더–팔로워 원격 조작과 카메라 설정 (Ubuntu 24.04, ROS 2 Jazzy)

| 폴더 | 내용 |
|---|---|
| `Docs/guide` | 설정 가이드 (HTML, 브라우저로 열기) |
| `Docs/setup` | 소스 받기, 시스템 패키지·USB 권한, 빌드 |
| `Docs/teleop` | 원격 조작 (속도 제한, 데이터 끊김·걸림 감지, 집게 보정) |
| `Docs/camera` | USB 카메라 보기 |
| `Docs/tools` | 모터 ID ping, 방아쇠 값 측정 (읽기 전용) |

## 시작
```bash
cd Docs
cp config.example.env config.env   # 시리얼과 카메라 경로 입력
setup/get_sources.sh
sudo bash setup/install_system.sh  # 기존 패키지를 바꿔야 하면 중단합니다
rosdep install --from-paths ~/omx_ws/src --ignore-src --rosdistro jazzy -y
setup/build.sh
camera/start_cameras.sh
teleop/start_teleop.sh             # 모터가 켜집니다
```
로봇 없이 시험: `OMX_MOCK=1 OMX_DOMAIN=88 Docs/teleop/start_teleop.sh`

## 주의
- 실행하면 모터가 켜지고, **종료하면 토크가 풀려 팔이 떨어질 수 있습니다.** 팔로워를 받치고 전원을 바로 끌 수 있게 준비하세요.
- 일시정지는 비상정지가 아닙니다. 충돌 감지가 없고, 1번 관절과 집게는 사실상 각도 제한이 없습니다.
- 집게 값(`G_*`)은 특정 로봇 한 대에서 측정한 값입니다. `Docs/tools/grip_probe.py`로 다시 측정하세요.
- 속도 5.0 rad/s와 집게 닫힘 -0.10은 작성 시점에 실물 검증 전입니다.
- `setup/install_system.sh`는 apt-get update와 패키지 설치, udev 규칙 추가를 수행합니다.

ROBOTIS 소스는 포함하지 않으며 `get_sources.sh`가 공식 저장소에서 받습니다. 공식 제품 저장소가 아닙니다.
