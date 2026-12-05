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

## 시작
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
