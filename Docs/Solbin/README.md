# Solbin OMX 개발 코드

코드는 저장소의 `subOmx/src/` 아래 기능별 폴더에 있습니다. 아래 경로와 명령은 `subOmx/src/` 기준입니다.

Ubuntu 24.04와 ROS 2 Jazzy용 OMX 작업을 모았습니다. 기본 실행기는 기존 OMX 패키지와 MoveIt 설정을 사용합니다.

| 폴더 | 내용 |
| --- | --- |
| `runtime`, `desktop` | 데스크톱 실행기, 장치 점검, RViz 없이 MoveIt 실행, 웹에서 Isaac Sim 수동 시작 및 전체 종료 |
| `monitor` | 핸드·탑뷰, 관절 상태·부하, 조작 녹화, 최고 부하를 표시한 Excel 및 영상 묶음, Mock 검증 |
| `hardware` | Follower 11–13의 읽기 전용 `Present Load` 설정 패치 |
| `isaac` | 관절 상태를 읽는 미러 확장, 계획 궤적 저장 예제 |
| `moveit`, `control` | 분리된 Mock 환경의 MoveIt 검증과 웹 제어 시험 |

## 실행

1. OMX와 MoveIt 의존성을 ROS 워크스페이스에 빌드합니다. `subOmx/src/config.example.env`를 `subOmx/src/config.env`로 복사하고 워크스페이스·포트·카메라·Isaac Sim 경로를 해당 PC에 맞춥니다. 카메라 설정 이름은 `front`와 `top`입니다.
2. `subOmx/src/`에서 `python3 -m venv --system-site-packages monitor/.venv`를 실행하고 `monitor/.venv/bin/python -m pip install -r monitor/requirements.txt -r monitor/requirements-report.txt`로 모니터 의존성을 설치합니다. 실제 카메라와 MP4 녹화에는 OpenCV도 필요합니다.
3. `bash runtime/run_omx.bash --desktop --mock`으로 격리된 환경에서 웹 화면을 확인합니다. 실물은 `--mock`을 제외하고 실행하며 시작 전 포트 점검과 터미널의 구동 확인을 거칩니다.
4. 실물 부하를 보려면 공식 `open_manipulator` 소스 루트에서 `hardware/follower-present-load.patch`를 적용하고 해당 패키지의 설치를 갱신합니다. 부하 패치는 Follower 11–13 XL430-W250용입니다. Follower 14–16 XL330-M288의 전류·전압·온도를 수집하려면 같은 소스 루트에서 `subOmx/src/hardware/follower-present-current.patch`도 적용한 뒤 설치를 갱신합니다.

웹의 **레코딩**은 첫 유의미한 Leader 목표 변화부터 기록하고 **정지** 시 영상·보고서 묶음을 만듭니다. **OMX 전체 종료**는 장치와 웹 리소스가 닫히면 실행 잠금을 해제합니다. 이전 세션의 보고서는 해당 세션의 기록 폴더에 별도로 저장됩니다.

Isaac Sim에서 사용할 `OMX_IsaacSim.usdc`와 메시 자산은 현지 환경에서 준비해야 합니다. `desktop`의 배치 스크립트는 기존 씬을 입력으로 받으며 68×48cm 상판과 상판 위 65.4cm 탑뷰를 정의합니다. 미러 확장은 관절 상태를 읽고 실물에 명령을 보내는 제어 경로와 분리되어 있습니다.

## 검증 범위

웹 레코딩과 일반 CSV·Excel 경로는 격리된 Mock에서 검증했습니다. 모터 부하는 ROBOTIS의 부호 있는 보고값과 웹의 절댓값 표시를 구분합니다. ROS의 관절 위치와 속도는 rad와 rad/s이며, 모터 부하와 토크는 각각 %와 N·m입니다. 설치 경로와 실물·Isaac Sim 동작은 대상 PC에서 확인합니다. 저장소에는 개인 장치 ID, 녹화물, 로그, 로컬 설정 파일 및 바이너리 장면을 포함하지 않습니다.
