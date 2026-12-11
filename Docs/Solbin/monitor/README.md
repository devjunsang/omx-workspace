# OMX 읽기 전용 모니터

코드 위치: `subOmx/src/monitor/`

Ubuntu 24.04의 ROS 2 Jazzy 시스템 Python으로 가상환경을 만듭니다. Isaac Sim Python과 분리합니다.

```bash
cd subOmx/src/monitor
/usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r requirements.txt -r requirements-report.txt
OMX_DOMAIN=42 ./start_monitor.sh --record-dir "$HOME/omx-data/raw/telemetry"
```

브라우저에서 `http://127.0.0.1:8765`를 엽니다. `OMX_DOMAIN`은 현재 구동 중인 ROS 작업에 맞춥니다. 팀 teleop 기본값은 42이며 기존 바탕화면 OMX는 173입니다. 종료는 실행한 터미널에서 Ctrl+C입니다. `--record-dir`은 연속 CSV 기록 옵션입니다. `start_monitor.sh`는 **레코딩**과 정지 후 Excel/MP4 저장을 기본으로 제공합니다. OpenCV는 시스템 Python에서 `python3-opencv`가 필요합니다. 레코딩 의존성이 빠져 있으면 버튼 영역에 이유가 표시됩니다. 관찰만 하려면 `--no-session-recording`을 사용하세요.

`GET /api/status`는 출처별 수신 상태와 경과 시간을 반환합니다. `/ws/telemetry`는 약 6.7 Hz로 최신 상태와 관절 표본을 보냅니다. 웹 화면에서 관절과 항목을 선택해 최근 30초를 비교합니다. 그래프는 관절·출처마다 최대 240표본을 보관하며 ROS 상태 수집과 CSV 기록은 화면 갱신 주기에 의존하지 않습니다. 브라우저 연결과 제어기 건강 상태는 별개입니다. 이름이 없거나 중복되는 ROS 메시지는 거절하고 건수를 상태에 표시합니다. CSV 파일은 UTC 시각과 순번으로 생성하며 기존 파일은 덮어쓰지 않습니다.

스키마 v1은 ROS 헤더의 원본 초·나노초와 수신 시스템 UTC를 별도로 기록합니다. OMX 회전 관절의 위치·속도·effort 단위는 각각 rad, rad/s, N·m입니다. effort의 실측 여부는 이 메시지에서 판단하지 않습니다. 필드 미제공, 배열 길이 불일치, NaN·Inf는 각각 표시하며 웹에서는 null, CSV에서는 빈 셀과 유효성 상태로 기록합니다. CSV는 수신한 유효 관절 메시지를 정규화한 관측 기록입니다. ROS 메시지 자체의 바이트 보존과 오류 메시지 원본 수집은 범위 밖입니다.

FastAPI 0.115.12(MIT)는 HTTP/WebSocket 앱, Uvicorn 0.34.2(BSD-3-Clause)는 로컬 ASGI 서버, websockets 15.0.1(BSD-3-Clause)는 WebSocket 전송에 사용합니다. Python 표준 라이브러리로 HTTP 서버를 직접 구성하는 대안도 있지만 WebSocket 구현과 검증을 별도로 유지해야 합니다. 설치 범위는 위 가상환경입니다. 배포 전에 의존성 보안·호환성 검토가 필요합니다.

격리된 로컬 ROS 도메인 179에서 모의 관절 발행, HTTP, WebSocket 재연결, 수신 중단, 유효성, CSV를 한 번에 확인하려면 ROS Jazzy 환경을 불러온 뒤 `.venv/bin/python check_mock.py`를 실행합니다.

## 장비 없이 MoveIt과 전체 화면 보기

기존 OMX ROS 작업공간과 공식 MoveIt 설정이 빌드되어 있어야 합니다. 별도 overlay를 사용한다면 `OMX_MOVEIT_OVERLAY`도 지정합니다. 모의 카메라 생성에는 Ubuntu 패키지 `python3-opencv`가 필요합니다. 이 PC의 OpenCV 4.6.0(Apache-2.0)과 패키지가 사용하는 NumPy로 확인했습니다. OpenCV는 팀의 USB 카메라 도구에도 쓰이며, V4L2 또는 FFmpeg를 직접 사용하는 대안에는 별도의 JPEG 처리와 재연결 구현이 필요합니다. 카메라를 사용하지 않는 기존 상태 화면에서는 OpenCV를 불러오지 않습니다.

```bash
OMX_WS="$HOME/omx_ws" ./start_demo.sh
```

브라우저에서 `http://127.0.0.1:8765`를 엽니다. 데모는 사용 중인 로컬 ROS 도메인 178을 감지하면 중단합니다. 정상 실행 시 공식 Mock Follower와 RViz 없는 MoveIt을 띄우며, 브라우저에는 Mock 관절 피드백과 두 가지 **MOCK_ONLY** JPEG가 표시됩니다. Mock 영상은 프레임 표시 시험용이며 물리 시뮬레이션과 동기화되지 않습니다. Leader를 따로 기동하지 않으므로 Leader 데이터 대기 표시는 정상입니다.

MoveIt 배지는 기존 표준 `/query_planner_interface` 서비스의 실제 응답 유무를 표시합니다. 관절값은 기존 JointState에서 옵니다. 양쪽과 비교용 카메라를 독립적으로 검증할 수 있으며, 이 UI에는 이동 명령 기능이 없습니다.

## USB 핸드·탑뷰 지정

실물 상태 화면은 `subOmx/src/config.env` 또는 실행 환경의 기존 `OMX_CAMERAS` 설정을 읽습니다. 물리 위치를 확인한 뒤 명칭을 `front`와 `top`으로 지정합니다. 기존 별도 카메라 프로그램은 실행을 종료해 동일 장치 중복 점유를 피합니다.

```bash
OMX_CAMERAS='front=/dev/v4l/by-id/<핸드 장치>;top=/dev/v4l/by-id/<탑뷰 장치>' \
OMX_DOMAIN=173 ./start_monitor.sh
```

이름은 대소문자를 구별하지 않습니다. 경로나 장치가 미확정이면 해당 카메라는 신호 없음으로 표시됩니다. 화면은 루프백 주소에만 제공되며 이미지는 파일로 저장하지 않습니다. 기존 `GET /api/status`와 `/ws/telemetry`에 실행 모드(`mode`)와 MoveIt 상태(`moveit`)를 추가합니다. `GET /api/cameras/front`와 `/api/cameras/top`은 최신 JPEG를 반환하며, 유효한 프레임이 없으면 503입니다. 기존 CSV 필드와 스키마 버전은 동일합니다.

데모를 실행한 상태에서 다른 터미널로 `.venv/bin/python check_demo.py`를 실행하면 HTTP 화면, MoveIt 서비스 응답, Follower의 5개 관절 위치, 서로 다른 JPEG 두 장을 재검증할 수 있습니다. 데모와 모니터의 기본 포트는 8765입니다. 다른 포트를 사용했다면 양쪽에 동일한 `--port`를 지정합니다.

## 실시간 모터 부하

웹 표와 최근 30초 그래프에는 `부하 크기 (%)`를 표시합니다. 실물 Follower의 XL430-W250(ID 11–13)이 제공하는 `Present Load`를 기존 `/dynamic_joint_states`에서 구독합니다. 모터가 추정한 부하의 부호는 방향을 나타내며, 표의 값에 마우스를 올리면 부호를 포함한 값을 확인할 수 있습니다. WebSocket의 `follower_load_percent`는 최근에 수신한 유효한 값과 부호를 보존합니다. Leader, Follower의 XL330 관절, 부하 정보가 없는 세션은 부하 열에 `미제공`으로 표시됩니다. Follower Joint 4·5와 그리퍼의 XL330 전류는 별도 열에 mA로 표시합니다. 기존 CSV 및 Excel 기록에는 부하 필드가 추가되지 않습니다.

## Excel 보고서

### 조작 레코딩

바탕화면 OMX의 웹 화면에서 **레코딩**을 누르면 Leader의 기존 `/leader/joint_trajectory`를 기다립니다. 첫 목표값을 기준으로 기억하고, 관절 이름으로 대조한 목표 위치가 0.01 rad 이상 바뀌면 처음 바뀐 명령부터 기록합니다. 이미 수신한 최신 목표값이 있으면 그 값을 기준으로 사용합니다. 로봇은 기존 방식으로 조작합니다.

**정지**를 누르면 실행 로그의 `recordings/session_*` 안에 보고서, 영상과 원본 시계열을 저장합니다. 원본에는 목표 명령, 관절 상태와 부하의 ROS 시각, 수신 경과 시간, 카메라의 수신 경과 시간과 영상 위치가 들어갑니다. 카메라에 640×480 MJPEG 30 FPS를 요청하고 수신 프레임을 별도로 제한하지 않습니다. 미리보기는 최대 30 FPS로 갱신하고, 녹화 MP4는 30 FPS로 저장합니다. 실제 프레임의 수신 시각과 영상 위치는 `frames.jsonl`과 XLSX의 숨겨진 시간축 데이터에 저장됩니다.

웹에서 **영상·보고서 묶음**을 내려받아 압축을 푼 뒤 `report.xlsx`를 열면 보고서의 상대 영상 링크가 유지됩니다. 전체 영상 링크는 기본 영상 플레이어에서 열립니다. 데스크톱 종료 시 진행 중인 조작 레코딩도 정리합니다.


Sub_OMX 실행기는 저장소 안의 `subOmx/src/보고서`와 `부하 영상`, `원본 기록` 폴더를 자동 생성합니다. 한국 시간 기준으로 녹화를 시작한 날짜를 사용합니다. 예를 들어 첫 번째 보고서는 `보고서/26/12/05/act_1.xlsx`, 원본 영상은 `보고서/부하 영상/26/12/05/act_1/hand.mp4` 및 `top.mp4`에 저장합니다. `OMX_REPORT_LIBRARY`로 루트 경로를 바꿀 수 있습니다.

첫 시트 **종합 보고**에서 노란 셀 E5에 경과 시간을 초 단위로 입력하면 가장 가까운 표본의 수치와 그래프의 세로선이 갱신됩니다. 부하 피크가 있으면 해당 시점부터 열리고, 카메라 카드에 피크에 가장 가까운 프레임과 시간차를 표시합니다. 미리보기와 **MP4 재생**은 원본 영상을 엽니다. 상세 시트 상단의 범례에는 단위, 부호와 기록 기준을 설명합니다.

### VLC와 시간 탐색 동기화

Ubuntu에서 VLC와 배포판의 `xdg-utils`, 그리고 `/opt/libreoffice*/program/python`을 제공하는 LibreOffice 설치본을 준비합니다. 저장소 루트에서 `bash subOmx/src/monitor/vlc_sync/install.sh`을 실행하면 이 사용자의 MP4 열기 동작을 등록합니다. 보고서의 영상 링크를 열면 VLC가 시작되고 LibreOffice Calc에서 **종합 보고**가 재생 위치를 따라갑니다. 기존 보고서의 **시간 탐색** 시트와 일반 MP4 열기도 지원합니다.

기본 앱만 VLC로 되돌리려면 `xdg-mime default vlc.desktop video/mp4`를 실행합니다.

### 기본 CSV 변환

기존 CSV v1을 한 번 읽어 Excel의 요약 및 소스·관절별 상세 시트로 변환합니다. 요약에는 유효·제외 건수와 유효한 값의 최솟값·최댓값·평균이 들어갑니다. 위치가 있는 관절 시트에는 수신 상대 시간 기준 그래프를 넣습니다. ROS 및 수신 시각의 원본 숫자는 Excel의 자릿수 손실을 막기 위해 텍스트로 보존합니다. CSV에 없는 목표·전류·토크 추정치를 계산하지 않습니다. 예상보다 큰 입력이 Excel 시트 행 한도를 넘으면 오류를 표시하고 원본 CSV를 보존합니다.

```bash
.venv/bin/python -m pip install -r requirements-report.txt
./start_monitor.sh --record-dir "$HOME/omx-data/raw/telemetry" --report-dir "$HOME/omx-data/reports"
# 또는 이미 종료된 기록을 변환
.venv/bin/python report.py /path/to/telemetry.csv "$HOME/omx-data/reports"
```

`--report-dir`을 지정한 기록은 Ctrl+C로 정상 종료한 뒤 Excel로 내보냅니다. 동일 이름의 Excel이 있으면 순번을 붙입니다. XlsxWriter 3.2.5(BSD-2-Clause)는 보고서 옵션에서만 사용합니다. 대안인 기존 CSV 직접 열기는 의존성이 추가되지 않지만 통계와 그래프를 자동 생성하지 않습니다. 가상환경에만 설치합니다.

`.venv/bin/python check_report.py`로 파일, 수치, 원본 보존을 확인할 수 있습니다. ROS Jazzy 환경에서는 `.venv/bin/python check_mock.py --check-report`로 기록 종료 후 자동 생성까지 검증합니다.

웹에서 핸드 카메라로 표시되는 기존 슬롯의 설정 키와 JPEG 주소는 호환성을 위해 `front`를 사용합니다. 탑뷰는 `top`입니다. 장치 번호가 바뀌어도 다시 연결될 수 있도록 `/dev/v4l/by-id/…-video-index0`를 지정합니다.

### Follower 전류와 팔 끝 위치

종합 보고의 전류 그래프는 Joint 4·5와 그리퍼의 기록 부호를 표시합니다.
팔 끝 좌표는 각 팔의 베이스 `link0`를 기준으로 한 `end_effector_link`의 XYZ(mm)이며,
부하 그래프는 크기(%)를 표시합니다. 탐색 지점에 값이 없으면 해당 칸을 비워 둡니다.

### Left·Right 양팔 Excel 레코딩

Cyclo의 `Record` 화면은 MCAP을 저장합니다. Excel과 MP4 묶음은 OMX
모니터의 **레코딩** 화면에서 생성합니다. OMX 데스크톱 실행기나 `subOmx/src/monitor/start_monitor.sh`를 실행하고
`http://127.0.0.1:8765`(직접 실행 기본 주소)에서 **레코딩**을 사용합니다.
`--session-record-dir`으로 원본 저장 위치를 바꿀 수 있습니다.

양팔 teleop은 기존 방식으로 시작하고, 같은 ROS 환경에서 모니터만 별도로
실행합니다. 듀얼 설정의 ROS 도메인 30, `rmw_zenoh_cpp`, 같은 Zenoh
라우터가 필요합니다. 아래 두 환경 변수에는 실제 왼쪽·오른쪽 핸드 카메라의
`/omx/cameras/cameraN/image_raw/compressed` 토픽을 각각 지정합니다.
카메라 번호와 손의 매핑은 실제 프리뷰로 확인하세요.

```bash
OMX_DOMAIN=30 RMW_IMPLEMENTATION=rmw_zenoh_cpp \
  subOmx/src/monitor/start_monitor.sh --dual \
  --left-hand-topic "${OMX_LEFT_HAND_TOPIC:?왼쪽 핸드 토픽 지정}" \
  --right-hand-topic "${OMX_RIGHT_HAND_TOPIC:?오른쪽 핸드 토픽 지정}"
```

브라우저의 `http://127.0.0.1:8765`에서 Left·Right 수신 상태와 두 핸드
프리뷰를 확인한 뒤 **레코딩**을 누릅니다. 어느 쪽이 먼저 조작되어도
같은 세션에 왼쪽·오른쪽 명령과 관절 상태를 기록합니다.
기본 원본 저장 위치는 `subOmx/src/보고서/원본 기록`, 보고서 위치는
`subOmx/src/보고서`입니다. 영상은 보고서 생성 72시간 후 자동 정리됩니다. 부하·전류는 각 Follower의
`dynamic_joint_states`에 해당 읽기 인터페이스가 발행될 때만 기록합니다.

### Isaac Sim 수동 조작 보고서

1. OMX 양팔 장면을 연 뒤 Isaac Sim의 Script Editor에서 아래 코드를 실행합니다. 장면을 재생하면 양팔 관절 상태와 좌·우 핸드 카메라, 탑뷰 카메라가 로컬 ROS 도메인 177에 발행됩니다.

   ```python
   import runpy
   from pathlib import Path
   runpy.run_path(str(Path.home() / "omx-workspace/subOmx/src/isaac/sim_report_capture.py"))
   ```

2. 저장소 루트에서 `subOmx/src/monitor/start_isaac_report.sh`을 실행합니다. 기존 모니터용 가상환경이나 `OMX_MONITOR_PYTHON`을 사용합니다. 시뮬레이션 녹화에서는 **레코딩**을 누르면 즉시 시작합니다.
3. Isaac Sim의 **OMX 수동 조작 및 녹화** 패널에서 관절 각도(도)를 입력하고 **적용**한 뒤 Sub_OMX 화면에서 **정지**를 누릅니다. 보고서 보관함에 `(아이작심)act_1.xlsx` 형식으로 저장되며 각 카메라 MP4를 종합 보고에서 열 수 있습니다. 실물 녹화는 `(실물)act_1.xlsx` 형식입니다. 시뮬레이션에는 실물 모터 부하와 전류가 기록되지 않습니다.

시뮬레이션 녹화는 양팔 관절과 좌·우 핸드 근접 카메라 및 탑뷰가 수신된 뒤 시작할 수 있습니다.
보고서는 관절 각도(rad), 팔 끝 좌표(mm), PhysX 모델이 계산한 관절 토크 추정값(N·m)을 표시합니다.
영상과 함께 내려받으려면 **영상·보고서 묶음**을 사용합니다. 압축을 풀고 Calc에서 엑셀을 열면,
설치된 VLC 동기화 도구가 각 영상의 프레임 시각에 맞춰 그래프의 세로선을 이동합니다.
