# OMX 읽기 전용 모니터

Ubuntu 24.04의 ROS 2 Jazzy 시스템 Python으로 가상환경을 만듭니다. Isaac Sim Python과 분리합니다.

```bash
cd Docs/monitor
/usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r requirements.txt
OMX_DOMAIN=42 ./start_monitor.sh --record-dir "$HOME/omx-data/raw/telemetry"
```

브라우저에서 `http://127.0.0.1:8765`를 엽니다. `OMX_DOMAIN`은 현재 구동 중인 ROS 작업에 맞춥니다. 팀 teleop 기본값은 42이며 기존 바탕화면 OMX는 173입니다. 종료는 실행한 터미널에서 Ctrl+C입니다. `--record-dir`을 생략하면 브라우저에서만 볼 수 있습니다.

`GET /api/status`는 출처별 수신 상태와 경과 시간을 반환합니다. `/ws/telemetry`는 약 6.7 Hz로 최신 상태와 관절 표본을 보냅니다. 웹 화면에서 관절과 항목을 선택해 최근 30초를 비교합니다. 그래프는 관절·출처마다 최대 240표본을 보관하며 ROS 상태 수집과 CSV 기록은 화면 갱신 주기에 의존하지 않습니다. 브라우저 연결과 제어기 건강 상태는 별개입니다. 이름이 없거나 중복되는 ROS 메시지는 거절하고 건수를 상태에 표시합니다. CSV 파일은 UTC 시각과 순번으로 생성하며 기존 파일은 덮어쓰지 않습니다.

스키마 v1은 ROS 헤더의 원본 초·나노초와 수신 시스템 UTC를 별도로 기록합니다. OMX 회전 관절의 위치·속도·effort 단위는 각각 rad, rad/s, N·m입니다. effort의 실측 여부는 이 메시지에서 판단하지 않습니다. 필드 미제공, 배열 길이 불일치, NaN·Inf는 각각 표시하며 웹에서는 null, CSV에서는 빈 셀과 유효성 상태로 기록합니다. CSV는 수신한 유효 관절 메시지를 정규화한 관측 기록입니다. ROS 메시지 자체의 바이트 보존과 오류 메시지 원본 수집은 범위 밖입니다.

FastAPI 0.115.12(MIT)는 HTTP/WebSocket 앱, Uvicorn 0.34.2(BSD-3-Clause)는 로컬 ASGI 서버, websockets 15.0.1(BSD-3-Clause)는 WebSocket 전송에 사용합니다. Python 표준 라이브러리로 HTTP 서버를 직접 구성하는 대안도 있지만 WebSocket 구현과 검증을 별도로 유지해야 합니다. 설치 범위는 위 가상환경입니다. 배포 전에 의존성 보안·호환성 검토가 필요합니다.

격리된 로컬 ROS 도메인 179에서 모의 관절 발행, HTTP, WebSocket 재연결, 수신 중단, 유효성, CSV를 한 번에 확인하려면 ROS Jazzy 환경을 불러온 뒤 `.venv/bin/python check_mock.py`를 실행합니다.
