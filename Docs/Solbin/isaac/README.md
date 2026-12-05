# MoveIt Mock 계획의 Isaac Sim 미리보기

코드 위치: `subOmx/src/isaac/`

로컬 Mock 도메인 181의 공식 MoveIt에서 계획만 요청해 궤적을 임시 파일로 저장합니다. 설치된 OMX 장면과 기존 미러의 관절 변환을 사용해 Follower 링크의 시간 샘플을 새 USD에 기록합니다. 최종 USD는 독립 파일이며 물리 동작을 비활성화한 기구학 미리보기입니다. Isaac Sim에서 열고 시간축을 이동해 계획 자세를 확인할 수 있습니다.

1. Mock 제어 세션을 연 상태에서 Jazzy 환경으로 내부 계획 파일을 만듭니다. `ROS_DOMAIN_ID=181 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST /usr/bin/python3 record_mock_plan.py /path/to/mock-plan.json`
2. 설치된 Isaac Sim과 호환되는 OpenUSD Python으로 `bake_usd_preview.py MOCK_PLAN_JSON SOURCE_OMX_USD EXISTING_OMX_MIRROR_PY OUTPUT_PREVIEW_USDC`를 실행합니다.
3. 별도 뷰에서 `OUTPUT_PREVIEW_USDC`를 열어 확인합니다. 원본 장면은 편집하지 않으며 새 파일의 메타데이터에 `MOCK_ONLY` 표시를 둡니다.

관절 이동 모양을 살피는 단계입니다. 물리 엔진에서의 궤적 추종, 충돌, 실물 비교는 별도 검증 항목입니다.

## 기본 ROS 브리지

이 PC의 데스크톱 Isaac Sim 실행기는 기존 ROS 2 워크스페이스 Python 경로를 격리한 다음 벤더의 설치 스크립트가 내장 Jazzy 라이브러리를 설정하도록 합니다. 이전 실행기의 `--no-ros-env`가 이 초기화를 건너뛰었습니다. 번들 Python 3.11로 로컬 Mock Leader·Follower 스트림을 각각 수신했습니다. Kit GUI 브리지 활성화 상태는 새 Isaac Sim 세션에서 확인합니다. [NVIDIA Isaac Sim 5.1 공식 ROS 2 설치 문서](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html)
