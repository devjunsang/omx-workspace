# OMX 로컬 Mock 제어

코드 위치: `subOmx/src/control/`

`start_mock_control.sh`는 공식 OMX-F Mock과 RViz 없는 MoveIt을 별도 로컬 ROS 도메인 181에서 시작합니다. OMX 작업공간을 빌드한 환경과 기존 웹 모니터의 Python 가상환경을 사용합니다. Mock 제어 화면은 기본 `http://127.0.0.1:8767/`입니다. 기존 OMX 데스크톱 모니터는 포트 8766입니다.

```bash
OMX_WS="$HOME/omx_ws" ./start_mock_control.sh
```

공식 MoveIt 설정을 별도 작업공간에 빌드했다면 기존 테스트와 동일하게 `OMX_MOVEIT_OVERLAY`를 지정합니다. 모니터 기본 가상환경 외의 Python을 사용하는 PC에서는 `OMX_MONITOR_PYTHON`을 지정합니다.

1. 제어권을 획득합니다.
2. 현재값을 불러오고 원하는 관절의 목표를 rad로 입력합니다. 한 목표는 확인한 현 위치에서 관절당 최대 0.20 rad인 Mock 시험 값입니다.
3. **계획**과 **계획 실행**을 따로 누릅니다. 계획은 한 번만 사용할 수 있고 만료되거나 시작 상태가 바뀌면 다시 계획합니다.
4. **소프트웨어 정지** 또는 링크 단절 이후에는 신선한 정지 상태를 받은 다음 수동 재설정과 제어권 획득을 거칩니다.

## 계약 및 안전 경계

로컬 동일 출처 WebSocket `/ws/mock-control`은 `acquire`, `heartbeat`, `plan`, `execute`, `stop`, `reset`을 받습니다. `plan`만 검증된 OMX-F arm 순서의 `positions_rad`(joint1~joint5)를 받습니다. 순간 상태는 제어권, 관절 피드백·정지 여부 및 오류를 반환합니다. 잘못된 출처와 제어권을 소유하지 않은 이동 명령은 거절합니다. 2.5초 이내 갱신이 없거나 브라우저가 끊기거나 관절 상태가 오래되면 제어권을 회수합니다. 취소 확인을 받지 못한 경로는 재설정할 수 없는 오류로 잠깁니다.

새 ROS 인터페이스를 추가하지 않습니다. 공식 `MoveGroup`의 계획 전용 요청만 보내고, 현재 Planning Scene에서 계획의 각 웨이포인트를 검증합니다. 실제 실행은 기존 `FollowJointTrajectory` Goal을 소유한 관리자가 수행합니다. Mock 드라이버와 활성 상태가 확인되지 않으면 이동을 보내지 않습니다. 이 제어권은 이 웹 앱의 제어 입력을 중재합니다. 실물 제어, 외부 ROS 노드 격리, 물리적 비상 정지와 동일하게 취급하지 않습니다. MoveIt 자체 `ExecuteTrajectory` 취소 실패는 별도 기록으로 유지합니다.

확인 명령은 실행 중인 Mock 화면에 대해 기존 가상환경에서 `python check_mock_control.py`입니다. 두 연결 경쟁, Mock 목표 제한, 계획·실행 분리, 동작 중 연결 단절, 수동 재설정, heartbeat 상실, 소프트웨어 정지를 확인합니다.
