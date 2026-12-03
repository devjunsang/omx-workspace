# OMX 구현 현황

| 번호 | 항목 | 현재 상태 |
| --- | --- | --- |
| 1 | MoveIt 2 백엔드 | PARTIAL. RViz 없는 Mock 계획·실행·IK·충돌 검사와 웹 상태 확인을 검증했다. `ExecuteTrajectory` 취소는 FAILED이며 컨트롤러 Action 취소는 별도 로컬 브랜치의 Mock에서 검증했다. 실물·Isaac Sim 실행은 UNVERIFIED. |
| 2 | Web UI 기본 환경 | PARTIAL. 로컬 읽기 전용 UI, WebSocket, MoveIt 서비스 응답, 정면·탑뷰 JPEG, 기동·종료 스크립트가 있다. 네트워크 공유·사용자 권한은 TBD. 물리 카메라 영상은 UNVERIFIED. |
| 3 | Web UI 로봇 제어 | TBD. 승인된 명령 계약과 제어권 연결 이후 구현. |
| 4 | Control Manager 및 안전 | TBD. 기존 Leader 경로 전환, 명령 중재, 장애 대응과 실물 정지 수단 검증 필요. |
| 5 | 실시간 Joint 모니터링 | PARTIAL. 관절 위치·속도·effort·유효성, 수신 상태와 30초 그래프가 있다. 목표 대비 오차, TCP 및 전기 텔레메트리는 TBD. |
| 6 | CSV·Excel | PARTIAL. 수신 관절 CSV와 Excel 변환·정상 종료 후 자동 생성을 Mock에서 검증했다. 목표·명령 기록, 동기화 분석 및 목표 대비 오차 보고는 TBD. |
| 7 | Isaac Sim 연동 | UNVERIFIED. 기존 Real-to-Sim 동작을 기준으로 별도의 궤적 실행과 실물 비교 시험 필요. |
| 8 | 성능과 경량화 | PARTIAL. RViz 없는 실행, UI 갱신 분리, 상한 있는 그래프 버퍼를 적용했다. 자원 비교와 장시간 시험은 NOT RUN. |
