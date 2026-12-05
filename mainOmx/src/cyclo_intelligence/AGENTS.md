# OMX Project Development Standard v1.0

> 이 문서는 OMX 프로젝트에 참여하는 사람과 Codex, Claude, ChatGPT 등 모든 LLM이 공통으로 적용해야 하는 개발 표준이다. 개별 구현 속도보다 **안전성 > 호환성 > 데이터 무결성 > 신뢰성 > 성능 > 개발 속도**를 우선한다.

## 1. 적용 범위와 규칙 등급

이 문서는 저장소 루트와 그 하위 전체에 적용한다. 하위 디렉터리에 더 구체적인 `AGENTS.md`가 있다면 해당 범위에서는 두 문서를 함께 적용하되, 충돌 시 더 엄격한 규칙을 따른다. 프로젝트의 공식 사양과 이 문서가 충돌하면 공식 사양을 우선하고, 차이를 문서화한다.

요청 범위 안에서 코드·문서·설정을 수정하고 테스트·빌드·로컬 커밋을 진행한다. `MUST`, `SHOULD`, `MAY`는 기술 기준의 강도만 나타낸다. 어떤 등급도 작업 시작·수정·검증·통합 단계에서 별도의 사람 승인이나 검토 대기를 요구하지 않는다. 변경 사항과 검증 결과는 작업 후 보고한다.

- **MUST**: 필수 규칙이다. 충족할 수 없으면 사유와 영향 범위를 기록하고 해당 조건에 의존하지 않는 작업부터 진행한다.
- **SHOULD**: 특별한 기술적 이유가 없다면 지킨다. 따르지 않을 때는 이유를 작업 보고와 PR에 남긴다.
- **MAY**: MUST/SHOULD와 확정된 인터페이스를 침해하지 않는 범위에서 선택할 수 있다.

## 2. 최우선 원칙

1. **MUST** 기존 코드, 문서, 공식 OMX 패키지, URDF, 하드웨어 인터페이스를 먼저 조사한 뒤 변경한다.
2. **MUST** Topic, Service, Action, Message, Joint, Link, TF Frame, Namespace, 단위, 데이터 Schema, API 요청·응답 구조를 변경할 때 기존 계약과 호출자를 확인하고 변경 및 호환성 범위를 기록한다.
3. **MUST** 다른 담당자의 코드, 공통 인터페이스, Launch, Controller, 시스템 설정을 수정할 때 요청 범위를 지키고 기존 작업과 동작을 보존한다.
4. **MUST** 요청 범위 밖의 기존 코드를 삭제하거나 프로젝트 전체를 한 번에 재작성하지 않는다.
5. **MUST** 직접 실행하지 않은 Build/Test를 성공했다고 보고하지 않는다. 미실행은 `NOT RUN`, 실패는 `FAILED`, 검증 불가는 `UNVERIFIED`로 표시한다.
6. **MUST** 문서와 코드가 다르면 임의로 어느 한쪽을 정답으로 확정하지 않는다. 차이와 근거를 보고하고, 독립적으로 진행 가능한 작업만 계속한다.
7. **SHOULD** 기존 ROS 2 표준 인터페이스와 검증된 공식 패키지를 Custom 구현보다 우선한다.
8. **MAY** 내부 구현 방식은 담당자가 선택한다. 요청에 외부 계약이나 안전 계층 변경이 포함되면 해당 호환성과 안전 검증을 수행한다.

## 3. 미확정 사양 처리 — 검증 전 임의 확정 금지

다음은 현재 **프로젝트 원본, 공식 문서 및 실제 동작 환경과 대조하기 전까지 미확정**이다.

- 공식 OMX Topic/Service/Action/Message 및 Custom Interface
- Namespace, Joint/Link 이름과 순서, TF Frame 및 좌표계
- Controller 종류, Command/State Interface, 제어 주기
- 모터·펌웨어·감속기·센서·펌프 등 하드웨어 사양과 제한값
- 속도, 가속도, 토크, 전류, 온도 및 작업공간 안전 한계
- 토크가 실측값인지 전류 기반 추정값인지 여부와 환산식
- Isaac Sim 세부 버전, Extension, Asset/USD 및 ROS 2 Bridge 호환 조합
- RMW 구현체, DDS 설정, 공식 OMX 패키지 및 MoveIt 2 구성 버전
- 기존 Publisher/Subscriber의 실제 QoS Profile

이 항목은 **MUST** 검증 전 임의 확정하거나 추정값을 운영 코드의 상수로 넣지 않는다. 문서와 코드에는 `UNVERIFIED` 또는 `TBD`로 표시한다. 임시 Mock 값이 필요하면 실물 명령 경로와 분리하고 `MOCK_ONLY`임을 명시한다. 확정에는 출처, 검증 방법, 검증 환경을 기록한다.

## 4. 개발 환경

| 항목 | 기준 | 등급 |
|---|---|---|
| OS | Ubuntu 24.04 LTS | MUST |
| ROS 2 | Jazzy | MUST |
| Python | ROS 2 Jazzy 호환 Python 3.12 계열 | MUST |
| C++ | 공통 Build 기준 C++17 | MUST |
| Build | colcon + ament | MUST |
| Motion Planning | MoveIt 2 Jazzy | MUST |
| Simulation | Isaac Sim, **세부 버전은 검증 전 미확정** | MUST |
| 버전 관리 | Git/GitHub | MUST |
| 문자 인코딩/줄바꿈 | UTF-8 / LF | MUST |
| Python 형식 | 공백 4칸, PEP 8 | SHOULD |
| Web Backend | FastAPI | SHOULD |
| Web 통신 | REST API + WebSocket | SHOULD |

- **MUST** Isaac Sim 내부 Python과 ROS 2 Workspace의 Python 환경을 분리한다. 한 환경에 의존성을 강제로 섞지 않는다.
- **MUST** OS, ROS, Python, RMW, DDS, 시스템 라이브러리 또는 고정된 의존성 버전을 변경할 때 영향과 호환성을 검증하고 복구 방법을 기록한다.
- **MUST** 새 의존성을 추가할 때 목적, 버전, 라이선스, 대안, 설치 방법과 영향 범위를 기록한다.
- **SHOULD** 재현 가능한 설치 및 Build 절차를 `README.md` 또는 프로젝트 지정 문서에 유지한다.

## 5. 명명 규칙

| 대상 | 규칙 | 예시 |
|---|---|---|
| ROS Package/Node | `snake_case` | `omx_control`, `control_manager` |
| Topic/Service/Action | 소문자 `snake_case` | `/omx/follower_01/telemetry` |
| Python 파일/함수 | `snake_case` | `data_logger.py`, `get_joint_state()` |
| Python Class | `PascalCase` | `ControlManager` |
| 상수 | `UPPER_SNAKE_CASE` | `MAX_JOINT_SPEED` |
| 설정 파일 | `snake_case` | `robot_config.yaml` |
| Git Branch | `type/kebab-case` | `feature/web-ui` |
| 관리 문서 | `UPPER_SNAKE_CASE.md` | `INTERFACE_CONTRACT.md` |

- **MUST** 공식 OMX URDF와 기존 인터페이스에 정의된 이름 및 대소문자는 원본 그대로 유지한다.
- **MUST** 이름에 단위를 포함하는 신규 필드는 `position_rad`, `temperature_c`처럼 단위를 명확히 한다. 표준 ROS Message 필드명은 바꾸지 않는다.
- **SHOULD** 하나의 개념에 여러 이름을 만들지 말고 `INTERFACE_CONTRACT.md`의 용어를 재사용한다.

## 6. 물리 단위, 좌표계와 시간

| 물리량 | 내부 표준 |
|---|---|
| 길이/위치 | m |
| 회전각 | rad |
| 선속도 | m/s |
| 각속도 | rad/s |
| 선가속도 | m/s² |
| 각가속도 | rad/s² |
| 힘 | N |
| 토크 | N·m |
| 전류/전압 | A / V |
| 온도 | °C |
| 지연 시간 | ms |
| 자세 | Quaternion |
| ROS 데이터 시간 | `header.stamp`의 ROS Time |

- **MUST** ROS 내부와 저장 데이터의 기준 단위는 SI를 사용한다. UI에서 degree 또는 mm로 표시할 수 있지만 ROS 명령 전 반드시 표준 단위로 변환한다.
- **MUST** 모든 Pose/Vector에 기준 Frame을 명시하고, Frame 변환은 검증된 TF를 사용한다. 미확정 좌표계는 임의로 가정하지 않는다.
- **MUST** ROS Time, System Time, Simulation Time을 혼용하지 않는다. 저장 시 `clock_type`과 시간 출처를 기록한다.
- **MUST** 측정하지 못한 값을 `0`으로 채우지 않는다. `validity`, `null/NaN` 등 합의된 방식으로 유효성을 표시한다.
- **MUST** 토크 데이터는 `measured`, `estimated`, `unknown` 등 출처를 구분한다.

## 7. ROS 2 인터페이스 규칙

### 7.1 통신 방식

| 목적 | 기본 선택 |
|---|---|
| 연속 상태, 센서, 영상, 현재 모드 발행 | Topic |
| 짧은 요청·응답, 모드 변경, 기록 시작/종료 | Service |
| 취소·Feedback이 필요한 이동 또는 장시간 작업 | Action |

- **MUST** 표준 Message/Action이 요구사항을 충족하면 중복 Custom Interface를 만들지 않는다.
- **MUST** 새 Custom Interface는 `omx_interfaces` 등 해당 인터페이스의 공통 패키지에 두고 Versioning, 유효 범위, 단위, Frame, 시간, 오류 의미를 문서화한다.
- **MUST** 인터페이스 변경 전 변경 목적, 영향 패키지, 하위 호환성, Migration, Rollback 및 테스트 계획을 확인하고 변경 기록에 남긴다.
- **SHOULD** 로봇 추가는 코드 복제보다 Namespace와 Parameter로 확장한다.

### 7.2 검증 전 초안인 인터페이스

아래는 설계 후보일 뿐 공식 OMX 계약이 아니다. **MUST** 실제 Publisher/Subscriber, 공식 패키지와 `INTERFACE_CONTRACT.md`를 대조한 뒤 채택한다.

| 후보 기능 | 후보 표준 인터페이스 |
|---|---|
| Joint 상태 | `sensor_msgs/msg/JointState` |
| Joint 궤적 | `trajectory_msgs/msg/JointTrajectory` |
| 궤적 실행 | `control_msgs/action/FollowJointTrajectory` |
| TCP Pose | `geometry_msgs/msg/PoseStamped` |
| Camera | `sensor_msgs/msg/Image`, `sensor_msgs/msg/CameraInfo` |
| 진단 | `diagnostic_msgs/msg/DiagnosticArray` |
| Telemetry/Control Mode/Set Mode/Move Pose | Custom 후보 — **UNVERIFIED** |

Namespace 후보 `/omx/{robot_id}/...` 및 `leader_01`, `follower_01`, `simulation`, `system`, `recording`도 **UNVERIFIED**다.

### 7.3 QoS

기존 Endpoint가 있으면 그 QoS와 호환되는 설정이 우선이다. 아래 값은 신규 연결 시험용 초기 후보이며 **검증 전 확정 금지**다.

| 데이터 | Reliability | Durability | Depth |
|---|---|---|---:|
| Joint 상태 | Best Effort | Volatile | 10 |
| 센서/Camera | Best Effort | Volatile | 5 |
| 제어 명령 Topic | Reliable | Volatile | 10 |
| 시스템 상태 | Reliable | Transient Local | 1 |
| 오류/경고 | Reliable | Volatile | 10 |

- **MUST** `ros2 topic info --verbose` 등으로 실제 Offered/Requested QoS를 확인한다.
- **MUST** 제어 명령의 유실·지연·중복·오래된 명령 처리 방식을 정의한다.
- **SHOULD** 고주파 데이터는 Deadline, Lifespan, History와 부하를 실측하여 결정한다.

## 8. 제어권과 안전

- **MUST** MoveIt, Leader, Web UI, AI가 각각 실물 로봇에 직접 명령하는 다중 경로를 금지한다. 모든 실물 명령은 프로젝트의 Control Manager/Arbiter와 안전 계층을 통과한다.
- **MUST** 한 시점에 하나의 제어 주체만 제어권을 가진다. 획득, 갱신, Timeout, 해제, 강제 회수 규칙을 구현한다.
- **MUST** 모드 전환 전에 기존 Goal/Command를 취소하고 정지·상태·권한을 확인한다.
- **MUST** `FAULT` 또는 `ESTOP` 이후 자동 재가동하지 않는다. 원인 제거, 수동 Acknowledge, 안전 상태 확인 후 명시적으로 재개한다.
- **MUST** Web UI의 STOP을 물리적 E-Stop의 대체물로 표현하거나 사용하지 않는다.
- **MUST** Simulation과 안전 검증 없이 실물 자동 운전을 실행하지 않는다. 최초 실물 시험은 시험용으로 확보한 작업공간에서 저속·저가속·제한된 범위로 수행하고 즉시 정지 수단을 준비한다.
- **MUST** Joint/Workspace Limit, 속도·가속도 제한, Watchdog, Command Timeout, 통신 단절 시 Fail-safe를 우회하지 않는다.
- **MUST** AI 출력은 그대로 Actuator 명령으로 전달하지 않고 범위, 속도, 충돌, 상태, 제어권 검사를 거친다.

제어 모드 후보 `IDLE`, `TELEOP`, `MANUAL_JOINT`, `MANUAL_TCP`, `MOVEIT`, `AI`와 상태 후보 `DISCONNECTED`, `INITIALIZING`, `READY`, `RUNNING`, `STOPPED`, `FAULT`, `ESTOP`은 **공식 인터페이스 검증 전 초안**이다. 모드와 시스템 상태는 별도 개념으로 관리한다.

## 9. 데이터 보존과 Schema

권장 구조:

```text
data/
├── raw/{telemetry,camera,commands}/
├── processed/
├── datasets/
├── models/
├── reports/
└── logs/
```

- **MUST** `raw` 원본은 기록 완료 후 수정·덮어쓰기·자동 삭제하지 않는다. 정정 데이터는 별도 파일로 만들고 원본과 연결한다.
- **MUST** 원본, 가공 데이터, 학습 Dataset, Model, Report, Log를 구분한다.
- **MUST** Schema 변경 시 `schema_version`을 올리고 호환성, 변환 도구, Rollback 방법을 제공한다.
- **MUST** Dataset과 Model에 생성 코드/설정, 원본 출처, Version, Hash, 학습 환경, 평가 결과를 연결한다.
- **MUST** 대용량 Binary 및 Dataset은 프로젝트 저장소 정책에 따라 LFS 또는 지정된 데이터 저장소에 둔다.
- **MUST** 비밀번호, Token, Private Key, 개인정보, 개인 PC 절대경로를 저장소와 Log에 남기지 않는다.
- **SHOULD** 원본 Record에는 `schema_version`, `session_id`, `robot_id`, `joint_name`, `timestamp_sec`, `timestamp_nanosec`, `clock_type`, `control_mode`, 상태·목표·측정값, `torque_source`, `validity`를 포함한다. 실제 필드는 수집 데이터와 호환성을 검증한 뒤 확정한다.
- **SHOULD** 파일명은 UTC와 순번을 포함한다. 예: `telemetry_follower_01_20261202T060000Z_0001.csv`.

## 10. Git, Commit과 Pull Request

- **MUST** 모든 변경은 목적별 Feature Branch에서 진행한다. `main`과 `develop`에 직접 Push하지 않는다.
- **MUST** PR로 통합하며 필수 CI를 통과한다. 사람 검토는 필요에 따라 요청할 수 있다.
- **MUST** Force Push, 공유 History Rewrite, 다른 사람 변경 덮어쓰기, 무관한 대규모 Format 변경을 금지한다.
- **MUST** 한 PR은 가능한 한 하나의 목적만 포함하고 작게 유지한다.
- **MUST** 인터페이스·안전·Hardware·Dependency 변경은 PR에서 변경 범위와 검증 결과를 눈에 띄게 표시한다.
- **MUST** Merge 전 최신 통합 Branch와의 충돌 및 회귀를 확인한다.
- **SHOULD** Commit Prefix는 `feat:`, `fix:`, `refactor:`, `docs:`, `test:`, `perf:`, `chore:`를 사용한다.
- **SHOULD** PR에는 목적, 변경 파일, 인터페이스/Schema/Dependency 변화, 실행한 Test와 결과, 미해결 위험, Rollback 방법을 기록한다.

## 11. 통합 Gate와 통합 시점

개발이 모두 끝난 뒤 한 번에 합치지 않고 연결 가능한 가장 이른 시점부터 Mock과 실제 Endpoint로 통합한다.

| Gate | 대상 | 통과 조건 |
|---|---|---|
| 0 — Contract | 환경·Interface·단위·Frame·QoS | 공식 소스 대조, 미확정 항목 표시 |
| 1 — Skeleton | Node/Launch/Mock | 모든 Node 기동, 가상 데이터 연결, 기본 오류 처리 |
| 2 — Module | 개별 Package | Build, Lint, Unit Test, Interface Contract 통과 |
| 3 — Software | Control Manager, MoveIt, Web UI, Logger | End-to-End 통신, 제어권 충돌·실패 복구 검증 |
| 4 — Simulation | Isaac Sim | 동기화, Limit, 충돌, Timeout, E-Stop 흐름 검증 |
| 5 — Hardware | 실물 OMX | 저속 시험, Fail-safe, 복구·기록 검증 |
| 6 — Release | 전체 시스템 | 전체 회귀 Test, 문서·설치·운영·Rollback 검토 |

- 작업 시작 전: 최신 통합 Branch를 반영하고 Contract 변경을 확인한다.
- 기능 단위 완료 시: Commit/PR을 만들고 Mock 통합을 실행한다.
- 인터페이스 변경 발견 시: 구현을 확대하기 전에 즉시 영향도를 공유한다.
- 매일 작업 종료 전: 변경, Test, Blocker, 통합 가능 상태를 남긴다.
- Gate 통과 시: 검증된 안정 Version Tag와 검증 기록을 남긴다.

## 12. 자동 검증

프로젝트가 해당 도구를 제공하면 **MUST** 사용한다. 아직 없다면 작업에 필요한 범위에서 도입하고 기존 설정과의 호환성을 확인한다.

- `.editorconfig`: UTF-8, LF, 들여쓰기
- Formatter/Linter: Python `ruff`/`black` 또는 프로젝트 도구, C++ `clang-format`/`clang-tidy`
- ROS 검사: `ament_lint_auto`, `rosdep`, `colcon build`, `colcon test`, `colcon test-result --verbose`
- Interface 검사: Message/Service/Action, Namespace, Unit, Frame, QoS Contract Test
- Unit/Integration/Launch Test와 Mock Hardware Test
- Safety Test: 제어권 충돌, Timeout, 통신 단절, Fault/ESTOP, 오래된 명령, Limit 위반
- Data Test: Schema, 필수 Metadata, 유효성, 원본 불변성, Version 호환성
- Secret/Dependency 검사와 GitHub Actions 등 CI
- `CODEOWNERS` 담당 경로, Branch Protection 및 필수 CI Status Check

**MUST** 자동 검증을 통과시키기 위해 Test를 삭제·Skip하거나 Threshold를 완화하지 않는다. 실패 원인과 수정 근거를 기록한다.

## 13. Definition of Done (DoD)

다음 조건을 모두 충족해야 `DONE`으로 보고한다.

- [ ] 요청 범위와 Acceptance Criteria를 충족했다.
- [ ] 공식 Interface, Unit, Frame, QoS, Schema와 일치한다.
- [ ] Build와 정적 검사가 통과했다.
- [ ] 관련 Unit/Integration/Regression Test를 실제 실행해 통과했다.
- [ ] 실패, Timeout, 취소, 재시작, 통신 단절 등 예외 처리를 검증했다.
- [ ] 제어권과 Safety Rule을 우회하지 않았다.
- [ ] 데이터 원본과 기존 기능의 호환성을 보존했다.
- [ ] 문서, 설정, Launch, Test, `TODO.md`, `CHANGELOG.md`를 실제 변경과 맞췄다.
- [ ] PR에 변경·영향·Test 증거·미해결 위험·Rollback을 기록했다.
- [ ] 미확정 항목을 `UNVERIFIED/TBD`로 남기고 확정된 것처럼 보고하지 않았다.

하나라도 충족하지 못하면 `PARTIAL`, `BLOCKED` 또는 `UNVERIFIED`로 보고하고 남은 작업을 명시한다.

## 14. 작업 시작 절차

1. 저장소 범위의 `AGENTS.md`와 사용 중인 LLM의 지침 파일을 읽는다.
2. `README.md`, `TODO.md`, `CHANGELOG.md`, `docs/TECHNICAL_SPEC.md`, `docs/INTERFACE_CONTRACT.md`, `docs/INTEGRATION_PLAN.md`, `docs/TEST_PLAN.md` 중 존재하는 최신 문서를 확인한다.
3. 현재 Branch, 변경 중인 파일, 담당 Package 및 다른 사람의 미완료 변경을 확인한다.
4. 요청 범위, Acceptance Criteria, 변경 금지 영역과 예상 Interface/Dependency 영향을 요약한다.
5. 관련 공식 OMX 코드·URDF·Launch·Controller·QoS·Hardware 자료를 확인하고 확정/미확정을 구분한다.
6. 가장 작은 구현·검증 단위를 정하고 필요한 Test를 먼저 계획한다.
7. 실물 제어가 포함되면 Simulation 결과, 제한값, 정지 수단을 확인한다.

## 15. 작업 종료 절차와 보고 형식

작업 종료 시 다음을 빠짐없이 보고한다.

1. 상태: `DONE`, `PARTIAL`, `BLOCKED`, `UNVERIFIED` 중 하나
2. 구현·수정한 기능
3. 생성·수정·삭제한 파일
4. Interface, QoS, Unit, Frame, Schema, Dependency 변화
5. 실제 실행한 명령/Test와 결과
6. 실행하지 못한 Test와 이유
7. 기존 기능, 다른 Package, Hardware에 미치는 영향
8. 미확정 사항, Known Issue, 안전 위험
9. Rollback 방법
10. 다음 담당자가 해야 할 일

## 16. Claude에서 참조하는 방법

저장소 루트의 `CLAUDE.md`에는 이 규칙을 복제하여 따로 관리하지 말고 아래처럼 단일 원본을 참조한다.

```markdown
# Claude Project Instructions

이 프로젝트의 공통 개발 표준은 저장소 루트의 `AGENTS.md`이다.
모든 작업을 시작하기 전에 `AGENTS.md` 전체를 읽고 MUST/SHOULD/MAY 규칙을 적용한다.
두 지침이 충돌하면 더 엄격한 안전·호환성 규칙을 따르고 충돌 내용을 사용자에게 보고한다.
`AGENTS.md`에 접근할 수 없으면 확인 가능한 규칙을 적용하고, 누락된 문서에 의존하지 않는 작업을 진행한다.
```

Claude의 Project Instructions 또는 세션 시작 Prompt에도 “먼저 루트 `AGENTS.md`를 읽고 적용하라”고 명시한다. `CLAUDE.md`에 전체 규칙을 복사하면 두 파일이 달라질 수 있으므로 참조 방식이 원칙이다.

## 17. 다른 LLM에 첨부할 적용 지시

아래 문장을 `AGENTS.md` 파일과 함께 전달한다.

```text
첨부된 AGENTS.md는 OMX 프로젝트의 공통 개발 표준이자 필수 준수 지침입니다.
작업 전에 전체 내용을 읽고 MUST/SHOULD/MAY를 구분하여 이번 작업에 적용하십시오.

먼저 요청 범위, 관련 인터페이스, 미확정 사양, 안전 및 데이터 위험을 짧게 정리하십시오.
공식 OMX 인터페이스·하드웨어 사양·Isaac Sim 세부 버전은 원본과 실제 환경으로 검증하기 전 임의 확정하지 마십시오.
불확실한 항목은 UNVERIFIED 또는 TBD로 표시하고, 공통 인터페이스나 안전 계층을 변경할 때 호환성과 안전 동작을 검증하십시오.

개별 기능의 구현 속도보다 안전성, 호환성, 데이터 무결성과 통합 가능성을 우선하십시오.
작업 종료 시 AGENTS.md의 Definition of Done과 종료 보고 형식에 따라 실제 수행한 검증과 미수행 항목을 구분해 보고하십시오.
AGENTS.md에 접근할 수 없거나 지침이 충돌하면 적용 가능한 규칙과 영향 범위를 기록하고, 독립적으로 진행 가능한 작업을 계속하십시오.
```

## 18. 예외와 변경 관리

- 이 표준의 예외는 **MUST** 사유, 범위, 위험, 기간, 보완책을 기록해야 한다.
- 공통 규칙 변경은 **MUST** PR에 기록하며 관련 Contract/Test/문서를 함께 갱신한다.
- 안전, Interface, Data 보존 규칙을 일시적으로 우회하는 예외는 원칙적으로 허용하지 않는다.
- LLM이 제안한 사양은 공식 자료와 실제 환경의 검증 근거를 확인한 뒤 적용한다.

---

**핵심 원칙:** LLM마다 내부 구현 방식은 달라도 되지만, 연결 방식·단위·제어권·안전·데이터 의미는 달라져서는 안 된다.
