# Isaac Sim 증강 작업 인수인계

작성일: 2026-12-08, 갱신 2026-12-09. 작성 환경: 1번 노트북(Ubuntu)의 Claude Code 대화.
Windows PC의 Claude Code에서 이어서 작업하기 위한 문서입니다. 새 세션에서는 이 파일을 먼저 읽고 시작합니다.

## 목표

PushMimic 논문의 "동적 모션 증강 + 참조 증류" 아이디어를 OMX Dual 양팔 공중 조립 작업에 적용합니다.
Isaac Sim에서 리더 시연을 물리 조건(부품 위치·yaw, 질량, 마찰, 파지 오프셋, 베이스 캘리브레이션 오차)별로 다시 최적화해 데이터를 늘리고, 실물 데이터와 함께 SmolVLA를 학습합니다.

- 논문: Zhuang et al., "PushMimic: Learning Adaptive Humanoid Box Pushing via Dynamic Motion Augmentation and Reference Distillation", arXiv:2611.30077 (https://arxiv.org/abs/2611.30077)
- 방법론 정리와 OMX 적용 방안 페이지(같은 claude.ai 계정으로 열림): https://claude.ai/artifact/RjuFXnBdt3tVpfZJgrQJF6
  - 저장소 사본: `Docs/devjunsang/PUSHMIMIC_REVIEW.html`. OMX 적용 방안은 Isaac Sim과 아래 데이터 점검 결과 기준으로 고쳐져 있습니다.

## 결정 사항

1. **AGENTS.md 규칙은 사용자가 다시 지시할 때까지 적용하지 않습니다.** (2026-12-08 사용자 지시) 실물 로봇을 움직이는 작업의 안전 위험은 계속 짚습니다.
2. **시뮬레이터는 Isaac Sim 5.1**을 씁니다. 영상 기반 정책(SmolVLA)이라 렌더링 품질이 중요하고, 이후 RL 단계에서 Isaac Lab을 쓸 수 있기 때문입니다. MuJoCo(`sim_mujoco/`)는 쓰지 않고, 부품 치수·질량만 `sim_mujoco/omx_assembly_sim/omx_assembly_sim/tasks.py`에서 가져옵니다.
3. **듀얼부팅은 하지 않습니다.** 남는 SSD가 없어서, Isaac Sim은 Windows에 바로 설치합니다.
4. **PC 역할 분담**

| PC | 사양 | 역할 |
|---|---|---|
| 1번 노트북 | Ubuntu 24.04, RTX 5070 Ti Laptop (VRAM 12GB), 램 16GB, 디스크 여유 251GB | SmolVLA 학습, 실물 녹화·로봇 연결, URDF→USD 변환 준비 |
| **2번 데스크탑** | **Windows, RTX 3060 Ti (VRAM 8GB), 램 32GB, 디스크 여유 211GB** | **Isaac Sim 전담: 장면 제작, 증강 생성, 시뮬 평가** |
| 3번 노트북 | Windows, RTX 4060 (VRAM 8GB), 램 24GB | 예비: 증강 생성·평가 보조 |

1번 노트북의 램이 16GB인 이유는 장착된 램이 16GB이기 때문입니다(BIOS가 OS에 넘긴 양이 약 16GB). 슬롯별 장착 상태는 `sudo dmidecode -t memory`로 아직 확인하지 않았습니다.

## 확인한 사실

- **sobin 녹화 데이터** (1번 노트북, git 무시 경로): `mainOmx/data/cyclo/workspace/rosbag2/`
  - `Task_1_task_sobin_01_MCAP` 1개, `Task_2_task_sobin_02_MCAP` 1개, `Task_3_task_sobin_03_MCAP` 15개 에피소드(1.3GB)
  - 에피소드마다 `<n>_0.mcap`, `metadata.yaml`, `episode_info.json`, `robot.urdf`, `camera_info/`, `videos/<n>_0/camera1~4.mp4`(+ `_timestamps.parquet`)
  - 토픽: `/omx/{left,right}/leader/joint_states`, `/omx/{left,right}/leader/joint_trajectory`, `/omx/{left,right}/follower/joint_states`. 관절은 약 100Hz, 카메라는 약 30fps
  - **부품 위치는 기록되지 않습니다.** 그래서 실물 데이터 자체는 증강할 수 없고, 시연 궤적의 원본과 공동학습용으로 씁니다.
  - `joint_states`의 effort 필드는 있지만 값이 모두 NaN입니다(2026-12-08 확인). 관절 부하 정보가 없으므로 질량·마찰 증강의 효과는 제한적일 수 있습니다.
- **URDF**: 각 에피소드 폴더의 `robot.urdf`. 로봇 이름 `omx_f`(팔 하나), 메시는 `package://open_manipulator_description/meshes/omx_f/...` → 실제 파일은 `mainOmx/src/open_manipulator` 아래에 있습니다.
- **Isaac 자산**: 물리가 켜진 좌·우 Follower 장면과 URDF가 `mainOmx/isaac_sim/`에 있습니다. 관절 한계는 실물 기준으로 맞췄고, 영상 속 흰색 조립 부품 두 개(t1_bottom, t1_top)를 넣었습니다. 카메라 4대는 아직 실물과 다릅니다(그 폴더 README 참고).
- **1번 노트북의 Isaac Sim은 5.1.0-rc.19**(출시 후보)입니다. 2번에는 정식 5.1.0을 설치합니다. rc에서 만든 USD가 정식판에서 열리지 않으면 URDF와 메시를 옮겨서 2번에서 다시 변환합니다.
- **Isaac Sim 5.1 공식 요구사항**에 Windows 10/11이 지원 OS로 올라 있습니다. Isaac Lab 2.3 문서는 Windows 11 기준 램 32GB 이상을 요구합니다. VRAM 최소 사양은 자료마다 8GB~16GB로 엇갈려서, Compatibility Checker로 직접 확인해야 합니다.
- **SmolVLA 학습 스크립트** `scripts/train_smolvla.sh`는 아직 main에 없고 `fix/omx-dual-leader-trigger-init` 브랜치에 있습니다.

## 영상 점검 결과와 카메라 기준 (2026-12-08)

sobin 영상 68개(에피소드 17개 × 카메라 4대)를 전수 점검했습니다. 점검은 읽기만 했습니다.

- 파일 상태 정상: 빠진 프레임·기록 오류 0건, 수신·저장·mp4·타임스탬프 프레임 수 일치, H.264 640×480.
- **Task 3 ep 7은 0.5초짜리라 제외합니다.**
- 카메라 1·2는 손목 카메라(그리퍼가 보임), 카메라 3·4는 작업대 시점입니다.
- **카메라 3·4 시점이 중간에 바뀌었습니다.** A(가깝게 내려다봄): Task 3 ep 0–4와 Task 1·2. B(멀리서 팔 베이스까지 보임): Task 3 ep 5, 6, 8–14.
  - **에피소드가 많은 B를 기준으로 정했습니다.** 기준 학습 데이터는 B 그룹 9개이고, Isaac 장면의 카메라 3·4도 B 시점에 맞춥니다. A 그룹 5개는 추가 데이터 실험용입니다.
- 카메라 1이 ep 6·10에서 약 21fps, ep 12에서 27.7fps로 떨어집니다(카메라 2는 ep 6에서 26fps). 빠진 프레임은 없어서 카메라가 프레임을 덜 보낸 것으로 보입니다.
- 영상 header 시각이 수신 시각보다 약 443ms 이릅니다(ep 13·14는 688ms). → **해결(2026-12-08):** 영상 움직임과 관절 속도의 상호상관으로 수신 시각이 맞다는 것을 확인했고, 변환기에 `--camera-time-source recv`를 추가했습니다(PR #30). B 그룹 9개를 이 옵션으로 다시 변환한 데이터셋이 `lerobot/omx_dual_sobin3_B_recv`입니다(영상–관절 지연 0–33ms). 기존 `omx_dual_task3_bimanual`은 영상이 약 0.95초 앞서 있어 쓰지 않습니다.

## 현재 상태 (2026-12-09)

자세한 수치와 근거는 `mainOmx/isaac_sim/README.md`에 있습니다. 요약:

- **과제 구조(영상 재분석):** 한 팔이 옆으로 누운 상자를 집어 세워 가운데에 놓고, 다른 팔이 옆으로 누운 상단 부품(기둥을 쥠)을 집어 손목으로 세운 뒤 상자 위에서 끼웁니다. 어느 팔이 상자를 맡는지는 에피소드마다 다릅니다(ep 3, 5, 7은 오른팔).
- **장면 보정:** 장면의 LeftFollower/RightFollower 이름은 녹화의 좌우와 반대라 스크립트에서 바꿔 매핑합니다(`DATA_TO_PRIM`). 받침 중심 간격은 0.407m(녹화로 확인, 실측 26cm는 받침 사이 틈으로 봄). 링크 치수와 메시는 공식 ROBOTIS `omx_f`와 같습니다.
- **부품 시작 상태:** `reconstruct_part_poses.py`가 그리퍼가 막힌 첫 잡기에서 위치를, 잡기·놓기 사이 손목 회전에서 방향(서 있음/누움과 방향)을 계산합니다.
- **보정 재생:** `mimic_replay.py`가 시연을 하위 동작으로 나눠 IK로 손끝 경로를 옮깁니다. 부품 위치를 바꾼 변형(기하 증강)도 만듭니다.
- **결과(ep 0, 변형 16개):** 상자 단계 15/16 성공, 상단 부품 들기 11/16, **조립 0/16**. 상단 부품을 세운 직후 내리면서 그리퍼에서 빠집니다.
- **미검증 설정값:** 팔별 높이 보정(왼팔 -12mm, 오른팔 -30mm, 관절 영점 차이로 추정), 마찰 1.0(고무 패드와 3D 프린트 층진 표면), 그리퍼 최대 힘 0.6 N·m.
- **기준 학습:** 1번 노트북에서 `omx_dual_sobin3_B_recv`로 SmolVLA 20k step 학습 중(`model/lerobot/smolvla_sobin3_B_recv_baseline`). 증강 효과를 비교할 기준입니다.
- **비교 영상:** 실제 camera3와 시뮬 TopView를 나란히 붙인 `processed/sobin3_B_recv/viz_ep0/ep0_real_vs_sim.mp4`(1번 노트북, git 밖).

## 다음 할 일

### 2번 데스크탑 (Windows): Isaac 시뮬 전담
1. **Isaac Sim 설치** (아직 안 했다면)
   1. PowerShell에서 `nvidia-smi`로 드라이버 확인
   2. NVIDIA 공식 문서에서 Isaac Sim **5.1.0 Windows용 zip**을 받아 `C:\isaacsim`처럼 짧은 경로에 풀기(경로 길이 제한)
   3. `post_install.bat`, `isaac-sim.compatibility_check.bat`(VRAM 8GB 통과 확인), `isaac-sim.bat`로 첫 실행(셰이더 컴파일로 오래 걸림)
2. **저장소와 데이터 준비**
   - `git clone` 후 main을 받습니다. 장면·URDF·메시·스크립트는 모두 `mainOmx/isaac_sim/`에 있습니다.
   - 1번 노트북에서 데이터 파일 2개를 옮깁니다(git 밖, 수 MB): `mainOmx/data/cyclo/workspace/processed/sobin3_B_recv/joints.npz`, `part_poses.json`. 같은 상대 경로에 둡니다.
   - Linux 명령의 `~/isaacsim/python.sh`는 Windows에서 `C:\isaacsim\python.bat`입니다. `reconstruct_part_poses.py`는 numpy만 있으면 일반 Python으로도 돕니다.
3. **같은 결과가 나오는지 확인**
   ```bat
   C:\isaacsim\python.bat mainOmx\isaac_sim\mimic_replay.py mainOmx\data\cyclo\workspace\processed\sobin3_B_recv\joints.npz mainOmx\data\cyclo\workspace\processed\sobin3_B_recv\part_poses.json out\ep0 --episode 0 --grip-effort 0.6 --frames-every 1
   ```
   `out\ep0\report.json`에서 상자 단계가 성공하고 상단 부품이 들리는지 봅니다. `out\ep0\frames`에 위에서 본 장면이 1초마다 저장됩니다. GPU·OS가 달라 물리 결과가 조금 다를 수 있으니 1번 결과(README 표)와 비교해 기록합니다.
4. **끼우기 구간을 IK 계획 동작으로 바꾸기(가장 먼저 할 개발):** 상단 부품을 든 뒤 녹화 궤적 대신 "상자 위 약 5cm로 이동 → 기둥이 아래를 향하는 자세 → 천천히 내리기 → 놓기"를 IK로 계산해 실행합니다. 조립 성공 판정은 `mimic_replay.py`의 `SUCCESS_XY`, `SUCCESS_DZ`를 그대로 씁니다.
5. **안 되면 최적화:** 실패 구간의 관절 보정값을 CEM으로 찾습니다(PushMimic의 SBTO와 같은 구조).
6. **증강 데모 대량 생성:** `--variants N --shift D`로 부품 위치를 바꾼 변형을 돌리고, 성공한 `runNNN.npz`와 `report.json`을 1번 노트북으로 보냅니다. 파일에는 Isaac 버전과 설정값(마찰, 그리퍼 힘, 높이 보정)을 함께 남깁니다.
7. **카메라 렌더링:** 성공 궤적만 다시 재생하며 손목 카메라(camera1·2)를 렌더링합니다. 손목 카메라는 그리퍼에 붙어 있어 책상 배치와 무관합니다. 장착 위치는 미측정입니다. camera3·4는 위치를 모르므로 대략 맞추고 무작위로 흔듭니다.
8. **(나중에) 강화학습:** Isaac Lab으로 끼우기 보정 정책을 PPO로 학습합니다. VRAM 8GB라 카메라 없이 물리만 돌립니다. Isaac Lab의 Windows 지원 범위는 설치 때 확인합니다(미검증).

### 1번 노트북 (Ubuntu)
1. 기준 SmolVLA 학습 마무리, 체크포인트 보관
2. 2번에서 온 증강 데모를 LeRobot 형식으로 바꿔 실제 데이터와 공동학습하고, 증강 유무를 비교
3. 실물 측정 기회가 생기면 확인할 것: 두 받침 **중심** 사이 거리, 받침 앞뒤 위치와 방향, 관절 영점(손끝을 책상의 표시점에 대고 `joint_states` 기록), 부품 치수

## 새 세션 시작 문장 예시

```text
Docs/devjunsang/ISAAC_HANDOFF.md와 mainOmx/isaac_sim/README.md를 읽고 이어서 진행해줘. 지금 PC는 2번 데스크탑(Windows)이야. 다음 할 일 3번(같은 결과 확인)부터 해줘.
```
