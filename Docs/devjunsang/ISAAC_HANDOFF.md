# Isaac Sim 증강 작업 인수인계

작성일: 2026-12-08. 작성 환경: 1번 노트북(Ubuntu)의 Claude Code 대화.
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
- 영상 header 시각이 수신 시각보다 약 443ms 이릅니다(ep 13·14는 688ms). 영상과 관절을 맞출 때 어느 시각을 쓰는지 변환기에서 확인해야 합니다.

## 다음 할 일

### 2번 데스크탑 (Windows)
1. Windows 11 확인, PowerShell에서 `nvidia-smi`로 드라이버 버전 확인
2. NVIDIA 공식 문서에서 Isaac Sim **5.1.0 Windows용 zip** 다운로드
3. `C:\isaacsim`처럼 짧은 경로에 압축 해제(Windows 경로 길이 제한 때문)
4. `post_install.bat` 실행
5. `isaac-sim.compatibility_check.bat`으로 VRAM 8GB와 드라이버 통과 여부 확인
6. `isaac-sim.bat`으로 첫 실행(셰이더 컴파일로 오래 걸릴 수 있음)
7. 이후 작업은 `python.bat 스크립트.py`로 헤드리스 실행

### 1번 노트북 (Ubuntu)
1. `robot.urdf`와 메시를 한 폴더로 모으고 `package://` 경로를 상대 경로로 변환
2. URDF→USD 변환, 좌·우 팔 배치 장면 만들기(좌우 베이스 간격은 `sim_mujoco` 기준 260mm. 실측값이라고 적혀 있음)
3. B 그룹 9개 에피소드의 관절 궤적을 MCAP에서 CSV로 추출(effort 기록 여부, 영상·관절 시간 정렬 기준도 함께 확인)
4. 결과물을 2번으로 복사(데이터 폴더는 git에 없으므로 USB·공유 폴더·네트워크로 전달)

### 이후 단계 (적용 방안 요약)
1. Task 3 부품 하나(예: 삼각형 부품 삽입)로 장면을 만들고, 시연 궤적을 헤드리스로 재생하며 메모리·속도 측정
2. 부품 기준 기하학적 증강(MimicGen 방식): 부품 위치·yaw 변경 → IK → 재생해서 성공한 것만 남김
3. PushMimic 방식 동적 재최적화: 질량·마찰 등 θ 격자별로 관절 잔차 knot을 CEM으로 최적화
   - 비용 대응: 부품 기준 그리퍼 위치(논문의 상자 기준 손 위치), 두 부품의 조립 정렬(상자 추종), 삽입 축 방향은 넓고 측면은 좁은 dead zone(발 위치 dead zone), 그리퍼 외 링크 접촉 패널티
   - 가중치는 미정. 논문 값은 휴머노이드·상자 규모라 그대로 쓸 수 없음
4. 물리 최적화(카메라 끔)와 카메라 4대 렌더링(성공 궤적만 재생)을 분리해서 메모리를 아낌
5. 실물 sobin 15개 + 시뮬 증강 데이터로 SmolVLA 공동학습(1번 노트북), 증강 유무 비교
6. (선택) 관측은 원본, 보상은 증강본으로 나눈 RL 잔차 정책(Isaac Lab)

## 새 세션 시작 문장 예시

```text
Docs/devjunsang/ISAAC_HANDOFF.md를 읽고 이어서 진행해줘. 지금 PC는 2번 데스크탑(Windows)이야.
```
