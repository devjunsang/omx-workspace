# OMX Dual Isaac Sim 장면

OMX Follower 두 대를 책상 위에 둔 Isaac Sim 장면(`omx_dual_table.usdc`)과 Follower URDF(`omx_f.urdf`, 메시 포함)입니다.
PushMimic 방식 증강 계획(`Docs/devjunsang/ISAAC_HANDOFF.md`)의 Isaac 장면 출발점으로 씁니다.

## 구성

| 파일 | 내용 |
|---|---|
| `omx_dual_table.usdc` | 책상, 바닥, 좌·우 Follower, 상단 카메라, 전체 보기 카메라, 조명, 물리 장면. 외부 파일 참조 없음 |
| `omx_f.urdf` + `meshes/omx_f/*.stl` | Follower 한 대 URDF(xacro 생성본). 메시는 상대 경로 `meshes/omx_f/...` |
| `open_scene.py` | Isaac Sim GUI에서 장면을 여는 스크립트. 자기 위치 기준으로 `omx_dual_table.usdc`를 찾음 |
| `launch.sh` | Linux용 실행기. `~/isaacsim/isaac-sim.sh`로 GUI를 띄우고 장면을 엶 |

장면 주요 값(USD에서 읽은 값):

| 항목 | 값 |
|---|---|
| 단위, 위쪽 축 | 1 m, Z |
| 좌 Follower | `/World/LeftFollower`, 위치 (-0.200, 0.180, 0.000) m |
| 우 Follower | `/World/RightFollower`, 위치 (0.207, 0.180, 0.000) m. 좌우 간격 0.407 m |
| 상단 카메라 | `/World/TopCameraRig/TopView`, 위치 (0.07, -0.03, 0.56) m, 초점거리 15, 수평 aperture 24 |
| 전체 보기 카메라 | `/World/Overview`, 위치 (-1.12, -0.85, 0.83) m |
| 관절 (팔마다 7개) | joint1–5, gripper_joint_1, gripper_joint_2(gripper_joint_1을 -1배로 따라감) |

## 실행

Linux:

```bash
subOmx/src/isaac/omx_dual_scene/launch.sh
```

Windows(설치 경로가 `C:\isaacsim`일 때, 저장소 루트에서):

```bat
C:\isaacsim\isaac-sim.bat --/isaac/startup/create_new_stage=false --exec "%CD%\subOmx\src\isaac\omx_dual_scene\open_scene.py"
```

Windows 명령은 아직 실행해 보지 않았습니다.

## 시험 결과 (2026-12-08, 1번 노트북)

환경: Ubuntu 24.04, Isaac Sim 5.1.0-rc.19, RTX 5070 Ti Laptop, 헤드리스 실행.

| 시험 | 결과 |
|---|---|
| `omx_dual_table.usdc` 열기 | 성공. 물리 장면 1개, 관절 16개(회전 14, 고정 2), articulation root 2개(좌·우 Follower) |
| `open_scene.py` 열기 | 성공. `isaac-sim.sh --exec`로 실행해 `/World/LeftFollower`가 있는 장면이 열림 |
| USD 장면 물리 구동 | 성공. 120 Hz로 2초 유지 후 joint1–5에 +0.3 rad 목표를 주고 4초 구동. 값이 모두 유한하고 추종 오차는 좌 최대 0.013 rad, 우 최대 0.016 rad |
| `omx_f.urdf` 임포트 | 성공. URDF 임포터로 관절 10개(회전 7, 고정 3), DOF 7개가 생성됨 |
| URDF 임포트본 물리 구동 | 성공. 같은 시험에서 값이 모두 유한하고 추종 오차 최대 0.042 rad(joint3) |

시험 스크립트는 저장소에 넣지 않았습니다.

## 알아 둘 점

- **카메라가 실물과 다릅니다.** 장면에는 상단 카메라 1대와 전체 보기 카메라만 있습니다. 실물 녹화는 손목 카메라 2대(camera1·2)와 작업대 카메라 2대(camera3·4)를 씁니다. 증강 렌더링 전에 실물 B 그룹 시점(Task 3 ep 5, 6, 8–14)에 맞춰 카메라를 추가해야 합니다.
- **조립 부품이 없습니다.** Task 3 부품은 따로 넣어야 합니다(치수·질량은 `sim_mujoco/omx_assembly_sim/omx_assembly_sim/tasks.py`).
- **좌우 간격이 MuJoCo 시뮬과 다릅니다.** 이 장면은 0.407 m, `sim_mujoco`는 0.260 m(사용자 실측이라고 적혀 있음)입니다. 실물 배치를 다시 재서 맞춰야 합니다.
- **URDF 관절 한계는 실물 값이 아닙니다.** 모든 회전 관절이 ±2π rad, effort 1000, velocity 4.8로 되어 있습니다.
- **구동 게인이 두 자산 사이에 다릅니다.** USD 장면은 kp 14.3, kd 1.15이고 URDF 임포트본은 kp 35810, kd 2.9–5.7입니다(Isaac API가 돌려준 값). 실물 추종 특성에 맞춘 값은 아직 없습니다.
- URDF 임포트 시 `/omx_f/world/visuals` 참조를 찾지 못했다는 경고가 나옵니다. `world` 링크에 시각 요소가 없어서 생기는 경고이고 구동에는 영향이 없었습니다.
