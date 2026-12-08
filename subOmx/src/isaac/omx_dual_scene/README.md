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

## 실물 관절 한계 반영 (`apply_real_limits.py`)

`omx_dual_table.usdc`(좌·우 Follower)와 `omx_f.urdf`의 관절 한계를 실물 기준으로 바꿨습니다. 처음 받은 파일은 모든 관절이 ±2π rad였습니다.
다시 적용하려면 `~/isaacsim/python.sh subOmx/src/isaac/omx_dual_scene/apply_real_limits.py`를 실행합니다(두 파일을 덮어씀).

| 관절 | 공식 설정 (rad) | 실물 녹화 범위 (rad) | 적용 값 (rad) |
|---|---|---|---|
| joint1 | 제한 없음 (확장 위치 모드) | -1.686 – 1.695 | ±6.283 (그대로) |
| joint2 | -1.868 – 1.658 | -1.896 – 0.884 | **-1.916 – 1.658** |
| joint3 | -1.571 – 1.675 | -1.511 – 1.707 | **-1.571 – 1.727** |
| joint4 | -3.142 – 3.140 | -1.546 – 1.821 | -3.142 – 3.140 |
| joint5 | -3.142 – 3.140 | -1.852 – 1.532 | -3.142 – 3.140 |
| gripper_joint_1 | -0.086 – 0.907 (오른쪽 실측 멈춤 위치) | -0.192 – 0.793 | **-0.212 – 0.907** |
| gripper_joint_2 | gripper_joint_1의 -1배 | | -0.907 – 0.212 |

- 공식 설정은 `open_manipulator_description/ros2_control/omx_f.ros2_control.xacro`의 Dynamixel Min/Max Position Limit(ID 12–15)를 `rad = tick × 0.0015339807878856412 − π`로 바꾼 값입니다. 변환식은 `dynamixel_hardware_interface`의 모델 파일에서 가져왔습니다.
- 실물 녹화 범위는 sobin Task 1–3 전체 에피소드의 좌·우 Follower `joint_states` 최솟값·최댓값입니다. 녹화값이 공식 한계를 조금 넘는 관절은 녹화 범위에 0.02 rad 여유를 더해 넓혔습니다. 실물 시연을 시뮬에서 재생할 때 실물에서는 안 걸린 한계에 걸리지 않게 하려는 것입니다.
- 집게 한계는 오른쪽 Follower를 손으로 잰 멈춤 위치(2026-12-07)입니다. 현재 왼쪽 Follower(`4FE67225`)는 아직 재지 않아 같은 값을 씁니다.
- velocity 4.8, effort 1000(URDF)과 구동 게인·최대 힘(USD: kp 0.25/deg, kd 0.02/deg, maxForce 3, 집게 0.3)은 바꾸지 않았습니다. 실물 모터 모델과 토크 값을 확인하지 못했습니다.

시험(2026-12-08, Isaac Sim 5.1.0-rc.19 헤드리스, 120 Hz 5초씩):

| 명령 | 결과 |
|---|---|
| joint2 -2.5, joint3 -2.3 rad (하한 밖) | 좌·우 모두 joint2 -1.916, joint3 -1.571에서 멈춤. 한계가 적용됨 |
| joint2 +2.4, joint3 +2.3 rad (상한 밖) | joint2 약 -0.07, joint3 약 1.29에서 멈춤. 팔이 앞쪽 책상에 막힌 것으로 보이며, 상한 자체는 이 시험으로 확인하지 못함 |
| 한계 안의 자세 6관절 | 추종 오차 최대 0.021 rad(joint3), 값 모두 유한 |

## 조립 부품 (`add_task_parts.py`)

sobin 영상에 나오는 흰색 부품 두 개를 `/World/Parts` 아래에 넣었습니다. 다시 만들려면 `~/isaacsim/python.sh subOmx/src/isaac/omx_dual_scene/add_task_parts.py`를 실행합니다(`/World/Parts`를 지우고 새로 만듦).

| 부품 | 모양 | 크기 | 질량 | 놓은 위치 (m) |
|---|---|---|---|---|
| `t1_bottom` | 위가 뚫린 상자 | 30×30×30 mm, 안쪽 구멍 22×22 mm | 18.5 g | (-0.200, -0.020), 왼팔 앞 |
| `t1_top` | 21×21×25 mm 기둥 위에 40×40×15 mm 덮개 | 높이 40 mm | 43.4 g | (0.207, -0.020), 오른팔 앞 |

- 치수와 질량은 팀 CAD 파일에서 뽑은 근사치입니다(`sim_mujoco/omx_assembly_sim/tools/gen_assets.py`의 `t1_bottom`, `t1_top`, PLA 밀도 기준). 영상의 부품과 모양은 같지만 실물을 자로 재지는 않았습니다.
- 충돌 형상은 상자 여러 개로 만들었고 색은 흰색입니다. 마찰은 Isaac 기본값이며 실측하지 않았습니다.
- 기둥(21 mm)과 구멍(22 mm) 사이 틈은 한쪽 0.5 mm입니다.
- 시험(Isaac Sim 5.1.0-rc.19 헤드리스): 3초 동안 두 부품이 책상 위에 넘어지지 않고 그대로 놓여 있었고(위치 변화 0.1 mm 미만), 질량이 설정값대로 읽혔습니다. 팔로 집는 시험은 하지 않았습니다.

## 실물 녹화에서 확인한 사실

- Follower `joint_states`에는 effort 필드가 있지만 **값이 모두 NaN**입니다(Task 3 ep 5 왼팔 7,168개 메시지 확인). 관절 부하는 기록되지 않습니다.

## 알아 둘 점

- **카메라가 실물과 다릅니다.** 장면에는 상단 카메라 1대와 전체 보기 카메라만 있습니다. 실물 녹화는 손목 카메라 2대(camera1·2)와 작업대 카메라 2대(camera3·4)를 씁니다. 증강 렌더링 전에 실물 B 그룹 시점(Task 3 ep 5, 6, 8–14)에 맞춰 카메라를 추가해야 합니다.
- **구동 게인이 두 자산 사이에 다릅니다.** USD 장면은 kp 14.3, kd 1.15이고 URDF 임포트본은 kp 35810, kd 2.9–5.7입니다(Isaac API가 돌려준 값). 실물 추종 특성에 맞춘 값은 아직 없습니다.
- URDF 임포트 시 `/omx_f/world/visuals` 참조를 찾지 못했다는 경고가 나옵니다. `world` 링크에 시각 요소가 없어서 생기는 경고이고 구동에는 영향이 없었습니다.
