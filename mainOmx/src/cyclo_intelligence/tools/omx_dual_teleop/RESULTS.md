# OMX 양팔 구축 검증 결과 — 2026-12-05

## 결과

사용자가 안전 준비를 승인한 뒤 실물 검증을 진행했다. 사용자는 L 단독 및 양쪽 팔·그리퍼의 독립 정상 동작과 반대편 오동작 없음을 확인했다. 최종 40초 동시 수신 검증도 통과했다. 현재 양팔·카메라 4대와 이 도구의 Zenoh router는 실행 중이다.

## 최종 측정

| 토픽 | 수신 수 | Hz / FPS | 최대 수신 간격(s) | payload 크기 오류 |
|---|---:|---:|---:|---:|
| `/omx/left/leader/joint_states` | 3992 | 99.78 | 0.0364 | 0 |
| `/omx/left/follower/joint_states` | 3993 | 99.85 | 0.0379 | 0 |
| `/omx/left/leader/joint_trajectory` | 3990 | 99.79 | 0.0362 | 0 |
| `/omx/right/leader/joint_states` | 3990 | 99.79 | 0.0360 | 0 |
| `/omx/right/follower/joint_states` | 3991 | 99.81 | 0.0368 | 0 |
| `/omx/right/leader/joint_trajectory` | 3990 | 99.78 | 0.0357 | 0 |
| `/omx/cameras/camera1/image_raw` | 910 | 23.00 | 0.0877 | 0 |
| `/omx/cameras/camera2/image_raw` | 821 | 21.05 | 0.0956 | 0 |
| `/omx/cameras/camera3/image_raw` | 1190 | 30.00 | 0.0829 | 0 |
| `/omx/cameras/camera4/image_raw` | 1176 | 29.98 | 0.0955 | 0 |

네 영상은 모두 640×480 RGB8이다. USB 전송은 MJPEG를 사용한다. Innomaker 두 대의 실제 FPS는 요청 30보다 낮고 측정 구간마다 변했다. 자동 노출·조명 등 원인별 정밀 분리는 수행하지 않았다. payload 크기 검사 오류는 없었으나 USB 패킷 손실/전체 센서 프레임 손실이 0이라는 증명은 아니다.

명령 토픽의 유일한 제어 구독자는 각 세트의 Follower `arm_controller`였다. 반대 세트의 구독자는 없었다. TF 토픽과 frame prefix도 로봇별로 분리했다.

## USB 문제 해결

두 SNAP U2를 같은 허브에 연결한 초기 구성에서는 커널이 `Not enough bandwidth for altsetting 11`을 기록했다. 저해상도 및 YUYV 시험도 실패했다. 사용자가 SNAP 한 대와 다른 허브의 Innomaker 한 대를 교환하여 허브별로 각 모델을 한 대씩 배치한 후 해결됐다. 새 by-path를 devices.json에 기록했다. 카메라 재배치 이후 확인한 커널 로그에는 새 대역폭/USB reset 오류가 없었다.

허브 두 대는 USB descriptor상 Self Powered이고 카메라는 각각 최대 500 mA를 선언한다. 실제 허브 전압·전류·장시간 전원 안정성은 소프트웨어만으로 확정할 수 없다. 커널 quirk, USB 모듈, udev rule은 변경하지 않았다.

## 보존 및 변경

기존 tracked 파일은 수정하지 않았다. 추가한 파일은 이 디렉터리의 Python 도구, devices.json, README.md, RESULTS.md, .gitignore이다. 기존 main 브랜치와 두 저장소의 로컬 변경을 그대로 유지했다. Git commit이나 branch 변경은 하지 않았다. 기존 LPF와 원본 백업의 해시도 조사 전과 일치한다. 컨테이너는 재시작/재빌드하지 않았고 패키지는 설치하지 않았다. 학습·체크포인트·데이터를 삭제하거나 수정하지 않았다.

컨테이너에는 `/tmp/omx_dual_teleop/` 신규 실행 파일과 `/tmp/omx_dual_teleop_state/` 로그/상태/이미지를 추가했다. host runtime/ 사본은 Git에서 제외했다. 카메라 시험 초기에 usb_cam이 바꾼 밝기는 원래 0으로 복원하고 새 launch에서 임의 밝기 변경을 피했다.

## 검증 범위

- mock 양팔 동시 실행에서 경로 분리와 약 100 Hz 동작 확인 후 mock 프로세스 종료.
- 실물 L 단독 → R 추가 → 양팔·4카메라 동시 실행 검증.
- 수신 전용 observer의 영상 payload 검사와 주파수/구독자 검사 통과.
- 오프라인 안전 회귀 테스트 5개 및 전체 Python syntax 검사 통과.
- 기존 단일 팔 launch의 파일 보존은 확인했지만, 새 실물 세트를 끄고 기존 launch를 다시 구동하는 회귀 실험은 수행하지 않았다.
- 재부팅 및 장시간 연속 운용, 카메라 캘리브레이션, 양팔 충돌 회피는 이번 검증에 포함하지 않았다.

원본 최종 JSON: `runtime/verification_1796437931450765376.json`

실행 및 지지 상태 확인 후 종료 방법은 README.md를 참조한다.
