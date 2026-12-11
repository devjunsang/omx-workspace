# OMX T–U 조립 시뮬레이션

`omx_assembly`는 고정 카메라로 T 블록과 U 소켓을 찾고, 손목 카메라로 위치를 보정해 두 팔의 조립 동작을 계획한다. `TwinRig`가 `omx_simulation`의 MuJoCo 모델에서 동작을 실행한다. 현재 상태는 `PARTIAL / SIM_ONLY`다.

저장소 루트에서 `colcon build --base-paths mainOmx/src/omx_simulation mainOmx/src/omx_assembly`로 두 패키지를 함께 빌드한다. MuJoCo 실행 환경은 [시뮬레이션 패키지 안내](../omx_simulation/README.md)를 참고한다.

로컬 평가 스크립트와 검증 결과는 [인수인계 문서](HANDOFF.md)에 기록되어 있다. 해당 스크립트와 녹화 데이터는 로컬 `mainOmx/data/`에 있다.

실물 앱 `omx_assembly.real_app`의 기본 모드는 **전체 조립**이다. 앱에서 **왼팔 U 파지만**을 선택하면 U를 한 번 잡아 들어 올리는 시험을 실행한다. 연결 전 준비와 결과 확인 방법은 [왼팔 U 파지 시험 모드](HANDOFF.md#왼팔-u-파지-시험-모드)를 참고한다.
