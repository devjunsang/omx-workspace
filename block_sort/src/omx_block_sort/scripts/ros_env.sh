# 블럭 정리 실물 실행용 ROS 환경 — 터미널마다 `source scripts/ros_env.sh` 후 실행.
# 리더·팔로워·real_view·policy_run 이 같은 도메인·같은 RMW 를 써야 서로 보인다.
# 이 PC에서는 CycloneDDS + 로컬 전용이 가장 안정적이었음 (다른 PC와 섞이지 않게). 값은 PC마다 바꿔도 됨.
source /opt/ros/jazzy/setup.bash
source "${OMX_WS:-$HOME/omx_ws}/install/setup.bash"           # ROBOTIS open_manipulator 빌드 결과
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-37}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset CYCLONEDDS_URI ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
