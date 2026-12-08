#!/usr/bin/env bash

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
desktop=false
if [[ "${1:-}" == --desktop ]]; then
    desktop=true
    shift
fi

mock=false
if [[ "${1:-}" == --mock ]]; then
    mock=true
    shift
fi
if (( $# )); then
    printf 'Usage: %s [--desktop] [--mock]\n' "$0" >&2
    exit 2
fi

finish() {
    local status=$? pid attempt active
    local pids=("${leader_pid:-}" "${follower_pid:-}")
    trap '' INT TERM HUP
    if [[ -n "${run_log:-}" ]]; then
        touch "$run_log/shutdown.requested" 9>&- || true
    fi
    if [[ -n "${stop_watcher_pid:-}" ]]; then
        kill "$stop_watcher_pid" 2>/dev/null || true
    fi
    # The dashboard closes CSV first and may need longer to export a report.
    if [[ -n "${dashboard_pid:-}" ]]; then
        kill -TERM -- "-$dashboard_pid" 2>/dev/null || true
    fi
    for pid in "${pids[@]}"; do
        if [[ -n "$pid" ]]; then kill -INT -- "-$pid" 2>/dev/null || true; fi
    done
    for ((attempt=0; attempt<50; attempt++)); do
        active=false
        for pid in "${pids[@]}"; do
            if [[ -n "$pid" ]] && kill -0 -- "-$pid" 2>/dev/null; then active=true; fi
        done
        "$active" || break
        sleep 0.2
    done
    for pid in "${pids[@]}"; do
        if [[ -n "$pid" ]]; then kill -TERM -- "-$pid" 2>/dev/null || true; fi
    done
    for pid in "${pids[@]}"; do
        if [[ -n "$pid" ]]; then wait "$pid" 2>/dev/null || true; fi
    done
    # Once the runtime is down, the previous session can finish writing its own reports.
    if [[ -n "${dashboard_pid:-}" ]]; then
        while kill -0 "$dashboard_pid" 2>/dev/null; do
            if [[ -f "$run_log/monitor-stopped" && -f "$run_log/moveit-stopped" ]] &&
               { [[ -z "${leader_pid:-}" ]] || ! kill -0 -- "-$leader_pid" 2>/dev/null; } &&
               { [[ -z "${follower_pid:-}" ]] || ! kill -0 -- "-$follower_pid" 2>/dev/null; }; then
                exec 9>&-
                printf '%s\n' '장치 연결이 정리됐습니다. 보고서 저장 중에도 OMX를 다시 실행할 수 있습니다.'
                break
            fi
            sleep 0.2 9>&-
        done
    fi
    wait 2>/dev/null || true
    # A terminal waiting for acknowledgment must not keep the run locked.
    exec 9>&-
    if [[ -n "${run_log:-}" ]]; then
        printf 'OMX 종료 및 정리가 완료됐습니다. 로그  %s\n' "$run_log"
    fi
    if [[ "$desktop" == true && -t 0 ]] && (( status > 0 && status < 128 )); then
        read -r -p 'Enter를 누르면 닫힙니다. '
    fi
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

source "$workspace/setup_omx.bash" || exit 1

if [[ "$desktop" == true ]]; then
    export OMX_ISAAC_LAUNCHER="$workspace/start_omx_isaac.bash"
    launcher_config="$workspace/desktop_dashboard.local.bash"
    if [[ ! -r "$launcher_config" ]]; then
        printf '%s\n' 'OMX 대시보드의 로컬 실행 설정 파일을 찾을 수 없습니다.' >&2
        exit 1
    fi
    source "$launcher_config" || exit 1
    if ! [[ -x "$OMX_DASHBOARD_RUNNER" && -x "$OMX_MONITOR_PYTHON" ]]; then
        printf '%s\n' '대시보드 실행 파일 또는 Python 환경을 찾을 수 없습니다.' >&2
        exit 1
    fi
    ros2 pkg prefix open_manipulator_moveit_config >/dev/null || exit 1
    "$OMX_MONITOR_PYTHON" -c 'import fastapi, xlsxwriter' || exit 1

fi

mkdir -p "$workspace/log" || exit 1
lock_file="$workspace/log/omx-launch.lock"
exec 9<>"$lock_file"
if ! flock -n 9; then
    read -r active_run < "$lock_file" || active_run=
    if [[ "$desktop" == true && "$active_run" == "$workspace"/log/omx-run.* &&
          -f "$active_run/shutdown.requested" ]]; then
        printf '%s\n' '이전 OMX의 장치 연결이 정리되면 이어서 실행합니다.'
        if ! flock -w 25 9; then
            printf '이전 OMX가 아직 정리 중입니다. 로그  %s\n' "$active_run" >&2
            exit 1
        fi
    else
        printf '%s\n' 'OMX 실행기가 이미 동작 중입니다.' >&2
        exit 1
    fi
fi
: > "$lock_file" || exit 1

leader=true
follower=true
single_role=
unset OMX_SINGLE_ROLE
ports=()
if [[ "$mock" == false ]]; then
    [[ -c "${OMX_LEADER_PORT:-}" ]] || leader=false
    [[ -c "${OMX_FOLLOWER_PORT:-}" ]] || follower=false
    if [[ "$leader" == false && "$follower" == false ]]; then
        if [[ "$desktop" == true ]]; then
            printf '%s\n' '설정된 실물 OMX 포트가 없어 격리된 Mock으로 실행합니다.'
            mock=true
            leader=true
            follower=true
        else
            printf '%s\n' '설정된 OMX USB 장치가 없습니다.' >&2
            exit 1
        fi
    else
        if "$leader"; then ports+=("$OMX_LEADER_PORT"); fi
        if "$follower"; then ports+=("$OMX_FOLLOWER_PORT"); fi
        if [[ "$leader" == false ]]; then single_role=follower; fi
        if [[ "$follower" == false ]]; then single_role=leader; fi
    fi
fi

export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
if [[ -n "$single_role" ]]; then
    export ROS_DOMAIN_ID=177
    export OMX_SINGLE_ROLE="$single_role"
fi

if [[ "$mock" == false ]]; then
    port_access=true
    for port in "${ports[@]}"; do
        [[ -r "$port" && -w "$port" ]] || port_access=false
    done
    if [[ "$port_access" == false ]]; then
        # A graphical session may predate the user's existing dialout membership.
        if [[ "${OMX_DIALOUT_RETRY:-}" != 1 ]] &&
            id -nG "$(id -un)" | tr ' ' '\n' | grep -qx dialout; then
            export OMX_DIALOUT_RETRY=1
            printf -v group_command 'exec /bin/bash %q' "$workspace/run_omx.bash"
            if [[ "$desktop" == true ]]; then
                group_command+=' --desktop'
            fi
            exec sg dialout -c "$group_command" 9>&-
        fi
        printf '%s\n' 'OMX USB 포트 접근 권한이 없습니다. dialout 그룹과 로그인 상태를 확인하세요.' >&2
        exit 1
    fi
fi

if [[ "$mock" == false ]]; then
    if fuser -s "${ports[@]}"; then
        printf '%s\n' 'OMX 포트가 사용 중입니다. 기존 리더·팔로워 터미널을 Ctrl+C로 종료하세요.' >&2
        exit 1
    fi
    check_args=()
    if [[ -n "$single_role" ]]; then
        existing_nodes="$(timeout 8s ros2 node list --no-daemon --spin-time 2)" || exit 1
        if [[ -n "$existing_nodes" ]]; then
            printf '%s\n' '단일 실물 전용 ROS 도메인 177이 이미 사용 중입니다.' >&2
            exit 1
        fi
        check_args=(--role "$single_role")
    fi
    if /usr/bin/python3 "$workspace/check_omx_ports.py" "${check_args[@]}"; then
        if [[ -n "$single_role" ]]; then
            printf '%s\n' "실물 $single_role 한 대만 사용합니다. Leader–Follower 추종은 시작하지 않습니다."
            printf '%s\n' '작업 반경을 비우세요. 시작하면 연결된 장치의 토크가 켜질 수 있습니다. Enter를 눌러 시작합니다.'
        else
            printf '%s\n' '작업 반경을 비우고 두 팔의 자세를 가깝게 맞춘 뒤 Enter를 누르세요.'
            printf '%s\n' '시작하면 팔로워 토크가 켜지고, 리더가 연결된 뒤 팔로워가 움직일 수 있습니다.'
        fi
        read -r || exit 1
    else
        printf '%s\n' 'OMX 시작 전 점검 실패로 실물 구동을 차단했습니다.' >&2
        if [[ "$desktop" != true || ! -t 0 ]]; then exit 1; fi
        read -r -p '격리된 Mock 웹 UI를 열려면 mock을 입력하세요. Enter만 누르면 종료합니다. ' choice || exit 1
        if [[ "$choice" != mock ]]; then exit 0; fi
        mock=true
        leader=true
        follower=true
        unset OMX_SINGLE_ROLE
        printf '%s\n' '격리된 Mock을 시작합니다. 웹 화면에는 모의 관절과 카메라가 표시됩니다.'
    fi
fi

if [[ "$mock" == true ]]; then
    export ROS_DOMAIN_ID=176
    OMX_LEADER_PORT=/dev/null
    OMX_FOLLOWER_PORT=/dev/null
    if [[ "$desktop" == true ]]; then
        mock_nodes="$(timeout 8s ros2 node list --no-daemon --spin-time 2)" || exit 1
        if [[ -n "$mock_nodes" ]]; then
            printf '%s\n' 'OMX 데스크톱 Mock 도메인 176이 이미 사용 중입니다.' >&2
            exit 1
        fi
    fi
fi
run_log="$(mktemp -d "$workspace/log/omx-run.XXXXXXXX")" || exit 1
printf '%s\n' "$run_log" > "$lock_file" || exit 1
printf '로그  %s\n' "$run_log"

robot_pids=()
if "$follower"; then
    PYTHONUNBUFFERED=1 setsid ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py \
        port_name:="$OMX_FOLLOWER_PORT" init_position:=false use_mock_hardware:="$mock" \
        >"$run_log/follower.log" 2>&1 9>&- &
    follower_pid=$!

    follower_ready=false
    for (( attempt=0; attempt<120; attempt++ )); do
        kill -0 "$follower_pid" 2>/dev/null || break
        if grep -q 'Configured and activated arm_controller' "$run_log/follower.log" &&
           grep -q 'Configured and activated joint_state_broadcaster' "$run_log/follower.log"; then
            follower_ready=true
            break
        fi
        if grep -Eq 'Failed to initialize hardware|process has died' "$run_log/follower.log"; then
            break
        fi
        sleep 0.25
    done
    if [[ "$follower_ready" == false ]]; then
        printf '%s\n' '팔로워가 준비되지 않아 실행을 종료합니다.' >&2
        tail -n 30 "$run_log/follower.log" >&2
        exit 1
    fi

    robot_pids+=("$follower_pid")
fi
if "$leader"; then
    printf '%s\n' '리더를 시작합니다.'
    PYTHONUNBUFFERED=1 setsid ros2 launch open_manipulator_bringup omx_l_leader_ai.launch.py \
        port_name:="$OMX_LEADER_PORT" use_mock_hardware:="$mock" \
        >"$run_log/leader.log" 2>&1 9>&- &
    leader_pid=$!

    leader_ready=false
    for (( attempt=0; attempt<120; attempt++ )); do
        kill -0 "$leader_pid" 2>/dev/null || break
        if [[ -n "${follower_pid:-}" ]]; then kill -0 "$follower_pid" 2>/dev/null || break; fi
        if grep -q 'Configured and activated joint_trajectory_command_broadcaster' "$run_log/leader.log"; then
            leader_ready=true
            break
        fi
        if grep -Eq 'Failed to initialize hardware|process has died' "$run_log/leader.log"; then
            break
        fi
        sleep 0.25
    done
    if [[ "$leader_ready" == false ]]; then
        printf '%s\n' '리더가 준비되지 않았습니다. 양쪽을 종료합니다.' >&2
        tail -n 30 "$run_log/leader.log" >&2
        exit 1
    fi

    robot_pids+=("$leader_pid")
fi

printf '%s\n' '연결된 OMX 장치가 준비됐습니다. Ctrl+C로 종료할 수 있습니다.'
if [[ "$desktop" == true ]]; then
    setsid /bin/bash "$OMX_DASHBOARD_RUNNER" "$run_log" >"$run_log/dashboard.log" 2>&1 9>&- &
    dashboard_pid=$!
    printf '%s\n' '웹 UI를 시작합니다. Isaac Sim은 화면의 시작 버튼으로 여세요.'
    for (( attempt=0; attempt<160; attempt++ )); do
        kill -0 "${robot_pids[@]}" "$dashboard_pid" 2>/dev/null || break
        if [[ -r "$run_log/dashboard-url" ]] && read -r dashboard_url < "$run_log/dashboard-url"; then
            printf 'OMX UI 주소: %s\n' "$dashboard_url"
            break
        fi
        sleep 0.25
    done
    (
        while [[ ! -f "$run_log/shutdown.requested" ]]; do sleep 0.25; done
    ) 9>&- &
    stop_watcher_pid=$!
    wait -n "${robot_pids[@]}" "$dashboard_pid" "$stop_watcher_pid"
    status=$?
    if (( status != 0 )); then
        tail -n 20 "$run_log/dashboard.log" >&2
    fi
else
    wait -n "${robot_pids[@]}"
    status=$?
fi
exit "$status"
