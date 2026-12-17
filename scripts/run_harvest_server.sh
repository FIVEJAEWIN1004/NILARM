#!/usr/bin/env bash
# LAPTOP side (Pinky calls this over SSH): run the OMX /harvest Action Server
# at most once, in the background, exactly as verified by hand:
#   source scripts/activate_pumpkin_harvest.sh; export ROS_DOMAIN_ID=99
#   python3 -m arm_control_pkg.pumpkin_harvest.harvest_action_server \
#     --ros-args -p harvest_all_detected:=true
# usage: run_harvest_server.sh start | check | status | build | restart | prescan | match | warmup
#   build:   colcon build --packages-up-to arm_control_pkg in the OMX env
#   restart: SIGTERM exactly the one running server (PID file / exact cmdline),
#            start the current code, wait until /harvest has exactly 1 server
#   prescan: ask the running server for an OMX pre-scan (/harvest/prescan)
#   match:   ksam_nilarm_7th's one call: build only if sources changed, reuse the
#            running server if it predates no source change and is on the
#            /harvest graph, else restart it (READY from its log). No pre-scan:
#            Pinky's drive node asks for it the moment it is armed.
#   warmup:  ksam_nilarm_ready: build if changed, fresh server, no pre-scan
# NILARM_HARVEST_VERSION (default 5 = 7th KSAM; ksam_nilarm_8th sends 8): the
# server's harvest_version; match restarts a running server of another version.
# Log: <repo>/.nilarm_logs/harvest_server.log, PID: harvest_server.pid (git-ignored)
repo="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
log_dir="${repo}/.nilarm_logs"
log="${log_dir}/harvest_server.log"
pid_file="${log_dir}/harvest_server.pid"
domain="${ROS_DOMAIN_ID:-99}"
version="${NILARM_HARVEST_VERSION:-5}"
version_file="${log_dir}/harvest_server.version"

server_pids() {
    pgrep -f -- 'pumpkin_harvest\.harvest_action_server|/harvest_action_server( |$)'
}

use_desktop_display() {
    # The scan shows an OpenCV (Qt/xcb) window; with no X display Qt aborts the
    # whole server mid-harvest. Attach to the logged-in desktop session.
    [[ -n "${DISPLAY}" ]] && return 0
    local sock auth
    sock="$(ls /tmp/.X11-unix/ 2>/dev/null | head -1)"
    auth="$(ls "/run/user/$(id -u)"/.mutter-Xwaylandauth.* 2>/dev/null | head -1)"
    [[ -z "${auth}" && -f "$HOME/.Xauthority" ]] && auth="$HOME/.Xauthority"
    [[ -n "${sock}" && -n "${auth}" ]] || return 1
    export DISPLAY=":${sock#X}" XAUTHORITY="${auth}"
}

in_harvest_env() {  # run "$@" inside the verified OMX/ROS environment
    (cd "${repo}" && source scripts/activate_pumpkin_harvest.sh >/dev/null \
        && export ROS_DOMAIN_ID="${domain}" && "$@")
}

start_server() {
    if pids="$(server_pids)"; then
        echo "harvest server already running (pid ${pids//$'\n'/ }); not starting another"
        return 0
    fi
    use_desktop_display || {
        echo "FAIL: no desktop X display for the OpenCV scan window; log in on the laptop"
        return 1
    }
    echo "=== $(date '+%F %T') start (DISPLAY=${DISPLAY}, ROS_DOMAIN_ID=${domain}, harvest_version ${version})" >>"${log}"
    # 9>&- : the long-running server must not keep holding the start lock.
    setsid nohup bash -c 'cd "$1" && source scripts/activate_pumpkin_harvest.sh \
        && export ROS_DOMAIN_ID="$2" \
        && exec python3 -m arm_control_pkg.pumpkin_harvest.harvest_action_server \
           --ros-args -p harvest_all_detected:=true -p harvest_version:="$3"' \
        _ "${repo}" "${domain}" "${version}" \
        >>"${log}" 2>&1 </dev/null 9>&- &
    pid=$!
    echo "${pid}" >"${pid_file}"
    echo "${version}" >"${version_file}"
    # Only catches an immediate crash (import/env); READY is then polled.
    sleep "${NILARM_HARVEST_SETTLE_SEC:-1}"
    if ! kill -0 "${pid}" 2>/dev/null; then
        echo "FAIL: harvest server exited during startup; last log lines:"
        tail -n 20 "${log}"
        return 1
    fi
    echo "harvest server started (pid ${pid}, log ${log})"
}

stop_server() {  # SIGTERM only the one verified server pid, never a pattern kill
    local pids pid count _
    pids="$(server_pids)" || { echo "no harvest server running"; return 0; }
    count="$(wc -l <<<"${pids}")"
    if (( count > 1 )); then
        echo "FAIL: ${count} harvest servers running (pid ${pids//$'\n'/ }); stop them by hand first"
        return 1
    fi
    pid="$(cat "${pid_file}" 2>/dev/null)"
    if [[ "${pid}" == "${pids}" ]]; then
        echo "stopping harvest server pid ${pid} (PID file verified)"
    else
        pid="${pids}"
        echo "stopping harvest server pid ${pid} (PID file missing/stale; exact cmdline match)"
    fi
    kill -TERM "${pid}" || { echo "FAIL: cannot signal harvest server pid ${pid}"; return 1; }
    for _ in $(seq 1 $(( ${NILARM_HARVEST_STOP_SEC:-15} * 10 ))); do
        kill -0 "${pid}" 2>/dev/null || { rm -f "${pid_file}"; echo "stopped pid ${pid}"; return 0; }
        sleep 0.1
    done
    echo "FAIL: harvest server pid ${pid} did not exit after SIGTERM; not starting another"
    return 1
}

wait_harvest_ready() {  # exactly one /harvest server on the ROS graph
    local servers deadline=$(( SECONDS + ${NILARM_HARVEST_READY_SEC:-30} ))
    while :; do
        servers="$(in_harvest_env timeout 10 ros2 action info /harvest 2>/dev/null \
            | awk '/^Action servers:/ {print $NF; exit}')"
        [[ "${servers}" == 1 ]] && { echo "OK: /harvest ready (1 server)"; return 0; }
        (( SECONDS >= deadline )) && break
        sleep 1
    done
    echo "FAIL: /harvest not ready (servers=${servers:-0}, need 1); log ${log}"
    return 1
}

wait_log_ready() {  # $1 = log size before start: READY printed by the new server
    local pid deadline=$(( SECONDS + ${NILARM_HARVEST_READY_SEC:-30} ))
    pid="$(cat "${pid_file}")"
    until tail -c +$(( $1 + 1 )) "${log}" | grep -q 'Harvest Action Server READY'; do
        if ! kill -0 "${pid}" 2>/dev/null; then
            echo "FAIL: harvest server exited before READY; last log lines:"
            tail -n 20 "${log}"
            return 1
        fi
        (( SECONDS >= deadline )) && { echo "FAIL: /harvest not READY; log ${log}"; return 1; }
        sleep 0.2
    done
    echo "OK: /harvest server READY (pid ${pid})"
}

prescan_request() {  # $1 = timeout s; prints the server's message
    local reply
    reply="$(in_harvest_env timeout "$1" ros2 service call /harvest/prescan \
        std_srvs/srv/Trigger "{}" 2>&1)"
    grep -o "message='[^']*'" <<<"${reply}" || echo "no response"
    grep -q 'success=True' <<<"${reply}"
}

newer_src() {  # prints a server source/env file changed after file $1 (none: empty)
    (cd "${repo}" && find src/arm_control_pkg src/interfaces_pkg src/vision_pkg/models \
        src/vision_pkg/vision_pkg \
        scripts/activate_pumpkin_harvest.sh \
        -type f -newer "$1" -not -path '*/__pycache__/*' -not -path '*/.pytest_cache/*' \
        -not -path '*/test/*' -print -quit 2>/dev/null)
}

build_if_changed() {
    local stamp="${log_dir}/build.stamp" changed
    changed="$(newer_src "${stamp}")"
    if [[ ! -f "${stamp}" || -n "${changed}" ]]; then
        echo "build: ${changed:-first build} changed"
        touch "${stamp}.new"  # edits made during the build still count next time
        bash "$0" build || return 1
        mv "${stamp}.new" "${stamp}"
    else
        echo "build: skipped (no source change)"
    fi
}

case "${1:-start}" in
status)
    pids="$(server_pids)" && echo "running: ${pids//$'\n'/ }" || { echo "not running"; exit 1; }
    ;;
check)
    in_harvest_env python3 -c \
        'import arm_control_pkg.pumpkin_harvest.harvest_action_server, interfaces_pkg.action' \
        || { echo "FAIL: harvest server does not import in the OMX env"; exit 1; }
    echo "OK: OMX env + harvest_action_server import"
    use_desktop_display || { echo "FAIL: no desktop X display (log in on the laptop)"; exit 1; }
    in_harvest_env python3 -c 'import cv2, numpy
cv2.imshow("nilarm check", numpy.zeros((8, 8, 3), "uint8")); cv2.waitKey(1)
cv2.destroyAllWindows()' || { echo "FAIL: OpenCV window cannot open on ${DISPLAY}"; exit 1; }
    echo "OK: OpenCV window on ${DISPLAY}"
    ;;
start)
    mkdir -p "${log_dir}"
    exec 9>"${log_dir}/harvest_server.lock"
    flock -w 20 9 || { echo "FAIL: another start is still in progress"; exit 1; }
    start_server || exit 1
    ;;
build)
    [[ -f "$HOME/venv/omx/bin/activate" ]] || { echo "FAIL: OMX venv missing ($HOME/venv/omx)"; exit 1; }
    cd "${repo}" || exit 1
    source scripts/activate_pumpkin_harvest.sh || { echo "FAIL: OMX/ROS env (scripts/activate_pumpkin_harvest.sh)"; exit 1; }
    export ROS_DOMAIN_ID="${domain}"
    colcon build --packages-up-to arm_control_pkg --symlink-install \
        || { echo "FAIL: colcon build arm_control_pkg"; exit 1; }
    source install/setup.bash || exit 1
    echo "OK: arm_control_pkg built (${repo})"
    ;;
restart)
    mkdir -p "${log_dir}"
    exec 9>"${log_dir}/harvest_server.lock"
    flock -w 20 9 || { echo "FAIL: another start is still in progress"; exit 1; }
    stop_server || exit 1
    start_server || exit 1
    wait_harvest_ready || exit 1
    echo "log: ${log}"
    ;;
prescan)
    prescan_request 15 || exit 1
    ;;
match)
    mkdir -p "${log_dir}"
    exec 9>"${log_dir}/harvest_server.lock"
    flock -w 20 9 || { echo "FAIL: another start is still in progress"; exit 1; }
    build_if_changed || exit 1
    pids="$(server_pids)"
    if [[ -n "${pids}" && "${pids}" == "$(cat "${pid_file}" 2>/dev/null)" \
          && -z "$(newer_src "${pid_file}")" \
          && "$(cat "${version_file}" 2>/dev/null || echo 5)" == "${version}" ]]; then
        echo "reusing harvest server pid ${pids} (harvest_version ${version}, no source change since start)"
        NILARM_HARVEST_READY_SEC="${NILARM_REUSE_READY_SEC:-6}" wait_harvest_ready && exit 0
        echo "reused server is not on the /harvest graph: restarting it"
    fi
    stop_server || exit 1
    log_size="$(stat -c %s "${log}" 2>/dev/null || echo 0)"
    start_server || exit 1
    wait_log_ready "${log_size}" || exit 1
    ;;
warmup)
    # Before the match, on the match Wi-Fi: always a fresh server (a reused
    # one may still sit on the old network), never the pre-scan (arm stays
    # still). The next `match` then reuses it and only asks for the pre-scan.
    mkdir -p "${log_dir}"
    exec 9>"${log_dir}/harvest_server.lock"
    flock -w 20 9 || { echo "FAIL: another start is still in progress"; exit 1; }
    build_if_changed || exit 1
    stop_server || exit 1
    log_size="$(stat -c %s "${log}" 2>/dev/null || echo 0)"
    start_server || exit 1
    wait_log_ready "${log_size}" || exit 1
    ;;
preflight)
    # ksam_check (Pinky) over SSH, read-only: never starts/stops the server or
    # moves the arm. stdin = Pinky's `sha256sum` list of its robot files.
    # Prints OK|WARN|FAIL<TAB>item<TAB>detail lines; exit 1 if any FAIL.
    pinky_sums="$(cat)"
    code_paths="scripts src/nilarm_bringup src/pinky_camera_drive src/pinky_media src/interfaces_pkg"
    out() { printf '%s\t%s\t%s\n' "$1" "$2" "$3"; }
    arm="$(in_harvest_env timeout 60 python3 -m arm_control_pkg.pumpkin_harvest.preflight 2>&1)"
    if grep -qP '^(OK|WARN|FAIL)\t' <<<"${arm}"; then
        grep -P '^(OK|WARN|FAIL)\t' <<<"${arm}"
    else
        out FAIL "노트북 OMX 환경" "점검 모듈 실행 실패: $(tail -n 1 <<<"${arm}")"
    fi
    if use_desktop_display && in_harvest_env timeout 20 python3 -c 'import cv2, numpy
cv2.imshow("nilarm check", numpy.zeros((8, 8, 3), "uint8")); cv2.waitKey(1)
cv2.destroyAllWindows()' >/dev/null 2>&1; then
        out OK "노트북 화면" "스캔 창 표시 가능 (${DISPLAY})"
    else
        out FAIL "노트북 화면" "스캔 창을 띄울 수 없음 -> 노트북 화면 로그인/잠금 해제"
    fi
    if pids="$(server_pids)"; then
        if (( $(wc -l <<<"${pids}") > 1 )); then
            out FAIL "수확 서버" "${pids//$'\n'/ } 여러 개 실행 중 -> 하나만 남기세요"
        elif [[ ! -f "${pid_file}" || -n "$(newer_src "${pid_file}")" ]]; then
            out WARN "수확 서버" "실행 중이지만 코드가 그 뒤에 바뀜 -> ksam_nilarm_ready 로 재시작"
        else
            out OK "수확 서버" "실행 중 (pid ${pids}, 최신 코드)"
        fi
    else
        out WARN "수확 서버" "꺼져 있음 -> ksam_nilarm_ready 로 켜세요 (ksam_nilarm_7th 도 켜 줌)"
    fi
    ac="$(cat /sys/class/power_supply/A*/online 2>/dev/null | head -1)"
    bat="$(cat /sys/class/power_supply/BAT*/capacity 2>/dev/null | head -1)"
    if [[ "${ac}" == 1 ]]; then
        out OK "노트북 전원" "충전기 연결${bat:+ (배터리 ${bat}%)}"
    elif [[ -n "${bat}" ]] && (( bat < 30 )); then
        out FAIL "노트북 전원" "배터리 ${bat}%, 충전기 없음 -> 충전기 연결"
    else
        out WARN "노트북 전원" "충전기 없음${bat:+ (배터리 ${bat}%)}"
    fi
    if [[ -z "${pinky_sums}" ]]; then
        out WARN "코드 동기화" "Pinky 파일 목록을 받지 못해 비교 못함"
    else
        stale="$(cd "${repo}" && git ls-files -- ${code_paths} \
            | grep -v '/test/' | while read -r f; do
                want="$(sha256sum "${f}" | cut -d' ' -f1)"
                have="$(awk -v f="${f}" '$2 == f {print $1; exit}' <<<"${pinky_sums}")"
                [[ "${have}" == "${want}" ]] || echo "${f}"
            done)"
        if [[ -z "${stale}" ]]; then
            out OK "코드 동기화" "Pinky 코드가 노트북과 같음"
        else
            out FAIL "코드 동기화" "Pinky와 다른 파일 $(wc -l <<<"${stale}")개: $(head -3 <<<"${stale}" | paste -sd' ')... -> 노트북에서 Pinky로 복사"
        fi
    fi
    ;;
*)
    echo "usage: $0 start|check|status|build|restart|prescan|match|warmup|preflight" >&2
    exit 2
    ;;
esac
