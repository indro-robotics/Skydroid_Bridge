#!/bin/bash
# This script sets up the environment of one skydroid_bridge service role and execs its process.
set -u

WS="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd -P)"
# Exit status the units name in RestartPreventExitStatus: a broken install or an invalid ROS key is not retried.
EX_CONFIG=78
CONFIG_DIR="${SKYDROID_CONFIG_DIR:-${HOME}/.config/skydroid_bridge}"
LEGACY_FLEET="${WS}/config/cameras.yaml"
LIB="${WS}/install/skydroid_cam_bridge/lib/skydroid_cam_bridge"
ROS_SETUP="/opt/ros/humble/setup.bash"
LOCAL_SETUP="${WS}/install/local_setup.bash"
MARKER="${WS}/install/.skydroid_build_incomplete"
LOGS_KEEP=20
EXITS_MAX=400
EXITS_KEEP=200
BOOT_ID_FILE="/proc/sys/kernel/random/boot_id"

usage() {
    cat <<'EOF'
Usage: run.sh core|ros|mavlink|webui [--exited] [--dry-run]
Starts one service role of skydroid_bridge; its unit runs it.
  --exited   records how the last run of the role ended
  --dry-run  prints the start and writes nothing
EOF
}

role=""
exited=0
dry=0
for arg in "$@"; do
    case "${arg}" in
        core|ros|mavlink|webui)
            if [[ -n "${role}" ]]; then usage >&2; exit 2; fi
            role="${arg}" ;;
        --exited) exited=1 ;;
        --dry-run) dry=1 ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
if [[ -z "${role}" ]]; then usage >&2; exit 2; fi

case "${role}" in
    core) unit="skydroid_bridge" ;;
    ros) unit="skydroid_ros" ;;
    mavlink) unit="skydroid_mavlink" ;;
    webui) unit="skydroid_webui" ;;
esac

if [[ ${EUID} -eq 0 ]]; then
    echo "${role}  refused - running as root. Start it with sudo systemctl start ${unit}.service." >&2
    exit 1
fi

LOGS=""
[[ "${role}" == "webui" ]] || LOGS="${SKYDROID_RUN_LOGS:-${WS}/run_logs}/services/${unit}"
SEQ=""
TEE_PID=""

boot_id() {
    local id=""
    { read -r id < "${SKYDROID_BOOT_ID_FILE:-${BOOT_ID_FILE}}"; } 2>/dev/null
    printf '%s' "${id}"
}

uptime_s() {
    local up=""
    { read -r up _ < /proc/uptime; } 2>/dev/null
    printf '%s' "${up%%.*}"
}

# Prints the value of key in a line of key=value words.
field() {
    local word
    for word in $2; do
        if [[ "${word}" == "$1="* ]]; then printf '%s' "${word#*=}"; return; fi
    done
}

# Prints the rest of the first line of text that starts with key=.
value() {
    local line
    while IFS= read -r line; do
        if [[ "${line}" == "$1="* ]]; then printf '%s' "${line#*=}"; return; fi
    done <<< "$2"
}

finish() {
    if [[ -n "${TEE_PID}" ]]; then
        # Closing both writers lets tee drain before the script exits.
        exec 1>&- 2>&-
        wait "${TEE_PID}" 2>/dev/null
    fi
    exit "$1"
}

refuse() {
    echo "$1" >&2
    if [[ -n "${LOGS}" ]] && (( ! dry )); then
        { printf '%s\n' "$1" > "${LOGS}/reason.tmp" && mv -f "${LOGS}/reason.tmp" "${LOGS}/reason"; } 2>/dev/null
    fi
    finish "${EX_CONFIG}"
}

record_exit() {
    local boot up started="" b0 u0 run_s=-1 line
    local result="${SERVICE_RESULT:-}" code="${EXIT_CODE:-}" status="${EXIT_STATUS:-}"
    [[ -n "${LOGS}" ]] || exit 0
    # A start refused while the switch is off is no failure: the first start after on waits no delay.
    if [[ "${status}" == "${EX_CONFIG}" ]] && grep -qs "^${role}  off, adapter not started\." "${LOGS}/reason"; then
        exit 0
    fi
    boot="$(boot_id)"
    up="$(uptime_s)"
    [[ -r "${LOGS}/started" ]] && read -r started < "${LOGS}/started"
    b0="$(field boot "${started}")"
    u0="$(field up "${started}")"
    if [[ -n "${b0}" && "${b0}" == "${boot}" && "${u0}" =~ ^[0-9]+$ && "${up}" =~ ^[0-9]+$ ]]; then
        run_s=$(( up - u0 ))
    fi
    line="boot=${boot:-unknown} run_s=${run_s} result=${result//[[:space:]]/} code=${code//[[:space:]]/}"
    line+=" status=${status//[[:space:]]/} log=$(field seq "${started}") at=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
    if (( dry )); then
        echo "  + append ${LOGS}/exits: ${line}"
        exit 0
    fi
    mkdir -p "${LOGS}" 2>/dev/null || exit 0
    printf '%s\n' "${line}" >> "${LOGS}/exits" 2>/dev/null || exit 0
    if (( $(wc -l < "${LOGS}/exits") > EXITS_MAX )); then
        tail -n "${EXITS_KEEP}" "${LOGS}/exits" > "${LOGS}/exits.tmp" && mv -f "${LOGS}/exits.tmp" "${LOGS}/exits"
    fi
    exit 0
}

open_log() {
    local g="${LOGS}/prior" s n
    if ! mkdir -p "${g}" 2>/dev/null || [[ ! -w "${g}" ]]; then
        echo "run_logs  ${g} not writable by $(id -un). Run sudo chown -R $(id -un) ${WS}/run_logs." >&2
        LOGS=""
        return
    fi
    s="$(cat "${g}/.seq" 2>/dev/null)"
    # Generations are numbered by a counter: a boot with the clock at the epoch would misorder them by time.
    [[ "${s}" =~ ^[0-9]+$ ]] || s=0
    s=$(( s + 1 ))
    echo "${s}" > "${g}/.seq"
    n="${g}/${s}.${INVOCATION_ID:-$$}.log"
    : > "${n}"
    [[ -s "${LOGS}/${unit}.log" ]] && ln -f "${LOGS}/${unit}.log" "${LOGS}/${unit}.prev.log"
    ln -f "${n}" "${LOGS}/${unit}.log"
    rm -f "${LOGS}/reason"
    SEQ="${s}"
    printf 'boot=%s up=%s seq=%s\n' "$(boot_id)" "$(uptime_s)" "${SEQ}" > "${LOGS}/started"
    # SIGINT ignored: the unit stop signals the whole cgroup, and tee keeps writing until the process closes its output.
    exec > >(trap '' INT; exec tee -a "${n}") 2>&1
    TEE_PID=$!
}

# Deletes the start logs beyond the newest LOGS_KEEP, except the first log of the current failure series.
prune_logs() {
    local keep="$1" g="${LOGS}/prior" f total i=0
    local -a logs=()
    mapfile -t logs < <(find "${g}" -maxdepth 1 -name '*.log' -printf '%f\n' 2>/dev/null | sort -V)
    total=${#logs[@]}
    for f in "${logs[@]}"; do
        if (( total - i <= LOGS_KEEP )); then break; fi
        i=$(( i + 1 ))
        [[ -n "${keep}" && "${f%%.*}" == "${keep}" ]] && continue
        rm -f -- "${g:?}/${f}"
    done
}

(( exited )) && record_exit

if [[ -n "${LOGS}" ]] && (( ! dry )); then
    open_log
fi

if [[ ! -r "${ROS_SETUP}" ]]; then
    refuse "ros2  ${ROS_SETUP} missing. Install ROS 2 Humble, then run ${WS}/install.sh."
fi
if [[ -e "${MARKER}" || ! -r "${LOCAL_SETUP}" ]]; then
    refuse "build  incomplete in ${WS}. Run ./install.sh."
fi
# The ROS setup files read unset variables.
set +u
# shellcheck source=/dev/null
source "${ROS_SETUP}"
# shellcheck source=/dev/null
source "${LOCAL_SETUP}"
set -u
# A package outside the workspace tree finds its run_logs through SKYDROID_WS.
export SKYDROID_WS="${WS}"
export SKYDROID_CONFIG_DIR="${CONFIG_DIR}"

case "${role}" in
    core) cmd=("${LIB}/skydroid_cam_bridge" core --config-dir "${CONFIG_DIR}" --legacy "${LEGACY_FLEET}") ;;
    ros|mavlink) cmd=("${LIB}/skydroid_cam_bridge" "${role}") ;;
    webui) cmd=("${LIB}/skydroid_webui") ;;
esac
[[ -x "${cmd[0]}" ]] || refuse "build  incomplete in ${WS}. Run ./install.sh."

# The legacy cameras.yaml contains the ROS keys until the core's first start splits it into node.yaml.
check_source="${CONFIG_DIR}"
if [[ ! -f "${CONFIG_DIR}/node.yaml" && -f "${LEGACY_FLEET}" ]]; then
    check_source="${LEGACY_FLEET}"
fi
# From /: python3 -m puts the working folder first on the import path, and a source checkout there would shadow the installed package.
checks="$(cd / && timeout 60 python3 -m skydroid_cam_bridge.services start-check "${role}" "${check_source}")"
rc=$?
if (( rc == 124 )); then
    echo "${role}  start checks no answer within 60 s" >&2
    finish 1
elif (( rc == 4 )); then
    reason="$(value reason "${checks}")"
    refuse "${reason:-ros  ROS keys refused. Set them in the ROS section.}"
elif (( rc != 0 )); then
    refuse "build  incomplete in ${WS}. Run ./install.sh."
fi
delay="$(value delay "${checks}")"
keep="$(value keep "${checks}")"
domain="$(value domain "${checks}")"
local_only="$(value local "${checks}")"

if (( dry )); then
    [[ "${delay:-0}" == "0" ]] || echo "  + sleep ${delay}"
    [[ "${role}" != "ros" ]] || echo "  + export ROS_DOMAIN_ID=${domain} ROS_LOCALHOST_ONLY=${local_only}"
    echo "  + exec ${cmd[*]}"
    exit 0
fi

[[ -n "${LOGS}" ]] && prune_logs "${keep}"
[[ "${delay:-0}" == "0" ]] || sleep "${delay}"
if [[ "${role}" == "ros" ]]; then
    # Every start replaces what the service manager passed: rcl reads both once, and treats only 1 as on.
    export ROS_DOMAIN_ID="${domain}" ROS_LOCALHOST_ONLY="${local_only}"
fi
if [[ -n "${LOGS}" ]]; then
    printf 'boot=%s up=%s seq=%s\n' "$(boot_id)" "$(uptime_s)" "${SEQ}" > "${LOGS}/started"
fi
# exec keeps the unit's main PID, notify messages and stop signal on the process.
exec "${cmd[@]}"
