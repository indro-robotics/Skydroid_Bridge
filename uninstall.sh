#!/bin/bash
# This script removes what install.sh added to this host, keeps what was present before and lists both; --help lists the options.
# No -e: a failed item is reported and stays in the manifest, and the remaining steps still run.
set -u -o pipefail

SELF="$(readlink -f "${BASH_SOURCE[0]}")"
WS="$(cd "$(dirname "${SELF}")" && pwd -P)"
SESSION="skydroid-setup"
CORE_UNIT="skydroid_bridge.service"
RESUME_UNIT="skydroid-setup-resume.service"
# The web UI and the adapters stop before the core they depend on.
SYSTEM_UNITS=(skydroid_webui.socket skydroid_webui.service skydroid_ros.service skydroid_mavlink.service skydroid_bridge.service)
# Router first while its root helper and sudo rule exist, sudoers before units, shell block and manifest last for a resumable re-run.
STEPS=(router permission units network entries session packages linger workspace last)
PROFILE_NAMES=(Skydroid-G30 Skydroid-direct)
LOG_KEEP=10

ROOT="${SKYDROID_ROOT:-}"
ROOT_N=""
[[ -z "${ROOT}" ]] || ROOT_N="$(readlink -m -- "${ROOT}")"
HOME_DIR="${SKYDROID_HOME:-${HOME}}"
STATE_DIR="${SKYDROID_STATE_DIR:-${HOME_DIR}/.skydroid_setup}"
LOCK_FILE="${ROOT}/run/lock/skydroid_bridge.setup.lock"
ROOT_HELPER="${ROOT}/usr/local/lib/skydroid_bridge/skydroid_network"
LEGACY_ENV="${ROOT}/etc/default/skydroid_bridge"
LINGER_DIR="${ROOT}/var/lib/systemd/linger"
TMUX_RUN="${WS}/scripts/skydroid_tmux_run.sh"
NET_HELPER="${WS}/scripts/skydroid_network.sh"
CONFIG_DIR="${HOME_DIR}/.config/skydroid_bridge"
NODE_FILE="${CONFIG_DIR}/node.yaml"
ROUTER_MARK="# managed by skydroid_bridge"
USER_NAME="$(id -un)"

read -r -a SYSTEMCTL <<< "${SKYDROID_SYSTEMCTL:-systemctl}"
read -r -a NMCLI <<< "${SKYDROID_NMCLI:-nmcli}"
read -r -a APT <<< "${SKYDROID_APT:-apt-get}"
read -r -a PIP <<< "${SKYDROID_PIP:-python3 -I -m pip}"
# The router module of the source tree: the build may already be gone, and it imports no ROS package.
# shellcheck disable=SC2016
ROUTER_CMD=(python3 -I -c 'import sys; sys.path.insert(0, sys.argv[1]); from skydroid_cam_bridge.mavlink_router import main; sys.exit(main(sys.argv[2:]))' "${WS}/src/skydroid_cam_bridge")
[[ -z "${SKYDROID_ROUTER:-}" ]] || read -r -a ROUTER_CMD <<< "${SKYDROID_ROUTER}"

DRY_RUN=0
HELP=0
REMOVE_ROUTER=0
MODE=""
WS_REC="${WS}"
LOG=""
PLAN_TEXT=""
ARMED_LINE=""
DPKG_BROKEN=0
NEED_ROOT=0
SUDO_READY=0
REFRESHER=""
RECORD_WRITTEN=0
OTHER_WS_DONE=0
CHANGE_OUT=""
SIM_OUT=""
SIM_ERR=""
WS_NEED_ERR=""
ROUTER_FILE=""
ROUTER_ROOT=0
ROUTER_KEPT=""
ROUTER_KEPT_FIX=""
ROUTER_SKIP=""
ROUTER_SKIP_FIX=""
ROUTER_MANAGE=on
ROUTER_NODE_ERR=""
ROUTER_CONF=""
ROUTER_REFUSAL=""

# One entry per plan line: action, kind, the record's fields, its step, its state and its closing-line category.
declare -a I_ACT=() I_KIND=() I_ID=() I_F4=() I_F5=() I_REC=() I_EXTRA=() I_STEP=() I_STATE=() I_CAT=() I_NOTE=() I_CHANGED=()
declare -a MEDIA_ROOTS=() MEDIA_TEXT=() REC_CACHES=() PROTECT=() OTHER_WS=() LEFT_FIX=() PLAN_NOTES=() EXTRA_RETAIN=() DELETED=()
declare -A STEP_RESULT=() SIM=() REASON=() WS_NEED=() APT_FINAL=() PIP_FINAL=() STOP_OUT=()

if [[ -t 1 ]]; then
    RED=$'\033[0;31m'; GREEN=$'\033[0;32m'; YELLOW=$'\033[1;33m'; NC=$'\033[0m'
else
    RED=''; GREEN=''; YELLOW=''; NC=''
fi

# shellcheck source=scripts/skydroid_manifest.sh
. "${WS}/scripts/skydroid_manifest.sh" || true

usage() {
    cat << 'EOF'
Usage: ./uninstall.sh [--dry-run] [--remove-router-endpoints]
Removes what ./install.sh added to this host, keeps what was present before and lists both.
The media folder, the camera settings and the setup logs are kept; the closing lines name them.
  --dry-run                  prints the plan and every command; changes nothing
  --remove-router-endpoints  removes the router endpoints of the bridge also with Manage router file off
Exit codes: 0 removed, 1 an item failed, 2 usage error, 4 refused.
EOF
}

say() {
    printf '%s\n' "$*"
    [[ -z "${LOG}" ]] || printf '%s\n' "$*" >> "${LOG}"
}

tagged() {
    local tag="$1" color="$2" fd="$3"
    shift 3
    printf '  %s%s%s %s\n' "${color}" "${tag}" "${color:+${NC}}" "$*" >&"${fd}"
    [[ -z "${LOG}" ]] || printf '  %s %s\n' "${tag}" "$*" >> "${LOG}"
}
ok()   { tagged '[OK]   ' "${GREEN}" 1 "$*"; }
warn() { tagged '[WARN] ' "${YELLOW}" 1 "$*"; }
err()  { tagged '[ERROR]' "${RED}" 2 "$*"; }
fix()  { say "          FIX: $*"; }

refuse() {
    printf 'uninstall  refused - %s\n' "$*" >&2
    [[ -z "${LOG}" ]] || printf 'uninstall  refused - %s\n' "$*" >> "${LOG}"
}

# The plan goes to the terminal now and into the attempt log once it opens.
plan_say() {
    say "$*"
    PLAN_TEXT+="$*"$'\n'
}

join_by() {
    local sep="$1" out="" x
    shift
    for x in "$@"; do out+="${out:+${sep}}${x}"; done
    printf '%s' "${out}"
}

last_line() {
    local s="$1"
    while [[ "${s}" == *$'\n' ]]; do s="${s%$'\n'}"; done
    printf '%s' "${s##*$'\n'}"
}

human_size() {
    awk -v b="$1" 'BEGIN {
        if (b < 1000) printf "%d B", b
        else if (b < 1000000) printf "%d KB", b / 1000 + 0.5
        else if (b < 1000000000) printf "%.1f MB", b / 1000000
        else printf "%.1f GB", b / 1000000000 }'
}

# A path compared with another resolves its existing parts, so a path through the workspace link matches the physical one.
norm_path() { readlink -m -- "$1"; }

is_system_path() {
    local p
    p="$(norm_path "$1")"
    case "${p}" in
        "${ROOT_N}/etc/"*|"${ROOT_N}/usr/"*|"${ROOT_N}/var/"*|"${ROOT_N}/opt/"*|"${ROOT_N}/run/"*) return 0 ;;
    esac
    return 1
}

show_cmd() {
    local as="$1"
    shift
    case "${as}" in
        root) set -- sudo "$@" ;;
        root-home) set -- sudo -H "$@" ;;
    esac
    printf '  +'
    printf ' %q' "$@"
    printf '\n'
}

log_cmd() {
    [[ -n "${LOG}" ]] || return 0
    show_cmd "$@" >> "${LOG}"
}

run() {
    if (( DRY_RUN )); then show_cmd user "$@"; return 0; fi
    log_cmd user "$@"
    "$@"
}

srun() {
    if (( DRY_RUN )); then show_cmd root "$@"; return 0; fi
    log_cmd root "$@"
    sudo -n "$@"
}

# Runs one host change with its output in CHANGE_OUT and the attempt log: change user|root|root-home <command>...
change() {
    local as="$1" rc
    shift
    CHANGE_OUT=""
    if (( DRY_RUN )); then
        show_cmd "${as}" "$@"
        return 0
    fi
    log_cmd "${as}" "$@"
    case "${as}" in
        root) CHANGE_OUT="$(sudo -n "$@" 2>&1 < /dev/null)" ;;
        root-home) CHANGE_OUT="$(sudo -n -H "$@" 2>&1 < /dev/null)" ;;
        *) CHANGE_OUT="$("$@" 2>&1 < /dev/null)" ;;
    esac
    rc=$?
    if [[ -n "${LOG}" && -n "${CHANGE_OUT}" ]]; then printf '%s\n' "${CHANGE_OUT}" >> "${LOG}"; fi
    return "${rc}"
}

parse_args() {
    while (( $# )); do
        case "$1" in
            --yes|-y) ;;
            --dry-run) DRY_RUN=1 ;;
            --remove-router-endpoints) REMOVE_ROUTER=1 ;;
            -h|--help) HELP=1 ;;
            *)
                printf 'argument  %s unknown. Run ./uninstall.sh --help.\n' "$1" >&2
                return 2
                ;;
        esac
        shift
    done
}

# Under SKYDROID_ROOT every host command runs through an override; without it no override may run, as sudo would run it as root.
check_overrides() {
    local v c p
    if [[ -n "${ROOT}" ]]; then
        if [[ "${ROOT}" != /?* || "${ROOT}" == */ ]]; then
            refuse "SKYDROID_ROOT ${ROOT} is not an alternate root. Set it to an absolute path below /."
            return 1
        fi
        for v in SKYDROID_SYSTEMCTL SKYDROID_NMCLI SKYDROID_APT SKYDROID_PIP SKYDROID_ROUTER; do
            if [[ -z "${!v:-}" ]]; then
                refuse "SKYDROID_ROOT set without ${v}. Set ${v} to its override."
                return 1
            fi
        done
        for c in sudo loginctl; do
            p="$(command -v "${c}" 2> /dev/null)" || continue
            p="$(readlink -f -- "${p}")"
            case "${p}" in
                /usr/*|/bin/*|/sbin/*)
                    refuse "SKYDROID_ROOT set while ${c} is ${p}. Put the ${c} override first on PATH."
                    return 1
                    ;;
            esac
        done
    else
        for v in SKYDROID_SYSTEMCTL SKYDROID_NMCLI SKYDROID_APT SKYDROID_PIP SKYDROID_DPKG_QUERY SKYDROID_IP SKYDROID_ROUTER; do
            if [[ -n "${!v:-}" ]]; then
                refuse "${v} set without SKYDROID_ROOT. Set SKYDROID_ROOT to the alternate root."
                return 1
            fi
        done
    fi
}

# systemctl --user reaches the manager on its private socket, or on the session bus that dbus-user-session adds.
user_manager_at() { [[ -S "$1/systemd/private" || -S "$1/bus" ]]; }

# A su, sudo or bare SSH shell carries no XDG_RUNTIME_DIR, so systemctl --user finds no manager; points this run at the user's manager.
user_bus() {
    local dir
    [[ -z "${ROOT}" && -z "${XDG_RUNTIME_DIR:-}" ]] || return 0
    dir="/run/user/$(id -u)"
    user_manager_at "${dir}" || return 0
    export XDG_RUNTIME_DIR="${dir}"
    [[ -n "${DBUS_SESSION_BUS_ADDRESS:-}" || ! -S "${dir}/bus" ]] || export DBUS_SESSION_BUS_ADDRESS="unix:path=${dir}/bus"
}

refuse_locked() {
    local pid=""
    { read -r pid < "${LOCK_FILE}"; } 2> /dev/null
    [[ "${pid}" =~ ^[0-9]+$ ]] || pid=""
    refuse "setup running${pid:+, pid ${pid}}. Run ./uninstall.sh once it ends."
}

# A dry run only checks the lock, so it creates no file.
take_lock() {
    if (( DRY_RUN )); then
        [[ -e "${LOCK_FILE}" ]] || return 0
        exec 9< "${LOCK_FILE}" || return 0
        if ! flock -n 9; then
            exec 9<&-
            refuse_locked
            return 1
        fi
        exec 9<&-
        return 0
    fi
    if ! exec 9>> "${LOCK_FILE}"; then
        refuse "lock ${LOCK_FILE} not writable. Check that ${LOCK_FILE%/*} exists."
        return 1
    fi
    if ! flock -n 9; then
        refuse_locked
        return 1
    fi
    printf '%s\n' "$$" > "${LOCK_FILE}"
}

# Sets ARMED_LINE; a core that answers decides, a core that is not running cannot report an armed vehicle.
probe_armed() {
    local out line active="" sub="" ans="" rc=1 ctl=""
    ARMED_LINE=""
    out="$("${SYSTEMCTL[@]}" show -p ActiveState -p SubState "${CORE_UNIT}" 2> /dev/null)" || out=""
    while IFS= read -r line; do
        case "${line}" in
            ActiveState=*) active="${line#*=}" ;;
            SubState=*) sub="${line#*=}" ;;
        esac
    done <<< "${out}"
    if [[ "${active}" == activating || "${sub}" == auto-restart ]]; then
        refuse "${CORE_UNIT} restarting. Run ./uninstall.sh again once it is active, or stop it with sudo systemctl stop skydroid_bridge."
        return 1
    fi
    case "${active}" in
        active|reloading|deactivating) ;;
        *)
            ARMED_LINE="armed  unknown, core not running"
            return 0
            ;;
    esac
    ctl="$(command -v skydroidctl 2> /dev/null)" || ctl=""
    [[ -n "${ctl}" || ! -x "${ROOT}/usr/local/bin/skydroidctl" ]] || ctl="${ROOT}/usr/local/bin/skydroidctl"
    if [[ -n "${ctl}" ]]; then
        ans="$(timeout 20 "${ctl}" armed 2> /dev/null)"
        rc=$?
        ans="${ans%%$'\n'*}"
        ans="${ans//[[:space:]]/}"
    fi
    case "${ans}" in
        armed)
            refuse "vehicle armed. Disarm, then run ./uninstall.sh."
            return 1
            ;;
        disarmed) (( rc != 0 )) || ARMED_LINE="armed  no" ;;
        unknown) (( rc != 0 )) || ARMED_LINE="armed  unknown, no MAVLink session" ;;
    esac
    if [[ -z "${ARMED_LINE}" ]]; then
        refuse "armed state unreadable from ${CORE_UNIT}. Stop it with sudo systemctl stop skydroid_bridge, then run ./uninstall.sh."
        return 1
    fi
}

preflight() {
    local owner session rc
    if (( EUID == 0 )); then
        refuse "running as root. Run ./uninstall.sh as the user that installed skydroid_bridge."
        return 4
    fi
    check_overrides || return 4
    user_bus
    if ! declare -F manifest_plan > /dev/null; then
        refuse "${WS}/scripts/skydroid_manifest.sh not loaded. Restore it from the repository."
        return 4
    fi
    take_lock || return 4
    if [[ -e "$(manifest_path)" && ! -r "$(manifest_path)" ]]; then
        refuse "$(manifest_path) unreadable. Check its owner and mode, root 0644."
        return 4
    fi
    manifest_exists
    rc=$?
    case "${rc}" in
        0) MODE=manifest ;;
        2)
            refuse "$(manifest_path) format $(manifest_meta format), expected ${MANIFEST_FORMAT}. Run the uninstall.sh of the release that installed it."
            return 4
            ;;
        *) MODE=owned ;;
    esac
    if [[ "${MODE}" == manifest ]] && owner="$(manifest_owner)"; then
        if [[ "${owner%%$'\t'*}" != "${USER_NAME}" ]]; then
            refuse "installed by ${owner%%$'\t'*} for ${owner#*$'\t'}. Run ${owner#*$'\t'}/uninstall.sh as ${owner%%$'\t'*}."
            return 4
        fi
        [[ ! -d "${owner#*$'\t'}" ]] || WS_REC="$(cd -P -- "${owner#*$'\t'}" && pwd -P)"
    fi
    session="$(bash "${TMUX_RUN}" --status setup 2> /dev/null)" || session=""
    if [[ "${session}" == running ]]; then
        refuse "setup running in tmux session ${SESSION}. Attach: tmux attach -t ${SESSION}"
        return 4
    fi
    probe_armed || return 4
    if [[ "${MODE}" == manifest && -n "$(dpkg --audit 2>&1)" ]]; then DPKG_BROKEN=1; fi
    return 0
}

# Prints the step of a file, folder or link: the order of the steps decides when it is removed.
path_step() {
    local p
    p="$(norm_path "${1%/*}")/${1##*/}"
    case "${p}/" in
        "${ROOT_N}/etc/sudoers.d/"*) echo permission ;;
        "${ROOT_N}/etc/systemd/"*) echo units ;;
        "${ROOT_N}/etc/NetworkManager/"*) echo network ;;
        "${WS_REC}/install/skydroid_msgs/"*) echo entries ;;
        "${WS_REC}/"*) echo workspace ;;
        "$(norm_path "${HOME_DIR}")/"*|"$(norm_path "${STATE_DIR}")/"*) echo last ;;
        *) echo entries ;;
    esac
}

item_step() {
    case "$1" in
        unit) echo units ;;
        nm) echo network ;;
        apt|pip) echo packages ;;
        setting) if [[ "$2" == linger ]]; then echo linger; else echo none; fi ;;
        block) echo last ;;
        file|dir|link) path_step "$2" ;;
        *) echo none ;;
    esac
}

initial_cat() {
    case "$1" in
        remove|purge) echo remove ;;
        keep) case "$3" in preexisting|adopted) echo before ;; *) echo notcreated ;; esac ;;
        leave) if [[ "$2" == setting ]]; then echo leftpath; else echo left; fi ;;
        manual|changed) echo needed ;;
        *) echo none ;;
    esac
}

load_plan() {
    local line act rec extra i
    local -a f
    while IFS= read -r line; do
        [[ -n "${line}" && "${line}" == *$'\t'* ]] || continue
        act="${line%%$'\t'*}"
        rec="${line#*$'\t'}"
        extra=""
        if [[ "${rec}" == *$'\t.\t'* ]]; then
            extra="${rec#*$'\t.\t'}"
            rec="${rec%%$'\t.\t'*}"$'\t.'
        fi
        IFS=$'\t' read -r -a f <<< "${rec}"
        i=${#I_ACT[@]}
        I_ACT[i]="${act}"
        I_KIND[i]="${f[0]}"
        I_ID[i]="${f[1]:-}"
        I_F4[i]="${f[3]:-}"
        I_F5[i]="${f[4]:-}"
        I_REC[i]="${rec}"
        I_EXTRA[i]="${extra}"
        I_STEP[i]="$(item_step "${f[0]}" "${f[1]:-}")"
        I_STATE[i]=planned
        I_CAT[i]="$(initial_cat "${act}" "${f[0]}" "${f[2]:-}")"
        I_CHANGED[i]=0
        case "${act}" in
            manual) I_NOTE[i]="marked manual after the install" ;;
            changed) I_NOTE[i]="changed after the install" ;;
            *) I_NOTE[i]="" ;;
        esac
    done <<< "$1"
}

item_name() {
    local i="$1"
    case "${I_KIND[i]}" in
        pip) printf '%s %s' "${I_ID[i]}" "${I_EXTRA[i]:-${I_F4[i]}}" ;;
        setting)
            case "${I_ID[i]}" in
                linger) printf 'linger of %s' "${USER_NAME}" ;;
                rosdep_init) printf '%s' "${ROOT}/etc/ros/rosdep/sources.list.d/20-default.list" ;;
                rosdep_update) printf '%s' "${HOME_DIR}/.ros/rosdep" ;;
                *) printf '%s' "${I_ID[i]}" ;;
            esac
            ;;
        *) printf '%s' "${I_ID[i]}" ;;
    esac
}

# The last step's lines name the shell files and the state they touch, not the step.
subject_of() {
    case "${I_STEP[$1]}:${I_KIND[$1]}" in
        last:block) echo shell ;;
        last:*) echo state ;;
        *) echo "${I_STEP[$1]}" ;;
    esac
}

fail_item() {
    local i="$1"
    shift
    I_STATE[i]=failed
    STEP_RESULT["${I_STEP[i]}"]=failed
    [[ -z "$*" ]] || err "$(subject_of "${i}")  $*"
}

# Prints the indexes of the items a step removes, optionally of the kinds named.
items_in() {
    local step="$1" i k
    shift
    for i in "${!I_ACT[@]}"; do
        [[ "${I_STEP[i]}" == "${step}" && "${I_STATE[i]}" == planned ]] || continue
        [[ "${I_ACT[i]}" == remove || "${I_ACT[i]}" == purge ]] || continue
        if (( $# == 0 )); then
            echo "${i}"
            continue
        fi
        for k in "$@"; do
            if [[ "${I_KIND[i]}" == "${k}" ]]; then
                echo "${i}"
                break
            fi
        done
    done
}

other_workspaces() {
    local f w ws_n
    (( OTHER_WS_DONE )) && return 0
    OTHER_WS_DONE=1
    OTHER_WS=()
    ws_n="$(norm_path "${WS}")"
    while IFS= read -r f; do
        [[ -n "${f}" ]] || continue
        w="$(norm_path "${f%/install/.colcon_install_layout}")"
        [[ "${w}" == "${WS_REC}" || "${w}" == "${ws_n}" ]] && continue
        OTHER_WS+=("${w}")
    done < <(find "${HOME_DIR}" -maxdepth 5 -name .colcon_install_layout -path '*/install/.colcon_install_layout' 2> /dev/null | LC_ALL=C sort -u)
}

# Fills WS_NEED[package] with the other workspaces whose rosdep keys resolve to it; rc 1 sets WS_NEED_ERR.
ws_apt_needs() {
    local w keys k out line key="" inst="" p n=0
    local -A key_ws=()
    WS_NEED=()
    WS_NEED_ERR=""
    other_workspaces
    for w in "${OTHER_WS[@]}"; do
        [[ -d "${w}/src" ]] || continue
        if ! command -v rosdep > /dev/null 2>&1; then
            WS_NEED_ERR="rosdep not installed, keys of ${w} unread"
            return 1
        fi
        # Installed ROS keys drop out of rosdep keys while ROS is sourced.
        if ! keys="$(env -u AMENT_PREFIX_PATH -u ROS_PACKAGE_PATH timeout 300 rosdep keys --from-paths "${w}/src" --ignore-src --rosdistro humble 2> /dev/null)"; then
            WS_NEED_ERR="rosdep keys of ${w} unreadable"
            return 1
        fi
        for k in ${keys}; do key_ws["${k}"]+="${key_ws[${k}]:+, }${w}"; done
    done
    (( ${#key_ws[@]} )) || return 0
    out="$(env -u AMENT_PREFIX_PATH -u ROS_PACKAGE_PATH timeout 300 rosdep resolve "${!key_ws[@]}" --rosdistro humble 2> /dev/null)"
    while IFS= read -r line; do
        case "${line}" in
            '#ROSDEP['*']') key="${line#\#ROSDEP[}"; key="${key%]}"; inst="" ;;
            '#'*) inst="${line#\#}"; n=$((n + 1)) ;;
            *)
                [[ "${inst}" == apt && -n "${key}" ]] || continue
                for p in ${line}; do WS_NEED["${p}"]="${key_ws[${key}]:-}"; done
                ;;
        esac
    done <<< "${out}"
    if (( n == 0 )); then
        WS_NEED_ERR="rosdep resolve answered no key of ${OTHER_WS[*]}"
        return 1
    fi
}

# Sets SIM_OUT to the packages apt-get -s removes with the ones named, space separated; rc 1 sets SIM_ERR.
apt_sim_into() {
    local out rc
    out="$(LC_ALL=C "${APT[@]}" -s -o APT::Get::AutomaticRemove=false remove "$@" 2>&1 < /dev/null)"
    rc=$?
    SIM_OUT=""
    SIM_ERR=""
    if (( rc != 0 )); then
        SIM_ERR="$(last_line "${out}")"
        return 1
    fi
    SIM_OUT="$(awk '$1 == "Remv" || $1 == "Purg" { p = $2; sub(/:.*/, "", p); print p }' <<< "${out}" | LC_ALL=C sort -u | tr '\n' ' ')"
    SIM_OUT="${SIM_OUT% }"
}

# Drops from the set each package whose removal alone removes a package outside the set and the allowed ones, until stable.
reduce_set() {
    local -n set_ref="$1" allowed_ref="$2"
    local p q outside changed=1
    while (( changed )); do
        changed=0
        for p in "${!set_ref[@]}"; do
            [[ -n "${set_ref[${p}]:-}" ]] || continue
            if [[ -z "${SIM[${p}]+x}" ]]; then
                if apt_sim_into "${p}"; then SIM["${p}"]="${SIM_OUT}"; else SIM["${p}"]="!${SIM_ERR}"; fi
            fi
            if [[ "${SIM[${p}]}" == '!'* ]]; then
                REASON["${p}"]="!removal not simulated: ${SIM[${p}]#!}"
                unset "set_ref[${p}]"
                changed=1
                continue
            fi
            outside=""
            for q in ${SIM[${p}]}; do
                [[ -n "${set_ref[${q}]:-}" || -n "${allowed_ref[${q}]:-}" ]] || outside+="${outside:+, }${q}"
            done
            if [[ -n "${outside}" ]]; then
                REASON["${p}"]="needed by ${outside}"
                unset "set_ref[${p}]"
                changed=1
            fi
        done
    done
}

# Succeeds when one simulation of the whole set removes exactly the set; SIM_ERR names the difference otherwise.
set_removes_exactly() {
    local -n want_ref="$1"
    local q extra="" missing=""
    local -A got=()
    (( ${#want_ref[@]} )) || return 0
    apt_sim_into "${!want_ref[@]}" || return 1
    for q in ${SIM_OUT}; do
        got["${q}"]=1
        [[ -n "${want_ref[${q}]:-}" ]] || extra+="${extra:+, }${q}"
    done
    for q in "${!want_ref[@]}"; do
        [[ -n "${got[${q}]:-}" ]] || missing+="${missing:+, }${q}"
    done
    [[ -z "${extra}${missing}" ]] && return 0
    SIM_ERR="${extra:+also removes ${extra}}${extra:+${missing:+; }}${missing:+leaves ${missing}}"
    return 1
}

# Decides the apt candidates: manual marks and other workspaces keep a package, then the removal simulation.
plan_apt() {
    local i p ws_ok=1
    # shellcheck disable=SC2034
    local -A cand=() none=() leave=()
    APT_FINAL=()
    LEFT_FIX=()
    for i in "${!I_ACT[@]}"; do
        [[ "${I_KIND[i]}" == apt ]] || continue
        case "${I_ACT[i]}" in
            purge|remove) cand["${I_ID[i]}"]="${i}" ;;
            leave) leave["${I_ID[i]}"]="${i}" ;;
        esac
    done
    (( ${#cand[@]} + ${#leave[@]} )) || return 0
    if ! ws_apt_needs; then
        ws_ok=0
        PLAN_NOTES+=("apt  ${WS_NEED_ERR}; application packages kept")
        PLAN_NOTES+=("FIX: rosdep update, then run ./uninstall.sh again")
        for p in "${!cand[@]}"; do
            i="${cand[${p}]}"
            I_STATE[i]=failed
            I_CAT[i]=needed
            STEP_RESULT[packages]=failed
        done
        cand=()
    fi
    for p in "${!cand[@]}"; do
        [[ -n "${WS_NEED[${p}]:-}" ]] || continue
        REASON["${p}"]="needed by ${WS_NEED[${p}]}"
        unset "cand[${p}]"
    done
    reduce_set cand none
    if ! set_removes_exactly cand; then
        PLAN_NOTES+=("apt  removal of $(join_by ', ' "${!cand[@]}") stopped: ${SIM_ERR}")
        for p in "${!cand[@]}"; do REASON["${p}"]="!removal stopped: ${SIM_ERR}"; done
        cand=()
    fi
    for p in "${!cand[@]}"; do APT_FINAL["${p}"]="${cand[${p}]}"; done
    for i in "${!I_ACT[@]}"; do
        [[ "${I_KIND[i]}" == apt && ( "${I_ACT[i]}" == purge || "${I_ACT[i]}" == remove ) ]] || continue
        p="${I_ID[i]}"
        [[ -z "${APT_FINAL[${p}]:-}" && -n "${REASON[${p}]:-}" ]] || continue
        I_CAT[i]=needed
        if [[ "${REASON[${p}]}" == '!'* ]]; then
            I_NOTE[i]="${REASON[${p}]#!}"
            I_STATE[i]=failed
            STEP_RESULT[packages]=failed
        else
            I_NOTE[i]="${REASON[${p}]}"
            I_STATE[i]=kept
        fi
    done
    # The FIX line of the low-level packages names only what apt-get remove removes without any other package.
    (( ${#leave[@]} && ws_ok )) || return 0
    for p in "${!leave[@]}"; do
        [[ -z "${WS_NEED[${p}]:-}" ]] || unset "leave[${p}]"
    done
    reduce_set leave APT_FINAL
    for p in "${!APT_FINAL[@]}"; do leave["${p}"]=1; done
    if set_removes_exactly leave; then
        for p in "${!leave[@]}"; do
            [[ -n "${APT_FINAL[${p}]:-}" ]] || LEFT_FIX+=("${p}")
        done
        mapfile -t LEFT_FIX < <(printf '%s\n' "${LEFT_FIX[@]}" | LC_ALL=C sort)
        [[ -n "${LEFT_FIX[0]:-}" ]] || LEFT_FIX=()
    fi
}

# Decides the pip packages: a distribution that requires one outside the set keeps it.
plan_pip() {
    local i n line name req changed=1 out
    local -A set=()
    PIP_FINAL=()
    for i in "${!I_ACT[@]}"; do
        [[ "${I_KIND[i]}" == pip && "${I_ACT[i]}" == remove ]] || continue
        set["${I_ID[i]}"]="${i}"
    done
    (( ${#set[@]} )) || return 0
    if ! out="$(manifest_pip_requirers "${!set[@]}" 2>&1)"; then
        for n in "${!set[@]}"; do
            i="${set[${n}]}"
            I_STATE[i]=failed
            I_CAT[i]=needed
            I_NOTE[i]="requirers unreadable: $(last_line "${out}")"
            STEP_RESULT[packages]=failed
        done
        return 0
    fi
    while (( changed )); do
        changed=0
        while IFS=$'\t' read -r name req; do
            [[ -n "${name}" && -n "${set[${name}]:-}" && -z "${set[${req}]:-}" ]] || continue
            i="${set[${name}]}"
            I_STATE[i]=kept
            I_CAT[i]=needed
            I_NOTE[i]="needed by ${req}"
            unset "set[${name}]"
            changed=1
        done <<< "${out}"
    done
    for n in "${!set[@]}"; do PIP_FINAL["${n}"]="${set[${n}]}"; done
}

# Prints "folder<TAB>value<TAB>base" per media folder; an unsplit cameras.yaml resolves against the workspace, the rest against home.
read_fleet() {
    local legacy="${WS_REC}/config/cameras.yaml"
    # shellcheck disable=SC2016
    python3 -I -c '
import glob
import os
import sys
try:
    import yaml
except ImportError:
    sys.exit(0)
config, legacy, home, ws = sys.argv[1:5]
def load(path):
    try:
        with open(path, encoding="utf-8") as fh:
            doc = yaml.safe_load(fh)
    except Exception:
        return None
    return doc if isinstance(doc, dict) else None
def text(s):
    return isinstance(s, str) and s != "" and all(" " <= c and c != "\x7f" for c in s)
def folder(block, base):
    rec = block.get("recording") if isinstance(block, dict) else None
    if isinstance(rec, dict) and text(rec.get("folder")):
        print("folder\t" + rec["folder"] + "\t" + base)
folder(load(os.path.join(config, "node.yaml")), home)
for path in sorted(glob.glob(os.path.join(config, "cameras", "*.yaml"))):
    folder(load(path), home)
doc = load(legacy)
node = None
for v in (doc or {}).values():
    if isinstance(v, dict) and isinstance(v.get("ros__parameters"), dict):
        node = v["ros__parameters"]
        break
if node is not None:
    folder(node, ws)
    cams = node.get("cameras")
    for c in cams if isinstance(cams, list) else []:
        if text(c) and "/" not in c and c not in (".", ".."):
            folder(node.get(c), ws)
' "${CONFIG_DIR}" "${legacy}" "${HOME_DIR}" "${WS_REC}" 2> /dev/null
}

# resolve_folder <value> <base>: the absolute path of a media folder value.
resolve_folder() {
    # shellcheck disable=SC2088
    case "$1" in
        "~") printf '%s' "${HOME_DIR}" ;;
        "~/"*) printf '%s/%s' "${HOME_DIR}" "${1#\~/}" ;;
        /*) printf '%s' "$1" ;;
        *) printf '%s/%s' "${2:-${HOME_DIR}}" "$1" ;;
    esac
}

# Fills MEDIA_ROOTS and MEDIA_TEXT (one "<path>, <n> files, <size>" per media folder present) and REC_CACHES.
scan_media() {
    local kind a b root c sum recorded
    local -a roots=()
    local -A seen=()
    MEDIA_ROOTS=() MEDIA_TEXT=() REC_CACHES=()
    roots+=("$(norm_path "${HOME_DIR}/skydroid_media")")
    if [[ "${MODE}" == manifest ]] && recorded="$(manifest_meta media_folder 2> /dev/null)" && [[ -n "${recorded}" ]]; then
        roots+=("$(norm_path "$(resolve_folder "${recorded}" "${HOME_DIR}")")")
    fi
    while IFS=$'\t' read -r kind a b; do
        [[ "${kind}" != folder ]] || roots+=("$(norm_path "$(resolve_folder "${a}" "${b}")")")
    done < <(read_fleet)
    for c in "${WS_REC}"/run_logs/media/*/cache "${WS_REC}/run_logs/thumbnails"; do
        [[ -d "${c}" && ! -L "${c}" ]] && REC_CACHES+=("$(norm_path "${c}")")
    done
    for root in "${roots[@]}" "$(norm_path "${WS_REC}/run_logs/media")" "$(norm_path "${WS_REC}/run_logs/snapshots")"; do
        [[ -z "${seen[${root}]:-}" ]] || continue
        seen["${root}"]=1
        [[ -d "${root}" && ! -L "${root}" && "${root}" == /?*/?* ]] || continue
        # A folder that is or contains the home folder or the workspace is never scanned.
        for c in "$(norm_path "${HOME_DIR}")" "$(norm_path "${WS}")" "${WS_REC}"; do
            [[ "${c}" == "${root}" || "${c}" == "${root}"/* ]] && continue 2
        done
        sum="$(find "${root}" -type f -printf '%s\t%p\n' 2> /dev/null | _SKY_CACHES="$(printf '%s\n' "${REC_CACHES[@]}")" awk -F'\t' '
            BEGIN { n = split(ENVIRON["_SKY_CACHES"], c, "\n") }
            { for (i = 1; i <= n; i++) if (c[i] != "" && index($2, c[i] "/") == 1) next; files++; bytes += $1 }
            END { printf "%d %d", files, bytes }')"
        # The run_logs media and snapshots folders count as media only while they contain a file.
        if [[ "${root}" == "$(norm_path "${WS_REC}/run_logs/media")" || "${root}" == "$(norm_path "${WS_REC}/run_logs/snapshots")" ]] \
            && [[ "${sum%% *}" == 0 ]]; then
            continue
        fi
        MEDIA_ROOTS+=("${root}")
        MEDIA_TEXT+=("${root}, ${sum%% *} files, $(human_size "${sum##* }")")
    done
}

compute_need_root() {
    local i
    NEED_ROOT=0
    if [[ "${MODE}" == manifest && ! -w "$(manifest_dir)" ]]; then NEED_ROOT=1; fi
    for i in "${!I_ACT[@]}"; do
        [[ "${I_ACT[i]}" == remove || "${I_ACT[i]}" == purge ]] || continue
        case "${I_KIND[i]}" in
            unit) [[ "${I_F4[i]}" == user ]] || NEED_ROOT=1 ;;
            apt|pip|nm) NEED_ROOT=1 ;;
            setting) [[ "${I_ID[i]}" != linger ]] || NEED_ROOT=1 ;;
            file|dir|link) if is_system_path "${I_ID[i]}"; then NEED_ROOT=1; fi ;;
        esac
    done
    (( ! ROUTER_ROOT )) || NEED_ROOT=1
}

# Sets ROUTER_MANAGE from mavlink.router_manage as mavlink_router.manage_switch reads it, else unreadable with ROUTER_NODE_ERR, and ROUTER_CONF.
read_router_manage() {
    local out
    ROUTER_MANAGE=on
    ROUTER_NODE_ERR=""
    ROUTER_CONF=""
    [[ -e "${NODE_FILE}" ]] || return 0
    out="$(python3 -I -c '
import sys
def done(text):
    print(text)
    sys.exit(0)
try:
    import yaml
    with open(sys.argv[1], encoding="utf-8") as fh:
        doc = yaml.load(fh, Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))
except ImportError:
    done("unreadable: python3-yaml missing")
except FileNotFoundError:
    done("on")
except OSError as e:
    done("unreadable: " + (e.strerror or "read error"))
except UnicodeDecodeError:
    done("not UTF-8")
except yaml.YAMLError:
    done("not YAML")
if doc is None:
    doc = {}
if not isinstance(doc, dict):
    done("not a mapping")
mav = doc.get("mavlink")
mav = mav if isinstance(mav, dict) else {}
value = mav.get("router_manage")
conf = mav.get("router_conf")
print("on" if value is None or value is True else "off")
done(conf if isinstance(conf, str) and "\n" not in conf else "")
' "${NODE_FILE}" 2> /dev/null)"
    case "${out%%$'\n'*}" in
        on|off)
            ROUTER_MANAGE="${out%%$'\n'*}"
            [[ "${out}" != *$'\n'* ]] || ROUTER_CONF="${out#*$'\n'}"
            ;;
        *)
            ROUTER_MANAGE=unreadable
            ROUTER_NODE_ERR="${out:-unreadable}"
            ;;
    esac
}

# The way out for a router file only root can write once the root helper is gone: router_hand_fix <file> <scope> <unit>.
router_hand_fix() {
    local restart="sudo systemctl restart $3"
    [[ "$2" != user ]] || restart="systemctl --user restart $3"
    [[ -n "$3" && "$3" != None ]] || restart="restart mavlink-routerd"
    printf 'sudoedit %s, delete the blocks marked %s, then %s' "$1" "${ROUTER_MARK}" "${restart}"
}

# Sets ROUTER_FILE and ROUTER_ROOT for a router file holding bridge endpoints, else ROUTER_KEPT, ROUTER_REFUSAL or ROUTER_SKIP.
plan_router() {
    local out line running="" path="" writable="" scope="" unit="" again="then run ./uninstall.sh --remove-router-endpoints again."
    ROUTER_FILE=""
    ROUTER_ROOT=0
    ROUTER_KEPT=""
    ROUTER_KEPT_FIX=""
    ROUTER_SKIP=""
    ROUTER_SKIP_FIX=""
    ROUTER_REFUSAL=""
    read_router_manage
    if ! out="$("${ROUTER_CMD[@]}" status ${ROUTER_CONF:+"${ROUTER_CONF}"} 2> /dev/null < /dev/null)"; then
        (( ! REMOVE_ROUTER )) || ROUTER_REFUSAL="mavlink_router status failed. Restore src/skydroid_cam_bridge from the repository, ${again}"
        return 0
    fi
    while IFS= read -r line; do
        case "${line}" in
            "running  "*) running="${line#running  }" ;;
            "path  "*) path="${line#path  }" ;;
            "writable  "*) writable="${line#writable  }" ;;
            "scope  "*) scope="${line#scope  }" ;;
            "unit  "*) unit="${line#unit  }" ;;
        esac
    done <<< "${out}"
    if [[ "${running}" != True || "${path}" != /* ]]; then
        (( ! REMOVE_ROUTER )) || ROUTER_REFUSAL="no mavlink-routerd running as ${USER_NAME} or root. Start the MAVLink router, ${again}"
        return 0
    fi
    if [[ -e "${path}" && ! -r "${path}" ]]; then
        (( ! REMOVE_ROUTER )) || ROUTER_REFUSAL="${path} unreadable. Make ${path} readable for ${USER_NAME}, ${again}"
        return 0
    fi
    # A device or a pipe named as the router file would block the read.
    [[ -f "${path}" ]] || return 0
    grep -qE "^[[:space:]]*${ROUTER_MARK}[[:space:]]*\$" -- "${path}" 2> /dev/null || return 0
    # The core writes no router file while the node file does not load.
    if [[ "${ROUTER_MANAGE}" != on ]] && (( ! REMOVE_ROUTER )); then
        ROUTER_KEPT="${path}"
        ROUTER_KEPT_FIX="./uninstall.sh --remove-router-endpoints"
        # A run removes the root helper, and only the helper writes a file the user cannot write.
        if [[ "${writable}" != True ]] && { (( ! DRY_RUN )) || [[ ! -x "${ROOT_HELPER}" ]]; }; then
            ROUTER_KEPT_FIX="$(router_hand_fix "${path}" "${scope}" "${unit}")"
        fi
        return 0
    fi
    if [[ "${writable}" != True && ! -x "${ROOT_HELPER}" ]]; then
        ROUTER_SKIP="root helper ${ROOT_HELPER} absent"
        ROUTER_SKIP_FIX="$(router_hand_fix "${path}" "${scope}" "${unit}")"
        return 0
    fi
    ROUTER_FILE="${path}"
    [[ "${writable}" == True ]] || ROUTER_ROOT=1
}

build_plan() {
    local plan
    if [[ "${MODE}" == manifest ]]; then
        if ! plan="$(manifest_plan)"; then
            err "plan  manifest $(manifest_path) not planned; nothing changed"
            return 1
        fi
    else
        plan="$(manifest_owned_names "${WS}")"
    fi
    load_plan "${plan}"
    plan_router
    scan_media
    if [[ "${MODE}" == manifest ]] && (( ! DPKG_BROKEN )); then
        plan_apt
        plan_pip
    fi
    compute_need_root
}

# Paths below the run_logs folder that the uninstall keeps and lists as not created by the install.
other_run_logs() {
    local d
    for d in "${WS_REC}"/run_logs/*; do
        [[ -e "${d}" ]] || continue
        case "${d##*/}" in services|video|video_ros|media|snapshots|thumbnails|setup) continue ;; esac
        printf '%s\n' "${d}"
    done
}

print_kept_lines() {
    local i
    local -a before=() needed=() left=() leftp=() notcreated=() protected=()
    for i in "${!I_ACT[@]}"; do
        case "${I_CAT[i]}" in
            before) before+=("$(item_name "${i}")") ;;
            needed) needed+=("$(item_name "${i}")") ;;
            left) left+=("${I_ID[i]}") ;;
            leftpath) leftp+=("$(item_name "${i}")") ;;
            notcreated) notcreated+=("$(item_name "${i}")") ;;
            protected) protected+=("${I_ID[i]}") ;;
        esac
    done
    if [[ "${MODE}" == manifest ]]; then
        while IFS= read -r i; do [[ -z "${i}" ]] || notcreated+=("${i}"); done < <(other_run_logs)
    fi
    if [[ -e "${LEGACY_ENV}" && " ${notcreated[*]} " != *" ${LEGACY_ENV} "* ]]; then notcreated+=("${LEGACY_ENV}"); fi
    (( ${#before[@]} == 0 )) || "$1" "kept, present before the install  $(join_by ', ' "${before[@]}")"
    (( ${#needed[@]} == 0 )) || "$1" "kept, needed elsewhere  $(join_by ', ' "${needed[@]}")"
    if (( ${#left[@]} )); then
        "$1" "left in place  $(join_by ', ' "${left[@]}")"
        (( ${#LEFT_FIX[@]} == 0 )) || "$2" "sudo apt-get remove ${LEFT_FIX[*]}"
    fi
    (( ${#leftp[@]} == 0 )) || "$1" "left in place  $(join_by ', ' "${leftp[@]}")"
    (( ${#notcreated[@]} == 0 )) || "$1" "kept, not created by the install  $(join_by ', ' "${notcreated[@]}")"
    (( ${#protected[@]} == 0 )) || "$1" "kept, contains media, camera settings or setup logs  $(join_by ', ' "${protected[@]}")"
    for i in "${MEDIA_TEXT[@]}"; do "$1" "kept  media folder ${i}"; done
    if [[ -d "${CONFIG_DIR}" ]]; then
        i="$(find "${CONFIG_DIR}/cameras" -maxdepth 1 -type f -name '*.yaml' 2> /dev/null | wc -l)"
        "$1" "kept  camera settings ${CONFIG_DIR}, ${i} camera files"
    fi
    [[ ! -f "${WS_REC}/config/cameras.yaml.bak" ]] || "$1" "kept  split camera settings ${WS_REC}/config/cameras.yaml.bak"
    [[ ! -d "${WS_REC}/run_logs/setup" ]] || "$1" "kept  setup logs ${WS_REC}/run_logs/setup"
    router_kept "$1" "$2"
}

# router_kept <line printer> <FIX printer>
router_kept() {
    local why="Manage router file off"
    [[ -n "${ROUTER_KEPT}" ]] || return 0
    [[ "${ROUTER_MANAGE}" != unreadable ]] || why="${NODE_FILE} ${ROUTER_NODE_ERR}"
    "$1" "kept  router endpoints of the bridge in ${ROUTER_KEPT}, ${why}"
    "$2" "${ROUTER_KEPT_FIX}"
}

plan_line() { plan_say "  $*"; }
plan_fix() { plan_say "          FIX: $*"; }

print_plan() {
    local i u note
    local -a units=() uunits=() files=() dirs=() profiles=() blocks=() purge=() aptrm=() pip=() linger=() logs=() made=()
    local -A sysset=()
    for i in "${!I_ACT[@]}"; do
        [[ "${I_CAT[i]}" == remove ]] || continue
        case "${I_KIND[i]}" in
            unit) if [[ "${I_F4[i]}" == user ]]; then uunits+=("${I_ID[i]}"); else sysset["${I_ID[i]}"]=1; fi ;;
            file|link) files+=("${I_ID[i]}") ;;
            dir) dirs+=("${I_ID[i]}") ;;
            nm) profiles+=("${I_ID[i]}") ;;
            block) blocks+=("${I_ID[i]}") ;;
            apt) if [[ "${I_ACT[i]}" == purge ]]; then purge+=("${I_ID[i]}"); else aptrm+=("${I_ID[i]}"); fi ;;
            pip) pip+=("$(item_name "${i}")") ;;
            setting) linger+=("${USER_NAME}") ;;
        esac
    done
    for u in "${SYSTEM_UNITS[@]}"; do [[ -z "${sysset[${u}]:-}" ]] || { units+=("${u}"); unset "sysset[${u}]"; }; done
    for u in "${!sysset[@]}"; do units+=("${u}"); done
    if [[ "${MODE}" == manifest ]]; then
        for u in "${WS_REC}/run_logs/services" "${WS_REC}/run_logs/video" "${WS_REC}/run_logs/video_ros" "${REC_CACHES[@]}"; do
            [[ ! -e "${u}" ]] || holds_media "${u}" || logs+=("${u}")
        done
        for u in bashrc_created:.bashrc login_file_created:.profile user_unit_dir_created:.config/systemd/user; do
            note="${HOME_DIR}/${u#*:}"
            [[ "$(manifest_meta "${u%%:*}" 2> /dev/null)" == "${note}" && -e "${note}" && ! -L "${note}" ]] && made+=("${note}")
        done
    fi
    plan_say "uninstall  plan for ${WS_REC}, user ${USER_NAME}"
    [[ "${MODE}" == manifest ]] || plan_line "uninstall  no install record; packages untouched"
    [[ ! -e "$(manifest_path uninstall)" ]] || plan_line "uninstall  interrupted earlier; this run continues it"
    plan_line "${ARMED_LINE}"
    if (( DPKG_BROKEN )); then
        plan_line "dpkg  interrupted transaction; packages skipped"
        plan_fix "sudo dpkg --configure -a"
    fi
    if [[ -n "${ROUTER_SKIP}" ]]; then
        plan_line "router  skipped, ${ROUTER_SKIP}"
        plan_fix "${ROUTER_SKIP_FIX}"
    fi
    [[ -z "${ROUTER_FILE}" ]] || plan_line "remove  router endpoints of the bridge in ${ROUTER_FILE} and its backup ${ROUTER_FILE}.bak while it holds them; mavlink-router restarts once"
    (( ${#units[@]} == 0 )) || plan_line "remove  units  $(join_by ', ' "${units[@]}")"
    (( ${#uunits[@]} == 0 )) || plan_line "remove  user units  $(join_by ', ' "${uunits[@]}")"
    (( ${#files[@]} == 0 )) || plan_line "remove  files  $(join_by ', ' "${files[@]}")"
    (( ${#dirs[@]} == 0 )) || plan_line "remove  folders  $(join_by ', ' "${dirs[@]}")"
    (( ${#profiles[@]} == 0 )) || plan_line "remove  network profiles  $(join_by ', ' "${profiles[@]}")"
    (( ${#blocks[@]} == 0 )) || plan_line "remove  shell lines in  $(join_by ', ' "${blocks[@]}")"
    (( ${#purge[@]} == 0 )) || plan_line "purge  apt  $(join_by ', ' "${purge[@]}")"
    (( ${#aptrm[@]} == 0 )) || plan_line "remove  apt  $(join_by ', ' "${aptrm[@]}")"
    (( ${#pip[@]} == 0 )) || plan_line "remove  pip  $(join_by ', ' "${pip[@]}")"
    (( ${#linger[@]} == 0 )) || plan_line "disable  linger  ${linger[*]}"
    (( ${#logs[@]} == 0 )) || plan_line "remove  service logs and caches  $(join_by ', ' "${logs[@]}")"
    (( ${#made[@]} == 0 )) || plan_line "remove  when left empty, made by the install  $(join_by ', ' "${made[@]}")"
    for i in "${!I_ACT[@]}"; do
        [[ "${I_CAT[i]}" == needed && -n "${I_NOTE[i]}" ]] || continue
        note="${I_NOTE[i]}"
        case "${I_KIND[i]}" in
            pip) plan_line "pip  $(item_name "${i}") kept, ${note}" ;;
            *) plan_line "${I_KIND[i]}  ${I_ID[i]} kept, ${note}" ;;
        esac
    done
    for note in "${PLAN_NOTES[@]}"; do
        case "${note}" in
            FIX:*) plan_fix "${note#FIX: }" ;;
            *) plan_line "${note}" ;;
        esac
    done
    print_kept_lines plan_line plan_fix
}

build_protect() {
    local p
    PROTECT=()
    for p in "${HOME_DIR}" "${WS_REC}" "${WS}" "${WS_REC}/run_logs/setup" "${WS_REC}/run_logs/firmware"; do PROTECT+=("$(norm_path "${p}")"); done
    for p in "${MEDIA_ROOTS[@]}"; do PROTECT+=("$(norm_path "${p}")"); done
    PROTECT+=("$(norm_path "${CONFIG_DIR}")")
}

# Succeeds for a path that is or contains the home folder, the workspace, the setup logs, a media folder or the camera settings.
is_protected() {
    local p q
    p="$(norm_path "$1")"
    for q in "${PROTECT[@]}"; do
        [[ "${q}" == "${p}" || "${q}" == "${p}"/* ]] && return 0
    done
    return 1
}

stop_refresher() {
    [[ -z "${REFRESHER}" ]] || kill "${REFRESHER}" 2> /dev/null
    REFRESHER=""
}

# One password prompt for the whole run; the refresher keeps the sudo timestamp until the run ends.
sudo_prime() {
    (( SUDO_READY )) && return 0
    if sudo -n true 2> /dev/null; then
        SUDO_READY=1
    elif [[ -t 0 ]]; then
        if ! sudo -p '  [sudo] password for %u: ' true; then
            refuse "sudo authentication failed; nothing changed. Run ./uninstall.sh again."
            return 1
        fi
        SUDO_READY=1
    else
        refuse "sudo password required, no terminal; nothing changed. Run ./uninstall.sh in a terminal."
        return 1
    fi
    # 9>&-: the background refresher would otherwise hold the setup lock after the run ends.
    (
        p=$$
        while kill -0 "${p}" 2> /dev/null; do
            sleep 60
            sudo -n -v 2> /dev/null
        done
    ) 9>&- > /dev/null 2>&1 &
    REFRESHER=$!
}

open_log() {
    local dir="${WS}/run_logs/setup" f b n=0
    local -a logs=()
    if ! mkdir -p -- "${dir}" 2> /dev/null; then
        warn "log  ${dir} not writable; this attempt is not logged"
        return 0
    fi
    for f in "${dir}"/[0-9][0-9][0-9][0-9]_*.log; do
        [[ -e "${f}" ]] || continue
        b="${f##*/}"
        b="${b%%_*}"
        (( 10#${b} > n )) && n=$((10#${b}))
    done
    LOG="${dir}/$(printf '%04d' $((n + 1)))_uninstall_$(date +%Y%m%d_%H%M%S).log"
    if ! printf '%s' "${PLAN_TEXT}" > "${LOG}" 2> /dev/null; then
        LOG=""
        warn "log  ${dir} not writable; this attempt is not logged"
        return 0
    fi
    mapfile -t logs < <(printf '%s\n' "${dir}"/[0-9][0-9][0-9][0-9]_*.log | LC_ALL=C sort -r)
    (( ${#logs[@]} > LOG_KEEP )) && rm -f -- "${logs[@]:LOG_KEEP}"
    return 0
}

write_record() {
    [[ "${MODE}" == manifest ]] || (( NEED_ROOT )) || return 0
    if ! printf 'pid=%s\nstarted=%s\nlog=%s\nworkspace=%s\n' "$$" "$(date +%Y-%m-%dT%H:%M:%S)" "${LOG}" "${WS_REC}" \
        | manifest_write uninstall; then
        err "record  $(manifest_path uninstall) not written; nothing changed"
        return 1
    fi
    RECORD_WRITTEN=1
}

report_deleted() {
    local step="$1"
    shift
    (( DRY_RUN || $# == 0 )) || ok "${step}  $(join_by ', ' "$@") deleted"
}

# Deletes the file, folder or link of an item; an object already absent counts as done.
remove_item() {
    local i="$1" p q as=user
    p="${I_ID[i]}"
    if [[ "${I_KIND[i]}" == dir ]] && is_protected "${p}"; then
        I_STATE[i]=kept
        I_CAT[i]=protected
        return 0
    fi
    if [[ ! -e "${p}" && ! -L "${p}" ]]; then
        I_STATE[i]=finished
        return 0
    fi
    if is_system_path "${p}"; then as=root; fi
    if [[ "${I_KIND[i]}" == dir && ! -L "${p}" ]]; then
        q="$(norm_path "${p}")"
        [[ -z "${ROOT_N}" || "${q}" != "${ROOT_N}/"* ]] || q="${q#"${ROOT_N}"}"
        # The shared skydroid_msgs prefix is the one folder of the install two levels below /.
        if [[ "${q}" != /?*/?*/?* && "${q}" != /opt/skydroid_msgs ]]; then
            fail_item "${i}" "${p} refused, expected a folder at least three levels below /"
            return 1
        fi
        change "${as}" rm -rf -- "${p}"
    else
        change "${as}" rm -f -- "${p}"
    fi
    I_CHANGED[i]=1
    if (( ! DRY_RUN )) && [[ -e "${p}" || -L "${p}" ]]; then
        fail_item "${i}" "${p} not deleted: $(last_line "${CHANGE_OUT}")"
        return 1
    fi
    I_STATE[i]=finished
}

# Deletes the files, folders and links of a step; DELETED lists what was deleted for the step's line.
remove_step_items() {
    local step="$1" i
    local -a idx
    DELETED=()
    mapfile -t idx < <(items_in "${step}" file dir link)
    for i in "${idx[@]}"; do
        remove_item "${i}"
        [[ "${I_STATE[i]}" == finished && "${I_CHANGED[i]}" == 1 ]] && DELETED+=("${I_ID[i]}")
    done
}

# Removes the bridge's endpoint blocks from the router file; the router module restarts the router once when any was removed.
step_router() {
    if [[ -n "${ROUTER_SKIP}" ]]; then
        STEP_RESULT[router]=skipped
        (( DRY_RUN )) && return 0
        err "router  skipped, ${ROUTER_SKIP}"
        fix "${ROUTER_SKIP_FIX}"
        return 0
    fi
    [[ -n "${ROUTER_FILE}" ]] || return 0
    if ! change user "${ROUTER_CMD[@]}" remove ${ROUTER_CONF:+"${ROUTER_CONF}"}; then
        err "router  ${ROUTER_FILE} endpoints not removed: $(last_line "${CHANGE_OUT}")"
        STEP_RESULT[router]=failed
        return 0
    fi
    (( DRY_RUN )) || ok "router  endpoints of the bridge removed from ${ROUTER_FILE}, mavlink-router restarted"
    drop_router_backup
}

# Deletes <router file>.bak once it holds bridge endpoints and the router file none: every router write keeps the previous file there.
drop_router_backup() {
    local bak="${ROUTER_FILE}.bak" as=user pat="^[[:space:]]*${ROUTER_MARK}[[:space:]]*\$"
    (( ! ROUTER_ROOT )) || as=root
    [[ -f "${bak}" && ! -L "${bak}" ]] || return 0
    if (( ! DRY_RUN )); then
        grep -qE "${pat}" -- "${bak}" 2> /dev/null || return 0
        ! grep -qE "${pat}" -- "${ROUTER_FILE}" 2> /dev/null || return 0
    fi
    if ! change "${as}" rm -f -- "${bak}"; then
        warn "router  ${bak} not deleted: $(last_line "${CHANGE_OUT}")"
        if [[ "${as}" == root ]]; then fix "sudo rm ${bak}"; else fix "rm ${bak}"; fi
    fi
}

step_permission() {
    remove_step_items permission
    report_deleted permission "${DELETED[@]}"
}

# Stops, disables and deletes units of one scope: unit_scope system|user <unit>...
unit_scope() {
    local scope="$1" u f l as=root dir
    local -a sctl=("${SYSTEMCTL[@]}")
    shift
    (( $# )) || return 0
    dir="${ROOT}/etc/systemd/system"
    if [[ "${scope}" == user ]]; then
        as=user
        sctl+=(--user)
        dir="${HOME_DIR}/.config/systemd/user"
    fi
    for u in "$@"; do
        change "${as}" "${sctl[@]}" stop "${u}" || STOP_OUT["${u}"]="$(last_line "${CHANGE_OUT}")"
    done
    for u in "$@"; do
        f="${dir}/${u}"
        if [[ -e "${f}" ]]; then change "${as}" "${sctl[@]}" disable "${u}"; fi
        # Links of an enabled unit whose file is already gone remain after a disable.
        if (( ! DRY_RUN )) || [[ ! -e "${f}" ]]; then
            for l in "${dir}"/*.wants/"${u}" "${dir}"/*.requires/"${u}"; do
                [[ -L "${l}" ]] && change "${as}" rm -f -- "${l}"
            done
        fi
        if [[ -e "${f}" || -L "${f}" ]]; then change "${as}" rm -f -- "${f}"; fi
    done
    if [[ "${scope}" == system && -d "${dir}/${CORE_UNIT}.wants" ]] \
        && { (( DRY_RUN )) || [[ -z "$(ls -A -- "${dir}/${CORE_UNIT}.wants" 2> /dev/null)" ]]; }; then
        change "${as}" rmdir -- "${dir}/${CORE_UNIT}.wants"
    fi
}

unit_gone() {
    local scope="$1" u="$2" f
    local -a sctl=("${SYSTEMCTL[@]}")
    f="${ROOT}/etc/systemd/system/${u}"
    if [[ "${scope}" == user ]]; then
        sctl+=(--user)
        f="${HOME_DIR}/.config/systemd/user/${u}"
    fi
    [[ ! -e "${f}" && ! -L "${f}" ]] || return 1
    ! "${sctl[@]}" is-active --quiet "${u}" 2> /dev/null
}

step_units() {
    local i u scope
    local -a idx sys=() usr=() others=() removed=()
    local -A sys_i=() usr_i=()
    mapfile -t idx < <(items_in units unit)
    for i in "${idx[@]}"; do
        if [[ "${I_F4[i]}" == user ]]; then usr_i["${I_ID[i]}"]="${i}"; else sys_i["${I_ID[i]}"]="${i}"; fi
    done
    for u in "${SYSTEM_UNITS[@]}"; do
        [[ -z "${sys_i[${u}]:-}" ]] || sys+=("${u}")
    done
    mapfile -t others < <(printf '%s\n' "${!sys_i[@]}" | LC_ALL=C sort)
    for u in "${others[@]}"; do
        [[ -n "${u}" && " ${SYSTEM_UNITS[*]} " != *" ${u} "* ]] && sys+=("${u}")
    done
    mapfile -t usr < <(printf '%s\n' "${!usr_i[@]}" | LC_ALL=C sort)
    [[ -n "${usr[0]:-}" ]] || usr=()
    unit_scope system "${sys[@]}"
    mapfile -t idx < <(items_in units file dir link)
    for i in "${idx[@]}"; do remove_item "${i}"; done
    if (( ${#sys[@]} + ${#idx[@]} )); then
        change root "${SYSTEMCTL[@]}" daemon-reload
        for u in "${sys[@]}"; do change root "${SYSTEMCTL[@]}" reset-failed "${u}"; done
    fi
    unit_scope user "${usr[@]}"
    if (( ${#usr[@]} )); then
        change user "${SYSTEMCTL[@]}" --user daemon-reload
        for u in "${usr[@]}"; do change user "${SYSTEMCTL[@]}" --user reset-failed "${u}"; done
    fi
    drop_user_unit_dir
    for scope in system user; do
        if [[ "${scope}" == system ]]; then set -- "${sys[@]}"; else set -- "${usr[@]}"; fi
        for u in "$@"; do
            if [[ "${scope}" == system ]]; then i="${sys_i[${u}]}"; else i="${usr_i[${u}]}"; fi
            if (( DRY_RUN )) || unit_gone "${scope}" "${u}"; then
                I_STATE[i]=finished
                removed+=("${u}")
            else
                fail_item "${i}" "${u} not removed${STOP_OUT[${u}]:+: ${STOP_OUT[${u}]}}"
            fi
        done
    done
    (( DRY_RUN || ${#removed[@]} == 0 )) || ok "units  $(join_by ', ' "${removed[@]}") removed"
}

unescape_nm() {
    local v="${1//\\:/:}"
    printf '%s' "${v//\\\\/\\}"
}

# Deletes the created camera profiles through the root helper, which keeps a profile that carries this SSH session.
step_network() {
    local i rc=0 out line uuid name helper listed=0
    local -a idx envs=()
    local -A nm_names=()
    remove_step_items network
    report_deleted network "${DELETED[@]}"
    mapfile -t idx < <(items_in network nm)
    if (( ${#idx[@]} == 0 )); then
        [[ "${MODE}" == manifest ]] && grep -q $'^nm\t' "$(manifest_path)" 2> /dev/null || return 0
    fi
    helper="${NET_HELPER}"
    [[ ! -x "${ROOT_HELPER}" ]] || helper="${ROOT_HELPER}"
    if (( DRY_RUN )); then
        out="$(bash "${helper}" --dry-run delete 2>&1)"
        rc=$?
    elif [[ "${helper}" == "${ROOT_HELPER}" ]]; then
        # sudo drops SSH_CONNECTION, which the helper reads to keep the profile this session arrives on.
        [[ -z "${SSH_CONNECTION:-}" ]] || envs=(env "SSH_CONNECTION=${SSH_CONNECTION}")
        change root "${envs[@]}" "${helper}" delete
        rc=$?
        out="${CHANGE_OUT}"
    else
        change user bash "${helper}" delete
        rc=$?
        out="${CHANGE_OUT}"
    fi
    while IFS= read -r line; do
        [[ -z "${line}" ]] || say "${line}"
    done <<< "${out}"
    if (( DRY_RUN )); then
        for i in "${idx[@]}"; do I_STATE[i]=finished; done
        return 0
    fi
    if out="$("${NMCLI[@]}" -t -f UUID,NAME connection show 2> /dev/null)"; then
        listed=1
        while IFS= read -r line; do
            [[ -n "${line}" ]] || continue
            nm_names["${line%%:*}"]="$(unescape_nm "${line#*:}")"
        done <<< "${out}"
    fi
    for i in "${idx[@]}"; do
        uuid="${I_F4[i]}"
        if (( ! listed )); then
            if (( rc == 0 )); then I_STATE[i]=finished; else fail_item "${i}" ""; fi
            continue
        fi
        name="${nm_names[${uuid}]-}"
        if [[ -z "${nm_names[${uuid}]+x}" ]]; then
            I_STATE[i]=finished
        elif [[ " ${PROFILE_NAMES[*]} " == *" ${name} "* ]]; then
            fail_item "${i}" ""
        else
            I_STATE[i]=kept
            I_CAT[i]=notcreated
        fi
    done
    if (( rc != 0 )); then
        STEP_RESULT[network]=failed
        retain_raw_profiles nm_names
    fi
}

# Records the helper wrote without the terminator are invisible to the plan; a profile still present keeps its record.
retain_raw_profiles() {
    local -n present_ref="$1"
    local kind name origin uuid rest i known
    [[ "${MODE}" == manifest ]] || return 0
    while IFS=$'\t' read -r kind name origin uuid rest; do
        [[ "${kind}" == nm && "${origin}" == created && "${rest}" != . && -n "${present_ref[${uuid}]+x}" ]] || continue
        [[ " ${PROFILE_NAMES[*]} " == *" ${present_ref[${uuid}]} "* ]] || continue
        known=0
        for i in "${!I_ACT[@]}"; do
            [[ "${I_KIND[i]}" == nm && "${I_F4[i]}" == "${uuid}" ]] && known=1
        done
        (( known )) || EXTRA_RETAIN+=("nm"$'\t'"${name}"$'\t'"created"$'\t'"${uuid}"$'\t'".")
    done < "$(manifest_path)"
}

# Lists each other workspace whose install chains this skydroid_msgs prefix: it loads stale messages until rebuilt.
list_overlays() {
    local w line p
    other_workspaces
    for w in "${OTHER_WS[@]}"; do
        [[ -r "${w}/install/setup.sh" ]] || continue
        while IFS= read -r line; do
            [[ "${line}" == 'COLCON_CURRENT_PREFIX="/'*'"' ]] || continue
            p="${line#COLCON_CURRENT_PREFIX=\"}"
            p="$(norm_path "${p%\"}")"
            if [[ "${p}" == "${WS_REC}/install/skydroid_msgs" || "${p}" == "${WS_REC}/install" \
                || "${p}" == "${ROOT_N}/opt/skydroid_msgs/skydroid_msgs" || "${p}" == "${ROOT_N}/opt/skydroid_msgs" ]]; then
                warn "overlay  ${w} chains ${p}"
                fix "rebuild ${w}"
                break
            fi
        done < "${w}/install/setup.sh"
    done
}

step_entries() {
    remove_step_items entries
    report_deleted entries "${DELETED[@]}"
    list_overlays
}

step_session() {
    local status out
    [[ -r "${TMUX_RUN}" ]] || return 0
    status="$(bash "${TMUX_RUN}" --status setup 2> /dev/null)" || status=""
    case "${status}" in
        finished*) ;;
        running)
            err "session  ${SESSION} running; not closed"
            fix "tmux attach -t ${SESSION}"
            STEP_RESULT[session]=failed
            return 0
            ;;
        *) return 0 ;;
    esac
    if (( DRY_RUN )); then
        bash "${TMUX_RUN}" --dry-run --close setup
        return 0
    fi
    log_cmd user bash "${TMUX_RUN}" --close setup
    if out="$(bash "${TMUX_RUN}" --close setup 2>&1)"; then
        ok "session  ${SESSION} closed"
    else
        err "session  $(last_line "${out}")"
        STEP_RESULT[session]=failed
    fi
}

# HUP and INT ignored: a dropped SSH connection or a Ctrl-C never interrupts dpkg mid-transaction.
apt_change() {
    local -a cmd=(env DEBIAN_FRONTEND=noninteractive "${APT[@]}" -y -o DPkg::Lock::Timeout=120 -o APT::Get::AutomaticRemove=false "$@")
    if (( DRY_RUN )); then
        show_cmd root "${cmd[@]}"
        return 0
    fi
    log_cmd root "${cmd[@]}"
    if [[ -n "${LOG}" ]]; then
        ( trap '' HUP INT; exec sudo -n "${cmd[@]}" ) >> "${LOG}" 2>&1 < /dev/null
        return
    fi
    CHANGE_OUT="$( ( trap '' HUP INT; exec sudo -n "${cmd[@]}" ) 2>&1 < /dev/null)"
}

remove_apt() {
    local p i state rest
    local -a purge=() remove=() gone=()
    local -A final=()
    for p in "${!APT_FINAL[@]}"; do
        final["${p}"]=1
        if [[ "${I_ACT[${APT_FINAL[${p}]}]}" == purge ]]; then purge+=("${p}"); else remove+=("${p}"); fi
    done
    (( ${#final[@]} )) || return 0
    if (( ! DRY_RUN )) && ! set_removes_exactly final; then
        for p in "${!APT_FINAL[@]}"; do fail_item "${APT_FINAL[${p}]}" ""; done
        err "apt  removal of $(join_by ', ' "${!final[@]}") stopped: ${SIM_ERR}"
        return 0
    fi
    # Packages in config-files state before the install keep their old configuration, so they are removed before the purge.
    (( ${#remove[@]} == 0 )) || apt_change remove "${remove[@]}"
    (( ${#purge[@]} == 0 )) || apt_change purge "${purge[@]}"
    if (( DRY_RUN )); then
        for p in "${!APT_FINAL[@]}"; do I_STATE[${APT_FINAL[${p}]}]=finished; done
        return 0
    fi
    while IFS=$'\t' read -r p state rest; do
        [[ -n "${p}" ]] || continue
        i="${APT_FINAL[${p}]}"
        if [[ "${state}" == installed ]]; then
            if [[ -n "${LOG}" ]]; then
                fail_item "${i}" "${p} still installed, apt-get output in ${LOG}"
            else
                fail_item "${i}" "${p} still installed: $(last_line "${CHANGE_OUT}")"
            fi
        else
            I_STATE[i]=finished
            gone+=("${p}")
        fi
    done < <(manifest_dpkg_state "${!APT_FINAL[@]}")
    (( ${#gone[@]} == 0 )) || ok "apt  $(join_by ', ' "${gone[@]}") removed"
    for p in "${!APT_FINAL[@]}"; do
        i="${APT_FINAL[${p}]}"
        [[ "${I_STATE[i]}" != planned ]] || fail_item "${i}" "${p} state unreadable"
    done
}

remove_pip() {
    local n v i
    local -a names=() gone=()
    for n in "${!PIP_FINAL[@]}"; do names+=("${n}"); done
    (( ${#names[@]} )) || return 0
    change root-home "${PIP[@]}" uninstall -y "${names[@]}"
    if (( DRY_RUN )); then
        for n in "${names[@]}"; do I_STATE[${PIP_FINAL[${n}]}]=finished; done
        return 0
    fi
    while IFS=$'\t' read -r n v; do
        [[ -n "${n}" && -n "${PIP_FINAL[${n}]:-}" ]] || continue
        i="${PIP_FINAL[${n}]}"
        if [[ "${v}" == absent ]]; then
            I_STATE[i]=finished
            gone+=("${n}")
        else
            fail_item "${i}" "${n} ${v} not removed: $(last_line "${CHANGE_OUT}")"
        fi
    done < <(manifest_pip_state "${names[@]}")
    for n in "${names[@]}"; do
        i="${PIP_FINAL[${n}]}"
        [[ "${I_STATE[i]}" != planned ]] || fail_item "${i}" "${n} state unreadable"
    done
    (( ${#gone[@]} == 0 )) || ok "pip  $(join_by ', ' "${gone[@]}") removed"
}

step_packages() {
    local i
    if (( DPKG_BROKEN )); then
        for i in "${!I_ACT[@]}"; do
            [[ "${I_STEP[i]}" == packages && "${I_STATE[i]}" == planned ]] || continue
            [[ "${I_ACT[i]}" == purge || "${I_ACT[i]}" == remove ]] && I_STATE[i]=failed
        done
        err "packages  skipped, dpkg interrupted transaction"
        fix "sudo dpkg --configure -a, then run ./uninstall.sh again"
        STEP_RESULT[packages]=skipped
        return 0
    fi
    remove_apt
    remove_pip
}

other_user_units() {
    local l n=0
    for l in "${HOME_DIR}"/.config/systemd/user/*.wants/* "${HOME_DIR}"/.config/systemd/user/*.requires/*; do
        [[ -L "${l}" && "${l##*/}" != "${RESUME_UNIT}" ]] && n=$((n + 1))
    done
    printf '%s' "${n}"
}

step_linger() {
    local i n
    local -a idx
    mapfile -t idx < <(items_in linger setting)
    (( ${#idx[@]} )) || return 0
    i="${idx[0]}"
    if [[ ! -e "${LINGER_DIR}/${USER_NAME}" ]]; then
        I_STATE[i]=finished
        return 0
    fi
    n="$(other_user_units)"
    if (( n > 0 )); then
        I_STATE[i]=kept
        warn "linger  kept for ${USER_NAME}, ${n} other user units enabled"
        fix "sudo loginctl disable-linger ${USER_NAME}"
        return 0
    fi
    change root loginctl disable-linger "${USER_NAME}"
    if (( DRY_RUN )); then
        I_STATE[i]=finished
    elif [[ -e "${LINGER_DIR}/${USER_NAME}" ]]; then
        fail_item "${i}" "linger of ${USER_NAME} not disabled: $(last_line "${CHANGE_OUT}")"
    else
        I_STATE[i]=finished
        ok "linger  disabled for ${USER_NAME}"
    fi
}

# Succeeds for a folder that is or holds a media folder.
holds_media() {
    local m p
    p="$(norm_path "$1")"
    for m in "${MEDIA_ROOTS[@]}"; do
        m="$(norm_path "${m}")"
        [[ "${m}" == "${p}" || "${m}" == "${p}"/* ]] && return 0
    done
    return 1
}

# Deletes a service state folder that is no manifest item; a failure fails the step. A folder that holds a media folder stays.
remove_state_dir() {
    [[ -e "$1" || -L "$1" ]] || return 1
    ! holds_media "$1" || return 1
    change user rm -rf -- "$1"
    if (( ! DRY_RUN )) && [[ -e "$1" || -L "$1" ]]; then
        err "workspace  $1 not deleted: $(last_line "${CHANGE_OUT}")"
        STEP_RESULT[workspace]=failed
        return 1
    fi
}

step_workspace() {
    local d
    remove_step_items workspace
    if [[ "${MODE}" == manifest ]]; then
        for d in "${WS_REC}/run_logs/services" "${WS_REC}/run_logs/video" "${WS_REC}/run_logs/video_ros" "${REC_CACHES[@]}"; do
            if remove_state_dir "${d}"; then DELETED+=("${d}"); fi
        done
    fi
    report_deleted workspace "${DELETED[@]}"
}

# Removes the marked lines of a shell file; every other line is unchanged byte for byte, at the target of a symbolic link.
strip_block() {
    local i="$1" file target tmp rc begin end
    file="${I_ID[i]}"
    begin="${I_F4[i]}"
    end="${I_F5[i]:--}"
    target="${file}"
    [[ ! -L "${file}" ]] || target="$(readlink -f -- "${file}")"
    if [[ ! -f "${target}" ]] || ! _manifest_has_marker "${target}" "${begin}" "${end}"; then
        I_STATE[i]=finished
        return 0
    fi
    if (( DRY_RUN )); then
        if [[ "${end}" == - ]]; then
            printf '  + edit %s  drop lines ending in %s\n' "${target}" "${begin}"
        else
            printf '  + edit %s  drop lines %s to %s\n' "${target}" "${begin}" "${end}"
        fi
        I_STATE[i]=finished
        return 0
    fi
    if ! tmp="$(mktemp "${target%/*}/.${target##*/}.skydroid.XXXXXX" 2> /dev/null)"; then
        fail_item "${i}" "${target} not edited: ${target%/*} not writable"
        return 1
    fi
    manifest_block_strip "${target}" "${begin}" "${end}" > "${tmp}"
    rc=$?
    if (( rc != 0 )); then
        rm -f -- "${tmp}"
        if (( rc == 2 )); then
            fail_item "${i}" "${target} contains ${begin} without ${end}; file unchanged"
            fix "remove the lines from ${begin} on in ${target} by hand"
        else
            fail_item "${i}" "${target} unreadable"
        fi
        return 1
    fi
    chmod --reference="${target}" -- "${tmp}" 2> /dev/null
    if ! change user mv -f -- "${tmp}" "${target}"; then
        rm -f -- "${tmp}"
        fail_item "${i}" "${target} not edited: $(last_line "${CHANGE_OUT}")"
        return 1
    fi
    I_STATE[i]=finished
    I_CHANGED[i]=1
}

step_last() {
    local i
    local -a idx edited=()
    mapfile -t idx < <(items_in last block)
    for i in "${idx[@]}"; do
        strip_block "${i}"
        [[ "${I_CHANGED[i]}" == 1 ]] && edited+=("${I_ID[i]}")
    done
    (( DRY_RUN || ${#edited[@]} == 0 )) || ok "shell  setup lines removed from $(join_by ', ' "${edited[@]}")"
    remove_step_items last
    drop_created_file bashrc_created "${HOME_DIR}/.bashrc" && DELETED+=("${HOME_DIR}/.bashrc")
    drop_created_file login_file_created "${HOME_DIR}/.profile" && DELETED+=("${HOME_DIR}/.profile")
    report_deleted state "${DELETED[@]}"
}

# Deletes a shell file the install created once only whitespace remains in it: drop_created_file <meta key> <file>.
drop_created_file() {
    local f="$2" text
    [[ "${MODE}" == manifest && "$(manifest_meta "$1" 2> /dev/null)" == "${f}" ]] || return 1
    [[ -f "${f}" && ! -L "${f}" ]] || return 1
    if (( DRY_RUN )); then
        text="$(manifest_block_strip "${f}" "${MANIFEST_BLOCK_BEGIN}" "${MANIFEST_BLOCK_END}" | manifest_block_strip /dev/stdin "${MANIFEST_GUARD_MARK}")" || return 1
    else
        text="$(cat -- "${f}")" || return 1
    fi
    [[ -z "${text//[[:space:]]/}" ]] || return 1
    if ! change user rm -f -- "${f}"; then
        warn "shell  ${f} not deleted: $(last_line "${CHANGE_OUT}")"
        fix "rm ${f}"
        return 1
    fi
    (( ! DRY_RUN ))
}

# Deletes the user unit folder the install created and its default.target.wants, each only while empty.
drop_user_unit_dir() {
    local dir="${HOME_DIR}/.config/systemd/user" d
    [[ "${MODE}" == manifest && "$(manifest_meta user_unit_dir_created 2> /dev/null)" == "${dir}" ]] || return 0
    for d in "${dir}/default.target.wants" "${dir}"; do
        [[ -d "${d}" && ! -L "${d}" ]] || continue
        (( DRY_RUN )) || [[ -z "$(ls -A -- "${d}" 2> /dev/null)" ]] || continue
        change user rmdir -- "${d}" || warn "units  ${d} not deleted: $(last_line "${CHANGE_OUT}")"
    done
}

# Deletes the manifest folder after a complete run; otherwise keeps the failed items in it for the next run.
finish_manifest() {
    local i
    local -a failed=()
    for i in "${!I_ACT[@]}"; do
        [[ "${I_STATE[i]}" == failed ]] && failed+=("${I_REC[i]}")
    done
    failed+=("${EXTRA_RETAIN[@]}")
    if [[ "${MODE}" == manifest && ${#failed[@]} -gt 0 ]]; then
        if printf '%s\n' "${failed[@]}" | manifest_retain; then
            (( DRY_RUN )) || ok "manifest  $(manifest_path) keeps ${#failed[@]} failed items"
        else
            err "manifest  $(manifest_path) not rewritten"
            STEP_RESULT[last]=failed
        fi
        manifest_unlink uninstall || err "manifest  $(manifest_path uninstall) not deleted"
        return 0
    fi
    [[ "${MODE}" == manifest ]] || (( RECORD_WRITTEN || DRY_RUN )) || return 0
    [[ -e "$(manifest_dir)" ]] || return 0
    if manifest_delete; then
        (( DRY_RUN )) || ok "manifest  $(manifest_dir) deleted"
    else
        err "manifest  $(manifest_dir) not deleted"
        STEP_RESULT[last]=failed
    fi
}

summary() {
    local s n=0
    local -a lines=()
    for s in "${STEPS[@]}"; do
        case "${STEP_RESULT[${s}]:-run}" in
            failed) n=$((n + 1)); lines+=("$(printf '  %-8s %s' failed "${s}")") ;;
            skipped) n=$((n + 1)); lines+=("$(printf '  %-8s %s' skipped "${s}")") ;;
            *) lines+=("$(printf '  %-8s %s' run "${s}")") ;;
        esac
    done
    if (( n == 0 )); then
        say "uninstall  removed"
    else
        say "uninstall  ${n} of ${#STEPS[@]} steps failed"
        for s in "${lines[@]}"; do say "${s}"; done
    fi
    [[ -z "${LOG}" ]] || say "log  ${LOG}"
    (( n == 0 ))
}

on_signal() {
    trap - INT HUP TERM
    stop_refresher
    if (( ! DRY_RUN )); then
        say "uninstall  stopped by signal $1"
        [[ -z "${LOG}" ]] || say "log  ${LOG}"
    fi
    exit 130
}

nothing_planned() {
    local i
    [[ "${MODE}" == owned && -z "${ROUTER_FILE}" && -z "${ROUTER_SKIP}" ]] || return 1
    for i in "${!I_ACT[@]}"; do
        [[ "${I_ACT[i]}" == remove || "${I_ACT[i]}" == purge ]] && return 1
    done
    return 0
}

main() {
    local rc s
    parse_args "$@" || return 2
    if (( HELP )); then
        usage
        return 0
    fi
    trap 'on_signal INT' INT
    trap 'on_signal HUP' HUP
    trap 'on_signal TERM' TERM
    trap stop_refresher EXIT
    preflight || return $?
    build_plan || return 1
    # Refused before any change: a run that went on would delete the root helper that writes a system router file.
    if [[ -n "${ROUTER_REFUSAL}" ]]; then
        refuse "${ROUTER_REFUSAL}"
        return 4
    fi
    if nothing_planned; then
        say "uninstall  no install record; nothing to remove"
        router_kept say fix
        return 0
    fi
    print_plan
    build_protect
    if (( ! DRY_RUN )); then
        if (( NEED_ROOT )); then sudo_prime || return 4; fi
        # The vehicle may have armed while the sudo prompt waited.
        probe_armed || return 4
        open_log
    fi
    write_record || return 1
    if [[ "${MODE}" == manifest ]]; then
        manifest_apt_settle || warn "manifest  open apt transaction not settled"
    fi
    for s in "${STEPS[@]}"; do "step_${s}"; done
    finish_manifest
    if (( DRY_RUN )); then
        say "uninstall  dry run; nothing changed"
        return 0
    fi
    print_kept_lines say fix
    summary
    rc=$?
    return $(( rc == 0 ? 0 : 1 ))
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
    exit $?
fi
