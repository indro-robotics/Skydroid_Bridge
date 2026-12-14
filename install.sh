#!/bin/bash
# This script installs skydroid_bridge on this host and updates an existing install; ./install.sh --help lists the options.
# No -e: a failed step is reported, and the steps that do not depend on it still run.
set -u

WS="$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
SELF="${WS}/install.sh"
ROOT="${SKYDROID_ROOT:-}"
HOME_DIR="${SKYDROID_HOME:-${HOME}}"
STATE_DIR="${SKYDROID_STATE_DIR:-${HOME_DIR}/.skydroid_setup}"
RECORD="${STATE_DIR}/resume"
SUDO_WAIT="${STATE_DIR}/sudo.wait"
LOCK_FILE="${ROOT}/run/lock/skydroid_bridge.setup.lock"
BOOT_ID_FILE="${SKYDROID_BOOT_ID_FILE:-/proc/sys/kernel/random/boot_id}"
LOG_DIR="${WS}/run_logs/setup"
LOG_KEEP=10
ROS_SETUP="${ROOT}/opt/ros/humble/setup.bash"
ROS_INSTALL_URL="https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html"
TMUX_RUN="${WS}/scripts/skydroid_tmux_run.sh"
MANIFEST_LIB="${WS}/scripts/skydroid_manifest.sh"
RESUME_UNIT="skydroid-setup-resume.service"
USER_UNIT_DIR="${HOME_DIR}/.config/systemd/user"
SYSTEM_UNIT_DIR="${ROOT}/etc/systemd/system"
UNITS=(skydroid_bridge.service skydroid_ros.service skydroid_mavlink.service skydroid_webui.socket skydroid_webui.service)
ADAPTERS=(ros mavlink)
# The shared prefix holds skydroid_msgs alone outside the home folder, which other accounts may not read.
MSGS_BASE="${ROOT}/opt/skydroid_msgs"
MSGS_PREFIX="${MSGS_BASE}/skydroid_msgs"
MSGS_BUILD="${WS}/build/shared"
MSGS_LOG="${WS}/log/shared"
WS_MSGS="${WS}/install/skydroid_msgs"
ENTRY="${ROOT}/etc/profile.d/skydroid_msgs.sh"
CTL="${ROOT}/usr/local/bin/skydroidctl"
HELPER_DIR="${ROOT}/usr/local/lib/skydroid_bridge"
HELPER="${HELPER_DIR}/skydroid_network"
ROUTE_HOOK_DIR="${ROOT}/etc/NetworkManager/dispatcher.d"
ROUTE_HOOK="${ROUTE_HOOK_DIR}/90-skydroid-camera-route"
SUDOERS="${ROOT}/etc/sudoers.d/skydroid_bridge"
CONFIG_DIR="${HOME_DIR}/.config/skydroid_bridge"
NODE_FILE="${CONFIG_DIR}/node.yaml"
LEGACY_FLEET="${WS}/config/cameras.yaml"
BRIDGE_CONSOLE="${WS}/install/skydroid_cam_bridge/lib/skydroid_cam_bridge/skydroid_cam_bridge"
REBOOT_PKGS="${ROOT}/var/run/reboot-required.pkgs"
LEGACY_ENV="${ROOT}/etc/default/skydroid_bridge"
LEGACY_PROGRESS="${HOME_DIR}/.skydroid_bridge_progress"
CONTROL_SOCKET="${SKYDROID_CONTROL_SOCKET:-${ROOT}/run/skydroid_bridge/control.sock}"
WEB_LISTEN="0.0.0.0:8781"
WEB_TLS_LISTEN="0.0.0.0:8782"
TLS_CERT="${CONFIG_DIR}/webui.crt"
TLS_KEY="${CONFIG_DIR}/webui.key"
TLS_DAYS=3650
CLEAN_PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
TOOLING=(tmux python3-rosdep python3-colcon-common-extensions python3-pip gstreamer1.0-tools)
declare -gA FALLBACK=([python3-pymavlink]="pip:pymavlink==2.4.49 pip:fastcrc==0.3.6")
# rosdep keys of the MAVLink adapter alone.
MAVLINK_KEYS=(python3-pymavlink)
MAVLINK_UNIT=skydroid_mavlink.service
FREE_KB_MIN=$(( 2 * 1024 * 1024 ))
STEP_SKIPPED=99

read -r -a SYSTEMCTL <<< "${SKYDROID_SYSTEMCTL:-systemctl}"
read -r -a APT_GET <<< "${SKYDROID_APT:-apt-get}"
read -r -a APT_CACHE <<< "${SKYDROID_APT_CACHE:-apt-cache}"
read -r -a APT_MARK <<< "${SKYDROID_APT_MARK:-apt-mark}"
read -r -a PIP <<< "${SKYDROID_PIP:-python3 -m pip}"
read -r -a IP_CMD <<< "${SKYDROID_IP:-ip}"
read -r -a SS_CMD <<< "${SKYDROID_SS:-ss}"
COLCON="${SKYDROID_COLCON:-colcon}"

# shellcheck source=/dev/null
[[ -r "${MANIFEST_LIB}" ]] && . "${MANIFEST_LIB}"
BLOCK_BEGIN="${MANIFEST_BLOCK_BEGIN:-# BEGIN SKYDROID SETUP}"
BLOCK_END="${MANIFEST_BLOCK_END:-# END SKYDROID SETUP}"
GUARD_MARK="${MANIFEST_GUARD_MARK:-# SKYDROID SETUP}"
BLOCK_LINE="[ -r ${WS}/scripts/skydroid_resume_prompt.sh ] && . ${WS}/scripts/skydroid_resume_prompt.sh"
# The login shell expands these lines; they are written verbatim.
# shellcheck disable=SC2016
GUARD_LINE='[ -n "${BASH_VERSION:-}" ] && [ -r "$HOME/.bashrc" ] && . "$HOME/.bashrc" '"${GUARD_MARK}"
# shellcheck disable=SC2016
SOURCES_BASHRC_RE='^[^#]*(^|[;&|[:space:]])(\.|source)[[:space:]]+["'"'"']?(\$HOME|\$\{HOME\}|~)/\.bashrc'

# The temporary file is in the target directory, so the rename is atomic and a glob never matches an unfinished name.
# shellcheck disable=SC2016
WRITE_SH='d=$(dirname -- "$1") && n=$(basename -- "$1") && t=$(mktemp "$d/.$n.XXXXXX") || exit 1
case "$1" in */dispatcher.d/*) late=1 ;; *) late=0 ;; esac
if cat > "$t" && { [ "$late" = 1 ] || chmod "$2" "$t"; } && mv -f -- "$t" "$1" && { [ "$late" = 0 ] || chmod "$2" "$1"; }; then
    exit 0
fi
rm -f -- "$t"
exit 1'

# sudo reads every dotless name in /etc/sudoers.d and the next sudo call reads whatever is in place, so the old file returns on a failed check.
# shellcheck disable=SC2016
SUDOERS_SH='d=$(dirname -- "$1") && n=$(basename -- "$1") && t=$(mktemp "$d/.$n.XXXXXX") || exit 1
if ! cat > "$t" || ! chmod 0440 "$t"; then rm -f -- "$t"; exit 1; fi
if ! visudo -cf "$t" > /dev/null 2>&1; then rm -f -- "$t"; exit 3; fi
p=
if [ -e "$1" ]; then
    p="$d/.$n.prev"
    if ! cp -p -- "$1" "$p"; then rm -f -- "$t"; exit 1; fi
fi
if ! mv -f -- "$t" "$1"; then rm -f -- "$t" ${p:+"$p"}; exit 1; fi
if visudo -c > /dev/null 2>&1; then rm -f -- ${p:+"$p"}; exit 0; fi
if [ -n "$p" ]; then mv -f -- "$p" "$1"; else rm -f -- "$1"; fi
exit 4'

DRY_RUN=0
OPT_ATTACHED=0
OPT_DETACHED=0
OPT_RESUME=0
ROLE=setup
KIND=install
LOG_FILE=""
TEE_PID=""
REFRESH_PID=""
NET_STATE=""
APT_UPDATED=0
BOOT_ID=""
ATTEMPT=1
INTERRUPTED=0
RESUMED=0
OPT_NO_RESUME=0
REBOOT_BEFORE=""
REBOOT_PENDING=0
REBOOT_LIST=""
BUILD_OK=0
SERVICES_RAN=0
CONFIG_PREEXISTING=0
CONFIG_LINE=""
CONSOLE_OUT=""
CORE_WORD=active
UNITS_CHANGED=" "
CERT_CREATED=0
ENTRIES_WRITTEN=()
REC_BOOT=""
REC_LOG=""
REC_KIND=""
REC_ATTEMPT=""
REC_INTERRUPTED=""
REC_PID=""
MAVLINK_SCOPE=""
LOG_OPENED=0
EARLY_LINES=()
LAST_ERR=()
OUTCOME=()
APT_NAMES=()
APT_ACCEPTED=()
APT_UPGRADES=()
APT_HELD=""
PIP_PINS=()
MSG_LINES=()
STEP_ORDER=()
declare -gA STEP_STATE=()
declare -gA UNIT_READY=()
declare -gA PLANNED_ON=()
declare -gA APT_NEEDED_BY=()

ok()   { printf '  [OK]    %s\n' "$*"; }
warn() { printf '  [WARN]  %s\n' "$*"; }
skip() { printf '  [SKIP]  %s\n' "$*"; }
say()  { printf '%s\n' "$*"; }

# An error line before the attempt log opens is kept for the log; the last error and its FIX lines are a failed run's outcome.
early() { (( LOG_OPENED )) || EARLY_LINES+=("$1"); }

err() {
    local l
    printf -v l '  [ERROR] %s' "$*"
    printf '%s\n' "${l}" >&2
    early "${l}"
    LAST_ERR=("${l}")
}

fix() {
    local l
    printf -v l '          FIX: %s' "$*"
    printf '%s\n' "${l}"
    early "${l}"
    LAST_ERR+=("${l}")
}

refuse() {
    say "$*" >&2
    early "$*"
    LAST_ERR=("$*")
}

join_by() {
    local sep="$1" out="" x
    shift
    for x in "$@"; do out+="${out:+${sep}}${x}"; done
    printf '%s' "${out}"
}

usage() {
    cat << 'EOF'
Usage: ./install.sh [--attached | --detached] [--no-resume] [--dry-run]
Installs skydroid_bridge on this host, or updates the install. On a terminal it first asks whether to run attached or detached.
  --attached  runs in this terminal without asking
  --detached  runs in tmux session skydroid-setup without asking
  --no-resume arms no resume after a reboot; a caller that runs the install again after it passes it
  --dry-run   prints every host change and every manifest record; changes nothing
  --resume    continues the armed run after a reboot; skydroid-setup-resume.service passes it
Exit codes: 0 complete, 1 a step failed, 2 usage error, 3 reboot pending, 4 refused,
10 detached run still running, 130 stopped by a signal.
EOF
}

parse_args() {
    while (( $# )); do
        case "$1" in
            --attached) OPT_ATTACHED=1 ;;
            --detached) OPT_DETACHED=1 ;;
            --resume)   OPT_RESUME=1 ;;
            --no-resume) OPT_NO_RESUME=1 ;;
            --dry-run)  DRY_RUN=1 ;;
            -h|--help)  usage; exit 0 ;;
            *) say "argument  $1 unknown. Run ./install.sh --help." >&2; return 2 ;;
        esac
        shift
    done
    if (( OPT_ATTACHED + OPT_DETACHED + OPT_RESUME > 1 )); then
        say "argument  --attached, --detached and --resume exclude each other. Run ./install.sh --help." >&2
        return 2
    fi
}

# Under SKYDROID_ROOT every root command runs through an override; the real sudo, loginctl or pip would change this host.
check_overrides() {
    local v p
    if [[ -z "${ROOT}" ]]; then
        for v in SKYDROID_HOME SKYDROID_STATE_DIR SKYDROID_MANIFEST_DIR; do
            if [[ -n "${!v:-}" ]]; then
                err "preflight  refused - ${v} set without SKYDROID_ROOT. Set SKYDROID_ROOT to the alternate root."
                return 1
            fi
        done
        return 0
    fi
    if [[ "${ROOT}" != /?* || "${ROOT}" == */ ]]; then
        err "preflight  refused - SKYDROID_ROOT ${ROOT} is not a directory below /. Set it to an absolute path below /."
        return 1
    fi
    for v in SKYDROID_SYSTEMCTL SKYDROID_NMCLI SKYDROID_PIP SKYDROID_SS; do
        if [[ -z "${!v:-}" ]]; then
            err "preflight  refused - SKYDROID_ROOT set without ${v}. Set ${v} to its override."
            return 1
        fi
    done
    for p in sudo loginctl; do
        case "$(command -v "${p}")" in
            ''|/usr/bin/*|/bin/*|/usr/sbin/*|/sbin/*)
                err "preflight  refused - SKYDROID_ROOT set without a ${p} override. Put a ${p} override first on PATH."
                return 1
                ;;
        esac
    done
}

on_terminal() { [[ -t 0 && -t 1 ]]; }

# Every host change runs here or in srun, so --dry-run prints each one and changes nothing.
run() {
    if (( DRY_RUN )); then
        printf '  +'
        printf ' %q' "$@"
        printf '\n'
        return 0
    fi
    "$@"
}

srun() { sudo_run "" "$@"; }
srun_home() { sudo_run -H "$@"; }

# Runs a run or srun command with HUP ignored and its output in the attempt log, so a dropped terminal never cuts it.
logged() {
    (( ! DRY_RUN )) || { "$@"; return 0; }
    ( trap '' HUP; "$@" ) >> "${LOG_FILE}" 2>&1 < /dev/null
}

# Each root command runs as sudo -n first, so a password is asked only when sudo answers that the command needs one.
sudo_run() {
    local opt="$1" out rc
    shift
    local -a pre=(sudo)
    [[ -z "${opt}" ]] || pre+=("${opt}")
    if (( DRY_RUN )); then
        run "${pre[@]}" "$@"
        return 0
    fi
    { out="$(LC_ALL=C "${pre[@]}" -n -- "$@" 2>&1 1>&3 3>&-)"; rc=$?; } 3>&1
    if (( rc != 0 )) && [[ "${out}" == *"a password is required"* ]]; then
        if ! { : < /dev/tty; } 2> /dev/null; then
            err "sudo  password required, no terminal. Run ./install.sh in a terminal."
            return 1
        fi
        [[ -z "${SKYDROID_IN_SESSION:-}" ]] || { : > "${SUDO_WAIT}"; } 2> /dev/null
        "${pre[@]}" -p '  [sudo] password for %u: ' -- "$@"
        rc=$?
        rm -f -- "${SUDO_WAIT}" 2> /dev/null
        (( rc != 0 )) || start_refresher
        return "${rc}"
    fi
    [[ -z "${out}" ]] || printf '%s\n' "${out}" >&2
    return "${rc}"
}

# One password at the start of a run; the refresher keeps it until the run ends.
sudo_begin() {
    local rc
    (( ! DRY_RUN )) || return 0
    if sudo -n true 2> /dev/null; then
        start_refresher
        return 0
    fi
    if ! { : < /dev/tty; } 2> /dev/null; then
        err "sudo  password required, no terminal. Run ./install.sh in a terminal."
        return 1
    fi
    [[ -z "${SKYDROID_IN_SESSION:-}" ]] || { : > "${SUDO_WAIT}"; } 2> /dev/null
    sudo -p '  [sudo] password for %u: ' true
    rc=$?
    rm -f -- "${SUDO_WAIT}" 2> /dev/null
    if (( rc != 0 )); then
        err "sudo  authentication failed. Run ./install.sh again."
        return 1
    fi
    start_refresher
}

# The refresher holds no lock descriptor, so the lock frees when this run ends or hands over.
start_refresher() {
    local main=$$
    if [[ -n "${REFRESH_PID}" ]] && kill -0 "${REFRESH_PID}" 2> /dev/null; then
        return 0
    fi
    (
        exec 7>&- 8>&- 9>&-
        while kill -0 "${main}" 2> /dev/null; do
            sleep 60
            sudo -n -v 2> /dev/null
        done
    ) < /dev/null > /dev/null 2>&1 &
    REFRESH_PID=$!
}

# Prints a template with its tokens replaced; refuses a value outside the safe characters and a token left behind.
render() {
    local tpl="$1" subject="$2" text user cc=$'[\x01-\x08\x0b-\x1f\x7f]'
    user="$(id -un)"
    if [[ ! "${user}" =~ ^[A-Za-z0-9._-]+$ ]]; then
        err "${subject}  name ${user} contains characters outside A-Z a-z 0-9 . _ -"
        return 1
    fi
    text="$(cat -- "${tpl}"; printf .)" || return 1
    text="${text%.}"
    text="${text//@USER@/${user}}"
    text="${text//@WS@/${WS}}"
    text="${text//@PREFIX@/${MSGS_PREFIX}}"
    text="${text//@WEB_LISTEN@/${WEB_LISTEN}}"
    text="${text//@WEB_TLS_LISTEN@/${WEB_TLS_LISTEN}}"
    if [[ "${text}" =~ @[A-Z][A-Z_]*@ ]]; then
        err "${subject}  ${tpl} contains ${BASH_REMATCH[0]} after rendering"
        return 1
    fi
    if [[ "${text}" =~ ${cc} ]]; then
        err "${subject}  ${tpl} contains a control character"
        return 1
    fi
    printf '%s' "${text}"
}

file_matches() {
    local scope="$1" path="$2" mode="$3" want="$4" cur
    [[ -f "${path}" && ! -L "${path}" && -r "${path}" ]] || return 1
    [[ "$(stat -c %a -- "${path}" 2> /dev/null)" == "${mode#0}" ]] || return 1
    if [[ "${scope}" == root && -z "${ROOT}" && "$(stat -c %U -- "${path}" 2> /dev/null)" != root ]]; then
        return 1
    fi
    cur="$(cat -- "${path}"; printf .)" || return 1
    [[ "${cur%.}" == "${want}" ]]
}

# Writes stdin to a file through a temporary file and a rename: write_file <user|root> <path> <mode> [show].
write_file() {
    local scope="$1" path="$2" mode="$3" show="${4:-1}" l
    if (( DRY_RUN )); then
        if [[ "${scope}" == root ]]; then
            printf '  + sudo write %s %s\n' "${path}" "${mode}"
        else
            printf '  + write %s %s\n' "${path}" "${mode}"
        fi
        if [[ "${show}" == 1 ]]; then
            while IFS= read -r l || [[ -n "${l}" ]]; do printf '      %s\n' "${l}"; done
        else
            cat > /dev/null
        fi
        return 0
    fi
    if [[ "${scope}" == root ]]; then
        srun sh -c "${WRITE_SH}" sh "${path}" "${mode}"
    else
        run sh -c "${WRITE_SH}" sh "${path}" "${mode}"
    fi
}

# put_item <user|root> <path> <mode> <file|unit|none> <record id> [record key]: a new file is recorded pending before the write; rc 0 written, 10 unchanged, 1 failed.
put_item() {
    local scope="$1" path="$2" mode="$3" kind="$4" id="$5" key="${6:-}" content absent=0
    local -a rk=()
    [[ -z "${key}" ]] || rk=("${key}")
    content="$(cat; printf .)"
    content="${content%.}"
    if file_matches "${scope}" "${path}" "${mode}" "${content}"; then
        [[ "${kind}" == none ]] || manifest_note "${kind}" "${id}" preexisting "${rk[@]}" || return 1
        return 10
    fi
    if [[ "${kind}" != none ]]; then
        if [[ -e "${path}" || -L "${path}" ]]; then
            manifest_note "${kind}" "${id}" preexisting "${rk[@]}" || return 1
        else
            absent=1
            manifest_add "${kind}" "${id}" pending "${rk[@]}" || return 1
        fi
    fi
    printf '%s' "${content}" | write_file "${scope}" "${path}" "${mode}" "${SHOW_CONTENT:-1}" || return 1
    [[ "${kind}" != none ]] || return 0
    if (( absent )) || [[ "$(manifest_origin "${kind}" "${id}" "${key}" 2> /dev/null)" == pending ]]; then
        manifest_add "${kind}" "${id}" created "${rk[@]}" || return 1
    fi
    return 0
}

# True when a folder is owned by root and writable by root alone; under SKYDROID_ROOT only the write bit for others counts.
root_only() {
    local owner group mode
    read -r owner group mode < <(stat -c '%U %G %a' -- "$1" 2> /dev/null) || return 1
    (( (8#${mode} & 8#002) == 0 )) || return 1
    [[ -z "${ROOT}" ]] || return 0
    [[ "${owner}" == root ]] && { [[ "${group}" == root ]] || (( (8#${mode} & 8#020) == 0 )); }
}

# The folder contains a program that sudo runs as root, so it and every folder above it are root's alone.
ensure_root_dir() {
    local dir="$1" p
    p="${dir%/*}"
    while [[ "${p}" == "${ROOT}/usr/local"* ]]; do
        if [[ -d "${p}" ]] && ! root_only "${p}"; then
            err "entries  ${p} $(stat -c '%U:%G %a' -- "${p}" 2> /dev/null), expected root:root and writable by root alone"
            fix "sudo chown root:root ${p} && sudo chmod o-w ${p}"
            return 1
        fi
        p="${p%/*}"
    done
    if [[ -L "${dir}" ]]; then
        err "entries  ${dir} is a link, expected a folder"
        fix "sudo rm ${dir}"
        return 1
    fi
    if [[ -d "${dir}" ]]; then
        manifest_note dir "${dir}" preexisting
        root_only "${dir}" && return 0
        if [[ -z "${ROOT}" ]] && ! srun chown root:root -- "${dir}"; then
            err "entries  ${dir} owner not set to root"
            return 1
        fi
        if ! srun chmod 0755 -- "${dir}"; then
            err "entries  ${dir} mode not set to 0755"
            return 1
        fi
        ok "entries  ${dir} set to root 0755"
        return 0
    fi
    manifest_add dir "${dir}" pending || return 1
    if ! srun install -d -m 0755 -- "${dir}"; then
        err "entries  ${dir} not created"
        return 1
    fi
    manifest_add dir "${dir}" created
}

read_boot_id() {
    local v=""
    { read -r v < "${BOOT_ID_FILE}"; } 2> /dev/null
    printf '%s' "${v//[[:space:]]/}"
}

# The run record is data: it is parsed key by key and never sourced.
read_record() {
    local k v
    REC_BOOT="" REC_LOG="" REC_KIND="" REC_ATTEMPT="" REC_INTERRUPTED="" REC_PID=""
    [[ -f "${RECORD}" && -r "${RECORD}" ]] || return 1
    while IFS='=' read -r k v || [[ -n "${k}" ]]; do
        case "${k}" in
            boot_id) REC_BOOT="${v}" ;;
            log) REC_LOG="${v}" ;;
            kind) if [[ "${v}" == install || "${v}" == update ]]; then REC_KIND="${v}"; fi ;;
            attempt) if [[ "${v}" =~ ^[0-9]{1,4}$ ]]; then REC_ATTEMPT="${v}"; fi ;;
            interrupted) if [[ "${v}" =~ ^[0-9]{1,4}$ ]]; then REC_INTERRUPTED="${v}"; fi ;;
            pid) if [[ "${v}" =~ ^[0-9]{1,10}$ ]]; then REC_PID="${v}"; fi ;;
        esac
    done < "${RECORD}"
    return 0
}

# The pid names the run that wrote the record, so a launcher never disarms a run that took over.
write_record() {
    [[ -d "${STATE_DIR}" ]] || run mkdir -p -m 0700 -- "${STATE_DIR}" || return 1
    printf 'boot_id=%s\nlog=%s\nkind=%s\nattempt=%s\ninterrupted=%s\nreboot=%s\npid=%s\n' \
        "${BOOT_ID}" "${LOG_FILE}" "${KIND}" "${ATTEMPT}" "${INTERRUPTED}" "$1" "$$" \
        | write_file user "${RECORD}" 0600 1
}

resume_unit_enabled() { "${SYSTEMCTL[@]}" --user --quiet is-enabled "${RESUME_UNIT}" 2> /dev/null; }

disarm() {
    if [[ -e "${RECORD}" ]] && ! run rm -f -- "${RECORD}"; then
        err "resume  ${RECORD} not removed"
    fi
    if resume_unit_enabled && ! run "${SYSTEMCTL[@]}" --user --quiet disable "${RESUME_UNIT}"; then
        err "resume  ${RESUME_UNIT} not disabled"
        fix "systemctl --user disable ${RESUME_UNIT}"
    fi
}

disarm_if_mine() {
    read_record || return 0
    [[ "${REC_PID}" == "$$" ]] || return 0
    disarm
}

# A run started by the launcher clears the launcher's arming when it refuses before it takes over.
handoff_refused() {
    (( ! DRY_RUN )) || return 0
    [[ -n "${SKYDROID_SETUP_LAUNCHER:-}" ]] || return 0
    read_record || return 0
    [[ "${REC_PID}" == "${SKYDROID_SETUP_LAUNCHER}" ]] || return 0
    disarm
}

linger_on() {
    local user
    user="$(id -un)"
    if [[ -e "${ROOT}/var/lib/systemd/linger/${user}" ]]; then
        manifest_note setting linger preexisting
        return
    fi
    manifest_add setting linger pending || return 1
    if ! srun loginctl enable-linger "${user}"; then
        err "resume  linger not enabled for ${user}"
        fix "sudo loginctl enable-linger ${user}"
        return 1
    fi
    manifest_add setting linger enabled
}

# systemctl --user reaches the manager on its private socket, or on the session bus that dbus-user-session adds.
user_manager_at() { [[ -S "$1/systemd/private" || -S "$1/bus" ]]; }

# A su, sudo or bare SSH shell carries no XDG_RUNTIME_DIR, so systemctl --user finds no manager; linger runs one from boot.
# user_bus [wait]: points this run at the user's manager; with wait, waits up to 10 s for it and fails without it.
user_bus() {
    local dir n tries=0
    [[ -z "${ROOT}" && -z "${XDG_RUNTIME_DIR:-}" ]] || return 0
    dir="/run/user/$(id -u)"
    [[ "${1:-}" != wait ]] || tries=20
    for (( n = 0; n < tries; n++ )); do
        ! user_manager_at "${dir}" || break
        sleep 0.5
    done
    if ! user_manager_at "${dir}"; then
        [[ "${1:-}" == wait ]] || return 0
        err "resume  no user service manager at ${dir}"
        fix "sudo loginctl enable-linger $(id -un), then run ./install.sh again"
        return 1
    fi
    export XDG_RUNTIME_DIR="${dir}"
    [[ -n "${DBUS_SESSION_BUS_ADDRESS:-}" || ! -S "${dir}/bus" ]] || export DBUS_SESSION_BUS_ADDRESS="unix:path=${dir}/bus"
}

resume_unit_on() {
    local content r rc=0
    content="$(render "${WS}/systemd/${RESUME_UNIT}.in" resume)" || return 1
    if [[ ! -d "${USER_UNIT_DIR}" ]]; then
        manifest_add meta user_unit_dir_created "${USER_UNIT_DIR}" || return 1
        run mkdir -p -- "${USER_UNIT_DIR}" || return 1
    fi
    put_item user "${USER_UNIT_DIR}/${RESUME_UNIT}" 0644 unit "${RESUME_UNIT}" user <<< "${content}"
    r=$?
    (( r != 1 )) || return 1
    if (( r == 0 )) && ! run "${SYSTEMCTL[@]}" --user daemon-reload; then
        err "resume  systemctl --user daemon-reload failed"
        rc=1
    fi
    if ! resume_unit_enabled && ! run "${SYSTEMCTL[@]}" --user --quiet enable "${RESUME_UNIT}"; then
        err "resume  ${RESUME_UNIT} not enabled"
        fix "systemctl --user enable ${RESUME_UNIT}"
        rc=1
    fi
    return "${rc}"
}

# Every real run arms the record and the boot unit at its start, so any reboot that cuts it resumes it.
arm_run() {
    local rc=0
    [[ -n "${BOOT_ID}" ]] || BOOT_ID="$(read_boot_id)"
    if [[ -z "${BOOT_ID}" ]]; then
        err "resume  boot id unreadable at ${BOOT_ID_FILE}"
        return 1
    fi
    if (( OPT_NO_RESUME )); then
        linger_on || rc=1
        return "${rc}"
    fi
    if ! write_record 0; then
        err "resume  ${RECORD} not written"
        rc=1
    fi
    linger_on || rc=1
    if user_bus wait; then resume_unit_on || rc=1; else rc=1; fi
    return "${rc}"
}

# rc 1 when another run holds the lock, 2 when the lock file cannot be opened.
take_lock() {
    if (( DRY_RUN )); then
        [[ -e "${LOCK_FILE}" ]] || return 0
        { exec 9< "${LOCK_FILE}"; } 2> /dev/null || return 0
        if flock -n 9; then
            exec 9<&-
            return 0
        fi
        exec 9<&-
        return 1
    fi
    [[ -d "${LOCK_FILE%/*}" ]] || run mkdir -p -- "${LOCK_FILE%/*}"
    if ! { exec 9>> "${LOCK_FILE}"; } 2> /dev/null; then
        err "lock  ${LOCK_FILE} not writable"
        return 2
    fi
    if ! flock -n 9; then
        exec 9>&-
        return 1
    fi
    printf '%s\n' "$$" > "${LOCK_FILE}"
}

release_lock() { exec 9>&-; }

session_status() { /bin/bash "${TMUX_RUN}" --status setup 2> /dev/null; }

lock_refused() {
    local pid=""
    { read -r pid < "${LOCK_FILE}"; } 2> /dev/null
    if [[ "$(session_status)" == running ]]; then
        refuse "install  refused - setup lock held by pid ${pid:-unknown}. Wait for that run to end, or attach: tmux attach -t skydroid-setup"
    else
        refuse "install  refused - setup lock held by pid ${pid:-unknown}. Wait for that run to end."
    fi
}

# tee ignores HUP and INT, so the attempt log keeps every line after a dropped terminal.
log_sink() {
    exec 7>&- 8>&- 9>&- 2> /dev/null
    trap '' HUP INT
    exec tee -a -- "${LOG_FILE}"
}

valid_log() {
    local name="${1##*/}"
    [[ "$1" == "${LOG_DIR}/${name}" && "${name}" =~ ^[0-9]{4,}_(install|update)_[0-9_]+\.log$ && -f "$1" ]]
}

# The number orders attempts, so a clock that starts in the past at boot never reorders them.
new_log_path() {
    local f n max=0
    for f in "${LOG_DIR}"/[0-9]*_*.log; do
        [[ -e "${f}" ]] || continue
        n="${f##*/}"
        n="${n%%_*}"
        [[ "${n}" =~ ^[0-9]+$ ]] || continue
        if (( 10#${n} > max )); then max=$(( 10#${n} )); fi
    done
    printf '%s/%04d_%s_%s.log' "${LOG_DIR}" $(( max + 1 )) "${KIND}" "$(date +%Y%m%d_%H%M%S)"
}

prune_logs() {
    local f n
    local -a old=()
    mapfile -t old < <(
        for f in "${LOG_DIR}"/[0-9]*_*.log; do
            [[ -e "${f}" ]] || continue
            n="${f##*/}"
            n="${n%%_*}"
            [[ "${n}" =~ ^[0-9]+$ ]] && printf '%d\t%s\n' "$(( 10#${n} ))" "${f}"
        done | sort -rn | tail -n +$(( LOG_KEEP + 1 )) | cut -f2-
    )
    (( ${#old[@]} == 0 )) || run rm -f -- "${old[@]}"
}

open_log() {
    local cand="$1" new=0
    if [[ -n "${cand}" ]] && valid_log "${cand}"; then
        LOG_FILE="${cand}"
    else
        LOG_FILE="$(new_log_path)"
        new=1
    fi
    (( ! DRY_RUN )) || return 0
    if [[ ! -d "${LOG_DIR}" ]] && ! run mkdir -p -- "${LOG_DIR}"; then return 1; fi
    run touch -- "${LOG_FILE}" || return 1
    (( ! new )) || prune_logs
    exec > >(log_sink) 2>&1
    TEE_PID=$!
    LOG_OPENED=1
}

restore_terminal() {
    exec 1>&7 2>&8 7>&- 8>&-
    if [[ -n "${TEE_PID}" ]]; then
        wait "${TEE_PID}" 2> /dev/null
        TEE_PID=""
    fi
}

mark_step() {
    STEP_ORDER+=("$1")
    STEP_STATE[$1]="$2"
}

run_step() {
    local name="$1" rc
    "step_${name}"
    rc=$?
    case "${rc}" in
        0) mark_step "${name}" run ;;
        "${STEP_SKIPPED}") mark_step "${name}" skipped ;;
        *) mark_step "${name}" failed ;;
    esac
    return 0
}

failed_count() {
    local s n=0
    for s in "${STEP_ORDER[@]}"; do
        [[ "${STEP_STATE[${s}]}" != failed ]] || n=$(( n + 1 ))
    done
    printf '%s' "${n}"
}

unit_state() { "${SYSTEMCTL[@]}" is-active "$1" 2> /dev/null; }
unit_enabled() { [[ "$("${SYSTEMCTL[@]}" is-enabled "$1" 2> /dev/null)" == enabled ]]; }
n_restarts() { "${SYSTEMCTL[@]}" show -p NRestarts --value "$1" 2> /dev/null; }

unit_on() { unit_enabled "skydroid_$1.service" || [[ -n "${PLANNED_ON[$1]:-}" ]]; }

# ARK-OS router folder, off the service PATH.
ROUTER_DIRS=(/usr/lib/ark-os/bin)
# A router started by its unit is absent from /proc between restarts.
ROUTER_UNIT_DIRS=(/etc/systemd/system /lib/systemd/system /usr/lib/systemd/system)

# Succeeds when a mavlink-routerd program is in a folder of the service PATH, ROUTER_DIRS or ~/.local/bin, a mavlink-router.service unit file is installed, or a mavlink-routerd runs.
router_installed() {
    local d f name
    local -a dirs
    IFS=: read -r -a dirs <<< "${CLEAN_PATH}"
    for d in "${dirs[@]/#/${ROOT}}" "${ROUTER_DIRS[@]/#/${ROOT}}" "${HOME_DIR}/.local/bin"; do
        [[ -f "${d}/mavlink-routerd" && -x "${d}/mavlink-routerd" ]] && return 0
    done
    for d in "${ROUTER_UNIT_DIRS[@]/#/${ROOT}}"; do
        [[ -e "${d}/mavlink-router.service" ]] && return 0
    done
    for f in "${ROOT}"/proc/[0-9]*/comm; do
        [[ -r "${f}" ]] && read -r name 2> /dev/null < "${f}" && [[ "${name}" == mavlink-routerd ]] && return 0
    done
    return 1
}

# The MAVLink unit and its packages install only with a router present; decided at the first call, which follows the network wait.
mavlink_in_scope() {
    if [[ -z "${MAVLINK_SCOPE}" ]]; then
        if router_installed; then MAVLINK_SCOPE=1; else MAVLINK_SCOPE=0; fi
    fi
    (( MAVLINK_SCOPE ))
}

# An earlier run's MAVLink unit is kept by a run without a router.
mavlink_unit_present() { [[ -e "${SYSTEM_UNIT_DIR}/${MAVLINK_UNIT}" || -L "${SYSTEM_UNIT_DIR}/${MAVLINK_UNIT}" ]]; }

# armed, disarmed or unknown; only a running core reports the armed flag.
armed_state() {
    local st
    if [[ "$(unit_state skydroid_bridge.service)" != active || ! -x "${CTL}" ]]; then
        printf 'unknown'
        return 0
    fi
    st="$(timeout 10 "${CTL}" armed 2> /dev/null | head -n 1)"
    case "${st}" in armed|disarmed) printf '%s' "${st}" ;; *) printf 'unknown' ;; esac
}

# The camera settings the installer reads: cameras.yaml while it is not split, else node.yaml.
config_source() {
    if [[ -e "${LEGACY_FLEET}" ]]; then printf '%s' "${LEGACY_FLEET}"; else printf '%s' "${NODE_FILE}"; fi
}

# Takes "ros" or "mavlink"; succeeds when node.yaml has that adapter on, or a camera of cameras.yaml has that branch on.
config_query() {
    python3 -I - "$1" "$(config_source)" 2> /dev/null << 'PY'
import sys

import yaml

query, path = sys.argv[1], sys.argv[2]
try:
    with open(path) as f:
        doc = yaml.safe_load(f) or {}
except (OSError, yaml.YAMLError):
    sys.exit(2)
if not isinstance(doc, dict):
    sys.exit(2)
params = None
for value in doc.values():
    if isinstance(value, dict) and isinstance(value.get('ros__parameters'), dict):
        params = value['ros__parameters']
        break
if params is None:
    branch = doc.get(query)
    sys.exit(0 if isinstance(branch, dict) and branch.get('enabled') is True else 1)


def on(value):
    if value is None:
        return True
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return value != 0
    if not isinstance(value, str):
        return False
    return value.strip().lower() in ('', 'true', 'on', 'yes', '1')


# The node switch set off turns that branch off on every camera.
node = params.get(query)
if isinstance(node, dict) and not on(node.get('enabled')):
    sys.exit(1)
names = params.get('cameras') or []
for name in names if isinstance(names, list) else []:
    cam = params.get(name)
    branch = cam.get(query) if isinstance(cam, dict) else None
    value = branch.get('enabled') if isinstance(branch, dict) else params.get(f'{name}.{query}.enabled')
    if on(value):
        sys.exit(0)
sys.exit(1)
PY
}

# Prints the media folder as written, nothing when the key is unset; rc 2 when the file is unreadable.
config_media() {
    python3 -I - "$(config_source)" 2> /dev/null << 'PY'
import sys

import yaml

try:
    with open(sys.argv[1]) as f:
        doc = yaml.safe_load(f) or {}
except (OSError, yaml.YAMLError):
    sys.exit(2)
params = doc
if isinstance(doc, dict):
    for value in doc.values():
        if isinstance(value, dict) and isinstance(value.get('ros__parameters'), dict):
            params = value['ros__parameters']
            break
if not isinstance(params, dict):
    sys.exit(2)
rec = params.get('recording')
folder = rec.get('folder') if isinstance(rec, dict) else params.get('recording.folder')
if isinstance(folder, str) and folder.strip():
    print(folder.strip())
PY
}

net_up() {
    [[ -n "$("${IP_CMD[@]}" route show default 2> /dev/null)" ]] || return 1
    timeout 3 getent hosts "$1" > /dev/null 2>&1
}

apt_source_host() {
    local f host=""
    for f in "${ROOT}/etc/apt/sources.list" "${ROOT}"/etc/apt/sources.list.d/*.list "${ROOT}"/etc/apt/sources.list.d/*.sources; do
        [[ -r "${f}" ]] || continue
        host="$(awk '$1 == "deb" || $1 == "URIs:" {
            for (i = 2; i <= NF; i++) if ($i ~ /^https?:\/\//) {
                h = $i; sub(/^https?:\/\//, "", h); sub(/[\/:].*$/, "", h); print h; exit
            } }' "${f}")"
        [[ -z "${host}" ]] || break
    done
    printf '%s' "${host:-ports.ubuntu.com}"
}

# One wait per run: a run resumed at boot starts before the default route and the name service are up.
net_wait() {
    local host limit="${SKYDROID_NET_WAIT_S:-120}" deadline
    case "${NET_STATE}" in
        up) return 0 ;;
        down) return 1 ;;
    esac
    if (( DRY_RUN )); then
        NET_STATE=up
        return 0
    fi
    [[ "${limit}" =~ ^[0-9]{1,3}$ ]] || limit=120
    host="$(apt_source_host)"
    deadline=$(( SECONDS + limit ))
    until net_up "${host}"; do
        if (( SECONDS >= deadline )); then
            err "network  ${host} unreachable after ${limit} s"
            NET_STATE=down
            return 1
        fi
        sleep 3
    done
    NET_STATE=up
}

dpkg_audit() {
    [[ -n "$(dpkg --audit 2> /dev/null)" ]] || return 0
    if logged srun dpkg --configure -a; then
        (( DRY_RUN )) || ok "dpkg  interrupted transaction completed"
        return 0
    fi
    err "dpkg  interrupted transaction not completed"
    fix "sudo dpkg --configure -a"
    return 1
}

apt_update() {
    local start=0 rc=0 key
    (( ! APT_UPDATED )) || return 0
    APT_UPDATED=1
    (( DRY_RUN )) || start="$(stat -c %s -- "${LOG_FILE}" 2> /dev/null)" || start=0
    logged srun "${APT_GET[@]}" update || rc=1
    (( ! DRY_RUN )) || return 0
    # apt keeps the old lists of a source whose signature fails and still exits 0.
    key="$(tail -c "+$(( start + 1 ))" -- "${LOG_FILE}" 2> /dev/null | awk '/packages\.ros\.org/ && /EXPKEYSIG/ { print "expired"; exit }
        /packages\.ros\.org/ && /NO_PUBKEY/ { print "missing"; exit }')"
    if [[ -n "${key}" ]]; then
        warn "apt  packages.ros.org signing key ${key}; present package lists used"
        fix "refresh the ROS 2 apt key with the ros2-apt-source package: ${ROS_INSTALL_URL}, then run ./install.sh"
    elif (( rc )); then
        warn "apt  apt-get update failed; present package lists used"
    fi
}

# NVIDIA L4T, ROS and held packages change only by hand.
apt_protected() {
    local name="${1%%:*}"
    case "${name}" in nvidia-*|ros-*) return 0 ;; esac
    [[ $'\n'"${APT_HELD:-}"$'\n' == *$'\n'"${name}"$'\n'* ]]
}

# Prints each named package whose installed or candidate version is listed under packages.ros.org or repo.download.nvidia.com.
apt_vendor() {
    (( $# )) || return 0
    LC_ALL=C "${APT_CACHE[@]}" policy "$@" 2> /dev/null | awk '
        /^[^ ]/ { p = $0; sub(/:.*/, "", p); c = ""; v = 0; next }
        $1 == "Candidate:" { c = $2; next }
        /^ \*\*\* / { v = 1; next }
        /^     [^ ]/ { v = ($1 == c); next }
        v && /^        [^ ]/ && /packages\.ros\.org|repo\.download\.nvidia\.com/ && !(p in seen) { seen[p]; print p }'
}

# Prints a kind and a name per installed package a simulated install would change: remove, downgrade, protected or upgrade; then error and apt's message on failure.
apt_victims() {
    local out rc rows vendor kind name old new rel
    # Release labels of packages.ros.org and repo.download.nvidia.com, as in "ROS jammy:jammy" and "L4T Jetson r36.4:stable".
    local vendor_re='(^|, )(ROS|L4T)[ :]'
    local -a names=()
    out="$(LC_ALL=C "${APT_GET[@]}" -s install "$@" 2>&1)"
    rc=$?
    rows="$(awk '$1 == "Remv" { print "remove\t" $2 }
        $1 == "Inst" && $3 ~ /^\[/ { o = $3; gsub(/^\[|\]$/, "", o); r = substr($0, index($0, " (") + 2); sub(/ \[[^]]*\]\).*$/, "", r)
            n = r; sub(/ .*$/, "", n); sub(/^[^ ]* */, "", r); print "upgrade\t" $2 "\t" o "\t" n "\t" r }' <<< "${out}")"
    mapfile -t names < <(awk -F'\t' '$1 == "upgrade" { print $2 }' <<< "${rows}")
    vendor=$'\n'"$(apt_vendor "${names[@]}")"$'\n'
    while IFS=$'\t' read -r kind name old new rel; do
        [[ -n "${kind}" ]] || continue
        if [[ "${kind}" == remove ]]; then
            printf 'remove\t%s\n' "${name}"
        elif dpkg --compare-versions "${new}" lt "${old}" 2> /dev/null; then
            printf 'downgrade\t%s\n' "${name}"
        elif apt_protected "${name}" || [[ "${rel}" =~ ${vendor_re} || "${vendor}" == *$'\n'"${name%%:*}"$'\n'* ]]; then
            printf 'protected\t%s\n' "${name}"
        else
            printf 'upgrade\t%s\n' "${name}"
        fi
    done <<< "${rows}"
    if (( rc != 0 )); then
        printf 'error\t%s\n' "$(grep -m 1 '^E: ' <<< "${out}" | cut -c4-)"
    fi
}

# Sorts apt_victims lines into the caller's rem, down, guard, up and errs arrays.
apt_kinds() {
    local kind name
    rem=()
    down=()
    guard=()
    up=()
    errs=()
    while IFS=$'\t' read -r kind name; do
        case "${kind}" in
            remove) rem+=("${name}") ;;
            downgrade) down+=("${name}") ;;
            protected) guard+=("${name}") ;;
            upgrade) up+=("${name}") ;;
            error) errs+=("${name}") ;;
        esac
    done <<< "$1"
}

# Sets APT_ACCEPTED to the requests apt installs without a removal, a downgrade or a protected upgrade, refuses the others, and sets APT_UPGRADES and APT_NEEDED_BY to the upgrades they pull in.
apt_accepted() {
    local subject="$1" r name all
    shift
    local -a rem=() down=() guard=() up=() errs=() keep=() bad=()
    APT_ACCEPTED=()
    APT_UPGRADES=()
    APT_NEEDED_BY=()
    APT_HELD="$("${APT_MARK[@]}" showhold 2> /dev/null | sed 's/:.*//')"
    all="$(apt_victims "$@")"
    if [[ -z "${all}" ]]; then
        APT_ACCEPTED=("$@")
        return 0
    fi
    for r in "$@"; do
        apt_kinds "$(apt_victims "${r}")"
        if (( ${#rem[@]} )); then
            err "${subject}  ${r} would remove $(join_by ', ' "${rem[@]}"); skipped"
            fix "sudo apt-get install ${r}, then run ./install.sh"
        elif (( ${#guard[@]} )); then
            err "${subject}  ${r} would upgrade $(join_by ', ' "${guard[@]}"); skipped"
            fix "sudo apt-get install ${r}, then run ./install.sh"
        elif (( ${#down[@]} )); then
            err "${subject}  ${r} would downgrade $(join_by ', ' "${down[@]}"); skipped"
            fix "sudo apt-get install ${r}, then run ./install.sh"
        elif (( ${#errs[@]} )); then
            err "${subject}  ${r} not installable: ${errs[0]:-apt-get -s failed}"
        else
            keep+=("${r}")
            for name in "${up[@]}"; do APT_NEEDED_BY[${name}]+="${APT_NEEDED_BY[${name}]:+, }${r}"; done
        fi
    done
    (( ${#keep[@]} )) || return 0
    (( ${#keep[@]} == $# )) || all="$(apt_victims "${keep[@]}")"
    apt_kinds "${all}"
    bad=("${rem[@]}" "${guard[@]}" "${down[@]}")
    if (( ${#bad[@]} )); then
        err "${subject}  $(join_by ', ' "${keep[@]}") together would remove or change $(join_by ', ' "${bad[@]}"); skipped"
        fix "sudo apt-get install $(join_by ' ' "${keep[@]}"), then run ./install.sh"
        return 0
    fi
    if (( ${#errs[@]} )); then
        err "${subject}  $(join_by ', ' "${keep[@]}") together not installable: ${errs[0]:-apt-get -s failed}"
        return 0
    fi
    for name in "${up[@]}"; do
        APT_UPGRADES+=("${name}")
        [[ -n "${APT_NEEDED_BY[${name}]:-}" ]] || APT_NEEDED_BY[${name}]="$(join_by ', ' "${keep[@]}")"
    done
    APT_ACCEPTED=("${keep[@]}")
}

# apt_ensure <subject> <loud 0|1> <package>...: installs the packages neither installed nor provided, never removing one; rc 0 when all are present.
apt_ensure() {
    local subject="$1" loud="$2" p state detail rc=0 present=0 word=added
    shift 2
    local -a absent=() accepted=() added=() missing=()
    local -A before=()
    (( $# )) || return 0
    if ! manifest_apt_present "$@"; then
        err "${subject}  package records not written"
        return 1
    fi
    while IFS=$'\t' read -r p state _; do
        [[ -n "${p}" ]] || continue
        case "${state}" in
            absent|config-files) absent+=("${p}") ;;
            *) present=$(( present + 1 )) ;;
        esac
    done < <(manifest_dpkg_state "$@")
    if (( ${#absent[@]} == 0 )); then
        (( ! loud )) || ok "${subject}  ${present} present"
        return 0
    fi
    if ! net_wait; then
        err "${subject}  $(join_by ', ' "${absent[@]}") not installed"
        return 1
    fi
    dpkg_audit || rc=1
    apt_update
    apt_accepted "${subject}" "${absent[@]}"
    accepted=("${APT_ACCEPTED[@]}")
    (( ${#accepted[@]} == ${#absent[@]} )) || rc=1
    (( ${#accepted[@]} )) || return 1
    # Recorded preexisting: uninstall keeps an upgraded package at its new version.
    while IFS=$'\t' read -r p state detail; do
        [[ "${state}" == installed ]] || continue
        before[${p}]="${detail}"
        if ! manifest_note apt "${p}" preexisting "${detail}" "$(manifest_pkg_class "${p}")" installed upgrade; then
            err "${subject}  package records not written"
            return 1
        fi
    done < <(manifest_dpkg_state "${APT_UPGRADES[@]}")
    if ! manifest_apt_begin "${accepted[@]}"; then
        err "${subject}  transaction records not written"
        return 1
    fi
    logged srun env DEBIAN_FRONTEND=noninteractive "${APT_GET[@]}" install -y --no-remove -o Dpkg::Options::=--force-confold "${accepted[@]}"
    if (( DRY_RUN )); then
        manifest_apt_end --sim < <(LC_ALL=C "${APT_GET[@]}" -s install "${accepted[@]}" 2> /dev/null)
        added=("${accepted[@]}")
        word=planned
    else
        if ! manifest_apt_end; then
            err "${subject}  transaction records not closed"
            rc=1
        fi
        while IFS=$'\t' read -r p state _; do
            [[ -n "${p}" ]] || continue
            case "${state}" in
                installed|provided) added+=("${p}") ;;
                *) missing+=("${p}") ;;
            esac
        done < <(manifest_dpkg_state "${accepted[@]}")
    fi
    if (( ${#missing[@]} )); then
        err "${subject}  $(join_by ', ' "${missing[@]}") not installed"
        fix "read ${LOG_FILE}, then run ./install.sh"
        rc=1
    fi
    if (( ${#added[@]} )); then
        if (( loud )); then
            ok "${subject}  ${present} present, ${#added[@]} ${word}: $(join_by ', ' "${added[@]}")"
        elif [[ "${added[*]}" == "${subject}" ]]; then
            ok "${subject}  ${word}"
        else
            ok "${subject}  $(join_by ', ' "${added[@]}") ${word}"
        fi
    fi
    if (( DRY_RUN )); then
        for p in "${APT_UPGRADES[@]}"; do ok "${subject}  ${p} upgrade planned, needed by ${APT_NEEDED_BY[${p}]}"; done
    elif (( ${#before[@]} )); then
        while IFS=$'\t' read -r p state detail; do
            [[ "${state}" == installed && -n "${before[${p}]:-}" && "${detail}" != "${before[${p}]}" ]] || continue
            ok "${subject}  ${p} upgraded, needed by ${APT_NEEDED_BY[${p}]}"
        done < <(manifest_dpkg_state "${APT_UPGRADES[@]}")
    fi
    return "${rc}"
}

add_apt() {
    local n
    for n in "$@"; do
        [[ " ${APT_NAMES[*]} " == *" ${n} "* ]] || APT_NAMES+=("${n}")
    done
}

# Succeeds when an apt source of packages.ros.org is configured, with or without its package lists.
ros_apt_source() {
    # shellcheck disable=SC2016
    LC_ALL=C "${APT_GET[@]}" indextargets --no-release-info --format '$(SITE)' 2> /dev/null | awk '/packages\.ros\.org/ { f = 1 } END { exit !f }'
}

# Succeeds when the install candidate of python3-rosdep comes from packages.ros.org.
rosdep_candidate() {
    LC_ALL=C "${APT_CACHE[@]}" policy python3-rosdep 2> /dev/null | awk '
        $1 == "Candidate:" { c = $2; next }
        /^ \*\*\* / { v = $2; next }
        /^     [^ ]/ { v = $1; next }
        /^        [^ ]/ && c != "" && c != "(none)" && v == c && /packages\.ros\.org/ { f = 1 }
        END { exit !f }'
}

step_preflight() {
    local k v os_id="" os_ver="" py avail="" mnt="" owner fmt
    if [[ -r "${ROOT}/etc/os-release" ]]; then
        while IFS='=' read -r k v; do
            v="${v//\"/}"
            case "${k}" in
                ID) os_id="${v}" ;;
                VERSION_ID) os_ver="${v}" ;;
            esac
        done < "${ROOT}/etc/os-release"
    fi
    if [[ "${os_id}" != ubuntu || "${os_ver}" != 22.04 ]]; then
        err "preflight  ${os_id:-unknown} ${os_ver:-unknown}, expected ubuntu 22.04"
        fix "run ./install.sh on JetPack 6 with Ubuntu 22.04"
        return 1
    fi
    if [[ ! -r "${ROS_SETUP}" ]]; then
        err "preflight  ${ROS_SETUP} missing"
        fix "install ros-humble-ros-base from packages.ros.org: ${ROS_INSTALL_URL}, then run ./install.sh"
        return 1
    fi
    if ! ros_apt_source; then
        err "preflight  packages.ros.org apt source absent"
        fix "add the ROS 2 apt source from packages.ros.org: ${ROS_INSTALL_URL}, then run ./install.sh"
        return 1
    fi
    py="$(command -v python3)"
    if [[ "${py}" != /usr/bin/python3 ]]; then
        err "preflight  python3 is ${py:-absent}, expected /usr/bin/python3"
        fix "put /usr/bin ahead of ${py%/*} on PATH"
        return 1
    fi
    if [[ ! "${WS}" =~ ^/[A-Za-z0-9._/-]+$ ]]; then
        err "preflight  workspace path ${WS} contains characters outside A-Z a-z 0-9 . _ / -"
        fix "move the workspace to a path of those characters"
        return 1
    fi
    read -r avail mnt < <(df -Pk -- "${WS}" 2> /dev/null | awk 'NR == 2 { print $4, $6 }')
    if [[ "${avail}" =~ ^[0-9]+$ ]] && (( avail < FREE_KB_MIN )); then
        err "preflight  $(awk -v k="${avail}" 'BEGIN { printf "%.1f", k / 1048576 }') GB free on ${mnt}, expected 2 GB"
        fix "free space on ${mnt}"
        return 1
    fi
    manifest_exists
    fmt=$?
    if (( fmt == 2 )); then
        err "preflight  $(manifest_path) format $(manifest_meta format), expected ${MANIFEST_FORMAT}"
        fix "run the uninstall.sh of the release that wrote it"
        return 1
    fi
    if owner="$(manifest_owner 2> /dev/null)" && [[ "${owner}" != "$(id -un)"$'\t'"${WS}" ]]; then
        err "preflight  installed for ${owner%%$'\t'*} in ${owner#*$'\t'}"
        fix "run ${owner#*$'\t'}/uninstall.sh as ${owner%%$'\t'*} first"
        return 1
    fi
    if [[ -e "$(manifest_path uninstall)" ]]; then
        refuse "install  refused - uninstall interrupted. Run ./uninstall.sh first."
        return 1
    fi
    if [[ "$(armed_state)" == armed ]]; then
        refuse "install  refused - vehicle armed. Disarm, then run ./install.sh."
        return 1
    fi
    web_port_free preflight
}

# A resumed run continues the record's attempt log; the run stops after 2 interrupted attempts.
resume_begin() {
    (( OPT_RESUME )) || return 0
    read_record || return 0
    RESUMED=1
    ATTEMPT=$(( ${REC_ATTEMPT:-1} + 1 ))
    BOOT_ID="${REC_BOOT}"
    INTERRUPTED="${REC_INTERRUPTED:-0}"
    (( INTERRUPTED >= 2 )) || return 0
    KIND="${REC_KIND:-install}"
    LOG_FILE="${REC_LOG}"
    ATTEMPT="${REC_ATTEMPT:-1}"
    if (( ! DRY_RUN )); then
        write_record 0 > /dev/null || err "resume  ${RECORD} not written"
        if resume_unit_enabled && ! run "${SYSTEMCTL[@]}" --user --quiet disable "${RESUME_UNIT}"; then
            err "resume  ${RESUME_UNIT} not disabled"
        fi
        if valid_log "${REC_LOG}"; then
            say "install  stopped after ${INTERRUPTED} interrupted attempts. Run ./install.sh." >> "${REC_LOG}"
        fi
    fi
    OUTCOME=("install  stopped after ${INTERRUPTED} interrupted attempts. Run ./install.sh.")
    say "${OUTCOME[0]}"
    exit 1
}

init_manifest() {
    local rc
    manifest_init "${WS}"
    rc=$?
    (( rc != 0 )) || return 0
    if (( rc == 4 )); then
        err "preflight  installed for another user or workspace"
        fix "run that workspace's uninstall.sh first"
    else
        err "manifest  $(manifest_dir)/manifest not created"
    fi
    return 1
}

lock_and_log() {
    local rc cand
    take_lock
    rc=$?
    if (( rc != 0 )); then
        if (( rc == 1 )) && [[ "${ROLE}" == launcher ]] && on_terminal && [[ "$(session_status)" == running ]]; then
            exec /bin/bash "${TMUX_RUN}" --label install --cd "${WS}" setup /bin/bash "${SELF}" --attached
        fi
        (( rc != 1 )) || lock_refused
        handoff_refused
        exit 4
    fi
    if (( RESUMED )) && [[ -n "${REC_KIND}" ]]; then
        KIND="${REC_KIND}"
    elif manifest_installed; then
        KIND=update
    fi
    cand="${SKYDROID_SETUP_LOG:-}"
    (( ! RESUMED )) || cand="${REC_LOG}"
    if ! open_log "${cand}"; then
        err "log  ${LOG_DIR} not writable"
        exit 1
    fi
    (( ! RESUMED )) || say "install  resumed after reboot, attempt ${ATTEMPT}"
    init_manifest || finish 1
    REBOOT_BEFORE="$(cat -- "${REBOOT_PKGS}" 2> /dev/null)"
    if arm_run; then mark_step lock run; else mark_step lock failed; fi
}

# Writes a shell file whole at its mode, 0644 when new; a dry run shows the added lines: shell_write <file> <text> <line>...
shell_write() {
    local target="$1" text="$2" mode
    shift 2
    mode="$(stat -c %a -- "${target}" 2> /dev/null)" || mode=644
    if (( DRY_RUN )); then
        printf '  + write %s 0%s\n' "${target}" "${mode}"
        printf '      %s\n' "$@"
    elif ! printf '%s' "${text}" | write_file user "${target}" "0${mode}" 0; then
        err "shell  ${target} not written"
        return 1
    fi
}

shell_block() {
    local file="${HOME_DIR}/.bashrc" target cur="" new rc
    target="${file}"
    [[ ! -L "${file}" ]] || target="$(readlink -f -- "${file}")"
    if [[ -e "${target}" ]]; then
        cur="$(cat -- "${target}"; printf .)" || return 1
        cur="${cur%.}"
    fi
    new="$(printf '%s' "${cur}" | _B="${BLOCK_BEGIN}" _L="${BLOCK_LINE}" _E="${BLOCK_END}" awk '
        BEGIN { b = ENVIRON["_B"]; l = ENVIRON["_L"]; e = ENVIRON["_E"] }
        !inb && $0 == b { if (!done) { print b; print l; print e; done = 1 } inb = 1; next }
        inb { if ($0 == e) inb = 0; next }
        { print }
        END { if (inb) exit 2; if (!done) { print b; print l; print e } }'; rc=$?; printf '.'; exit "${rc}")"
    rc=$?
    new="${new%.}"
    if (( rc == 2 )); then
        err "shell  ${file} contains '${BLOCK_BEGIN}' without '${BLOCK_END}'"
        fix "remove the line '${BLOCK_BEGIN}' from ${file}, then run ./install.sh"
        return 1
    fi
    if [[ "${new}" == "${cur}" ]]; then
        manifest_note block "${file}" added "${BLOCK_BEGIN}" "${BLOCK_END}"
        return
    fi
    if grep -qxF -- "${BLOCK_BEGIN}" "${target}" 2> /dev/null; then
        manifest_note block "${file}" added "${BLOCK_BEGIN}" "${BLOCK_END}" || return 1
    else
        manifest_add block "${file}" pending "${BLOCK_BEGIN}" "${BLOCK_END}" || return 1
    fi
    [[ -e "${file}" || -L "${file}" ]] || manifest_add meta bashrc_created "${file}" || return 1
    shell_write "${target}" "${new}" "${BLOCK_BEGIN}" "${BLOCK_LINE}" "${BLOCK_END}" || return 1
    manifest_add block "${file}" added "${BLOCK_BEGIN}" "${BLOCK_END}" || return 1
    ok "shell  hook block written to ${file}"
}

# bash reads the first login file it finds; one that does not source ~/.bashrc would skip the hook in SSH logins.
login_guard() {
    local f lf="" target cur=""
    for f in .bash_profile .bash_login .profile; do
        if [[ -e "${HOME_DIR}/${f}" ]]; then
            lf="${HOME_DIR}/${f}"
            break
        fi
    done
    [[ -n "${lf}" ]] || lf="${HOME_DIR}/.profile"
    if [[ -e "${lf}" ]] && grep -Eq -- "${SOURCES_BASHRC_RE}" "${lf}" 2> /dev/null; then
        if grep -q -e "${GUARD_MARK}\$" -- "${lf}" 2> /dev/null; then
            manifest_note block "${lf}" added "${GUARD_MARK}"
            return
        fi
        return 0
    fi
    manifest_add block "${lf}" pending "${GUARD_MARK}" || return 1
    target="${lf}"
    [[ ! -L "${lf}" ]] || target="$(readlink -f -- "${lf}")"
    if [[ -e "${target}" ]]; then
        cur="$(cat -- "${target}"; printf .)" || return 1
        cur="${cur%.}"
    fi
    [[ -z "${cur}" || "${cur}" == *$'\n' ]] || cur+=$'\n'
    [[ -e "${lf}" || -L "${lf}" ]] || manifest_add meta login_file_created "${lf}" || return 1
    shell_write "${target}" "${cur}${GUARD_LINE}"$'\n' "${GUARD_LINE}" || return 1
    manifest_add block "${lf}" added "${GUARD_MARK}" || return 1
    ok "shell  ${lf} sources ~/.bashrc"
}

step_shell() {
    local rc=0
    shell_block || rc=1
    login_guard || rc=1
    return "${rc}"
}

step_baseline() {
    local dir
    dir="$(manifest_dir)"
    [[ ! -e "${dir}/baseline.dpkg" || ! -e "${dir}/baseline.pip" ]] || return 0
    if ! manifest_baseline; then
        err "baseline  package lists not written"
        return 1
    fi
    (( DRY_RUN )) || ok "baseline  package lists recorded"
}

step_tmux() { apt_ensure tmux 0 tmux; }

step_rosdep() {
    local cache="${HOME_DIR}/.ros/rosdep" state=""
    IFS=$'\t' read -r _ state _ < <(manifest_dpkg_state python3-rosdep 2> /dev/null)
    if [[ "${state}" != installed && "${state}" != provided ]] && net_wait; then
        apt_update
        if ! rosdep_candidate; then
            err "rosdep  python3-rosdep no install candidate from packages.ros.org"
            fix "sudo apt-get update, then run ./install.sh"
            return 1
        fi
    fi
    apt_ensure rosdep 0 python3-rosdep || return 1
    if ! compgen -G "${ROOT}/etc/ros/rosdep/sources.list.d/*.list" > /dev/null; then
        manifest_add setting rosdep_init pending || return 1
        if ! net_wait; then
            err "rosdep  sources list not created"
            return 1
        fi
        if ! logged srun rosdep init; then
            err "rosdep  rosdep init failed"
            fix "sudo rosdep init"
            return 1
        fi
        manifest_add setting rosdep_init created || return 1
    else
        manifest_note setting rosdep_init preexisting || return 1
    fi
    if [[ -e "${cache}" ]]; then
        manifest_note setting rosdep_update preexisting || return 1
    else
        manifest_add setting rosdep_update pending || return 1
    fi
    if (( DRY_RUN )); then
        run rosdep update --rosdistro humble
        return 0
    fi
    if net_wait && ( trap '' HUP; HOME="${HOME_DIR}" exec rosdep update --rosdistro humble ) >> "${LOG_FILE}" 2>&1 < /dev/null; then
        if [[ "$(manifest_origin setting rosdep_update 2> /dev/null)" == pending ]]; then
            manifest_add setting rosdep_update created || return 1
        fi
        return 0
    fi
    if [[ -e "${cache}/sources.cache" ]]; then
        warn "rosdep  index not updated; cached index used"
        return 0
    fi
    err "rosdep  index not updated and no cached index in ${cache}"
    fix "rosdep update, then ./install.sh"
    return 1
}

step_resolve() {
    local out k line inst="" sec="" item name xml
    local -a keys=() unresolved=() kept=()
    local -A got=()
    APT_NAMES=()
    PIP_PINS=()
    if ! out="$(HOME="${HOME_DIR}" env -u AMENT_PREFIX_PATH -u ROS_PACKAGE_PATH rosdep keys --from-paths "${WS}/src" --ignore-src --rosdistro humble 2> /dev/null)"; then
        err "resolve  rosdep keys failed"
        fix "rosdep update, then ./install.sh"
        add_apt "${TOOLING[@]}"
        return 1
    fi
    mapfile -t keys < <(awk 'NF { print $1 }' <<< "${out}" | LC_ALL=C sort -u)
    if ! mavlink_in_scope; then
        for k in "${keys[@]}"; do
            [[ " ${MAVLINK_KEYS[*]} " == *" ${k} "* ]] || kept+=("${k}")
        done
        keys=("${kept[@]}")
    fi
    if (( ${#keys[@]} )); then
        out="$(HOME="${HOME_DIR}" rosdep resolve "${keys[@]}" --rosdistro humble 2> /dev/null)"
    else
        out=""
    fi
    while IFS= read -r line; do
        case "${line}" in
            '#ROSDEP['*']')
                sec="${line#'#ROSDEP['}"
                sec="${sec%']'}"
                inst=""
                ;;
            '#'*) inst="${line#'#'}" ;;
            *)
                [[ -n "${sec}" && -n "${line//[[:space:]]/}" ]] || continue
                if [[ "${inst}" == apt ]]; then
                    read -r -a item <<< "${line}"
                    add_apt "${item[@]}"
                    got[${sec}]=1
                else
                    err "resolve  key ${sec} resolves to ${inst:-an unknown installer} ${line}, expected apt"
                    got[${sec}]=other
                fi
                ;;
        esac
    done <<< "${out}"
    for k in "${keys[@]}"; do
        case "${got[${k}]:-}" in
            1) continue ;;
            other) unresolved+=("${k}"); continue ;;
        esac
        if [[ -n "${FALLBACK[${k}]:-}" ]]; then
            read -r -a item <<< "${FALLBACK[${k}]}"
            for name in "${item[@]}"; do
                case "${name}" in
                    pip:*) PIP_PINS+=("${name#pip:}") ;;
                    apt:*) add_apt "${name#apt:}" ;;
                esac
            done
            continue
        fi
        xml="$(grep -lF -- ">${k}<" "${WS}"/src/*/package.xml 2> /dev/null | head -n 1)"
        err "resolve  key ${k} has no rosdep rule; listed in ${xml:-${WS}/src}"
        unresolved+=("${k}")
    done
    add_apt "${TOOLING[@]}"
    (( ${#unresolved[@]} == 0 )) || return 1
    ok "resolve  ${#keys[@]} keys, ${#APT_NAMES[@]} apt packages, ${#PIP_PINS[@]} pip pins"
}

step_apt() {
    (( ${#APT_NAMES[@]} )) || add_apt "${TOOLING[@]}"
    apt_ensure apt 1 "${APT_NAMES[@]}"
}

step_pip() {
    local pin name ver found origin rc=0 word=added
    local -a added=()
    (( ${#PIP_PINS[@]} )) || return 0
    (( ! DRY_RUN )) || word=planned
    for pin in "${PIP_PINS[@]}"; do
        name="${pin%%==*}"
        ver="${pin#*==}"
        found="$(manifest_pip_state "${name}" | cut -f2)"
        if [[ -z "${found}" ]]; then
            err "pip  ${name} version unreadable"
            rc=1
            continue
        fi
        origin="$(manifest_origin pip "${name}" 2> /dev/null)"
        if [[ "${found}" == absent ]]; then
            if ! net_wait; then
                err "pip  ${pin} not installed"
                rc=1
                continue
            fi
            manifest_add pip "${name}" pending "${ver}" || { rc=1; continue; }
            if ! logged srun_home "${PIP[@]}" install --no-deps "${pin}" \
                || { (( ! DRY_RUN )) && [[ "$(manifest_pip_state "${name}" | cut -f2)" != "${ver}" ]]; }; then
                err "pip  ${pin} not installed"
                fix "read ${LOG_FILE}, then run ./install.sh"
                rc=1
                continue
            fi
            manifest_add pip "${name}" added "${ver}" || rc=1
            added+=("${pin}")
        elif [[ "${found}" == "${ver}" ]]; then
            if [[ "${origin}" == pending ]]; then
                manifest_add pip "${name}" added "${ver}" || rc=1
            else
                manifest_note pip "${name}" preexisting "${found}" || rc=1
            fi
        else
            manifest_note pip "${name}" preexisting "${found}" || rc=1
            warn "pip  ${name} ${found} present, pinned ${ver}; kept as found"
            fix "sudo -H python3 -m pip install --no-deps ${pin}"
        fi
    done
    (( ${#added[@]} == 0 )) || ok "pip  $(join_by ', ' "${added[@]}") ${word}"
    return "${rc}"
}

python_packages() {
    local f
    for f in "${WS}"/src/*/package.xml; do
        grep -q '<build_type>ament_python</build_type>' "${f}" 2> /dev/null || continue
        sed -n 's:.*<name>[[:space:]]*\([A-Za-z0-9_]*\)[[:space:]]*</name>.*:\1:p' "${f}" | head -n 1
    done
}

# A copied package folder in install/ shadows the sources a symlink install links to.
copied_python_package() {
    local d
    for d in "${WS}/install/$1"/lib/python3*/site-packages/"$1"; do
        if [[ -d "${d}" && ! -L "${d}" ]]; then return 0; fi
    done
    return 1
}

# Prints the workspace path the build trees record when it is not this physical path.
recorded_tree_path() {
    local f p
    for f in "${WS}"/build/*/CMakeCache.txt; do
        [[ -r "${f}" ]] || continue
        p="$(sed -n 's/^CMAKE_CACHEFILE_DIR:INTERNAL=//p' "${f}" | head -n 1)"
        if [[ -n "${p}" && "${p}" != "${WS}/build/"* ]]; then
            printf '%s' "${p%/build/*}"
            return 0
        fi
    done
    for f in "${WS}"/install/*/lib/python3*/site-packages/*.egg-link; do
        [[ -r "${f}" ]] || continue
        p=""
        read -r p < "${f}"
        if [[ -n "${p}" && "${p}" != "${WS}/"* ]]; then
            printf '%s' "${p%/build/*}"
            return 0
        fi
    done
    p="$(find "${WS}/install" -type l -lname '/*' -printf '%l\n' 2> /dev/null \
        | awk -v ws="${WS}/" 'index($0, ws) != 1 && /\/(build|src)\// { print; exit }')"
    if [[ -n "${p}" ]]; then
        p="${p%%/build/*}"
        printf '%s' "${p%%/src/*}"
    fi
    return 0
}

# Imports skydroid_msgs.msg in a clean login-order shell, without the byte code a private umask would leave unreadable to other accounts.
# The inner shell expands its own arguments.
# shellcheck disable=SC2016
msgs_import() {
    env -i HOME="${HOME_DIR}" USER="$(id -un)" LANG=C.UTF-8 PATH="${CLEAN_PATH}" PYTHONDONTWRITEBYTECODE=1 \
        bash --noprofile --norc -c "$1"$'\n''. "$1"; exec python3 -c "import skydroid_msgs.msg"' bash "${ROS_SETUP}" > /dev/null 2>&1
}

msgs_hash() {
    [[ -d "${WS}/src/skydroid_msgs" ]] || return 1
    (cd -- "${WS}/src/skydroid_msgs" && find msg srv action -type f -print0 2> /dev/null | LC_ALL=C sort -z | xargs -0 -r sha256sum) \
        | sha256sum | cut -c1-16
}

# A message change reaches neither running processes nor compiled overlays until they restart or rebuild.
collect_msg_users() {
    local f inst pid unit
    local -a overlays=() procs=()
    while IFS= read -r f; do
        inst="${f%/.colcon_install_layout}"
        [[ "${inst}" != "${WS}/install" ]] || continue
        grep -qsF -e "${MSGS_BASE}" -e "${WS_MSGS}" "${inst}/setup.sh" || continue
        overlays+=("${inst%/install}")
    done < <(find "${HOME_DIR}" -maxdepth 5 -path '*/install/.colcon_install_layout' 2> /dev/null)
    while IFS= read -r f; do
        pid="${f#/proc/}"
        pid="${pid%/maps}"
        unit="$(sed -n 's#.*/\([^/]*\.service\)$#\1#p' "/proc/${pid}/cgroup" 2> /dev/null | head -n 1)"
        [[ " ${procs[*]} " == *" ${unit:-${pid}} "* ]] || procs+=("${unit:-${pid}}")
    done < <(grep -lsF -e "${MSGS_PREFIX}/lib/libskydroid_msgs__" -e "${WS_MSGS}/lib/libskydroid_msgs__" /proc/[0-9]*/maps)
    (( ${#overlays[@]} + ${#procs[@]} )) || return 0
    MSG_LINES+=("WARN|skydroid_msgs  definitions changed; ${#overlays[@]} overlays and ${#procs[@]} processes use the old ones")
    for f in "${overlays[@]}"; do MSG_LINES+=("FIX|rebuild ${f}"); done
    for f in "${procs[@]}"; do MSG_LINES+=("FIX|restart ${f}"); done
}

write_prefix_files() {
    local f content r rc=0
    if (( ! DRY_RUN )) && [[ ! -d "${MSGS_PREFIX}" ]]; then
        err "msgs  ${MSGS_PREFIX} missing after the build"
        return 1
    fi
    for f in local_setup.sh local_setup.bash; do
        content="$(render "${WS}/scripts/skydroid_msgs.${f}" msgs)" || { rc=1; continue; }
        put_item user "${MSGS_PREFIX}/${f}" 0644 file "${MSGS_PREFIX}/${f}" <<< "${content}"
        r=$?
        if (( r == 1 )); then
            err "msgs  ${MSGS_PREFIX}/${f} not written"
            rc=1
        fi
    done
    return "${rc}"
}

# Succeeds when a stored firmware image is a Git LFS pointer, as in a clone made without git-lfs.
firmware_pointers() {
    local f l
    while IFS= read -r -d '' f; do
        l=""
        IFS= read -r l 2> /dev/null < "${f}" || [[ -n "${l}" ]] || continue
        [[ "${l}" != "version https://git-lfs"* ]] || return 0
    done < <(find "${WS}/src/skydroid_cam_bridge/firmware" -type f -size -1025c -print0 2> /dev/null)
    return 1
}

step_build() {
    local t bad old pkg rc=0 n hash old_hash
    local -a trees=("${WS}/build" "${WS}/install" "${WS}/log") absent=() pkgs=()
    BUILD_OK=0
    bad="$(find "${trees[@]}" ! -user "$(id -u)" -print -quit 2> /dev/null)"
    if [[ -n "${bad}" ]]; then
        err "build  ${bad} owned by $(stat -c %U -- "${bad}" 2> /dev/null)"
        fix "sudo chown -R $(id -un): ${WS}/build ${WS}/install ${WS}/log"
        return 1
    fi
    for t in "${trees[@]}"; do
        if [[ -e "${t}" ]]; then
            manifest_note dir "${t}" preexisting || return 1
        else
            absent+=("${t}")
            manifest_add dir "${t}" pending || return 1
        fi
    done
    old="$(recorded_tree_path)"
    if [[ -n "${old}" ]]; then
        say "build  trees record ${old}, expected ${WS}; trees removed"
        if ! run rm -rf -- "${trees[@]}"; then
            err "build  ${WS}/build, install and log not removed"
            return 1
        fi
    fi
    mapfile -t pkgs < <(python_packages)
    for pkg in "${pkgs[@]}"; do
        if copied_python_package "${pkg}" && ! run rm -rf -- "${WS}/build/${pkg}" "${WS}/install/${pkg}"; then
            err "build  copied ${pkg} not removed from ${WS}/install"
            return 1
        fi
    done
    if ! { [[ -d "${WS}/install" ]] || run mkdir -p -- "${WS}/install"; } || ! run touch -- "${WS}/install/.skydroid_build_incomplete"; then
        err "build  ${WS}/install not writable"
        return 1
    fi
    if firmware_pointers; then
        warn "firmware  stored images are Git LFS pointers"
        fix "install git-lfs, then git -C ${WS} lfs pull"
    fi
    n=0
    for t in "${WS}"/src/*/package.xml; do [[ ! -e "${t}" ]] || n=$(( n + 1 )); done
    # The inner shell expands its own arguments.
    # shellcheck disable=SC2016
    local -a build=(env -i "HOME=${HOME_DIR}" "USER=$(id -un)" "LANG=${LANG:-C.UTF-8}" "PATH=${CLEAN_PATH}"
        bash --noprofile --norc -c '. "$1" && cd "$2" && exec "$3" build --symlink-install --base-paths src'
        bash "${ROS_SETUP}" "${WS}" "${COLCON}")
    logged run "${build[@]}"
    rc=$?
    for t in "${absent[@]}"; do
        if (( DRY_RUN )) || [[ -e "${t}" ]]; then manifest_add dir "${t}" created || rc=1; fi
    done
    if (( rc == 0 )); then
        BUILD_OK=1
        run rm -f -- "${WS}/install/.skydroid_build_incomplete" || rc=1
        ok "build  ${n} packages"
    else
        err "build  colcon build exit ${rc}"
        fix "read ${LOG_FILE}, then run ./install.sh"
    fi
    if (( BUILD_OK )) && hash="$(msgs_hash)"; then
        old_hash="$(manifest_meta msgs_hash 2> /dev/null)" || old_hash=""
        if [[ "${hash}" != "${old_hash}" ]]; then
            manifest_add meta msgs_hash "${hash}" || rc=1
            [[ -z "${old_hash}" ]] || collect_msg_users
        fi
    fi
    (( BUILD_OK )) || return 1
    return "${rc}"
}

# The shared prefix belongs to the user, so its build runs without root.
ensure_msgs_base() {
    if [[ -L "${MSGS_BASE}" || ( -e "${MSGS_BASE}" && ! -d "${MSGS_BASE}" ) ]]; then
        err "msgs  ${MSGS_BASE} is not a folder"
        fix "sudo rm ${MSGS_BASE}, then run ./install.sh"
        return 1
    fi
    if [[ -d "${MSGS_BASE}" ]]; then
        manifest_note dir "${MSGS_BASE}" preexisting
        return
    fi
    manifest_add dir "${MSGS_BASE}" pending || return 1
    if ! srun install -d -o "$(id -un)" -g "$(id -gn)" -m 0755 -- "${MSGS_BASE}"; then
        err "msgs  ${MSGS_BASE} not created"
        return 1
    fi
    manifest_add dir "${MSGS_BASE}" created
}

# Prints the first folder or file of the shared prefix, or folder above it, that another account cannot read.
msgs_private() {
    local p="${MSGS_BASE%/*}" mode
    while [[ -n "${p}" && "${p}" != "${ROOT}" ]]; do
        mode="$(stat -c %a -- "${p}" 2> /dev/null)" || mode=0
        (( 8#${mode} & 8#001 )) || { printf '%s' "${p}"; return 0; }
        p="${p%/*}"
    done
    # Byte code a later import writes is optional: an account that cannot read it imports from the source.
    find "${MSGS_BASE}" -name __pycache__ -prune -o \( \( -type d ! -perm -o=rx \) -o \( -type f ! -perm -o=r \) \) -print -quit 2> /dev/null
}

# Builds skydroid_msgs alone, without links into the workspace, so another account sources it with the home folder closed.
step_msgs() {
    local bad rc=0 entry
    # The inner shell expands its own arguments.
    # shellcheck disable=SC2016
    local -a build=(env -i "HOME=${HOME_DIR}" "USER=$(id -un)" "LANG=${LANG:-C.UTF-8}" "PATH=${CLEAN_PATH}"
        bash --noprofile --norc -c 'umask 022 && . "$1" && cd "$2" && exec "$3" --log-base "$4" build --base-paths src --packages-select skydroid_msgs --build-base "$5" --install-base "$6"'
        bash "${ROS_SETUP}" "${WS}" "${COLCON}" "${MSGS_LOG}" "${MSGS_BUILD}" "${MSGS_BASE}")
    if (( ! BUILD_OK )); then
        skip "msgs  build failed"
        return "${STEP_SKIPPED}"
    fi
    ensure_msgs_base || return 1
    bad="$(find "${MSGS_BASE}" ! -user "$(id -u)" -print -quit 2> /dev/null)"
    if [[ -n "${bad}" ]]; then
        err "msgs  ${bad} owned by $(stat -c %U -- "${bad}" 2> /dev/null)"
        fix "sudo chown -R $(id -un): ${MSGS_BASE}"
        return 1
    fi
    logged run "${build[@]}"
    rc=$?
    if (( rc != 0 )); then
        err "msgs  colcon build exit ${rc}"
        fix "read ${LOG_FILE}, then run ./install.sh"
        return 1
    fi
    write_prefix_files || return 1
    (( ! DRY_RUN )) || return 0
    bad="$(msgs_private)"
    if [[ -n "${bad}" ]]; then
        err "msgs  ${bad} not readable by other accounts"
        if [[ "${bad}" == "${MSGS_BASE}"/* || "${bad}" == "${MSGS_BASE}" ]]; then
            fix "chmod -R a+rX ${MSGS_BASE}"
        else
            fix "sudo chmod o+rx ${bad}"
        fi
        return 1
    fi
    if ! entry="$(render "${WS}/scripts/skydroid_msgs.profile.sh" msgs)" || ! msgs_import "${entry}"; then
        err "skydroid_msgs  import failed after the build"
        fix "./install.sh"
        return 1
    fi
    ok "msgs  ${MSGS_BASE} built"
}

# Runs one config verb of the built console in a clean environment: config_console <verb> <arg>...; output in CONSOLE_OUT.
config_console() {
    local rc
    # The inner shell expands its own arguments.
    # shellcheck disable=SC2016
    local -a cmd=(env -i "HOME=${HOME_DIR}" "USER=$(id -un)" "LANG=${LANG:-C.UTF-8}" "PATH=${CLEAN_PATH}"
        bash --noprofile --norc -c '. "$1" && . "$2" && exec "${@:3}"'
        bash "${ROS_SETUP}" "${WS}/install/local_setup.bash" "${BRIDGE_CONSOLE}" "$@")
    CONSOLE_OUT="$("${cmd[@]}" 2>&1 < /dev/null)"
    rc=$?
    (( DRY_RUN )) || [[ -z "${LOG_FILE}" || -z "${CONSOLE_OUT}" ]] || printf '%s\n' "${CONSOLE_OUT}" >> "${LOG_FILE}"
    return "${rc}"
}

# Splits an existing cameras.yaml into node.yaml and camera files, or creates the config folder with node.yaml; never a camera file.
step_config() {
    local origin rc n
    if [[ -e "${LEGACY_FLEET}" ]]; then
        origin="$(manifest_origin file "${LEGACY_FLEET}" 2> /dev/null)" || origin=""
        [[ -n "${origin}" && "${origin}" != preexisting ]] || CONFIG_PREEXISTING=1
        manifest_note file "${LEGACY_FLEET}" preexisting || return 1
    fi
    origin="$(manifest_meta config_folder_origin 2> /dev/null)" || origin=""
    if [[ -e "${NODE_FILE}" && ( -z "${origin}" || "${origin}" == preexisting ) ]]; then CONFIG_PREEXISTING=1; fi
    manifest_add meta config_folder "${CONFIG_DIR}" || return 1
    if [[ -z "${origin}" ]]; then
        if [[ -d "${CONFIG_DIR}" ]]; then origin=preexisting; else origin=pending; fi
        manifest_add meta config_folder_origin "${origin}" || return 1
    fi
    if [[ -e "${LEGACY_FLEET}" && "$(unit_state skydroid_bridge.service)" == active ]]; then
        CONFIG_LINE="config  ${LEGACY_FLEET} splits at the next skydroid_bridge.service start"
        ok "${CONFIG_LINE}"
        return 0
    fi
    if [[ ! -x "${BRIDGE_CONSOLE}" ]] && (( ! DRY_RUN )); then
        skip "config  ${BRIDGE_CONSOLE} not built"
        return "${STEP_SKIPPED}"
    fi
    if [[ ! -e "${LEGACY_FLEET}" ]]; then
        if (( DRY_RUN )); then
            run "${BRIDGE_CONSOLE}" init-config --dir "${CONFIG_DIR}"
            return 0
        fi
        config_console init-config --dir "${CONFIG_DIR}"
        rc=$?
        if (( rc != 0 && rc != 3 )) || [[ ! -f "${NODE_FILE}" ]]; then
            err "config  ${NODE_FILE} not written: $(tail -n 1 <<< "${CONSOLE_OUT}")"
            return 1
        fi
        [[ "${origin}" != pending ]] || manifest_add meta config_folder_origin created || return 1
        (( rc != 0 )) || ok "config  ${CONFIG_DIR} created"
        return 0
    fi
    if (( DRY_RUN )); then
        if [[ ! -x "${BRIDGE_CONSOLE}" ]]; then
            run "${BRIDGE_CONSOLE}" split-fleet "${LEGACY_FLEET}" --dir "${CONFIG_DIR}"
            return 0
        fi
        config_console split-fleet "${LEGACY_FLEET}" --dir "${CONFIG_DIR}" --dry-run
        rc=$?
        if (( rc == 0 )); then printf '  + %s\n' "$(head -n 1 <<< "${CONSOLE_OUT}")"; else printf '  %s\n' "$(head -n 1 <<< "${CONSOLE_OUT}")"; fi
        return 0
    fi
    config_console split-fleet "${LEGACY_FLEET}" --dir "${CONFIG_DIR}"
    rc=$?
    CONFIG_LINE="$(head -n 1 <<< "${CONSOLE_OUT}")"
    case "${rc}" in
        0)
            [[ "${origin}" != pending ]] || manifest_add meta config_folder_origin created || return 1
            n=1
            [[ "${CONFIG_LINE}" =~ split\ into\ ([0-9]+)\  ]] && n="${BASH_REMATCH[1]}"
            manifest_add meta fleet_split "${n} $(date -u +%Y-%m-%dT%H:%M:%SZ)" || return 1
            ok "${CONFIG_LINE}"
            ;;
        2) warn "${CONFIG_LINE}" ;;
        3) CONFIG_LINE="" ;;
        *)
            [[ -n "${CONFIG_LINE}" ]] || CONFIG_LINE="config  ${LEGACY_FLEET} not split, exit ${rc}"
            err "${CONFIG_LINE}"
            return 1
            ;;
    esac
}

# Creates the default media folder; the core service creates any other folder node.yaml names.
step_media() {
    local value path origin
    value="$(config_media)"
    path="${HOME_DIR}/skydroid_media"
    # shellcheck disable=SC2088
    case "${value%/}" in
        ""|"~/skydroid_media"|"${path}") ;;
        *) return 0 ;;
    esac
    origin="$(manifest_meta media_folder_origin 2> /dev/null)" || origin=""
    manifest_add meta media_folder "${path}" || return 1
    if [[ -d "${path}" ]]; then
        case "${origin}" in
            "") manifest_add meta media_folder_origin preexisting || return 1 ;;
            pending) manifest_add meta media_folder_origin created || return 1 ;;
        esac
        ok "media  ~/skydroid_media present"
        return 0
    fi
    if [[ -e "${path}" || -L "${path}" ]]; then
        err "media  ${path} is not a folder"
        fix "move ${path} away, then run ./install.sh"
        return 1
    fi
    manifest_add meta media_folder_origin pending || return 1
    if ! run install -d -m 0755 -- "${path}"; then
        err "media  ${path} not created"
        return 1
    fi
    manifest_add meta media_folder_origin created || return 1
    ok "media  ~/skydroid_media created"
}

# Names and addresses the certificate of the https port is valid for: this host's name, its .local name, localhost and its addresses.
cert_names() {
    local host a san="DNS:localhost,IP:127.0.0.1"
    host="$(hostname 2> /dev/null)"
    [[ -z "${host}" ]] || san="DNS:${host},DNS:${host}.local,${san}"
    for a in $(hostname -I 2> /dev/null); do
        [[ "${a}" == 127.* || "${a}" == *%* ]] || san+=",IP:${a}"
    done
    printf '%s' "${san}"
}

# Makes the self-signed certificate of the https port once; a later run keeps it, so a browser's acceptance of it remains valid.
step_certificate() {
    local host out
    local -a cmd
    if [[ -f "${TLS_CERT}" && -f "${TLS_KEY}" ]]; then
        manifest_add meta web_certificate "${TLS_CERT}" || return 1
        ok "certificate  ${TLS_CERT} present"
        return 0
    fi
    if ! command -v openssl > /dev/null 2>&1; then
        err "certificate  openssl missing"
        fix "sudo apt-get install openssl, then run ./install.sh"
        return 1
    fi
    host="$(hostname 2> /dev/null)"
    cmd=(openssl req -x509 -newkey rsa:2048 -nodes -days "${TLS_DAYS}" -subj "/CN=${host:-skydroid}"
        -addext "subjectAltName=$(cert_names)" -keyout "${TLS_KEY}" -out "${TLS_CERT}")
    manifest_add meta web_certificate "${TLS_CERT}" || return 1
    if (( DRY_RUN )); then
        run "${cmd[@]}"
        run chmod 0644 "${TLS_CERT}"
        return 0
    fi
    if [[ ! -d "${CONFIG_DIR}" ]]; then
        skip "certificate  ${CONFIG_DIR} absent"
        return "${STEP_SKIPPED}"
    fi
    if ! out="$(umask 077 && "${cmd[@]}" 2>&1)"; then
        err "certificate  ${TLS_CERT} not written: $(tail -n 1 <<< "${out}")"
        rm -f -- "${TLS_KEY}" "${TLS_CERT}"
        return 1
    fi
    CERT_CREATED=1
    if ! chmod 0644 "${TLS_CERT}"; then
        err "certificate  ${TLS_CERT} mode not set"
        return 1
    fi
    ok "certificate  ${TLS_CERT} created"
}

step_units() {
    local u tpl content r rc=0 reload=0
    local -a written=()
    if (( ! BUILD_OK )); then
        skip "units  build failed"
        return "${STEP_SKIPPED}"
    fi
    for u in "${UNITS[@]}"; do
        [[ "${u}" != "${MAVLINK_UNIT}" ]] || mavlink_in_scope || continue
        tpl="${WS}/systemd/${u}.in"
        if [[ ! -r "${tpl}" ]]; then
            err "units  ${tpl} missing"
            rc=1
            continue
        fi
        content="$(render "${tpl}" units)" || { rc=1; continue; }
        put_item root "${SYSTEM_UNIT_DIR}/${u}" 0644 unit "${u}" system <<< "${content}"
        r=$?
        case "${r}" in
            0) written+=("${u}"); UNITS_CHANGED+="${u} "; reload=1; UNIT_READY[${u}]=1 ;;
            10) UNIT_READY[${u}]=1 ;;
            *) err "units  ${SYSTEM_UNIT_DIR}/${u} not written"; rc=1 ;;
        esac
    done
    if (( reload )) && ! srun "${SYSTEMCTL[@]}" daemon-reload; then
        err "units  systemctl daemon-reload failed"
        rc=1
    fi
    (( ${#written[@]} == 0 )) || ok "units  $(join_by ', ' "${written[@]}") written"
    return "${rc}"
}

entry_put() {
    local path="$1" r="$2"
    case "${r}" in
        0) ENTRIES_WRITTEN+=("${path}"); return 0 ;;
        10) return 0 ;;
    esac
    err "entries  ${path} not written"
    return 1
}

step_entries() {
    local rc=0 content
    ENTRIES_WRITTEN=()
    if [[ ! -r "${WS}/scripts/skydroidctl" ]]; then
        err "entries  ${WS}/scripts/skydroidctl missing"
        rc=1
    elif content="$(render "${WS}/scripts/skydroidctl" entries)"; then
        put_item root "${CTL}" 0755 file "${CTL}" <<< "${content}"
        entry_put "${CTL}" $? || rc=1
    else
        rc=1
    fi
    if ensure_root_dir "${HELPER_DIR}"; then
        SHOW_CONTENT=0 put_item root "${HELPER}" 0755 none "" < "${WS}/scripts/skydroid_network.sh"
        entry_put "${HELPER}" $? || rc=1
    else
        rc=1
    fi
    if [[ -d "${ROUTE_HOOK_DIR}" ]]; then
        if [[ -r "${WS}/scripts/skydroid_camera_route" ]]; then
            SHOW_CONTENT=0 put_item root "${ROUTE_HOOK}" 0755 file "${ROUTE_HOOK}" < "${WS}/scripts/skydroid_camera_route"
            entry_put "${ROUTE_HOOK}" $? || rc=1
        else
            skip "entries  ${WS}/scripts/skydroid_camera_route missing; route hook not installed"
        fi
    fi
    if (( ! BUILD_OK )); then
        skip "entries  build failed; ${ENTRY} not written"
    elif content="$(render "${WS}/scripts/skydroid_msgs.profile.sh" entries)"; then
        put_item root "${ENTRY}" 0644 file "${ENTRY}" <<< "${content}"
        entry_put "${ENTRY}" $? || rc=1
    else
        rc=1
    fi
    (( ${#ENTRIES_WRITTEN[@]} == 0 )) || ok "entries  $(join_by ', ' "${ENTRIES_WRITTEN[@]}") written"
    return "${rc}"
}

# The helper records what it creates or adopts; the profiles it lists are recorded here too, so an earlier run's profiles are never missed.
record_profiles() {
    local kind name uuid origin rest
    while IFS=$'\t' read -r kind name uuid origin rest; do
        [[ "${kind}" == profile && -n "${uuid}" ]] || continue
        case "${origin}" in
            created|adopted) manifest_add nm "${name}" "${origin}" "${uuid}" || return 1 ;;
        esac
    done < <("${HELPER}" list --terse 2> /dev/null)
}

step_network() {
    local rc
    if (( DRY_RUN )); then
        /bin/bash "${WS}/scripts/skydroid_network.sh" --dry-run create
        return
    fi
    if [[ ! -x "${HELPER}" ]]; then
        skip "network  ${HELPER} not installed"
        return "${STEP_SKIPPED}"
    fi
    srun "${HELPER}" create
    rc=$?
    record_profiles || rc=1
    return "${rc}"
}

# Prints the rendered drop-in without the MAVLink unit's commands and the router restart; rc 1 when a MAVLink command remains.
sudoers_without_mavlink() {
    local line item out=""
    local -a items kept
    while IFS= read -r line; do
        case "${line}" in
            "Cmnd_Alias SKYDROID_ROUTER = "*) continue ;;
            "Cmnd_Alias SKYDROID_ADAPTERS = "*)
                IFS=',' read -r -a items <<< "${line#*= }"
                kept=()
                for item in "${items[@]}"; do
                    [[ "${item}" == *" ${MAVLINK_UNIT}" ]] || kept+=("${item# }")
                done
                line="Cmnd_Alias SKYDROID_ADAPTERS = $(join_by ', ' "${kept[@]}")"
                ;;
            *" NOPASSWD: "*) line="${line//, SKYDROID_ROUTER/}" ;;
        esac
        out+="${line}"$'\n'
    done <<< "$1"
    out="${out%$'\n'}"
    [[ "${out}" != *"${MAVLINK_UNIT}"* && "${out}" != *mavlink-router* && "${out}" != *SKYDROID_ROUTER* ]] || return 1
    printf '%s' "${out}"
}

step_permission() {
    local tpl="${WS}/systemd/skydroid_bridge.sudoers.in" content sha rc=0 l
    if [[ ! -r "${tpl}" ]]; then
        err "permission  ${tpl} missing"
        return 1
    fi
    content="$(render "${tpl}" permission)" || return 1
    if ! mavlink_in_scope && ! mavlink_unit_present && ! content="$(sudoers_without_mavlink "${content}")"; then
        err "permission  ${tpl} grants a MAVLink command outside SKYDROID_ADAPTERS and SKYDROID_ROUTER"
        return 1
    fi
    sha="$(printf '%s\n' "${content}" | sha256sum | cut -c1-16)"
    # The drop-in is readable by root only, so a hash in the manifest tells a re-run it is current.
    if [[ -e "${SUDOERS}" && "$(manifest_meta sudoers_sha 2> /dev/null)" == "${sha}" ]]; then
        manifest_note file "${SUDOERS}" preexisting
        return
    fi
    if [[ -e "${SUDOERS}" ]]; then
        manifest_note file "${SUDOERS}" preexisting || return 1
    else
        manifest_add file "${SUDOERS}" pending || return 1
    fi
    if (( DRY_RUN )); then
        printf '  + sudo write %s 0440, checked with visudo\n' "${SUDOERS}"
        while IFS= read -r l; do printf '      %s\n' "${l}"; done <<< "${content}"
    else
        srun sh -c "${SUDOERS_SH}" sh "${SUDOERS}" <<< "${content}"
        rc=$?
    fi
    case "${rc}" in
        0)
            manifest_add file "${SUDOERS}" created || return 1
            manifest_add meta sudoers_sha "${sha}" || return 1
            (( DRY_RUN )) || ok "permission  ${SUDOERS} written"
            ;;
        3) err "permission  visudo rejects the rendered ${tpl}; ${SUDOERS} kept"; return 1 ;;
        4) err "permission  sudo configuration rejected with the new ${SUDOERS}; previous file restored"; return 1 ;;
        *) err "permission  ${SUDOERS} not written"; return 1 ;;
    esac
}

# An active unit is stale when its unit file changed in this run or a file under src/ or install/ is newer than its start.
unit_stale() {
    local unit="$1" ts epoch
    [[ "${UNITS_CHANGED}" != *" ${unit} "* ]] || return 0
    ts="$("${SYSTEMCTL[@]}" show -p ActiveEnterTimestamp --value "${unit}" 2> /dev/null)"
    [[ -n "${ts}" && "${ts}" != n/a ]] || return 1
    epoch="$(date -d "${ts}" +%s 2> /dev/null)" || return 1
    # Files every build or every import rewrites are no change: the build marker, colcon's setup scripts and metadata, byte code.
    [[ -n "$(find "${WS}/src" "${WS}/install" \
        \( -name __pycache__ -o -path "${WS}/install/*/share/colcon-core" \) -prune -o \
        -type f ! -name .skydroid_build_incomplete ! -name '*.pyc' ! -name 'local_setup.*' ! -name 'setup.*sh' \
        ! -name 'setup.ps1' ! -name '_local_setup_util*' ! -name '*.dsv' ! -name 'package.sh' ! -name 'package.bash' \
        ! -name 'package.zsh' ! -name 'package.ps1' ! -name 'package.dsv' ! -name 'COLCON_IGNORE' \
        -newermt "@${epoch}" -print -quit 2> /dev/null)" ]]
}

unit_enable() {
    unit_enabled "$1" && return 0
    srun "${SYSTEMCTL[@]}" --quiet enable "$1" && return 0
    err "services  $1 not enabled"
    return 1
}

unit_start() {
    local unit="$1" st="${2:-}"
    if [[ "${st}" == failed ]]; then srun "${SYSTEMCTL[@]}" reset-failed "${unit}"; fi
    srun "${SYSTEMCTL[@]}" --no-block start "${unit}" && return 0
    err "services  ${unit} not started"
    return 1
}

# Prints the first listener on a TCP port as "<name> (pid <pid>)", or nothing for a process of another user; rc 1 when the port is free.
port_holder() {
    local line
    line="$("${SS_CMD[@]}" -Hltnp "sport = :$1" 2> /dev/null | head -n 1)"
    [[ -n "${line}" ]] || return 1
    if [[ "${line}" =~ users:\(\(\"([^\"]+)\",pid=([0-9]+) ]]; then
        printf '%s (pid %s)' "${BASH_REMATCH[1]}" "${BASH_REMATCH[2]}"
    fi
    return 0
}

user_webui_on() {
    "${SYSTEMCTL[@]}" --user --quiet is-active skydroid_webui.socket 2> /dev/null \
        || "${SYSTEMCTL[@]}" --user --quiet is-enabled skydroid_webui.socket 2> /dev/null
}

web_port_fix() {
    if user_webui_on; then
        fix "systemctl --user disable --now skydroid_webui.socket skydroid_webui.service"
    elif [[ -n "$1" ]]; then
        fix "stop ${1}"
    else
        fix "sudo ss -ltnp 'sport = :${2}'"
    fi
}

# The web ports are free, or held by the system web UI socket; web_port_free <step>.
web_port_free() {
    local listen port holder
    [[ "$(unit_state skydroid_webui.socket)" != active ]] || return 0
    for listen in "$(socket_listen)" "$(socket_tls_listen)"; do
        port="${listen##*:}"
        holder="$(port_holder "${port}")" || continue
        err "${1}  web port ${port} held by ${holder:-a process of another user}"
        web_port_fix "${holder}" "${port}"
        return 1
    done
    return 0
}

# Prints address $1 of the web UI socket unit in the unit's order, without the socket type, or $2 when the unit lists none there.
socket_listen_at() {
    local v
    v="$("${SYSTEMCTL[@]}" show -p Listen --value skydroid_webui.socket 2> /dev/null | sed -n "$1{s/ .*//;p}")"
    printf '%s' "${v:-$2}"
}

socket_listen() { socket_listen_at 1 "${WEB_LISTEN}"; }
socket_tls_listen() { socket_listen_at 2 "${WEB_TLS_LISTEN}"; }

step_services() {
    local armed st a unit rc=0 core_moved=0 held=0
    if (( ! BUILD_OK )) || [[ -z "${UNIT_READY[skydroid_bridge.service]:-}" ]]; then
        skip "services  skydroid_bridge.service not installed"
        return "${STEP_SKIPPED}"
    fi
    SERVICES_RAN=1
    armed="$(armed_state)"
    unit_enable skydroid_bridge.service || rc=1
    if [[ -n "${UNIT_READY[skydroid_webui.socket]:-}" ]]; then unit_enable skydroid_webui.socket || rc=1; fi
    # The first install applies the ROS and MAVLink state of camera settings present before it; later runs never change an adapter's enablement.
    if ! manifest_installed && (( CONFIG_PREEXISTING )); then
        for a in "${ADAPTERS[@]}"; do
            unit="skydroid_${a}.service"
            if [[ -n "${UNIT_READY[${unit}]:-}" ]] && config_query "${a}"; then
                [[ "${a}" != mavlink ]] || router_installed || continue
                unit_enable "${unit}" || rc=1
                PLANNED_ON[${a}]=1
            fi
        done
    fi
    st="$(unit_state skydroid_bridge.service)"
    if [[ "${st}" == active ]]; then
        if unit_stale skydroid_bridge.service; then
            if [[ "${armed}" == armed ]]; then
                held=1
            elif srun "${SYSTEMCTL[@]}" --no-block restart skydroid_bridge.service; then
                core_moved=1
                CORE_WORD=restarted
            else
                err "services  skydroid_bridge.service not restarted"
                rc=1
            fi
        fi
    elif unit_start skydroid_bridge.service "${st}"; then
        core_moved=1
        CORE_WORD=started
    else
        rc=1
    fi
    # A core start or restart also starts the enabled adapters.
    for a in "${ADAPTERS[@]}"; do
        unit="skydroid_${a}.service"
        if [[ -z "${UNIT_READY[${unit}]:-}" ]] || ! unit_on "${a}" || (( core_moved )); then
            continue
        fi
        st="$(unit_state "${unit}")"
        # A start is a switch on, which an armed vehicle allows; a restart waits until it is disarmed.
        if [[ "${st}" != active ]]; then
            unit_start "${unit}" "${st}" || rc=1
        elif ! unit_stale "${unit}"; then
            continue
        elif [[ "${armed}" == armed ]]; then
            held=1
        elif ! srun "${SYSTEMCTL[@]}" --no-block restart "${unit}"; then
            err "services  ${unit} not restarted"
            rc=1
        fi
    done
    # A web UI started before the certificate existed drains the https port until its next start.
    if [[ -n "${UNIT_READY[skydroid_webui.service]:-}" && "$(unit_state skydroid_webui.service)" == active ]] \
        && { (( CERT_CREATED )) || unit_stale skydroid_webui.service; }; then
        srun "${SYSTEMCTL[@]}" stop skydroid_webui.service || rc=1
    fi
    if [[ -n "${UNIT_READY[skydroid_webui.socket]:-}" ]]; then
        st="$(unit_state skydroid_webui.socket)"
        if [[ "${st}" != active ]]; then
            unit_start skydroid_webui.socket "${st}" || rc=1
        elif [[ "${UNITS_CHANGED}" == *" skydroid_webui.socket "* ]]; then
            if [[ "$(unit_state skydroid_webui.service)" == active ]]; then srun "${SYSTEMCTL[@]}" stop skydroid_webui.service || rc=1; fi
            srun "${SYSTEMCTL[@]}" restart skydroid_webui.socket || { err "services  skydroid_webui.socket not restarted"; rc=1; }
        fi
    fi
    if (( held )); then
        warn "services  vehicle armed; restarts skipped"
        fix "disarm, then run ./install.sh"
    fi
    (( rc != 0 )) || ok "services  skydroid_bridge.service ${CORE_WORD}, skydroid_webui.socket listening on $(socket_listen)"
    return "${rc}"
}

step_legacy() {
    local rc=0
    if [[ -e "${LEGACY_PROGRESS}" ]]; then
        if run rm -f -- "${LEGACY_PROGRESS}"; then
            ok "legacy  ${LEGACY_PROGRESS} removed"
        else
            err "legacy  ${LEGACY_PROGRESS} not removed"
            rc=1
        fi
    fi
    if [[ -e "${LEGACY_ENV}" ]]; then
        manifest_note file "${LEGACY_ENV}" legacy || rc=1
        warn "legacy  ${LEGACY_ENV} unused"
    fi
    return "${rc}"
}

control_status() {
    python3 -I - "${CONTROL_SOCKET}" > /dev/null 2>&1 << 'PY'
import json
import socket
import sys

conn = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
conn.settimeout(5)
conn.connect(sys.argv[1])
conn.sendall(b'{"id": 1, "op": "status", "args": {}}\n')
buf = b''
while not buf.endswith(b'\n'):
    chunk = conn.recv(65536)
    if not chunk:
        break
    buf += chunk
sys.exit(0 if json.loads(buf.decode('utf-8')).get('ok') else 1)
PY
}

# A queued job or a start or stop in progress gets up to 120 s; a restart job leaves the old instance reading active until it runs.
wait_settled() {
    local deadline=$(( SECONDS + 120 )) u busy
    while :; do
        busy=0
        for u in "$@"; do
            case "$(unit_state "${u}")" in activating|deactivating|reloading) busy=1 ;; esac
        done
        [[ -z "$("${SYSTEMCTL[@]}" list-jobs --no-legend "$@" 2> /dev/null)" ]] || busy=1
        (( busy && SECONDS < deadline )) || return 0
        sleep 2
    done
}

# Fails with the verify lines unless a web port answers 200: web_answers <subject> <url> [certificate].
web_answers() {
    local subject="$1" url="$2" code
    code="$(python3 -I - "${url}" "${3:-}" 2> /dev/null << 'PY'
import ssl
import sys
import urllib.error
import urllib.request


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


url, cafile = sys.argv[1], sys.argv[2]
handlers = [urllib.request.ProxyHandler({}), NoRedirect()]
if cafile:
    handlers.append(urllib.request.HTTPSHandler(context=ssl.create_default_context(cafile=cafile)))
try:
    with urllib.request.build_opener(*handlers).open(url, timeout=20) as resp:
        print(resp.status)
except urllib.error.HTTPError as e:
    print(e.code)
except Exception:
    pass
PY
)"
    [[ "${code}" != 200 ]] || return 0
    err "verify  ${subject} answered ${code:-nothing}, expected 200"
    fix "skydroidctl status"
    return 1
}

step_verify() {
    local rc=0 st unit a listen port holder
    local -a adapters=()
    local -A before=()
    (( ! DRY_RUN )) || return "${STEP_SKIPPED}"
    if (( ! SERVICES_RAN )); then
        skip "verify  services not started"
        return "${STEP_SKIPPED}"
    fi
    for a in "${ADAPTERS[@]}"; do
        unit="skydroid_${a}.service"
        if [[ -n "${UNIT_READY[${unit}]:-}" ]] && unit_enabled "${unit}"; then adapters+=("${unit}"); fi
    done
    wait_settled skydroid_bridge.service "${adapters[@]}" ${UNIT_READY[skydroid_webui.socket]:+skydroid_webui.socket}
    st="$(unit_state skydroid_bridge.service)"
    if [[ "${st}" != active ]]; then
        err "verify  skydroid_bridge.service ${st:-unknown}"
        fix "skydroidctl status"
        rc=1
    elif ! control_status; then
        err "verify  control socket ${CONTROL_SOCKET} not answering status"
        fix "skydroidctl status"
        rc=1
    fi
    if (( ${#adapters[@]} )); then
        for unit in "${adapters[@]}"; do before[${unit}]="$(n_restarts "${unit}")"; done
        sleep 10
        for unit in "${adapters[@]}"; do
            st="$(unit_state "${unit}")"
            if [[ "${st}" != active ]]; then
                err "verify  ${unit} ${st:-unknown}, expected active"
            elif [[ "$(n_restarts "${unit}")" != "${before[${unit}]}" ]]; then
                err "verify  ${unit} restarted within 10 s"
            else
                continue
            fi
            fix "skydroidctl status"
            rc=1
        done
    fi
    if [[ -n "${UNIT_READY[skydroid_webui.socket]:-}" ]]; then
        listen="$(socket_listen)"
        port="${listen##*:}"
        st="$(unit_state skydroid_webui.socket)"
        if [[ "${st}" != active ]]; then
            if holder="$(port_holder "${port}")"; then
                err "verify  skydroid_webui.socket ${st:-unknown}; port ${port} held by ${holder:-a process of another user}"
                web_port_fix "${holder}" "${port}"
            else
                err "verify  skydroid_webui.socket ${st:-unknown}"
                fix "skydroidctl status"
            fi
            rc=1
        else
            web_answers "web port ${port}" "http://127.0.0.1:${port}/" || rc=1
            if [[ -f "${TLS_CERT}" ]]; then
                listen="$(socket_tls_listen)"
                port="${listen##*:}"
                web_answers "https port ${port}" "https://127.0.0.1:${port}/" "${TLS_CERT}" || rc=1
            fi
        fi
    fi
    if [[ -r "${ENTRY}" ]] && ! msgs_import "$(cat -- "${ENTRY}")"; then
        err "skydroid_msgs  import failed in a clean login shell"
        fix "./install.sh"
        rc=1
    fi
    if ! gst-inspect-1.0 nvv4l2decoder > /dev/null 2>&1; then
        warn "verify  GStreamer nvv4l2decoder missing; video decodes in software"
        fix "install the JetPack multimedia packages"
    fi
    (( rc != 0 )) || ok "verify  core, adapters, web port and skydroid_msgs answer"
    return "${rc}"
}

reboot_check() {
    local now
    REBOOT_PENDING=0
    REBOOT_LIST=""
    (( ! DRY_RUN )) || return 0
    now="$(cat -- "${REBOOT_PKGS}" 2> /dev/null)"
    [[ -n "${now}" && "${now}" != "${REBOOT_BEFORE}" ]] || return 0
    REBOOT_LIST="$(comm -13 <(sort -u <<< "${REBOOT_BEFORE}") <(sort -u <<< "${now}") | awk 'NF' | paste -sd, - | sed 's/,/, /g')"
    [[ -z "${REBOOT_LIST}" ]] || REBOOT_PENDING=1
}

# Prints the IPv4 address of the default route's interface, else the first IPv4 address outside 127/8 and 169.254/16.
host_address() {
    local dev a=""
    dev="$("${IP_CMD[@]}" route show default 2> /dev/null | awk '{
        d = ""; m = 0
        for (i = 1; i < NF; i++) { if ($i == "dev") d = $(i + 1); if ($i == "metric") m = $(i + 1) + 0 }
        if (d != "" && (best == "" || m < low)) { best = d; low = m }
    } END { print best }')"
    if [[ -n "${dev}" ]]; then
        a="$("${IP_CMD[@]}" -4 -o addr show dev "${dev}" 2> /dev/null \
            | awk '{ sub(/\/.*/, "", $4); if ($4 !~ /^169\.254\./) { print $4; exit } }')"
    fi
    if [[ -z "${a}" ]]; then
        for a in $(hostname -I 2> /dev/null); do
            [[ "${a}" =~ ^[0-9.]+$ && "${a}" != 127.* && "${a}" != 169.254.* ]] && break
            a=""
        done
    fi
    printf '%s' "${a}"
}

web_line() {
    local listen host port
    listen="$(socket_listen)"
    port="${listen##*:}"
    host="${listen%:*}"
    if [[ -z "${host}" || "${host}" == 0.0.0.0 ]]; then
        host="$(host_address)"
    fi
    say "web  http://${host:-127.0.0.1}:${port}/"
    if [[ -f "${TLS_CERT}" ]]; then
        listen="$(socket_tls_listen)"
        say "web  https://${host:-127.0.0.1}:${listen##*:}/"
    fi
}

print_summary() {
    local n="$1" s a l
    local -a failed=()
    say ""
    if (( n )); then say "install  ${n} of ${#STEP_ORDER[@]} steps failed"; else say "install  complete"; fi
    for s in "${STEP_ORDER[@]}"; do
        printf '  %-8s %s\n' "${STEP_STATE[${s}]}" "${s}"
        [[ "${STEP_STATE[${s}]}" != failed ]] || failed+=("${s}")
    done
    (( n == 0 )) || OUTCOME=("install  ${n} of ${#STEP_ORDER[@]} steps failed: $(join_by ', ' "${failed[@]}")")
    for a in "${ADAPTERS[@]}"; do
        if [[ "${a}" == mavlink ]] && ! mavlink_in_scope; then
            if ! mavlink_unit_present; then
                say "mavlink  not installed, no MAVLink router. Install mavlink-router, then run ./install.sh again."
            elif unit_on mavlink; then
                say "mavlink  on"
            else
                say "mavlink  off, MAVLink router not installed"
            fi
            continue
        fi
        [[ -n "${UNIT_READY[skydroid_${a}.service]:-}" ]] || continue
        if unit_on "${a}"; then
            say "${a}  on"
        elif [[ "${a}" == mavlink ]] && ! router_installed; then
            say "mavlink  off, MAVLink router not installed"
        else
            say "${a}  off. Switch it on in the web UI or run skydroidctl ${a} on."
        fi
    done
    [[ -z "${CONFIG_LINE}" ]] || say "${CONFIG_LINE}"
    for l in "${MSG_LINES[@]}"; do
        case "${l}" in
            WARN\|*) warn "${l#WARN|}" ;;
            FIX\|*) fix "${l#FIX|}" ;;
        esac
    done
    if (( SERVICES_RAN && ! DRY_RUN )); then web_line; fi
    if (( ! DRY_RUN )) && [[ "${STEP_STATE[msgs]:-}" == run ]]; then say "skydroid_msgs  another account: source ${MSGS_BASE}/setup.bash"; fi
    if (( REBOOT_PENDING )); then
        l="reboot  required by ${REBOOT_LIST}. Run sudo reboot; the setup resumes after it."
        (( ! OPT_NO_RESUME )) || l="reboot  required by ${REBOOT_LIST}. Run sudo reboot, then the install again."
        say "${l}"
        OUTCOME+=("${l}")
    fi
    if (( DRY_RUN )); then
        say "install  dry run, nothing changed"
    else
        say "log  ${LOG_FILE}"
    fi
}

# Every exit path disarms the record and the boot unit, except a pending reboot, which re-arms them for the next boot.
finish() {
    local code="$1"
    if (( ! DRY_RUN )); then
        if (( REBOOT_PENDING )); then
            if (( ! OPT_NO_RESUME )); then
                BOOT_ID="$(read_boot_id)"
                INTERRUPTED=0
                write_record 1 > /dev/null || err "resume  ${RECORD} not written"
            fi
            code=3
        else
            disarm_if_mine
        fi
    fi
    exit "${code}"
}

on_signal() {
    trap '' INT HUP TERM
    OUTCOME=("install  stopped by signal $1")
    say "${OUTCOME[0]}" >&2
    (( DRY_RUN )) || disarm_if_mine
    exit 130
}

# The attempt log of the launcher that started this run, else the log of the attempt a resume continues.
early_log() {
    if [[ -n "${SKYDROID_SETUP_LOG:-}" ]] && valid_log "${SKYDROID_SETUP_LOG}"; then
        printf '%s' "${SKYDROID_SETUP_LOG}"
    elif (( OPT_RESUME )) && read_record && valid_log "${REC_LOG}"; then
        printf '%s' "${REC_LOG}"
    fi
}

# A failed run in a tmux session writes its reason and log to the file skydroid_tmux_run.sh prints once the session closes.
leave_outcome() {
    local code="$1" log="${LOG_FILE}"
    local -a lines=()
    (( code != 0 && ! DRY_RUN )) || return 0
    if (( ! LOG_OPENED )); then
        log="$(early_log)"
        if [[ -n "${log}" ]] && (( ${#EARLY_LINES[@]} )) && ! printf '%s\n' "${EARLY_LINES[@]}" >> "${log}" 2> /dev/null; then
            log=""
        fi
    fi
    [[ -n "${SKYDROID_IN_SESSION:-}" && -n "${SKYDROID_SESSION_OUTCOME:-}" ]] || return 0
    if (( ${#OUTCOME[@]} )); then
        lines=("${OUTCOME[@]}")
    elif (( ! LOG_OPENED && ${#EARLY_LINES[@]} )); then
        lines=("${EARLY_LINES[@]}")
    elif (( ${#LAST_ERR[@]} )); then
        lines=("${LAST_ERR[@]}")
    else
        lines=("install  exit ${code}")
    fi
    [[ -z "${log}" ]] || lines+=("log  ${log}")
    printf '%s\n' "${lines[@]}" > "${SKYDROID_SESSION_OUTCOME}" 2> /dev/null
}

on_exit() {
    leave_outcome "$?"
    if [[ -n "${REFRESH_PID}" ]]; then kill "${REFRESH_PID}" 2> /dev/null; fi
    if [[ -n "${TEE_PID}" ]]; then
        exec 1>&- 2>&-
        wait "${TEE_PID}" 2> /dev/null
    fi
}

run_setup() {
    local n s
    resume_begin
    if ! step_preflight; then
        handoff_refused
        exit 4
    fi
    mark_step preflight run
    if ! sudo_begin; then
        handoff_refused
        exit 4
    fi
    lock_and_log
    for s in shell baseline tmux rosdep resolve apt pip build msgs config media certificate units entries network \
        permission services legacy verify; do
        run_step "${s}"
    done
    reboot_check
    n="$(failed_count)"
    if (( n == 0 )) && ! manifest_complete; then
        err "manifest  run end not recorded"
    fi
    print_summary "${n}"
    if (( n )); then finish 1; fi
    finish 0
}

# The launcher prepares the host for the question, then hands the run to tmux or to this terminal.
run_launcher() {
    local rc s no_attach=0
    local -a args=(--label install --cd "${WS}")
    ROLE=launcher
    exec 7>&1 8>&2
    step_preflight || exit 4
    mark_step preflight run
    lock_and_log
    for s in shell baseline tmux; do run_step "${s}"; done
    if (( OPT_DETACHED )); then
        if [[ ! -t 0 || ! -t 7 ]]; then
            args+=(--no-attach)
            no_attach=1
        fi
    else
        args+=(--ask)
    fi
    export SKYDROID_SETUP_LOG="${LOG_FILE}"
    export SKYDROID_SETUP_LAUNCHER="$$"
    release_lock
    restore_terminal
    /bin/bash "${TMUX_RUN}" "${args[@]}" setup /bin/bash "${SELF}" --attached
    rc=$?
    [[ "$(session_status)" == running ]] || disarm_if_mine
    if (( no_attach && rc == 0 )); then rc=10; fi
    exit "${rc}"
}

main() {
    parse_args "$@" || exit 2
    cd -- "${WS}" || exit 4
    trap 'on_signal INT' INT
    trap 'on_signal HUP' HUP
    trap 'on_signal TERM' TERM
    trap on_exit EXIT
    if (( EUID == 0 )); then
        err "preflight  running as root"
        fix "run ./install.sh as the user the bridge runs as"
        exit 4
    fi
    check_overrides || exit 4
    user_bus
    if ! declare -F manifest_add > /dev/null; then
        err "preflight  ${MANIFEST_LIB} missing"
        exit 4
    fi
    if (( DRY_RUN || OPT_ATTACHED || OPT_RESUME )) || [[ -n "${SKYDROID_IN_SESSION:-}" ]]; then
        run_setup
    elif (( OPT_DETACHED )) || on_terminal; then
        run_launcher
    else
        run_setup
    fi
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
