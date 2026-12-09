#!/bin/bash
# skydroid-setup-resume.service runs this script at boot to resume an armed setup in tmux session skydroid-setup.
set -u

SELF="$(readlink -f "${BASH_SOURCE[0]}")"
WS="$(cd "$(dirname "${SELF}")/.." && pwd -P)"
SESSION="skydroid-setup"
UNIT="skydroid-setup-resume.service"
STATE="${SKYDROID_STATE_DIR:-${SKYDROID_HOME:-${HOME}}/.skydroid_setup}"
RECORD="${STATE}/resume"
BOOT_ID_FILE="${SKYDROID_BOOT_ID_FILE:-/proc/sys/kernel/random/boot_id}"
SYSTEMCTL="${SKYDROID_SYSTEMCTL:-systemctl}"
TMUX_CMD=(tmux)
[[ -n "${SKYDROID_TMUX_SOCKET:-}" ]] && TMUX_CMD=(tmux -L "${SKYDROID_TMUX_SOCKET}")
DRY_RUN=0

usage() {
    cat <<EOF
Usage: ${0##*/} [--dry-run]
  no option   resume an armed setup in tmux session ${SESSION}; disable ${UNIT} when none is armed
  --dry-run   print each command that changes the host; change nothing
EOF
}

run() {
    if (( DRY_RUN )); then
        printf '  +'
        printf ' %q' "$@"
        printf '\n'
        return 0
    fi
    "$@"
}

# Boot ids compare without dashes and case, so both common spellings of one id match.
norm_id() {
    local v="${1//-/}"
    v="${v,,}"
    [[ "${v}" =~ ^[0-9a-f]{32}$ ]] && printf '%s' "${v}"
}

current_boot_id() {
    local v
    v="$(cat -- "${BOOT_ID_FILE}" 2>/dev/null)"
    norm_id "${v//[[:space:]]/}"
}

# The record is data and is never sourced; any line that pairs the key boot_id with an id counts.
armed_boot_id() {
    local line re='(^|[^A-Za-z0-9_])boot_id["'\'']?[[:space:]=:"'\'']+([0-9A-Fa-f-]{32,36})'
    [[ -r "${RECORD}" ]] || return 0
    while IFS= read -r line || [[ -n "${line}" ]]; do
        if [[ "${line}" =~ ${re} ]]; then
            norm_id "${BASH_REMATCH[2]}"
            return 0
        fi
    done < "${RECORD}"
}

# Value of a plain key=value line of the record; empty when absent.
record_key() {
    local line
    [[ -r "${RECORD}" ]] || return 0
    while IFS= read -r line || [[ -n "${line}" ]]; do
        if [[ "${line}" == "$1="* ]]; then
            printf '%s' "${line#"$1="}"
            return 0
        fi
    done < "${RECORD}"
}

# Replaced by rename: a cut during the write never leaves a partial record.
record_set_interrupted() {
    local n="$1" tmp line seen=0
    if (( DRY_RUN )); then
        echo "  + set interrupted=${n} in ${RECORD}"
        return 0
    fi
    tmp="$(mktemp "${RECORD}.XXXXXX")" || return 1
    {
        while IFS= read -r line || [[ -n "${line}" ]]; do
            if [[ "${line}" == interrupted=* ]]; then
                (( seen )) || printf 'interrupted=%s\n' "${n}"
                seen=1
            else
                printf '%s\n' "${line}"
            fi
        done < "${RECORD}"
        (( seen )) || printf 'interrupted=%s\n' "${n}"
    } > "${tmp}" && chmod 0600 -- "${tmp}" && mv -f -- "${tmp}" "${RECORD}" && return 0
    rm -f -- "${tmp}"
    return 1
}

disable_unit() {
    run "${SYSTEMCTL}" --user --quiet disable "${UNIT}" && return 0
    echo "skydroid setup  ${UNIT} disable failed. Run systemctl --user disable ${UNIT}."
    return 1
}

boot() {
    local now armed n
    local -a launch
    if [[ ! -e "${RECORD}" ]]; then
        (( DRY_RUN )) && echo "skydroid setup  no resume armed"
        disable_unit || return 1
        (( DRY_RUN )) || echo "skydroid setup  no resume armed; ${UNIT} disabled"
        return 0
    fi
    now="$(current_boot_id)"
    if [[ -z "${now}" ]]; then
        echo "skydroid setup  boot id unreadable at ${BOOT_ID_FILE}. Run ${WS}/install.sh."
        return 1
    fi
    armed="$(armed_boot_id)"
    # A record from this boot: nothing to resume.
    if [[ "${armed}" == "${now}" ]]; then
        [[ "$(record_key reboot)" != 1 ]] || echo "skydroid setup  waits for a reboot. Run sudo reboot."
        return 0
    fi
    # A password has nobody to answer it at boot: the next terminal offers the resume instead.
    if ! sudo -n true 2>/dev/null; then
        echo "skydroid setup  resume waits for a terminal login"
        return 0
    fi
    # A record without reboot=1 belongs to a run the reboot cut; the second cut in a row stops the resume.
    if [[ "$(record_key reboot)" != 1 ]]; then
        n="$(record_key interrupted)"
        [[ "${n}" =~ ^[0-9]{1,4}$ ]] || n=0
        n=$(( 10#${n} + 1 ))
        if ! record_set_interrupted "${n}"; then
            echo "skydroid setup  ${RECORD} not written. Run ${WS}/install.sh."
            return 1
        fi
        if (( n >= 2 )); then
            echo "skydroid setup  stopped after 2 interrupted attempts. Run ${WS}/install.sh."
            disable_unit
            return 0
        fi
    fi
    if ! command -v "${TMUX_CMD[0]}" >/dev/null 2>&1; then
        echo "skydroid setup  resume refused - tmux not found. Install tmux, then run ${WS}/install.sh --resume."
        return 1
    fi
    # A session already open contains a run, or a result not read yet.
    if "${TMUX_CMD[@]}" has-session -t "=${SESSION}" 2>/dev/null; then
        echo "skydroid setup  tmux session ${SESSION} already open. Attach: tmux attach -t ${SESSION}"
        return 0
    fi
    # The unit has no terminal: without --no-attach the setup would run inside the unit and exceed its start timeout.
    launch=(/bin/bash "${WS}/scripts/skydroid_tmux_run.sh" --no-attach --cd "${WS}")
    (( DRY_RUN )) && launch+=(--dry-run)
    launch+=(setup /bin/bash "${WS}/install.sh" --resume)
    if ! "${launch[@]}"; then
        echo "skydroid setup  resume did not start. Run ${WS}/install.sh."
        return 1
    fi
    return 0
}

main() {
    while (( $# )); do
        case "$1" in
            --dry-run) DRY_RUN=1 ;;
            -h|--help) usage; return 0 ;;
            *)         usage >&2; return 2 ;;
        esac
        shift
    done
    boot
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
