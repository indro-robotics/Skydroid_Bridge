#!/bin/bash
# Runs a named command in tmux session skydroid-<name>, which keeps running through a dropped SSH connection; --help lists the modes.

set -u

PROG="${0##*/}"
TMUX_CMD=(tmux)
[ -n "${SKYDROID_TMUX_SOCKET:-}" ] && TMUX_CMD=(tmux -L "${SKYDROID_TMUX_SOCKET}")
STATE_DIR="${SKYDROID_STATE_DIR:-${SKYDROID_HOME:-${HOME}}/.skydroid_setup}"

usage() {
    cat <<EOF
usage: ${PROG} [<option>...] <name> <command> [<arg>...]
       ${PROG} --attach|--status|--close [--dry-run] <name>

Runs <command> in tmux session skydroid-<name> and attaches to it.
  --ask           asks attached or detached first
  --no-attach     starts the session and returns, 0 once it runs
  --prepare       writes the session runner only and prints its path
  --label <text>  subject of the printed lines, default "skydroid <name>"
  --cd <dir>      directory the command runs in, default the current one
  --after <cmd>   shell command the session runs after <command>, whatever its exit code,
                  with that code in \${_skydroid_rc}
  --dry-run       prints each command that changes state and changes nothing
  --attach        attaches to the session
  --status        prints running, finished <code> or none
  --close         closes a finished session; refused while it runs

Exit: the command's code once it finished while attached, 10 while it still runs,
1 refused or failed, 2 usage error. After a nonzero code it prints the lines the command
wrote to \${SKYDROID_SESSION_OUTCOME}, else that code.
EOF
}

usage_error() { usage >&2; exit 2; }

MODE=run ASK=0 NO_ATTACH=0 DRY=0 LABEL="" CD_DIR="${PWD}" AFTER=""
while [ $# -gt 0 ]; do
    case "$1" in
        --ask)       ASK=1; shift ;;
        --no-attach) NO_ATTACH=1; shift ;;
        --prepare)   MODE=prepare; shift ;;
        --attach)    MODE=attach; shift ;;
        --status)    MODE=status; shift ;;
        --close)     MODE=close; shift ;;
        --dry-run)   DRY=1; shift ;;
        --label)     [ $# -ge 2 ] || usage_error; LABEL="$2"; shift 2 ;;
        --cd)        [ $# -ge 2 ] || usage_error; CD_DIR="$2"; shift 2 ;;
        --after)     [ $# -ge 2 ] || usage_error; AFTER="$2"; shift 2 ;;
        -h|--help)   usage; exit 0 ;;
        --)          shift; break ;;
        -*)          usage_error ;;
        *)           break ;;
    esac
done

NAME="${1:-}"
[ $# -gt 0 ] && shift
[ -n "${NAME}" ] || usage_error
# The name becomes a session name and a file name: '.', ':' and '/' break both.
if ! [[ "${NAME}" =~ ^[A-Za-z0-9][A-Za-z0-9_-]*$ ]]; then
    echo "${PROG}  name '${NAME}', expected letters, digits, '-' and '_'" >&2
    exit 2
fi
case "${MODE}" in
    run|prepare) [ $# -gt 0 ] || usage_error ;;
    *)           [ $# -eq 0 ] || usage_error ;;
esac
case "${CD_DIR}" in /*) ;; *) CD_DIR="${PWD}/${CD_DIR}" ;; esac

SESSION="skydroid-${NAME}"
RUNNER="${STATE_DIR}/${NAME}.sh"
RESULT="${STATE_DIR}/${NAME}.result"
ANNOUNCED="${STATE_DIR}/${NAME}.announced"
OUTCOME="${STATE_DIR}/${NAME}.outcome"
LABEL="${LABEL:-skydroid ${NAME}}"
SPAWN_ERR=""

# Every command that changes state goes through run: --dry-run prints it.
run() {
    if [ "${DRY}" = 1 ]; then
        printf '  +'
        printf ' %q' "$@"
        printf '\n'
        return 0
    fi
    "$@"
}

has_session() { "${TMUX_CMD[@]}" has-session -t "=${SESSION}" 2>/dev/null; }

# Prints the exit code the runner recorded; fails while the run has none.
result_code() {
    local rc=""
    [ -r "${RESULT}" ] && read -r rc < "${RESULT}"
    [[ "${rc}" =~ ^[0-9]+$ ]] && printf '%s\n' "${rc}"
}

running() { has_session && ! result_code >/dev/null; }

# Closes the session of a finished run; exits 1 when tmux does not close it.
close_session() {
    run "${TMUX_CMD[@]}" kill-session -t "=${SESSION}" && return 0
    echo "${LABEL}  finished session ${SESSION} not closed. Close it: tmux kill-session -t ${SESSION}"
    exit 1
}

# Inside tmux, attach refuses to nest: switch-client moves this client instead.
attach_session() {
    if [ -n "${TMUX:-}" ] && run "${TMUX_CMD[@]}" switch-client -t "=${SESSION}" 2>/dev/null; then
        return 0
    fi
    run "${TMUX_CMD[@]}" attach-session -t "=${SESSION}" 2>/dev/null && return 0
    echo "${LABEL}  attach failed. Attach: tmux attach -t ${SESSION}"
    return 1
}

# The pane's lines end with the session; a failed command's outcome lines print on the caller's terminal.
show_outcome() {
    [ "$1" != 0 ] || return 0
    if [ -s "${OUTCOME}" ]; then
        cat -- "${OUTCOME}"
    else
        echo "${LABEL}  exit $1"
    fi
}

finish() {
    local rc
    [ "${DRY}" = 1 ] && exit 0
    if rc="$(result_code)"; then show_outcome "${rc}"; exit "${rc}"; fi
    if has_session; then
        echo "${LABEL}  still running. Attach: tmux attach -t ${SESSION}"
        exit 10
    fi
    if rc="$(result_code)"; then show_outcome "${rc}"; exit "${rc}"; fi
    echo "${LABEL}  tmux session ${SESSION} closed before the command finished"
    exit 1
}

# Ignored signals persist across exec: INT returns to default first.
run_inline() {
    trap - INT
    if [ "${DRY}" = 1 ]; then
        run "$@"
        exit 0
    fi
    cd "${CD_DIR}" || exit 1
    exec "$@"
}

already_running() {
    if [ "${NO_ATTACH}" = 1 ]; then
        echo "${LABEL}  already running in tmux session ${SESSION}. Attach: tmux attach -t ${SESSION}"
        exit 0
    fi
    echo "${LABEL}  already running in tmux session ${SESSION}. Detach: Ctrl-B, then d."
    attach_session
    finish
}

# Returns 0 for detached; Enter takes detached.
ask_detached() {
    local ans
    echo ""
    echo "  1) Attached  - stops if this terminal disconnects"
    echo "  2) Detached  - keeps running through a disconnect"
    while :; do
        read -r -p "  Select (Enter = 2): " ans || ans=""
        ans="${ans//[[:space:]]/}"
        case "${ans}" in
            1)    return 1 ;;
            2|"") return 0 ;;
            *)    echo "  Answer 1 or 2." ;;
        esac
    done
}

q() { local s=$1; s=${s//\'/\'\\\'\'}; printf "'%s'" "${s}"; }

# The pane starts with the tmux server's environment, not the caller's: the runner carries the paths and the override variables.
runner_text() {
    local cmd="" a name
    for a in "$@"; do cmd+="$(q "${a}") "; done
    echo '#!/bin/bash'
    echo "trap ':' INT"
    # A kill-session or a lost server ends the run: the result reads 130, the same code install.sh exits with.
    printf 'trap %s HUP TERM\n' "$(q "printf '130\\n' > $(q "${RESULT}.tmp") && mv -f $(q "${RESULT}.tmp") $(q "${RESULT}"); exit 130")"
    printf 'export HOME=%s\n' "$(q "${HOME}")"
    printf 'export PATH=%s\n' "$(q "${PATH}")"
    printf 'export XDG_RUNTIME_DIR=%s\n' "$(q "${XDG_RUNTIME_DIR:-/run/user/${UID}}")"
    [ -z "${LANG:-}" ] || printf 'export LANG=%s\n' "$(q "${LANG}")"
    for name in $(compgen -e); do
        case "${name}" in
            SKYDROID_IN_SESSION|SKYDROID_STATE_DIR|SKYDROID_SESSION_OUTCOME) ;;
            # A secret never lands in a state file.
            *TOKEN*|*PASS*|*SECRET*|*KEY*|*CRED*|*AUTH*) ;;
            SKYDROID_*) printf 'export %s=%s\n' "${name}" "$(q "${!name}")" ;;
        esac
    done
    # install.sh refuses SKYDROID_STATE_DIR without SKYDROID_ROOT: only a caller's own setting is carried.
    [ -z "${SKYDROID_STATE_DIR:-}" ] || printf 'export SKYDROID_STATE_DIR=%s\n' "$(q "${STATE_DIR}")"
    cat <<EOF
export SKYDROID_IN_SESSION=1
export SKYDROID_SESSION_OUTCOME=$(q "${OUTCOME}")
rm -f $(q "${RESULT}") $(q "${ANNOUNCED}") $(q "${OUTCOME}")
if cd $(q "${CD_DIR}"); then
    ${cmd% }
    _skydroid_rc=\$?
else
    echo $(q "${LABEL}  directory ${CD_DIR} not found")
    _skydroid_rc=1
fi
EOF
    [ -z "${AFTER}" ] || printf '%s\n' "${AFTER}"
    cat <<EOF
printf '%s\n' "\${_skydroid_rc}" > $(q "${RESULT}.tmp") && mv -f $(q "${RESULT}.tmp") $(q "${RESULT}")
exec /bin/bash -c 'printf "Press Enter to close this session: "; read -r _'
EOF
}

write_runner() {
    local tmp
    run mkdir -p -m 0700 "${STATE_DIR}" || return 1
    if [ "${DRY}" = 1 ]; then
        printf '  + write %s\n' "${RUNNER}"
        runner_text "$@" | sed 's/^/      /'
        return 0
    fi
    tmp="$(mktemp "${STATE_DIR}/.${NAME}.sh.XXXXXX")" || return 1
    # Renamed into place: a pane still running the previous runner keeps reading its own copy.
    if runner_text "$@" > "${tmp}" && mv -f "${tmp}" "${RUNNER}"; then
        return 0
    fi
    rm -f "${tmp}"
    return 1
}

# A new tmux server keeps every inherited descriptor: a caller's lock stays held for the server's lifetime.
spawn_session() {
    if [ "${DRY}" = 1 ]; then
        run "${TMUX_CMD[@]}" new-session -d -s "${SESSION}" /bin/bash "${RUNNER}"
        return 0
    fi
    SPAWN_ERR="$(
        for fd in /proc/"${BASHPID}"/fd/*; do
            fd="${fd##*/}"
            case "${fd}" in 0|1|2) ;; *) exec {fd}>&- ;; esac
        done
        exec "${TMUX_CMD[@]}" new-session -d -s "${SESSION}" /bin/bash "${RUNNER}" 2>&1 >/dev/null
    )"
}

mode_run() {
    if [ -n "${SKYDROID_IN_SESSION:-}" ]; then
        run_inline "$@"
    fi
    if ! command -v tmux >/dev/null 2>&1; then
        if [ "${NO_ATTACH}" = 1 ]; then
            echo "${LABEL}  tmux not installed. Install tmux, then run the command again." >&2
            exit 1
        fi
        [ -t 1 ] && echo "${LABEL}  tmux not installed; running in this terminal"
        run_inline "$@"
    fi
    if [ "${NO_ATTACH}" = 0 ] && { ! [ -t 0 ] || ! [ -t 1 ]; }; then
        run_inline "$@"
    fi

    running && already_running
    if [ "${ASK}" = 1 ] && [ "${NO_ATTACH}" = 0 ] && [ "${DRY}" = 0 ]; then
        ask_detached || run_inline "$@"
        # The question waits on a person: another terminal may have started the run meanwhile.
        running && already_running
    fi

    # A session holding a result is a finished run; the new run replaces it.
    has_session && close_session
    run rm -f "${RESULT}" "${ANNOUNCED}" "${OUTCOME}"
    if ! write_runner "$@"; then
        echo "${LABEL}  runner ${RUNNER} not written"
        exit 1
    fi

    # Ignored from here: a Ctrl-C between the start and the attach would orphan the session unannounced.
    trap '' INT
    if ! spawn_session; then
        running && already_running
        if [ "${NO_ATTACH}" = 1 ]; then
            echo "${LABEL}  tmux session ${SESSION} not created: ${SPAWN_ERR}"
            exit 1
        fi
        echo "${LABEL}  tmux session ${SESSION} not created: ${SPAWN_ERR}; running in this terminal"
        run_inline "$@"
    fi
    if [ "${DRY}" = 1 ]; then
        exit 0
    fi
    if [ "${NO_ATTACH}" = 1 ]; then
        echo "${LABEL}  running in tmux session ${SESSION}. Attach: tmux attach -t ${SESSION}"
        exit 0
    fi
    echo "${LABEL}  running in tmux session ${SESSION}. Detach: Ctrl-B, then d."
    sleep 1
    attach_session
    finish
}

mode_prepare() {
    if ! write_runner "$@"; then
        echo "${LABEL}  runner ${RUNNER} not written" >&2
        exit 1
    fi
    printf '%s\n' "${RUNNER}"
    exit 0
}

mode_attach() {
    if ! has_session; then
        echo "${LABEL}  no tmux session ${SESSION}"
        exit 1
    fi
    attach_session
    finish
}

mode_status() {
    local rc
    if ! has_session; then
        echo "none"
    elif rc="$(result_code)"; then
        echo "finished ${rc}"
    else
        echo "running"
    fi
    exit 0
}

mode_close() {
    has_session || exit 0
    if ! result_code >/dev/null; then
        echo "${LABEL}  running in tmux session ${SESSION}; not closed. Attach: tmux attach -t ${SESSION}"
        exit 1
    fi
    close_session
    exit 0
}

case "${MODE}" in
    run)     mode_run "$@" ;;
    prepare) mode_prepare "$@" ;;
    attach)  mode_attach ;;
    status)  mode_status ;;
    close)   mode_close ;;
esac
