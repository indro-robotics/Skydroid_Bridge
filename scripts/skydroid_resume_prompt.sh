#!/bin/bash
# Sourced from the SKYDROID SETUP block in ~/.bashrc, this hook announces a running or finished setup and offers to attach.
# Runs inside the user's shell: never exits or sets -u, keeps every variable local, unsets its functions.

[ -n "${BASH_VERSION:-}" ] || return 0

_skydroid_prompt_tmux() {
    if [ -n "${SKYDROID_TMUX_SOCKET:-}" ]; then tmux -L "${SKYDROID_TMUX_SOCKET}" "$@"; else tmux "$@"; fi
}

# Returns 0 on yes; end of input reads as no, and Enter as yes when $2 is y.
_skydroid_prompt_ask() {
    local ans hint="(y/n)"
    [ "${2:-}" = y ] && hint="(y/n, Enter = y)"
    while :; do
        read -r -p "$1 ${hint}: " ans || { echo; return 1; }
        ans="${ans//[^A-Za-z]/}"
        [ -z "${ans}" ] && [ "${2:-}" = y ] && return 0
        case "${ans,,}" in
            y|yes) return 0 ;;
            n|no)  return 1 ;;
        esac
        echo "Answer y or n."
    done
}

# Prints the question, asks unless dry, and attaches on yes; returns 0 on yes.
_skydroid_prompt_offer() {
    local question=$1 session=$2 subject=$3 dry=$4
    if [ "${dry}" = 1 ]; then
        echo "${question} (y/n)"
        return 1
    fi
    _skydroid_prompt_ask "${question}" || return 1
    # Inside tmux, attach refuses to nest: switch-client moves this client instead.
    if [ -n "${TMUX:-}" ] && _skydroid_prompt_tmux switch-client -t "=${session}" 2>/dev/null; then
        return 0
    fi
    _skydroid_prompt_tmux attach-session -t "=${session}" 2>/dev/null \
        || echo "${subject}  attach failed. Attach: tmux attach -t ${session}"
    return 0
}

# After an attach, prints the lines a run that exited nonzero wrote for the terminal: _skydroid_prompt_outcome <state> <name>.
_skydroid_prompt_outcome() {
    local rc=""
    { read -r rc < "$1/$2.result"; } 2>/dev/null
    case "${rc}" in ''|0|*[!0-9]*) return 0 ;; esac
    [ -s "$1/$2.outcome" ] && cat -- "$1/$2.outcome" 2>/dev/null
    return 0
}

# Returns 0 when the pid on the first line of the file names a live process; the hook never takes the lock.
_skydroid_prompt_alive() {
    local pid=""
    { read -r pid < "$1"; } 2>/dev/null
    pid="${pid#pid=}"
    case "${pid}" in ''|*[!0-9]*) return 1 ;; esac
    kill -0 "${pid}" 2>/dev/null
}

_skydroid_prompt_main() {
    local dry=0 state boot="" armed="" record=0 earlier=0 cur="" line f n s rc rec subject src ws
    local is_live waits attached=0 runners=0 interrupted=0 reboot=0 lock held=0 uninstall
    local -a names=() live=()

    [ "${1:-}" = "--dry-run" ] && dry=1
    if [ "${dry}" = 0 ]; then
        [ -t 0 ] && [ -t 1 ] && [[ $- == *i* ]] || return 0
    fi
    [ -z "${SKYDROID_IN_SESSION:-}" ] || return 0
    state="${SKYDROID_STATE_DIR:-${SKYDROID_HOME:-${HOME}}/.skydroid_setup}"
    lock="${SKYDROID_ROOT:-}/run/lock/skydroid_bridge.setup.lock"
    uninstall="${SKYDROID_MANIFEST_DIR:-${SKYDROID_ROOT:-}/var/lib/skydroid_bridge}/uninstall"
    src="${BASH_SOURCE[0]}"
    case "${src}" in */*) src="${src%/*}" ;; *) src="." ;; esac
    ws="$(cd -- "${src}/.." 2>/dev/null && pwd -P)"

    if [ ! -d "${state}" ]; then
        # The uninstall deletes the state folder but keeps its own record.
        if [ -e "${uninstall}" ] && ! _skydroid_prompt_alive "${lock}"; then
            echo "skydroid uninstall  interrupted. Run ${ws}/uninstall.sh."
        fi
        return 0
    fi

    # Parsed with globs: a regex match overwrites the user's BASH_REMATCH.
    if [ -f "${state}/resume" ]; then
        record=1
        { read -r boot < "${SKYDROID_BOOT_ID_FILE:-/proc/sys/kernel/random/boot_id}"; } 2>/dev/null
        {
            while IFS= read -r line || [ -n "${line}" ]; do
                case "${line}" in
                    interrupted=[0-9]*) interrupted="${line#interrupted=}"; continue ;;
                    reboot=1) reboot=1; continue ;;
                    *boot_id*) ;;
                    *) continue ;;
                esac
                [ -z "${armed}" ] || continue
                case "${line%%boot_id*}" in *[A-Za-z0-9_]) continue ;; esac
                armed="${line#*boot_id}"
                armed="${armed#[\"\']}"
                case "${armed}" in [[:space:]=:\"\']*) ;; *) armed=""; continue ;; esac
                armed="${armed#"${armed%%[!=:[:space:]\"\']*}"}"
                armed="${armed%%[!0-9A-Fa-f-]*}"
            done < "${state}/resume"
        } 2>/dev/null
        case "${interrupted}" in ''|*[!0-9]*) interrupted=0 ;; esac
        # Boot ids compare without dashes or case; a current id other than 32 digits matches no record.
        boot="${boot//[[:space:]-]/}"
        boot="${boot,,}"
        armed="${armed//-/}"
        armed="${armed,,}"
        [ "${#boot}" = 32 ] || boot=""
        # A record without a boot id reads as an earlier boot: its way out is a resume, never a needless reboot.
        if [ -z "${armed}" ] || [ "${armed}" != "${boot}" ]; then earlier=1; fi
        _skydroid_prompt_alive "${lock}" && held=1
    fi

    names=(setup)
    for f in "${state}"/*.sh; do
        [ -e "${f}" ] || continue
        runners=1
        n="${f##*/}"
        n="${n%.sh}"
        [ "${n}" = setup ] || names+=("${n}")
    done

    # No runner means no session.
    if [ "${runners}" = 1 ] && command -v tmux >/dev/null 2>&1; then
        if [ -n "${TMUX:-}" ]; then
            cur="$(_skydroid_prompt_tmux display-message -p '#S' 2>/dev/null)"
            case "${cur}" in skydroid-*) return 0 ;; esac
        fi
        mapfile -t live < <(_skydroid_prompt_tmux list-sessions -F '#S' 2>/dev/null)
    fi

    for n in "${names[@]}"; do
        s="skydroid-${n}"
        subject="skydroid ${n}"
        is_live=0
        for f in "${live[@]}"; do
            if [ "${f}" = "${s}" ]; then is_live=1; break; fi
        done
        # The resume record belongs to the setup run alone.
        rec=0
        [ "${n}" = setup ] && rec="${record}"

        if [ "${is_live}" = 1 ]; then
            rc=""
            { read -r rc < "${state}/${n}.result"; } 2>/dev/null
            case "${rc}" in ''|*[!0-9]*) rc="" ;; esac
            if [ -z "${rc}" ]; then
                if [ "${rec}" = 1 ] && [ "${earlier}" = 1 ]; then
                    echo "${subject}  resumed after the reboot in tmux session ${s}"
                elif [ "${n}" = setup ] && [ -e "${state}/sudo.wait" ]; then
                    echo "${subject}  waits for the sudo password in tmux session ${s}"
                else
                    echo "${subject}  running in tmux session ${s}"
                fi
                if [ "${attached}" = 0 ] && _skydroid_prompt_offer "Attach?" "${s}" "${subject}" "${dry}"; then
                    attached=1
                    _skydroid_prompt_outcome "${state}" "${n}"
                fi
                continue
            fi
            if [ ! -e "${state}/${n}.announced" ]; then
                waits=0
                [ "${rec}" = 1 ] && [ "${earlier}" = 0 ] && [ "${reboot}" = 1 ] && waits=1
                if [ "${waits}" = 1 ]; then
                    echo "${subject}  waits for a reboot. Run sudo reboot."
                elif [ "${rc}" = 0 ]; then
                    echo "${subject}  finished"
                else
                    echo "${subject}  failed, exit ${rc}"
                fi
                # The mark lands before the question: an interrupted answer never repeats the announcement.
                if [ "${dry}" = 1 ]; then
                    echo "  + touch ${state}/${n}.announced"
                else
                    { : > "${state}/${n}.announced"; } 2>/dev/null
                fi
                if [ "${waits}" = 0 ] && [ "${attached}" = 0 ] \
                    && _skydroid_prompt_offer "View the result?" "${s}" "${subject}" "${dry}"; then
                    attached=1
                    _skydroid_prompt_outcome "${state}" "${n}"
                fi
                continue
            fi
        fi

        [ "${rec}" = 1 ] || continue
        if [ "${interrupted}" -ge 2 ] 2>/dev/null; then
            echo "${subject}  stopped after 2 interrupted attempts. Run ${ws}/install.sh."
        elif [ "${earlier}" = 0 ] && [ "${reboot}" = 1 ]; then
            echo "${subject}  waits for a reboot. Run sudo reboot."
        elif [ "${is_live}" = 1 ]; then
            continue
        elif [ "${earlier}" = 0 ] && [ "${held}" = 1 ]; then
            echo "${subject}  running in another terminal"
        elif [ "${earlier}" = 0 ]; then
            echo "${subject}  stopped before the end. Run ${ws}/install.sh."
        else
            if [ "${dry}" = 1 ]; then
                echo "Skydroid Bridge install in progress. Continue? (y/n, Enter = y)"
            elif [ "${attached}" = 0 ] && _skydroid_prompt_ask "Skydroid Bridge install in progress. Continue?" y; then
                attached=1
                /bin/bash "${ws}/install.sh"
            else
                echo "${subject}  paused. Run ${ws}/install.sh."
            fi
        fi
    done

    if [ -e "${uninstall}" ] && ! _skydroid_prompt_alive "${lock}"; then
        echo "skydroid uninstall  interrupted. Run ${ws}/uninstall.sh."
    fi
    return 0
}

_skydroid_prompt_main "$@" || :
unset -f _skydroid_prompt_main _skydroid_prompt_alive _skydroid_prompt_outcome _skydroid_prompt_offer _skydroid_prompt_ask _skydroid_prompt_tmux
