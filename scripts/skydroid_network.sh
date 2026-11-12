#!/bin/bash
# This script creates, changes, lists, starts and stops the camera network profiles Skydroid-G30 and Skydroid-direct; also sets the web UI socket address and writes a system mavlink-router file.
# No -e: each profile is handled and reported on its own, and the exit code carries the worst result.
set -u -o pipefail
export LC_ALL=C

G30_NAME="Skydroid-G30"
DIRECT_NAME="Skydroid-direct"
DEFAULT_SUBNET="192.168.144.0/24"
DIRECT_HOST=60
# A fixed MTU keeps the jumbo frames of another profile on the shared port off the camera link.
PROFILE_MTU=1500

ROOT="${SKYDROID_ROOT:-}"
NMCLI="${SKYDROID_NMCLI:-/usr/bin/nmcli}"
IPCMD="${SKYDROID_IP:-/usr/bin/ip}"
NET_DIR="${SKYDROID_MANIFEST_DIR:-${ROOT}/var/lib/skydroid_bridge}"
KEY_FILE="${NET_DIR}/network"
MANIFEST="${NET_DIR}/manifest"
ROUTE_HOOK="${ROOT}/etc/NetworkManager/dispatcher.d/90-skydroid-camera-route"
SYSTEMCTL="${SKYDROID_SYSTEMCTL:-/usr/bin/systemctl}"
WEB_DROPIN_DIR="${ROOT}/etc/systemd/system/skydroid_webui.socket.d"
UUID_FILE="${SKYDROID_UUID_FILE:-/proc/sys/kernel/random/uuid}"
ROUTE_WAIT_S="${SKYDROID_ROUTE_WAIT_S:-5}"
[[ "${ROUTE_WAIT_S}" =~ ^[0-9]{1,2}$ ]] || ROUTE_WAIT_S=5
SYS_NET="/sys/class/net"
[[ -n "${ROOT}" && -d "${ROOT}/sys/class/net" ]] && SYS_NET="${ROOT}/sys/class/net"
SELF="${0##*/}"
PROP_FIELDS="connection.id,connection.interface-name,connection.autoconnect,connection.secondaries,ipv4.method,ipv4.addresses,ipv4.gateway,ipv4.never-default,ipv4.routes"
IPV4_RE='^(25[0-5]|2[0-4][0-9]|1[0-9][0-9]|[1-9]?[0-9])(\.(25[0-5]|2[0-4][0-9]|1[0-9][0-9]|[1-9]?[0-9])){3}$'
UUID_RE='^[0-9A-Fa-f]{8}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{12}$'

DRY_RUN=0
OPT_INTERFACE=""
OPT_SUBNET=""
OPT_ADDRESS=""
OPT_FORCE=0
OPT_TERSE=0
OPT_PROFILE=""
OPT_CLIENT=""
CHANGE_OUT=""
SUDO=(sudo)
CONN_UUID=()
CONN_DEV=()
CONN_STATE=()
CONN_NAME=()
P_UUID=""
P_ORIGIN=""
P_COUNT=0
P_OTHERS=()
declare -A PROP=()
declare -A KEY=()
declare -A PLANNED=()

if [[ -t 1 ]]; then
    RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; NC='\033[0m'
else
    RED=''; GREEN=''; YELLOW=''; NC=''
fi
ok()   { printf '  %b[OK]%b    %s\n' "${GREEN}" "${NC}" "$*"; }
warn() { printf '  %b[WARN]%b  %s\n' "${YELLOW}" "${NC}" "$*"; }
skip() { printf '  [SKIP]  %s\n' "$*"; }
err()  { printf '  %b[ERROR]%b %s\n' "${RED}" "${NC}" "$*" >&2; }
fix()  { printf '          FIX: %s\n' "$*"; }

usage() {
    cat <<EOF
Usage: ${SELF} [--dry-run] <command>
  create [--interface <port>]   create the absent camera profiles on the wired Ethernet port
  update [--interface <port>] [--subnet <network>] [--address <address>]
                                change the port, the camera subnet or the direct cable address
  list [--terse]                camera profiles, their state, the port and the camera subnet
  up g30|direct [--client <ip>] [--force]
                                start a camera profile on its port
  down g30|direct [--client <ip>] [--force]
                                stop a camera profile
  delete                        delete the camera profiles the install created
  web-listen <bind> <port>      set the address the web UI socket listens on
  router-write <file> <staged-file>
                                write a system mavlink-router file whole from a staged copy
  --dry-run                     print every change instead of making it

${G30_NAME} obtains a DHCP address from the G30 controller and reaches the camera subnet through it.
${DIRECT_NAME} has a fixed address in the camera subnet for a camera connected directly.
Neither profile starts at boot or takes the default route.
up and down refuse the port that carries this SSH session or the --client address; --force overrides.
Exit codes: 0 done, 1 failed, 2 usage error, 4 refused.
EOF
}

show_cmd() {
    printf '  +'
    printf ' %q' "$@"
    printf '\n'
}

# Every host change runs here, so --dry-run prints each one and changes nothing.
change() {
    local cmd=("$@")
    if (( EUID != 0 )) && [[ -z "${ROOT}" ]]; then
        cmd=("${SUDO[@]}" "${cmd[@]}")
    fi
    CHANGE_OUT=""
    if (( DRY_RUN )); then
        show_cmd "${cmd[@]}"
        return 0
    fi
    CHANGE_OUT="$("${cmd[@]}" 2>&1)"
}

nm_error() {
    local line last=""
    while IFS= read -r line; do
        [[ -n "${line}" ]] || continue
        if [[ "${line}" == Error:* ]]; then
            printf '%s' "${line#Error: }"
            return 0
        fi
        last="${line}"
    done <<<"$1"
    printf '%s' "${last:-no output}"
}

unescape() {
    local v="${1//\\:/:}"
    printf '%s' "${v//\\\\/\\}"
}

check_overrides() {
    if [[ -n "${ROOT}" && ( "${ROOT}" != /* || "${ROOT}" == / ) ]]; then
        err "network  SKYDROID_ROOT ${ROOT} is not an alternate root. Set it to an absolute path below /."
        return 1
    fi
    if [[ "${NET_DIR}" != /* ]]; then
        err "network  SKYDROID_MANIFEST_DIR ${NET_DIR} is not an absolute path. Set it to the manifest directory."
        return 1
    fi
    # Under SKYDROID_ROOT the script runs without sudo, so the real nmcli would change this host.
    if [[ -n "${ROOT}" && -z "${SKYDROID_NMCLI:-}" ]]; then
        err "network  refused - SKYDROID_ROOT set without SKYDROID_NMCLI. Set SKYDROID_NMCLI to the nmcli override."
        return 1
    fi
    if (( EUID == 0 )); then
        if [[ -n "${SKYDROID_NMCLI:-}${SKYDROID_IP:-}${SKYDROID_MANIFEST_DIR:-}${SKYDROID_SYSTEMCTL:-}${SKYDROID_UUID_FILE:-}${SKYDROID_ROUTE_WAIT_S:-}${ROOT}" ]]; then
            err "network  refused - override variables set while running as root. Unset SKYDROID_NMCLI, SKYDROID_IP, SKYDROID_SYSTEMCTL, SKYDROID_UUID_FILE, SKYDROID_ROUTE_WAIT_S, SKYDROID_MANIFEST_DIR and SKYDROID_ROOT."
            return 1
        fi
        PATH="/usr/sbin:/usr/bin:/sbin:/bin"
    elif [[ -n "${SKYDROID_NMCLI:-}${SKYDROID_IP:-}${SKYDROID_SYSTEMCTL:-}" && -z "${ROOT}" ]]; then
        err "network  refused - command overrides set without SKYDROID_ROOT. Set SKYDROID_ROOT to the alternate root."
        return 1
    fi
    [[ -t 0 ]] || SUDO=(sudo -n)
}

# $1 lists the options the command takes; "profile" takes one profile word.
parse_opts() {
    local allowed=" $1 " a
    shift
    while (( $# )); do
        a="$1"
        case "${a}" in
            --interface|--subnet|--address|--client)
                if [[ "${allowed}" != *" ${a} "* ]]; then
                    err "argument  ${a} not taken by this command. Run ${SELF} --help."
                    return 1
                fi
                if (( $# < 2 )) || [[ -z "$2" ]]; then
                    err "argument  ${a} needs a value. Run ${SELF} --help."
                    return 1
                fi
                case "${a}" in
                    --interface) OPT_INTERFACE="$2" ;;
                    --subnet)    OPT_SUBNET="$2" ;;
                    --address)   OPT_ADDRESS="$2" ;;
                    --client)
                        if ! valid_ip "$2"; then
                            err "argument  --client $2 is not an IPv4 address."
                            return 1
                        fi
                        OPT_CLIENT="$2" ;;
                esac
                shift
                ;;
            --force|--terse)
                if [[ "${allowed}" != *" ${a} "* ]]; then
                    err "argument  ${a} not taken by this command. Run ${SELF} --help."
                    return 1
                fi
                if [[ "${a}" == --force ]]; then OPT_FORCE=1; else OPT_TERSE=1; fi
                ;;
            *)
                if [[ "${allowed}" == *" profile "* && -z "${OPT_PROFILE}" ]]; then
                    case "${a,,}" in
                        g30|skydroid-g30)       OPT_PROFILE="${G30_NAME}" ;;
                        direct|skydroid-direct) OPT_PROFILE="${DIRECT_NAME}" ;;
                        *) err "profile  ${a} unknown. Pass g30 or direct."; return 1 ;;
                    esac
                else
                    err "argument  ${a} unknown. Run ${SELF} --help."
                    return 1
                fi
                ;;
        esac
        shift
    done
    if [[ "${allowed}" == *" profile "* && -z "${OPT_PROFILE}" ]]; then
        err "profile  missing. Pass g30 or direct."
        return 1
    fi
}

valid_ip() { [[ "$1" =~ ${IPV4_RE} ]]; }

ip_to_int() {
    local a b c d
    IFS=. read -r a b c d <<<"$1"
    printf '%s' "$(( (a << 24) | (b << 16) | (c << 8) | d ))"
}

int_to_ip() {
    printf '%s.%s.%s.%s' "$(( ($1 >> 24) & 255 ))" "$(( ($1 >> 16) & 255 ))" "$(( ($1 >> 8) & 255 ))" "$(( $1 & 255 ))"
}

prefix_mask() { printf '%s' "$(( (0xFFFFFFFF << (32 - $1)) & 0xFFFFFFFF ))"; }

private_net() {
    local n="$1" p="$2"
    (( (n >> 24) == 10 && p >= 8 )) && return 0
    (( (n & 0xFFF00000) == 0xAC100000 && p >= 12 )) && return 0
    (( (n & 0xFFFF0000) == 0xC0A80000 && p >= 16 )) && return 0
    return 1
}

# A private network with prefix 8 to 30 and no host bits; never the default route.
valid_subnet() {
    local s="$1" a p n
    [[ "${s}" == */* ]] || return 1
    a="${s%/*}"
    p="${s#*/}"
    valid_ip "${a}" || return 1
    [[ "${p}" =~ ^[0-9]{1,2}$ ]] || return 1
    p=$(( 10#${p} ))
    (( p >= 8 && p <= 30 )) || return 1
    n="$(ip_to_int "${a}")"
    (( (n & $(prefix_mask "${p}")) == n )) || return 1
    private_net "${n}" "${p}"
}

# Prints $1 as <address>/<prefix of subnet $2>; fails outside the subnet or on its network or broadcast address.
normalize_address() {
    local in="$1" subnet="$2" a p sp net mask n
    a="${in%/*}"
    p=""
    [[ "${in}" == */* ]] && p="${in#*/}"
    valid_ip "${a}" || return 1
    sp="${subnet#*/}"
    if [[ -n "${p}" ]]; then
        [[ "${p}" =~ ^[0-9]{1,2}$ ]] || return 1
        (( 10#${p} == sp )) || return 1
    fi
    net="$(ip_to_int "${subnet%/*}")"
    mask="$(prefix_mask "${sp}")"
    n="$(ip_to_int "${a}")"
    (( (n & mask) == net )) || return 1
    (( n != net && n != (net | (~mask & 0xFFFFFFFF)) )) || return 1
    printf '%s/%s' "${a}" "${sp}"
}

default_address() {
    local subnet="$1" sp net host
    sp="${subnet#*/}"
    net="$(ip_to_int "${subnet%/*}")"
    host="${DIRECT_HOST}"
    (( host < (1 << (32 - sp)) - 1 )) || host=1
    printf '%s/%s' "$(int_to_ip $(( net + host )))" "${sp}"
}

load_key_file() {
    local k v
    KEY=()
    [[ -r "${KEY_FILE}" ]] || return 0
    while IFS='=' read -r k v || [[ -n "${k}" ]]; do
        case "${k}" in
            FORMAT|INTERFACE|SUBNET|DIRECT_ADDRESS|G30_UUID|G30_ORIGIN|DIRECT_UUID|DIRECT_ORIGIN) ;;
            *) continue ;;
        esac
        [[ "${v}" =~ ^[A-Za-z0-9._/:-]*$ ]] || continue
        KEY["${k}"]="${v}"
    done <"${KEY_FILE}"
}

configured_subnet() {
    if valid_subnet "${KEY[SUBNET]:-}"; then
        printf '%s' "${KEY[SUBNET]}"
    else
        printf '%s' "${DEFAULT_SUBNET}"
    fi
}

configured_address() {
    local a
    if a="$(normalize_address "${KEY[DIRECT_ADDRESS]:-}" "$1")"; then
        printf '%s' "${a}"
    else
        default_address "$1"
    fi
}

# Prints the first entry of an ipv4.addresses value when it is <address>/<prefix>.
first_address() {
    local first="${1%%,*}"
    first="${first//[[:space:]]/}"
    [[ "${first}" == */* ]] || return 0
    valid_ip "${first%/*}" && [[ "${first#*/}" =~ ^[0-9]{1,2}$ ]] && printf '%s' "${first}"
}

# Prints the wired Ethernet ports, PCI first, then the rest, each group by name.
wired_ports() {
    local d n devpath pci=() other=()
    for d in "${SYS_NET}"/*; do
        [[ -e "${d}" ]] || continue
        n="${d##*/}"
        [[ "$(cat "${d}/type" 2>/dev/null)" == 1 ]] || continue
        [[ -e "${d}/device" ]] || continue
        [[ -e "${d}/wireless" || -e "${d}/phy80211" || -e "${d}/bridge" || -e "${d}/brport" || -e "${d}/master" ]] && continue
        grep -qs '^DEVTYPE=' "${d}/uevent" && continue
        devpath="$(readlink -f "${d}/device" 2>/dev/null)"
        [[ "${devpath}" == */virtual/* ]] && continue
        if [[ "${devpath}" == */pci* ]]; then pci+=("${n}"); else other+=("${n}"); fi
    done
    (( ${#pci[@]} )) && printf '%s\n' "${pci[@]}"
    (( ${#other[@]} )) && printf '%s\n' "${other[@]}"
    return 0
}

is_wired_port() {
    local p
    while IFS= read -r p; do
        [[ "${p}" == "$1" ]] && return 0
    done < <(wired_ports)
    return 1
}

check_port() {
    local ports
    if [[ "$1" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]{0,14}$ ]] && is_wired_port "$1"; then
        return 0
    fi
    ports="$(wired_ports | paste -sd ' ' -)"
    if [[ -n "${ports}" ]]; then
        err "network  interface $1 is not a wired Ethernet port. Pass --interface with one of: ${ports}."
    else
        err "network  interface $1 is not a wired Ethernet port, and this host has none. Connect one, then run the command again."
    fi
    return 1
}

nm_running() { [[ "$("${NMCLI}" -t -f RUNNING general 2>/dev/null)" == running ]]; }

require_nm() {
    nm_running && return 0
    err "network  NetworkManager not running. Start NetworkManager, then run the command again."
    return 1
}

read_connections() {
    local out line uuid dev state name
    CONN_UUID=(); CONN_DEV=(); CONN_STATE=(); CONN_NAME=()
    if ! out="$("${NMCLI}" -t -f UUID,TYPE,DEVICE,STATE,NAME connection show 2>&1)"; then
        err "network  connection list unreadable: $(nm_error "${out}")"
        return 1
    fi
    while IFS= read -r line; do
        [[ -n "${line}" ]] || continue
        IFS=: read -r uuid _ dev state name <<<"${line}"
        [[ "${uuid}" =~ ${UUID_RE} ]] || continue
        [[ "${dev}" == "--" ]] && dev=""
        [[ "${state}" == "--" ]] && state=""
        CONN_UUID+=("${uuid}")
        CONN_DEV+=("${dev}")
        CONN_STATE+=("${state}")
        CONN_NAME+=("${name}")
    done <<<"${out}"
}

conn_index() {
    local i
    for i in "${!CONN_UUID[@]}"; do
        if [[ "${CONN_UUID[$i]}" == "$1" ]]; then
            printf '%s' "${i}"
            return 0
        fi
    done
    return 1
}

name_of()  { local i; i="$(conn_index "$1")" && printf '%s' "${CONN_NAME[$i]}"; }
dev_of()   { local i; i="$(conn_index "$1")" && printf '%s' "${CONN_DEV[$i]}"; }
state_of() { local i; i="$(conn_index "$1")" && printf '%s' "${CONN_STATE[$i]}"; }

is_up() {
    local s
    s="$(state_of "$1")"
    [[ "${s}" == activated || "${s}" == activating ]]
}

# Prints "<uuid><tab><name>" of the connection active on port $1.
active_on_port() {
    local i
    [[ -n "$1" ]] || return 1
    for i in "${!CONN_UUID[@]}"; do
        [[ "${CONN_DEV[$i]}" == "$1" ]] || continue
        [[ "${CONN_STATE[$i]}" == activated || "${CONN_STATE[$i]}" == activating ]] || continue
        printf '%s\t%s' "${CONN_UUID[$i]}" "$(unescape "${CONN_NAME[$i]}")"
        return 0
    done
    return 1
}

uuids_named() {
    local i
    for i in "${!CONN_UUID[@]}"; do
        [[ "${CONN_NAME[$i]}" == "$1" ]] && printf '%s\n' "${CONN_UUID[$i]}"
    done
    return 0
}

# Any adopted record takes precedence, so a connection present before the install is never deleted.
recorded_origin() {
    [[ -r "${MANIFEST}" ]] || return 0
    # A pending record names a UUID the helper chose before the add; a connection with it was created by the install.
    awk -F'\t' -v u="$1" '$1 == "nm" && NF >= 4 && $4 == u { o[$3] = 1 }
        END { if (o["adopted"]) print "adopted"; else if (o["created"] || o["pending"]) print "created" }' "${MANIFEST}"
}

# Sets P_UUID, P_ORIGIN, P_COUNT and P_OTHERS for profile name $1; P_UUID stays empty when absent or ambiguous.
resolve_profile() {
    local u o all=() recorded=()
    P_UUID=""
    P_ORIGIN=""
    P_OTHERS=()
    mapfile -t all < <(uuids_named "$1")
    P_COUNT=${#all[@]}
    (( P_COUNT )) || return 0
    if (( P_COUNT == 1 )); then
        P_UUID="${all[0]}"
    else
        for u in "${all[@]}"; do
            [[ -n "$(recorded_origin "${u}")" ]] && recorded+=("${u}")
        done
        (( ${#recorded[@]} == 1 )) && P_UUID="${recorded[0]}"
        for u in "${all[@]}"; do
            [[ "${u}" == "${P_UUID}" ]] || P_OTHERS+=("${u}")
        done
    fi
    [[ -n "${P_UUID}" ]] || return 0
    o="$(recorded_origin "${P_UUID}")"
    P_ORIGIN="${o:-unrecorded}"
}

refuse_ambiguous() {
    (( P_COUNT > 1 )) && [[ -z "${P_UUID}" ]] || return 0
    err "network  ${1} names ${P_COUNT} connections. Delete all but one with sudo nmcli connection delete uuid <uuid>, then run the command again."
    return 1
}

read_props() {
    local out line k v
    PROP=()
    if ! out="$("${NMCLI}" -t -f "${PROP_FIELDS}" connection show uuid "$1" 2>&1)"; then
        err "network  connection ${1} unreadable: $(nm_error "${out}")"
        return 1
    fi
    while IFS= read -r line; do
        [[ "${line}" == *:* ]] || continue
        k="${line%%:*}"
        v="$(unescape "${line#*:}")"
        [[ "${v}" == "--" ]] && v=""
        PROP["${k}"]="${v}"
    done <<<"${out}"
}

takes_default_route() {
    [[ "${PROP[ipv4.never-default]:-}" != yes ]] || return 1
    [[ "${PROP[ipv4.method]:-}" == auto || -n "${PROP[ipv4.gateway]:-}" ]]
}

# Writes only to a connection named Skydroid-G30 or Skydroid-direct, so no other profile is ever changed.
nm_change() {
    local verb="$1" uuid="$2" name
    shift 2
    name="$(name_of "${uuid}")"
    if [[ ! "${uuid}" =~ ${UUID_RE} || ( "${name}" != "${G30_NAME}" && "${name}" != "${DIRECT_NAME}" ) ]]; then
        CHANGE_OUT="connection ${uuid} is not a camera profile; nothing changed"
        return 1
    fi
    change "${NMCLI}" connection "${verb}" uuid "${uuid}" "$@"
}

# The manifest reader requires the terminator field '.'; without a manifest no install is recorded.
record() {
    local line
    line="$(printf '%s\t' "$@")."
    [[ -f "${MANIFEST}" ]] || return 0
    grep -qxF -- "${line}" "${MANIFEST}" && return 0
    if (( DRY_RUN )); then
        printf '  + manifest %s\n' "${line//$'\t'/  }"
        return 0
    fi
    # A partial last line gets its line break first, so it never joins this record.
    if [[ -s "${MANIFEST}" && -n "$(tail -c 1 -- "${MANIFEST}")" ]]; then line=$'\n'"${line}"; fi
    if ! change tee -a "${MANIFEST}" <<<"${line}"; then
        err "network  ${MANIFEST} not written: $(nm_error "${CHANGE_OUT}")"
        return 1
    fi
    sync -- "${MANIFEST}" 2>/dev/null || :
}

new_uuid() {
    local u=""
    { read -r u < "${UUID_FILE}"; } 2>/dev/null
    [[ "${u}" =~ ${UUID_RE} ]] || return 1
    printf '%s' "${u,,}"
}

# Replaced by rename, so the route hook never reads a partial file.
write_key_file() {
    local content="$1" tmp line
    if [[ -f "${KEY_FILE}" && "$(cat "${KEY_FILE}" 2>/dev/null)" == "${content}" ]]; then
        return 0
    fi
    [[ -d "${NET_DIR}" ]] || return 0
    if (( DRY_RUN )); then
        printf '  + write %s\n' "${KEY_FILE}"
        while IFS= read -r line; do printf '      %s\n' "${line}"; done <<<"${content}"
        return 0
    fi
    tmp="${NET_DIR}/.network.tmp"
    if change tee "${tmp}" <<<"${content}" && change chmod 0644 "${tmp}" && change mv -f "${tmp}" "${KEY_FILE}"; then
        return 0
    fi
    err "network  ${KEY_FILE} not written: $(nm_error "${CHANGE_OUT}")"
    change rm -f "${tmp}"
    return 1
}

save_key_file() {
    local subnet="$1" iface="$2" address="$3" g30_uuid g30_origin direct_uuid direct_origin
    resolve_profile "${G30_NAME}"
    g30_uuid="${P_UUID}"
    g30_origin="${P_ORIGIN}"
    if [[ -n "${PLANNED[${G30_NAME}]:-}" ]]; then g30_uuid="<new-uuid>"; g30_origin=created; fi
    resolve_profile "${DIRECT_NAME}"
    direct_uuid="${P_UUID}"
    direct_origin="${P_ORIGIN}"
    if [[ -n "${PLANNED[${DIRECT_NAME}]:-}" ]]; then direct_uuid="<new-uuid>"; direct_origin=created; fi
    write_key_file "# Camera network profiles of skydroid_bridge; read by the camera route hook and the switch permission.
FORMAT=1
INTERFACE=${iface}
SUBNET=${subnet}
DIRECT_ADDRESS=${address}
G30_UUID=${g30_uuid}
G30_ORIGIN=${g30_origin}
DIRECT_UUID=${direct_uuid}
DIRECT_ORIGIN=${direct_origin}"
}

lock_net_dir() {
    (( DRY_RUN )) && return 0
    [[ -d "${NET_DIR}" ]] || return 0
    exec 9<"${NET_DIR}" || return 0
    if ! flock -w 30 9; then
        err "network  another profile change holds ${NET_DIR}. Run the command again."
        return 1
    fi
}

# Returns 0 when this shell's SSH session arrives on port $1.
ssh_on_port() {
    local port="$1" local_addr addrs
    [[ -n "${SSH_CONNECTION:-}" && -n "${port}" ]] || return 1
    read -r _ _ local_addr _ <<<"${SSH_CONNECTION}"
    [[ -n "${local_addr}" ]] || return 1
    addrs="$("${IPCMD}" -o addr show dev "${port}" 2>/dev/null)" || return 1
    awk -v a="${local_addr}" '{ for (i = 1; i < NF; i++) if ($i == "inet" || $i == "inet6") { split($(i + 1), p, "/"); if (p[1] == a) f = 1 } }
        END { exit !f }' <<<"${addrs}"
}

# Returns 0 when the requester reaches this host over port $1: the --client address of the core, else this SSH session.
requester_on_port() {
    local dev
    [[ -n "$1" ]] || return 1
    if [[ -n "${OPT_CLIENT}" ]]; then
        dev="$("${IPCMD}" -4 route get "${OPT_CLIENT}" 2>/dev/null |
            awk '{ for (i = 1; i < NF; i++) if ($i == "dev") { print $(i + 1); exit } }')"
        [[ "${dev}" == "$1" ]] && return 0
    fi
    ssh_on_port "$1"
}

requester_refused() {
    if [[ -n "${OPT_CLIENT}" ]]; then
        err "network  refused - client ${OPT_CLIENT} reaches this host over $1. Connect over another interface, or pass --force."
    else
        err "network  refused - this SSH session runs over $1. Connect over another interface, or pass --force."
    fi
}

# Prints one nmcli fix per rule a created profile meets and profile $1 (props loaded) breaks.
profile_faults() {
    local uuid="$1"
    [[ "${PROP[connection.autoconnect]:-}" == no ]] \
        || printf 'sudo nmcli connection modify uuid %s connection.autoconnect no\n' "${uuid}"
    [[ "${PROP[ipv4.never-default]:-}" == yes ]] \
        || printf 'sudo nmcli connection modify uuid %s ipv4.never-default yes\n' "${uuid}"
    [[ -z "${PROP[connection.secondaries]:-}" ]] \
        || printf 'sudo nmcli connection modify uuid %s connection.secondaries ""\n' "${uuid}"
    [[ -n "${PROP[connection.interface-name]:-}" ]] \
        || printf 'sudo nmcli connection modify uuid %s connection.interface-name <port>\n' "${uuid}"
    return 0
}

port_address() {
    [[ -n "$1" ]] || return 0
    "${IPCMD}" -o -4 addr show dev "$1" 2>/dev/null |
        awk '{ for (i = 1; i < NF; i++) if ($i == "inet") { print $(i + 1); exit } }'
}

# Prints the next hop of the route to subnet $1 on port $2, "the port" for an on-link route, nothing when absent.
camera_route() {
    "${IPCMD}" -4 route show "$1" dev "$2" 2>/dev/null |
        awk 'NF { for (i = 1; i < NF; i++) if ($i == "via") { print $(i + 1); exit } print "the port"; exit }'
}

dhcp_router() {
    "${NMCLI}" -t -f DHCP4 connection show uuid "$1" 2>/dev/null |
        awk -F'routers = ' 'NF > 1 { split($2, r, " "); print r[1]; exit }'
}

applies_note() {
    if is_up "$1"; then printf ', applies at the next up'; fi
}

# Prints the route list with destination $2 replaced by $3; fails when no route has destination $2.
replace_route_dest() {
    local entry dest out=() hit=0 parts=() joined
    IFS=',' read -r -a parts <<<"$1"
    for entry in "${parts[@]}"; do
        entry="${entry#"${entry%%[![:space:]]*}"}"
        entry="${entry%"${entry##*[![:space:]]}"}"
        [[ -n "${entry}" ]] || continue
        dest="${entry%%[[:space:]]*}"
        if [[ "${dest}" == "$2" ]]; then
            entry="$3${entry#"${dest}"}"
            hit=1
        fi
        out+=("${entry}")
    done
    (( hit )) || return 1
    joined="$(printf '%s, ' "${out[@]}")"
    printf '%s' "${joined%, }"
}

add_profile() {
    local name="$1" port="$2" subnet="$3" address="$4" argv uuid
    if ! uuid="$(new_uuid)"; then
        err "network  ${name} not created: no UUID from ${UUID_FILE}"
        return 1
    fi
    # The pending record is written first, so a cut between the add and the created record still marks the profile as created.
    record nm "${name}" pending "${uuid}" || return 1
    argv=(connection add type ethernet con-name "${name}" ifname "${port}" connection.uuid "${uuid}" connection.autoconnect no)
    if [[ "${name}" == "${G30_NAME}" ]]; then
        argv+=(ipv4.method auto)
    else
        argv+=(ipv4.method manual ipv4.addresses "${address}")
    fi
    argv+=(ipv4.never-default yes ipv4.ignore-auto-dns yes ipv4.may-fail yes ipv6.method disabled ethernet.mtu "${PROFILE_MTU}")
    if ! change "${NMCLI}" "${argv[@]}"; then
        err "network  ${name} not created: $(nm_error "${CHANGE_OUT}")"
        return 1
    fi
    if (( DRY_RUN )); then
        PLANNED["${name}"]=1
        record nm "${name}" created "${uuid}"
        return 0
    fi
    read_connections || return 1
    resolve_profile "${name}"
    if [[ -z "${P_UUID}" ]]; then
        err "network  ${name} created but absent from the connection list. Run ${SELF} list."
        return 1
    fi
    record nm "${name}" created "${P_UUID}" || return 1
    if [[ "${name}" == "${G30_NAME}" ]]; then
        ok "network  ${name} created on ${port}, DHCP, camera subnet ${subnet} through the controller"
    else
        ok "network  ${name} created on ${port}, ${address}"
    fi
}

# A created profile is reset to the rules; an adopted one is reported with its fix and left as found.
keep_profile() {
    local name="$1" u fixes=()
    read_props "${P_UUID}" || return 1
    if [[ "${P_ORIGIN}" == created ]]; then
        [[ "${PROP[connection.autoconnect]:-}" == no ]] || fixes+=(connection.autoconnect no)
        [[ "${PROP[ipv4.never-default]:-}" == yes ]] || fixes+=(ipv4.never-default yes)
        if (( ${#fixes[@]} == 0 )); then
            ok "network  ${name} present"
        elif nm_change modify "${P_UUID}" "${fixes[@]}"; then
            warn "network  ${name} reset to start on request, without the default route"
        else
            err "network  ${name} not reset: $(nm_error "${CHANGE_OUT}")"
            return 1
        fi
    else
        if [[ "${P_ORIGIN}" == unrecorded ]]; then
            record nm "${name}" adopted "${P_UUID}" || return 1
        fi
        warn "network  ${name} present before the install, kept as found"
        if [[ "${PROP[connection.autoconnect]:-}" == yes ]]; then
            warn "network  ${name} starts at boot"
            fix "sudo nmcli connection modify uuid ${P_UUID} connection.autoconnect no"
        fi
        if takes_default_route; then
            warn "network  ${name} takes the default route"
            fix "sudo nmcli connection modify uuid ${P_UUID} ipv4.never-default yes"
        fi
    fi
    for u in "${P_OTHERS[@]}"; do
        warn "network  ${name} also names connection ${u}, left unmanaged"
        fix "sudo nmcli connection delete uuid ${u}"
    done
    return 0
}

cmd_create() {
    local subnet port address iface name rc=0 missing=0 u
    parse_opts "--interface" "$@" || return 2
    if [[ -n "${OPT_INTERFACE}" ]]; then check_port "${OPT_INTERFACE}" || return 2; fi
    if ! nm_running; then
        skip "network  NetworkManager not running"
        return 0
    fi
    read_connections || return 1
    load_key_file
    lock_net_dir || return 4
    subnet="$(configured_subnet)"
    address="$(configured_address "${subnet}")"
    port="${OPT_INTERFACE}"
    if [[ -z "${port}" && -n "${KEY[INTERFACE]:-}" ]] && is_wired_port "${KEY[INTERFACE]}"; then
        port="${KEY[INTERFACE]}"
    fi
    [[ -n "${port}" ]] || port="$(wired_ports | head -n 1)"
    for name in "${G30_NAME}" "${DIRECT_NAME}"; do
        resolve_profile "${name}"
        if (( P_COUNT == 0 )); then
            if [[ -z "${port}" ]]; then
                missing=1
                continue
            fi
            add_profile "${name}" "${port}" "${subnet}" "${address}" || rc=1
        elif [[ -z "${P_UUID}" ]]; then
            warn "network  ${name} names ${P_COUNT} connections, none adopted: ${P_OTHERS[*]}"
            fix "keep one; delete each other one with sudo nmcli connection delete uuid <uuid>"
        else
            keep_profile "${name}" || rc=1
        fi
    done
    (( missing )) && skip "network  no wired Ethernet port"
    iface="${port}"
    for name in "${DIRECT_NAME}" "${G30_NAME}"; do
        resolve_profile "${name}"
        [[ -n "${P_UUID}" ]] || continue
        read_props "${P_UUID}" || continue
        [[ -n "${PROP[connection.interface-name]:-}" ]] && iface="${PROP[connection.interface-name]}"
        if [[ "${name}" == "${DIRECT_NAME}" ]]; then
            u="$(first_address "${PROP[ipv4.addresses]:-}")"
            [[ -n "${u}" ]] && address="${u}"
        fi
    done
    save_key_file "${subnet}" "${iface}" "${address}" || rc=1
    return "${rc}"
}

# An adopted G30 profile reaches the camera subnet through its own static route, so a subnet change moves that route.
move_static_route() {
    local uuid="$1" old="$2" new="$3" name routes
    name="$(name_of "${uuid}")"
    read_props "${uuid}" || return 1
    if routes="$(replace_route_dest "${PROP[ipv4.routes]:-}" "${old}" "${new}")"; then
        if nm_change modify "${uuid}" ipv4.routes "${routes}"; then
            ok "network  ${name} route to ${new}$(applies_note "${uuid}")"
            return 0
        fi
        err "network  ${name} route unchanged: $(nm_error "${CHANGE_OUT}")"
        return 1
    fi
    warn "network  ${name} carries no route to ${new}"
    fix "sudo nmcli connection modify uuid ${uuid} +ipv4.routes \"${new} <controller-address>\""
    return 0
}

cmd_update() {
    local cur_subnet new_subnet cur_addr new_addr a g30_uuid direct_uuid uuid name iface rc=0 changed=0
    parse_opts "--interface --subnet --address" "$@" || return 2
    if [[ -z "${OPT_INTERFACE}${OPT_SUBNET}${OPT_ADDRESS}" ]]; then
        err "update  nothing to change. Pass --interface, --subnet or --address."
        return 2
    fi
    if [[ -n "${OPT_SUBNET}" ]] && ! valid_subnet "${OPT_SUBNET}"; then
        err "network  subnet ${OPT_SUBNET} invalid. Pass a private network such as ${DEFAULT_SUBNET}."
        return 2
    fi
    if [[ -n "${OPT_INTERFACE}" ]]; then check_port "${OPT_INTERFACE}" || return 2; fi
    require_nm || return 1
    read_connections || return 1
    load_key_file
    cur_subnet="$(configured_subnet)"
    new_subnet="${OPT_SUBNET:-${cur_subnet}}"
    resolve_profile "${G30_NAME}"
    refuse_ambiguous "${G30_NAME}" || return 4
    g30_uuid="${P_UUID}"
    resolve_profile "${DIRECT_NAME}"
    refuse_ambiguous "${DIRECT_NAME}" || return 4
    direct_uuid="${P_UUID}"
    cur_addr="$(configured_address "${cur_subnet}")"
    if [[ -n "${direct_uuid}" ]]; then
        read_props "${direct_uuid}" || return 1
        a="$(first_address "${PROP[ipv4.addresses]:-}")"
        [[ -n "${a}" ]] && cur_addr="${a}"
    fi
    new_addr="${cur_addr}"
    if [[ -n "${OPT_ADDRESS}" ]]; then
        if ! new_addr="$(normalize_address "${OPT_ADDRESS}" "${new_subnet}")"; then
            err "network  address ${OPT_ADDRESS} not a host address in the camera subnet ${new_subnet}. Pass one in ${new_subnet}."
            return 2
        fi
    elif [[ -n "${OPT_SUBNET}" ]] && ! new_addr="$(normalize_address "${cur_addr}" "${new_subnet}")"; then
        err "network  ${DIRECT_NAME} address ${cur_addr} outside the camera subnet ${new_subnet}. Pass --address with a host address in ${new_subnet}."
        return 2
    fi
    if [[ ! -d "${NET_DIR}" ]] && [[ "${new_subnet}" != "${cur_subnet}" || ( -z "${direct_uuid}" && "${new_addr}" != "${cur_addr}" ) ]]; then
        err "network  refused - ${NET_DIR} absent. Run ./install.sh, then run the command again."
        return 4
    fi
    lock_net_dir || return 4
    if [[ -n "${OPT_INTERFACE}" ]]; then
        for uuid in "${g30_uuid}" "${direct_uuid}"; do
            [[ -n "${uuid}" ]] || continue
            read_props "${uuid}" || { rc=1; continue; }
            [[ "${PROP[connection.interface-name]:-}" == "${OPT_INTERFACE}" ]] && continue
            name="$(name_of "${uuid}")"
            if nm_change modify "${uuid}" connection.interface-name "${OPT_INTERFACE}"; then
                ok "network  ${name} port ${OPT_INTERFACE}$(applies_note "${uuid}")"
                changed=1
            else
                err "network  ${name} port unchanged: $(nm_error "${CHANGE_OUT}")"
                rc=1
            fi
        done
    fi
    if [[ -n "${direct_uuid}" && "${new_addr}" != "${cur_addr}" ]]; then
        if nm_change modify "${direct_uuid}" ipv4.method manual ipv4.addresses "${new_addr}"; then
            ok "network  ${DIRECT_NAME} address ${new_addr}$(applies_note "${direct_uuid}")"
            changed=1
        else
            err "network  ${DIRECT_NAME} address unchanged: $(nm_error "${CHANGE_OUT}")"
            rc=1
        fi
    elif [[ -z "${direct_uuid}" && "${new_addr}" != "${cur_addr}" ]]; then
        ok "network  ${DIRECT_NAME} address ${new_addr}, applies at create"
        changed=1
    fi
    if [[ "${new_subnet}" != "${cur_subnet}" ]]; then
        if [[ -n "${g30_uuid}" && "$(recorded_origin "${g30_uuid}")" != created ]]; then
            move_static_route "${g30_uuid}" "${cur_subnet}" "${new_subnet}" || rc=1
        fi
        ok "network  camera subnet ${new_subnet}"
        changed=1
    fi
    iface="${OPT_INTERFACE:-${KEY[INTERFACE]:-}}"
    if [[ -z "${iface}" && -n "${g30_uuid}${direct_uuid}" ]]; then
        read_props "${g30_uuid:-${direct_uuid}}" && iface="${PROP[connection.interface-name]:-}"
    fi
    save_key_file "${new_subnet}" "${iface}" "${new_addr}" || rc=1
    (( changed || rc )) || ok "network  no change"
    return "${rc}"
}

cmd_list() {
    local subnet name state port method addr boot def origin uuid ports=() p active a_uuid a_name seen=" "
    parse_opts "--terse" "$@" || return 2
    require_nm || return 1
    read_connections || return 1
    load_key_file
    subnet="$(configured_subnet)"
    (( OPT_TERSE )) || printf '%-16s  %-9s  %-10s  %-24s  %-7s  %-13s  %-10s  %s\n' \
        profile state port IPv4 "at boot" "default route" origin uuid
    for name in "${G30_NAME}" "${DIRECT_NAME}"; do
        resolve_profile "${name}"
        if [[ -z "${P_UUID}" ]]; then
            state=absent
            (( P_COUNT > 1 )) && state="${P_COUNT}-names"
            if (( OPT_TERSE )); then
                printf 'profile\t%s\t\t%s\t%s\t\t\t\t\t\n' "${name}" "${state}" "${state}"
            else
                printf '%-16s  %s\n' "${name}" "${state}"
            fi
            continue
        fi
        uuid="${P_UUID}"
        origin="${P_ORIGIN}"
        read_props "${uuid}" || return 1
        port="${PROP[connection.interface-name]:-}"
        method="${PROP[ipv4.method]:-}"
        addr="$(first_address "${PROP[ipv4.addresses]:-}")"
        boot=no
        [[ "${PROP[connection.autoconnect]:-}" == yes ]] && boot=yes
        def=no
        takes_default_route && def=yes
        case "$(state_of "${uuid}")" in
            activated)    state=active ;;
            activating)   state=starting ;;
            deactivating) state=stopping ;;
            *)            state=inactive ;;
        esac
        if [[ "${state}" == active && "${method}" == auto ]]; then
            addr="$(port_address "$(dev_of "${uuid}")")"
        fi
        if [[ -n "${port}" && "${seen}" != *" ${port} "* ]]; then
            ports+=("${port}")
            seen+="${port} "
        fi
        if (( OPT_TERSE )); then
            printf 'profile\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' \
                "${name}" "${uuid}" "${origin}" "${state}" "${port}" "${method}" "${addr}" "${boot}" "${def}"
        else
            [[ "${method}" == auto ]] && addr="DHCP${addr:+ ${addr}}"
            printf '%-16s  %-9s  %-10s  %-24s  %-7s  %-13s  %-10s  %s\n' \
                "${name}" "${state}" "${port:-any}" "${addr:-${method}}" "${boot}" "${def}" "${origin}" "${uuid}"
        fi
    done
    for p in "${ports[@]}"; do
        a_uuid=""
        a_name=""
        if active="$(active_on_port "${p}")"; then
            a_uuid="${active%%$'\t'*}"
            a_name="${active#*$'\t'}"
        fi
        if (( OPT_TERSE )); then
            printf 'port\t%s\t%s\t%s\n' "${p}" "${a_uuid}" "${a_name}"
        elif [[ -n "${a_name}" ]]; then
            printf 'port %-11s  in use by %s\n' "${p}" "${a_name}"
        else
            printf 'port %-11s  free\n' "${p}"
        fi
    done
    if (( OPT_TERSE )); then
        printf 'subnet\t%s\n' "${subnet}"
    else
        printf 'camera subnet     %s\n' "${subnet}"
    fi
}

# Resolves profile $1 for up and down; sets P_UUID or prints why not.
target_profile() {
    require_nm || return 1
    read_connections || return 1
    resolve_profile "$1"
    if (( P_COUNT == 0 )); then
        err "network  ${1} absent. Run ${SELF} create."
        return 1
    fi
    refuse_ambiguous "$1" || return 4
}

report_up() {
    local name="$1" uuid="$2" port="$3" before="$4" dev addr route="" i tail="" subnet origin router
    read_connections || return 1
    dev="$(dev_of "${uuid}")"
    dev="${dev:-${port}}"
    addr="$(port_address "${dev}")"
    [[ -n "${before}" && "${before}" != "${name}" ]] && tail=", replaced ${before}"
    if [[ "${name}" == "${DIRECT_NAME}" ]]; then
        ok "network  ${name} up on ${dev}, ${addr:-no IPv4 address}${tail}"
        return 0
    fi
    subnet="$(configured_subnet)"
    for (( i = 0; i <= ROUTE_WAIT_S * 2; i++ )); do
        route="$(camera_route "${subnet}" "${dev}")"
        [[ -n "${route}" ]] && break
        (( i < ROUTE_WAIT_S * 2 )) && sleep 0.5
    done
    if [[ -n "${route}" ]]; then
        ok "network  ${name} up on ${dev}, ${addr:-no IPv4 address}, camera subnet ${subnet} via ${route}${tail}"
        return 0
    fi
    warn "network  ${name} up on ${dev}, ${addr:-no IPv4 address}, no route to ${subnet} after ${ROUTE_WAIT_S} s${tail}"
    origin="$(recorded_origin "${uuid}")"
    if [[ "${origin}" == created && ! -e "${ROUTE_HOOK}" ]]; then
        fix "run ./install.sh to install the camera route hook"
    elif [[ "${origin}" == created ]]; then
        fix "read the camera route lines with journalctl -b -u NetworkManager-dispatcher"
    else
        router="$(dhcp_router "${uuid}")"
        fix "sudo nmcli connection modify uuid ${uuid} +ipv4.routes \"${subnet} ${router:-<controller-address>}\""
    fi
    return 0
}

cmd_up() {
    local name uuid port before="" f faults=()
    parse_opts "profile --force --client" "$@" || return 2
    name="${OPT_PROFILE}"
    target_profile "${name}" || return
    uuid="${P_UUID}"
    read_props "${uuid}" || return 1
    port="${PROP[connection.interface-name]:-}"
    if [[ "$(state_of "${uuid}")" == activated ]]; then
        ok "network  ${name} already up on $(dev_of "${uuid}")"
        return 0
    fi
    mapfile -t faults < <(profile_faults "${uuid}")
    if (( ${#faults[@]} )); then
        err "network  ${name} refused - it starts at boot, takes the default route, brings up other connections or has no port."
        for f in "${faults[@]}"; do fix "${f}"; done
        return 4
    fi
    if (( ! OPT_FORCE )) && requester_on_port "${port}"; then
        requester_refused "${port}"
        return 4
    fi
    if before="$(active_on_port "${port}")"; then before="${before#*$'\t'}"; fi
    if ! nm_change up "${uuid}"; then
        err "network  ${name} up failed: $(nm_error "${CHANGE_OUT}")"
        return 1
    fi
    (( DRY_RUN )) && return 0
    report_up "${name}" "${uuid}" "${port}" "${before}"
}

cmd_down() {
    local name uuid dev
    parse_opts "profile --force --client" "$@" || return 2
    name="${OPT_PROFILE}"
    target_profile "${name}" || return
    uuid="${P_UUID}"
    if ! is_up "${uuid}"; then
        ok "network  ${name} inactive"
        return 0
    fi
    dev="$(dev_of "${uuid}")"
    if (( ! OPT_FORCE )) && requester_on_port "${dev}"; then
        requester_refused "${dev}"
        return 4
    fi
    if ! nm_change down "${uuid}"; then
        err "network  ${name} down failed: $(nm_error "${CHANGE_OUT}")"
        return 1
    fi
    (( DRY_RUN )) && return 0
    ok "network  ${name} down on ${dev}"
}

cmd_delete() {
    local uuid name now origin dev subnet rc=0
    parse_opts "" "$@" || return 2
    if [[ ! -f "${MANIFEST}" ]]; then
        ok "network  no install record; profiles kept"
        return 0
    fi
    if ! nm_running; then
        err "network  NetworkManager not running; profiles kept. Start NetworkManager, then run the command again."
        return 1
    fi
    read_connections || return 1
    lock_net_dir || return 4
    while IFS=$'\t' read -r name uuid; do
        [[ "${uuid}" =~ ${UUID_RE} ]] || continue
        now="$(name_of "${uuid}")"
        origin="$(recorded_origin "${uuid}")"
        if [[ -z "${now}" ]]; then
            ok "network  ${name} absent"
        elif [[ "${origin}" != created ]]; then
            ok "network  ${name} kept, present before the install"
        elif [[ "${now}" != "${G30_NAME}" && "${now}" != "${DIRECT_NAME}" ]]; then
            warn "network  connection ${uuid} renamed to $(unescape "${now}"), kept"
        else
            dev="$(dev_of "${uuid}")"
            if is_up "${uuid}" && ssh_on_port "${dev}"; then
                warn "network  ${name} kept, carries this SSH session on ${dev}"
                fix "connect over another interface, then run sudo nmcli connection delete uuid ${uuid}"
                rc=1
            elif nm_change delete "${uuid}"; then
                (( DRY_RUN )) || ok "network  ${name} deleted"
            else
                err "network  ${name} not deleted: $(nm_error "${CHANGE_OUT}")"
                rc=1
            fi
        fi
    done < <(awk -F'\t' -v g="${G30_NAME}" -v d="${DIRECT_NAME}" \
        '$1 == "nm" && NF >= 4 && ($2 == g || $2 == d) && !seen[$4]++ { print $2 "\t" $4 }' "${MANIFEST}")
    if [[ -f "${KEY_FILE}" ]] && (( ! DRY_RUN )); then
        load_key_file
        read_connections || return 1
        subnet="$(configured_subnet)"
        save_key_file "${subnet}" "${KEY[INTERFACE]:-}" "$(configured_address "${subnet}")" || rc=1
    fi
    return "${rc}"
}

# Sets the web UI socket addresses, http and https on one bind, through a drop-in that clears the packaged ListenStream first.
cmd_web_listen() {
    local bind="${1:-}" port="${2:-}" tmp content tls
    if (( $# != 2 )); then
        err "argument  web-listen takes <bind> <port>. Run ${SELF} --help."
        return 2
    fi
    if ! valid_ip "${bind}"; then
        err "web.bind  ${bind} refused - not an IPv4 address. Use 0.0.0.0 or one address of this host."
        return 2
    fi
    if [[ ! "${port}" =~ ^[1-9][0-9]{0,4}$ ]] || (( port > 65535 )); then
        err "web.port  ${port} refused - outside 1 to 65535. Set Web page port in that range."
        return 2
    fi
    # Under SKYDROID_ROOT the script runs without sudo, so the real systemctl would act on this host.
    if [[ -n "${ROOT}" && -z "${SKYDROID_SYSTEMCTL:-}" ]]; then
        err "web  refused - SKYDROID_ROOT set without SKYDROID_SYSTEMCTL. Set SKYDROID_SYSTEMCTL to the systemctl override."
        return 4
    fi
    # The second Listen of the unit is the https port; the drop-in clears both, so it writes both.
    tls="$("${SYSTEMCTL}" show -p Listen --value skydroid_webui.socket 2>/dev/null | sed -n '2{s/ .*//;s/.*://;p}')"
    [[ "${tls}" =~ ^[1-9][0-9]{0,4}$ ]] || tls=8782
    if (( port == tls )); then
        err "web.port  ${port} refused - the https port of skydroid_webui.socket."
        return 2
    fi
    content="$(printf '[Socket]\nListenStream=\nListenStream=%s:%s\nListenStream=%s:%s' \
        "${bind}" "${port}" "${bind}" "${tls}")"
    if [[ -f "${WEB_DROPIN_DIR}/listen.conf" && "$(cat "${WEB_DROPIN_DIR}/listen.conf" 2>/dev/null)" == "${content}" ]]; then
        ok "web  listening on ${bind}:${port}"
        return 0
    fi
    tmp="${WEB_DROPIN_DIR}/.listen.conf.tmp"
    if ! { [[ -d "${WEB_DROPIN_DIR}" ]] || change mkdir -p -m 0755 "${WEB_DROPIN_DIR}"; } \
        || ! change tee "${tmp}" <<<"${content}" || ! change chmod 0644 "${tmp}" \
        || ! change mv -f "${tmp}" "${WEB_DROPIN_DIR}/listen.conf"; then
        err "web  ${WEB_DROPIN_DIR}/listen.conf not written: $(nm_error "${CHANGE_OUT}")"
        (( DRY_RUN )) || change rm -f "${tmp}"
        return 1
    fi
    if ! change "${SYSTEMCTL}" daemon-reload || ! change "${SYSTEMCTL}" stop skydroid_webui.service \
        || ! change "${SYSTEMCTL}" restart skydroid_webui.socket; then
        err "web  skydroid_webui.socket not restarted: $(nm_error "${CHANGE_OUT}")"
        fix "sudo systemctl restart skydroid_webui.socket"
        return 1
    fi
    (( DRY_RUN )) || ok "web  listening on ${bind}:${port}"
}

# Runs as root for any caller, so only a .conf in /etc/mavlink-router or the file of a root mavlink-routerd is accepted.
cmd_router_write() {
    local out rc
    if (( $# != 2 )); then
        err "argument  router-write takes <file> <staged-file>. Run ${SELF} --help."
        return 2
    fi
    if (( EUID != 0 )) && [[ -z "${ROOT}" ]]; then
        err "router  refused - not root. Run sudo ${SELF} router-write $1 $2."
        return 4
    fi
    out="$(python3 -I - "$1" "$2" "${ROOT}" "${DRY_RUN}" "${SUDO_UID:-}" 2>&1 << 'PY'
import errno
import os
import re
import stat
import sys
import tempfile

target, staged, root, dry, sudo_uid = sys.argv[1:6]
owner = 0 if not root else os.geteuid()
conf_dir = root + '/etc/mavlink-router'
proc = root + '/proc' if root else '/proc'
kinds = ('general', 'uartendpoint', 'udpendpoint', 'tcpendpoint')
header = re.compile(r'\s*\[\s*([A-Za-z]+)(?:\s+([^\]]*?))?\s*\]\s*$')
key = re.compile(r'\s*([A-Za-z][A-Za-z0-9_]*)\s*=\s*(.*?)\s*$')
MAX_BYTES = 1 << 20


def refuse(text, code=4):
    print(text)
    sys.exit(code)


def running_files():
    out = set()
    try:
        pids = [p for p in os.listdir(proc) if p.isdigit()]
    except OSError:
        return out
    for pid in pids:
        base = f'{proc}/{pid}'
        try:
            with open(f'{base}/comm') as f:
                if f.read().strip() != 'mavlink-routerd':
                    continue
            with open(f'{base}/status') as f:
                uid = next((ln.split()[1] for ln in f if ln.startswith('Uid:')), None)
            with open(f'{base}/cmdline', 'rb') as f:
                args = [a.decode('utf-8', 'replace') for a in f.read().split(b'\0') if a]
        except OSError:
            continue
        if uid != str(owner):
            continue
        conf = None
        for i, a in enumerate(args[1:], 1):
            if a in ('-c', '--conf-file') and i + 1 < len(args):
                conf = args[i + 1]
            elif a.startswith('--conf-file='):
                conf = a.split('=', 1)[1]
            elif a.startswith('-c') and len(a) > 2:
                conf = a[2:]
        if conf is None:
            try:
                with open(f'{base}/environ', 'rb') as f:
                    env = dict(e.decode('utf-8', 'replace').split('=', 1) for e in f.read().split(b'\0') if b'=' in e)
                conf = env.get('MAVLINK_ROUTERD_CONF_FILE')
            except OSError:
                pass
        if conf is None:
            conf = '/etc/mavlink-router/main.conf'
        if conf.startswith('/'):
            out.add(root + conf if root else conf)
    return out


folder, name = os.path.split(target)
if not target.startswith('/') or os.path.normpath(target) != target or not name:
    refuse(f'router  {target} refused - not an absolute path. Pass the full path of the router file.', 2)
in_conf_dir = folder == conf_dir and re.fullmatch(r'[A-Za-z0-9._-]+\.conf', name) is not None
if not in_conf_dir and target not in running_files():
    refuse(f'router  {target} refused - not a system router file. '
           f'Pass a .conf file in {conf_dir} or the file of the mavlink-routerd that runs as root.')
try:
    st = os.lstat(folder)
except OSError:
    refuse(f'router  {target} refused - {folder} absent. Create {folder} first.')
if os.path.realpath(folder) != folder or not stat.S_ISDIR(st.st_mode) or st.st_uid != owner \
        or st.st_mode & 0o022:
    refuse(f'router  {target} refused - {folder} is a link, not a directory of root, or writable by a user other than root. Make {folder} a directory of root, mode 0755.')
mode, uid, gid = 0o644, owner, None
try:
    tst = os.lstat(target)
except FileNotFoundError:
    tst = None
if tst is not None:
    if not stat.S_ISREG(tst.st_mode) or tst.st_uid != owner:
        refuse(f'router  {target} refused - not a regular file of root. Replace {target} with a regular file of root.')
    mode, uid, gid = stat.S_IMODE(tst.st_mode), tst.st_uid, tst.st_gid
try:
    fd = os.open(staged, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
except OSError as e:
    refuse(f'router  {staged} refused - ' + ('a link. Pass the file the link points to.' if e.errno == errno.ELOOP else f'{e.strerror or e}.'))
with os.fdopen(fd, 'rb') as f:
    sst = os.fstat(f.fileno())
    want = int(sudo_uid) if sudo_uid.isdigit() else (os.geteuid() if root else None)
    if not stat.S_ISREG(sst.st_mode) or (want is not None and sst.st_uid != want):
        refuse(f'router  {staged} refused - not a regular file of the caller. Pass a regular file the caller owns.')
    if sst.st_size > MAX_BYTES:
        refuse(f'router  {staged} refused - {sst.st_size} bytes, limit {MAX_BYTES}.')
    data = f.read(MAX_BYTES + 1)
try:
    text = data.decode('utf-8')
except UnicodeDecodeError:
    refuse(f'router  {staged} refused - not UTF-8 text.')
section = None
for n, line in enumerate(text.splitlines(), 1):
    if any(ord(c) < 32 and c not in '\t\r' or ord(c) == 127 for c in line):
        refuse(f'router  {staged} refused - line {n} contains a control character.')
    s = line.strip()
    if not s or s.startswith(('#', ';')):
        continue
    m = header.match(line)
    if m:
        if m.group(1).lower() not in kinds:
            refuse(f'router  {staged} refused - line {n} names section {m.group(1)}, '
                   'expected General, UartEndpoint, UdpEndpoint or TcpEndpoint.')
        section = m.group(1)
        continue
    if section is None or not key.match(line):
        refuse(f'router  {staged} refused - line {n} is not a section header or key = value.')
if dry == '1':
    print(f'  + write {target} {mode:04o}' + (f', previous file kept as {name}.bak' if tst is not None else ''))
    sys.exit(0)
try:
    if tst is not None:
        fd, tmp = tempfile.mkstemp(prefix=f'.{name}.bak.', dir=folder)
        with open(target, 'rb') as src, os.fdopen(fd, 'wb') as dst:
            dst.write(src.read())
            dst.flush()
            os.fsync(dst.fileno())
        os.chmod(tmp, mode)
        os.replace(tmp, target + '.bak')
    fd, tmp = tempfile.mkstemp(prefix=f'.{name}.', dir=folder)
    with os.fdopen(fd, 'wb') as dst:
        dst.write(data)
        dst.flush()
        os.fsync(dst.fileno())
    os.chmod(tmp, mode)
    if gid is not None and os.geteuid() == 0:
        os.chown(tmp, uid, gid)
    os.replace(tmp, target)
    dfd = os.open(folder, os.O_RDONLY)
    try:
        os.fsync(dfd)
    finally:
        os.close(dfd)
except OSError as e:
    refuse(f'router  {target} not written: {e.strerror or e}', 1)
print(f'router  {target} written, previous file kept as {name}.bak' if tst is not None else f'router  {target} written')
PY
)"
    rc=$?
    case "${rc}" in
        0) if (( DRY_RUN )); then printf '%s\n' "${out}"; else ok "${out}"; fi ;;
        *) err "${out}" ;;
    esac
    return "${rc}"
}

main() {
    local args=() cmd
    while (( $# )); do
        case "$1" in
            --dry-run) DRY_RUN=1 ;;
            -h|--help) usage; return 0 ;;
            *) args+=("$1") ;;
        esac
        shift
    done
    if (( ${#args[@]} == 0 )); then
        usage >&2
        return 2
    fi
    cmd="${args[0]}"
    args=("${args[@]:1}")
    check_overrides || return 4
    case "${cmd}" in
        create|update|list|up|down|delete) "cmd_${cmd}" "${args[@]}" ;;
        web-listen) cmd_web_listen "${args[@]}" ;;
        router-write) cmd_router_write "${args[@]}" ;;
        *) err "command  ${cmd} unknown. Run ${SELF} --help."; return 2 ;;
    esac
}

[[ "${BASH_SOURCE[0]}" == "$0" ]] && { main "$@"; exit $?; }
