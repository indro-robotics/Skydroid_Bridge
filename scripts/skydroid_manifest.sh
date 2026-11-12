#!/bin/bash
# This library records what install.sh changes on the host and plans what uninstall.sh removes.
# Run directly, it answers read-only queries (--help).

MANIFEST_FORMAT=1
MANIFEST_BLOCK_BEGIN='# BEGIN SKYDROID SETUP'
MANIFEST_BLOCK_END='# END SKYDROID SETUP'
MANIFEST_GUARD_MARK='# SKYDROID SETUP'
# An open transaction resolves through the window from its start to the start of the run that finds it.
_SDM_RUN_START="${_SDM_RUN_START:-$(date +%Y-%m-%dT%H:%M:%S)}"

# Fields after the kind, in order; a record carries every field, "-" for none, then the terminator field ".".
declare -gA _SDM_FIELDS=(
    [meta]="key value"
    [apt]="package origin version class prior cause mark"
    [pip]="name origin version"
    [txn]="start origin end"
    [file]="path origin"
    [dir]="path origin"
    [link]="path origin target"
    [unit]="name origin scope"
    [block]="file origin begin end"
    [nm]="id origin uuid"
    [setting]="name origin"
)
# Fields a caller passes at least; the rest default to "-".
declare -gA _SDM_NEED=([meta]=2 [apt]=6 [pip]=3 [txn]=2 [file]=2 [dir]=2 [link]=3 [unit]=3 [block]=3 [nm]=3 [setting]=2)
declare -gA _SDM_ORIGINS=(
    [apt]="preexisting pending added"
    [pip]="preexisting pending added"
    [txn]="open closed"
    [file]="pending created preexisting legacy"
    [dir]="pending created preexisting"
    [link]="pending created"
    [unit]="pending created legacy"
    [block]="pending added"
    [nm]="pending created adopted"
    [setting]="pending enabled created preexisting"
)
declare -gA _SDM_PLANNED
_SDM_STAMP_RE='^[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}$'
_SDM_UUID_RE='^[0-9A-Fa-f]{8}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{12}$'

# Loads one dpkg table line (name, status, version, provides) under source src.
# shellcheck disable=SC2016
_SDM_AWK_DPKG='
function dpkg_line(src,    n, i, p, a) {
    if (NF < 2) return
    names[src, $1] = 1
    if ($2 != "config-files" && $2 != "not-installed") {
        inst[src, $1] = 1
        ver[src, $1] = $3
        n = split($4, a, ",")
        for (i = 1; i <= n; i++) {
            p = a[i]
            sub(/^ +/, "", p)
            sub(/[ (].*$/, "", p)
            if (p != "" && !((src, p) in prov)) prov[src, p] = $1
        }
    } else if ($2 == "config-files" && !((src, $1) in inst)) {
        cf[src, $1] = 1
        ver[src, $1] = $3
    }
}
function state(src, p) {
    if ((src, p) in inst) return "installed" OFS ver[src, p]
    if ((src, p) in prov) return "provided" OFS prov[src, p]
    if ((src, p) in cf) return "config-files" OFS ver[src, p]
    return "absent" OFS "-"
}
function ex_line() {
    if ($0 ~ /^Package: /) ex_pkg = substr($0, 10)
    else if ($0 ~ /^Auto-Installed: *1/) auto[ex_pkg] = 1
}
'

# A line without the terminator is torn and ignored.
# shellcheck disable=SC2016
_SDM_AWK_VALID='
BEGIN {
    FS = "\t"
    n = split(spec, s, " ")
    for (i = 1; i <= n; i++) {
        split(s[i], kv, "=")
        split(kv[2], co, ":")
        need[kv[1]] = co[1] + 0
        m = split(co[2], o, ",")
        for (j = 1; j <= m; j++) ok[kv[1], o[j]] = 1
    }
    nk = split(kinds, kk, " ")
    for (i = 1; i <= nk; i++) want[kk[i]] = 1
}
!($1 in need) || $NF != "." { next }
{ for (i = 2; i <= need[$1] + 1; i++) if (i >= NF || $i == "") next }
$1 != "meta" && !(($1, $3) in ok) { next }
nk == 0 || ($1 in want)
'

# A package new since the snapshot counts as added only when dpkg logged it installed inside the latest open window.
# shellcheck disable=SC2016
_SDM_AWK_RESOLVE='
function in_window(list, s, e,    n, i, a) {
    n = split(list, a, " ")
    for (i = 1; i <= n; i++) if (a[i] >= s && a[i] <= e) return 1
    return 0
}
BEGIN { FS = OFS = "\t" }
src == "ex" { ex_line(); next }
src == "dl" {
    split($0, w, " ")
    if (w[3] == "status" && w[4] == "installed") { p = w[5]; sub(/:.*$/, "", p); stamps[p] = stamps[p] " " w[1] "T" w[2] }
    next
}
NF < 2 { next }
src == "td" || src == "ld" { dpkg_line(src); next }
src == "m" && $1 == "txn" {
    if ($3 == "closed") { closed[$2] = 1; delete open[$2] }
    else if (!($2 in closed)) open[$2] = 1
    next
}
src == "m" && $1 == "apt" {
    if ($3 == "pending") req[$2] = $4
    else recorded[$2] = 1
}
END {
    s = ""
    for (x in open) if (x > s) s = x
    if (s == "") exit
    e = (s >= run_start) ? now : run_start
    if (s == td_start) {
        for (key in names) {
            split(key, kp, SUBSEP)
            if (kp[1] != "ld") continue
            p = kp[2]
            if (!(("ld", p) in inst) || (("td", p) in inst) || (p in recorded)) continue
            if (!in_window(stamps[p], s, e)) continue
            cause = ((p in req) && req[p] == s) ? "request" : "dependency"
            mark = ex_ok ? ((p in auto) ? "auto" : "manual") : ((cause == "request") ? "manual" : "auto")
            print "apt", p, "added", ver["ld", p], "-", ((("td", p) in cf) ? "config-files" : "absent"), cause, mark, "."
        }
    }
    for (x in open) print "txn", x, "closed", now, "."
}
'

# Plans one action per item; a preexisting or adopted record decides an item, so nothing present before is removed.
# shellcheck disable=SC2016
_SDM_AWK_FOLD='
function emit(k, action, rec) {
    if (nk == 0 || (k in want)) print action, rec
}
function with_origin(rec, o,    a, n, i, out) {
    n = split(rec, a, "\t")
    a[3] = o
    out = a[1]
    for (i = 2; i <= n; i++) out = out OFS a[i]
    return out
}
function item_id(k, f2, f4) {
    return (k == "unit" || k == "nm" || k == "block") ? f2 SUBSEP f4 : f2
}
function plan_apt(p,    a, b, r, mark) {
    if (("apt", p, "preexisting") in has) { emit("apt", "keep", first["apt", p, "preexisting"]); return }
    if (("bd", p) in inst) {
        split(last["apt", p], a, "\t")
        emit("apt", "keep", "apt" OFS p OFS "preexisting" OFS ver["bd", p] OFS a[5] OFS "installed" OFS "-" OFS "-" OFS ".")
        return
    }
    if (!(("apt", p, "added") in has) || !(("ld", p) in inst)) return
    r = first["apt", p, "added"]
    split(r, b, "\t")
    mark = (b[8] == "auto" || b[8] == "manual") ? b[8] : ((b[7] == "request") ? "manual" : "auto")
    if (b[5] != "application") emit("apt", "leave", r)
    else if (mark == "auto" && ex_ok && !(p in auto)) emit("apt", "manual", r)
    else emit("apt", (b[6] == "config-files") ? "remove" : "purge", r)
}
function plan_pip(n,    a, r, live) {
    if (("pip", n, "preexisting") in has) { emit("pip", "keep", first["pip", n, "preexisting"]); return }
    if (("bp", n) in pipv) { emit("pip", "keep", "pip" OFS n OFS "preexisting" OFS pipv["bp", n] OFS "."); return }
    r = last["pip", n]
    split(r, a, "\t")
    live = (("lp", n) in pipv) ? pipv["lp", n] : ""
    if (live == "" || (a[3] == "pending" && live != a[4])) return
    if (a[3] == "pending") r = with_origin(r, "added")
    if (live != a[4]) emit("pip", "changed", r OFS live)
    else emit("pip", "remove", r)
}
function plan_item(k, id,    a, o, r) {
    if (!((k, id) in owned)) {
        if ((k, id, "preexisting") in has) { emit(k, "keep", first[k, id, "preexisting"]); return }
        if ((k, id, "adopted") in has) { emit(k, "keep", first[k, id, "adopted"]); return }
    }
    r = last[k, id]
    split(r, a, "\t")
    o = a[3]
    if (o == "pending") {
        if (!((k, id) in present)) return
        o = (k == "block") ? "added" : ((k == "setting" && a[2] == "linger") ? "enabled" : "created")
        r = with_origin(r, o)
    }
    if ((k, id) in owned) emit(k, "remove", r)
    else if (k == "setting") emit(k, (o == "enabled") ? "remove" : "leave", r)
    else if (k == "file" && o == "legacy") emit(k, "keep", r)
    else if (k == "dir" && (a[2] == meta["home"] || a[2] == meta["workspace"])) emit(k, "keep", r)
    else if (k == "link" && ((k, id) in target) && target[k, id] != a[4]) emit(k, "keep", r)
    else emit(k, "remove", r)
}
BEGIN {
    FS = OFS = "\t"
    nk = split(kinds, kk, " ")
    for (i = 1; i <= nk; i++) want[kk[i]] = 1
}
src == "ex" { ex_line(); next }
NF < 2 { next }
src == "bd" || src == "ld" { dpkg_line(src); next }
src == "bp" || src == "lp" { pipv[src, $1] = $2; next }
src == "pr" { present[$1, item_id($1, $2, $3)] = 1; next }
src == "lt" { target["link", $2] = $3; next }
src == "ow" {
    id = item_id($1, $2, $4)
    if (!(($1, id) in owned)) { owned[$1, id] = $0; on++; okind[on] = $1; oid[on] = id }
    next
}
src == "m" && $1 == "meta" { meta[$2] = $3; next }
src == "m" && $1 == "txn" { next }
src == "m" {
    k = $1
    id = item_id(k, $2, $4)
    if (!((k, id) in seen)) { seen[k, id] = 1; cnt[k]++; item[k, cnt[k]] = id }
    has[k, id, $3] = 1
    if (!((k, id, $3) in first)) first[k, id, $3] = $0
    last[k, id] = $0
}
END {
    for (i = 1; i <= on; i++) {
        k = okind[i]
        id = oid[i]
        if (((k, id) in seen) || !((k, id) in present)) continue
        seen[k, id] = 1
        cnt[k]++
        item[k, cnt[k]] = id
        last[k, id] = owned[k, id]
    }
    n = split("unit file link nm block apt pip setting dir", order, " ")
    for (j = 1; j <= n; j++) {
        k = order[j]
        for (i = cnt[k] + 0; i >= 1; i--) {
            if (k == "apt") plan_apt(item[k, i])
            else if (k == "pip") plan_pip(item[k, i])
            else plan_item(k, item[k, i])
        }
    }
}
'

# Prints package, change, version and prior state for each package the transaction installed or removed.
# shellcheck disable=SC2016
_SDM_AWK_DIFF='
BEGIN { FS = OFS = "\t" }
NF < 2 { next }
src == "td" || src == "ld" { dpkg_line(src) }
END {
    for (key in names) {
        split(key, kp, SUBSEP)
        p = kp[2]
        if (kp[1] == "ld" && (("ld", p) in inst) && !(("td", p) in inst)) print p, "added", ver["ld", p], ((("td", p) in cf) ? "config-files" : "absent")
        else if (kp[1] == "td" && (("td", p) in inst) && !(("ld", p) in inst)) print p, "removed", "-", ver["td", p]
    }
}
'

# Same output as the diff, from the Inst lines of apt-get -s against the live table.
# shellcheck disable=SC2016
_SDM_AWK_SIM='
BEGIN { FS = OFS = "\t" }
src == "ld" { dpkg_line("ld"); next }
src == "sim" {
    n = split($0, a, " ")
    if (n < 3 || a[1] != "Inst" || a[3] ~ /^\[/) next
    nv = a[3]
    sub(/^\(/, "", nv)
    print a[2], "added", nv, ((("ld", a[2]) in cf) ? "config-files" : "absent")
}
'

_manifest_err() { printf 'manifest  %s\n' "$*" >&2; }
_manifest_dry() { [[ -n "${DRY_RUN:-}" && "${DRY_RUN}" != 0 ]]; }
_manifest_now() { date -u +%Y-%m-%dT%H:%M:%SZ; }
# dpkg.log stamps are local time, so transaction stamps are too.
_manifest_local_now() { date +%Y-%m-%dT%H:%M:%S; }
_manifest_join() { local IFS=$'\t'; printf '%s' "$*"; }
_manifest_cat() { [[ -r "$1" ]] && cat -- "$1"; return 0; }
_manifest_home() { printf '%s\n' "${SKYDROID_HOME:-${HOME}}"; }

_manifest_count() {
    if [[ -z "$1" ]]; then echo 0; else grep -c '' <<< "$1"; fi
}

# Run as root, a command override would execute a file the service user can write.
_manifest_overrides_ok() {
    local v
    (( EUID != 0 )) && return 0
    for v in SKYDROID_ROOT SKYDROID_HOME SKYDROID_STATE_DIR SKYDROID_MANIFEST_DIR SKYDROID_DPKG_QUERY SKYDROID_PIP SKYDROID_NMCLI; do
        if [[ -n "${!v:-}" ]]; then
            _manifest_err "refused - ${v} set while running as root. Unset it, or run as the service user."
            return 1
        fi
    done
}

# Splits a command override into the array _SDM_CMD: _manifest_cmd <override variable> <default command>.
_manifest_cmd() {
    local IFS=$' \t\n' value
    value="${!1:-}"
    _manifest_overrides_ok || return 1
    read -r -a _SDM_CMD <<< "${value:-$2}"
    (( ${#_SDM_CMD[@]} ))
}

# Succeeds when this user can write the path, or its nearest existing parent while the path does not exist.
_manifest_writable() {
    local p="$1"
    while [[ ! -e "${p}" && "${p}" == /*/* ]]; do p="${p%/*}"; done
    [[ -e "${p}" ]] || p=/
    [[ -w "${p}" ]]
}

# Runs a write as the owner of a manifest path: the caller's run or srun when defined, else directly or through sudo.
_manifest_owner_run() {
    local p="$1"
    shift
    if _manifest_writable "${p}"; then
        if declare -F run > /dev/null; then run "$@"; else "$@"; fi
    elif declare -F srun > /dev/null; then
        srun "$@"
    else
        sudo "$@"
    fi
}

# Prints a command the way the dry run shows it, once per run.
_manifest_show() {
    local p="$1" line
    shift
    _manifest_writable "${p}" || set -- sudo "$@"
    line="$(printf ' %q' "$@")"
    [[ -z "${_SDM_PLANNED["cmd${line}"]:-}" ]] || return 0
    _SDM_PLANNED["cmd${line}"]=1
    printf '  +%s\n' "${line}"
}

# Replaces a manifest file from stdin through a flushed temporary file in its directory: _manifest_put <path> <mode>.
_manifest_put() {
    local path="$1" mode="$2" dir tmp
    if _manifest_dry; then
        cat > /dev/null
        return 0
    fi
    dir="${path%/*}"
    tmp="${dir}/.${path##*/}.tmp.$$"
    if _manifest_owner_run "${dir}" tee -- "${tmp}" > /dev/null; then
        sync -- "${tmp}" 2> /dev/null
        if _manifest_owner_run "${dir}" chmod "${mode}" "${tmp}" < /dev/null \
            && _manifest_owner_run "${dir}" mv -f -- "${tmp}" "${path}" < /dev/null; then
            sync -- "${dir}" 2> /dev/null
            return 0
        fi
    fi
    _manifest_owner_run "${dir}" rm -f -- "${tmp}" < /dev/null
    return 1
}

_manifest_mkdir() {
    [[ ! -d "$1" ]] || return 0
    if _manifest_dry; then
        _manifest_show "$1" install -d -m 0755 "$1"
        return 0
    fi
    _manifest_owner_run "$1" install -d -m 0755 "$1" < /dev/null && return 0
    _manifest_err "$1 not created"
    return 1
}

# Succeeds for a file name of the manifest directory other than the manifest; rc 2 with one line on stderr otherwise.
_manifest_bare_name() {
    [[ -n "$1" && "$1" != */* && "$1" != . && "$1" != .. && "$1" != manifest ]] && return 0
    _manifest_err "file name ${1:-none} refused, expected a bare file name other than manifest"
    return 2
}

_manifest_spec() {
    local IFS=$' \t\n' k o out=""
    local -a names
    for k in "${!_SDM_FIELDS[@]}"; do
        read -r -a names <<< "${_SDM_FIELDS[${k}]}"
        o="${_SDM_ORIGINS[${k}]:-}"
        out+="${k}=${#names[@]}:${o// /,} "
    done
    printf '%s' "${out}"
}

_SDM_SPEC="$(_manifest_spec)"
_manifest_valid() { awk -v spec="${_SDM_SPEC}" -v kinds="$*" "${_SDM_AWK_VALID}"; }

_manifest_pip_name() {
    local n="${1,,}"
    n="${n//[._]/-}"
    while [[ "${n}" == *--* ]]; do n="${n//--/-}"; done
    printf '%s' "${n}"
}

# Prints an item name the way its record spells it: pip names normalized, trailing slashes off paths.
_manifest_norm_id() {
    local id="$2"
    case "$1" in
        pip) _manifest_pip_name "${id}" ;;
        file|dir|link|block)
            while [[ "${id}" == /?*/ ]]; do id="${id%/}"; done
            printf '%s' "${id}"
            ;;
        *) printf '%s' "${id}" ;;
    esac
}

_manifest_safe_path() {
    case "$1/" in */./*|*/../*|*//*) return 1 ;; esac
}

# Uninstall deletes a dir record as a tree, so it never names the root, a home or a top-level system folder.
_manifest_safe_dir() {
    local p="$1" root="${SKYDROID_ROOT:-}" slashes
    _manifest_safe_path "${p}" || return 1
    while [[ "${root}" == */ ]]; do root="${root%/}"; done
    [[ -z "${root}" || "${p}" != "${root}/"* ]] || p="${p#"${root}"}"
    # The shared skydroid_msgs prefix is the one folder of the install two levels below /.
    [[ "${p}" != /opt/skydroid_msgs ]] || return 0
    slashes="${p//[!\/]/}"
    (( ${#slashes} >= 3 ))
}

# Prints a checked record line with its terminator: _manifest_record <kind> <field>...; rc 2 with one line on stderr when refused.
_manifest_record() {
    local IFS=$' \t\n' kind="${1:-}" need f
    local -a names out=()
    shift || true
    if [[ ! "${kind}" =~ ^[a-z]+$ || -z "${_SDM_FIELDS[${kind}]:-}" ]]; then
        _manifest_err "record kind ${kind:-none} unknown"
        return 2
    fi
    read -r -a names <<< "${_SDM_FIELDS[${kind}]}"
    need="${_SDM_NEED[${kind}]}"
    if (( $# < need || $# > ${#names[@]} )); then
        _manifest_err "${kind} record  $# fields, expected ${need} to ${#names[@]}: ${names[*]}"
        return 2
    fi
    for f in "$@"; do
        if [[ "${f}" == *$'\t'* || "${f}" == *$'\n'* || "${f}" == . ]]; then
            _manifest_err "${kind} field with a tab, a line break or a lone dot refused"
            return 2
        fi
        out+=("${f:--}")
    done
    while (( ${#out[@]} < ${#names[@]} )); do out+=(-); done
    if [[ "${out[0]}" == - || "${out[1]}" == - ]]; then
        _manifest_err "${kind} record without ${names[0]} or ${names[1]}"
        return 2
    fi
    if [[ "${kind}" == meta ]]; then
        if [[ ! "${out[0]}" =~ ^[a-z][a-z0-9_]*$ || "${out[0]}" =~ token|pass|secret|psk|credential ]]; then
            _manifest_err "meta key ${out[0]} refused, expected lower snake case without token, pass, secret, psk or credential"
            return 2
        fi
    elif [[ " ${_SDM_ORIGINS[${kind}]} " != *" ${out[1]} "* ]]; then
        _manifest_err "${kind} origin ${out[1]} unknown, expected ${_SDM_ORIGINS[${kind}]// /, }"
        return 2
    fi
    case "${kind}" in
        file|dir|link|block)
            while [[ "${out[0]}" == /?*/ ]]; do out[0]="${out[0]%/}"; done
            if [[ "${out[0]}" != /?* ]] || ! _manifest_safe_path "${out[0]}"; then
                _manifest_err "${kind} ${out[0]} refused, expected an absolute path without . or .. parts"
                return 2
            fi
            ;;
    esac
    case "${kind}" in
        dir)
            if ! _manifest_safe_dir "${out[0]}"; then
                _manifest_err "dir ${out[0]} refused, expected a path at least three levels below /"
                return 2
            fi
            ;;
        link)
            if [[ "${out[2]}" == - ]]; then
                _manifest_err "link ${out[0]} refused, expected a target"
                return 2
            fi
            ;;
        block)
            if [[ "${out[2]}" == - ]]; then
                _manifest_err "block ${out[0]} refused, expected a begin marker"
                return 2
            fi
            ;;
        unit)
            if [[ ! "${out[0]}" =~ ^[A-Za-z0-9@._:-]+\.(service|socket|timer|path|target)$ || ! "${out[2]}" =~ ^(system|user)$ ]]; then
                _manifest_err "unit ${out[0]} ${out[2]} refused, expected a unit name and scope system or user"
                return 2
            fi
            ;;
        nm)
            if [[ ! "${out[2]}" =~ ${_SDM_UUID_RE} ]]; then
                _manifest_err "nm ${out[0]} uuid ${out[2]} refused, expected a UUID"
                return 2
            fi
            ;;
        txn)
            if [[ ! "${out[0]}" =~ ${_SDM_STAMP_RE} || ( "${out[2]}" != - && ! "${out[2]}" =~ ${_SDM_STAMP_RE} ) ]]; then
                _manifest_err "txn ${out[0]} ${out[2]} refused, expected local times as YYYY-MM-DDTHH:MM:SS"
                return 2
            fi
            ;;
        setting)
            if [[ ! "${out[0]}" =~ ^[a-z][a-z0-9_]*$ ]]; then
                _manifest_err "setting ${out[0]} refused, expected lower snake case"
                return 2
            fi
            ;;
        apt)
            if [[ ! "${out[0]}" =~ ^[a-z0-9][a-z0-9.+-]+$ || " library headers gstreamer build-tools application " != *" ${out[3]} "* ]]; then
                _manifest_err "apt ${out[0]} class ${out[3]} refused, expected a Debian package name and class library, headers, gstreamer, build-tools or application"
                return 2
            fi
            if [[ " auto manual - " != *" ${out[6]} "* ]]; then
                _manifest_err "apt ${out[0]} mark ${out[6]} refused, expected auto or manual"
                return 2
            fi
            if [[ "${out[1]}" == pending && ! "${out[2]}" =~ ${_SDM_STAMP_RE} ]]; then
                _manifest_err "apt ${out[0]} pending without its transaction start"
                return 2
            fi
            ;;
        pip)
            out[0]="$(_manifest_pip_name "${out[0]}")"
            if [[ "${out[2]}" == - ]]; then
                _manifest_err "pip ${out[0]} refused, expected a version"
                return 2
            fi
            ;;
    esac
    _manifest_join "${kind}" "${out[@]}" .
}

# One line per package known to dpkg: name, status, version, provides.
_manifest_dpkg_table() {
    local out
    _manifest_cmd SKYDROID_DPKG_QUERY dpkg-query || return 1
    # shellcheck disable=SC2016
    out="$("${_SDM_CMD[@]}" -W -f='${Package}\t${db:Status-Status}\t${Version}\t${Provides}\n' 2> /dev/null)" || return 1
    awk -F'\t' 'NF >= 2 && $2 != "not-installed"' <<< "${out}" | LC_ALL=C sort -u
}

# One line per Python distribution of the system site: normalized name, version.
_manifest_pip_table() {
    local out
    if [[ -n "${SKYDROID_PIP:-}" ]]; then
        _manifest_cmd SKYDROID_PIP - || return 1
        out="$(PYTHONNOUSERSITE=1 "${_SDM_CMD[@]}" list --format=freeze --disable-pip-version-check 2> /dev/null)" || return 1
    else
        # -I: the system site only, as sudo -H python3 -m pip sees it; no user site, no PYTHONPATH.
        out="$(cd / && python3 -I -c 'import importlib.metadata as m
for d in m.distributions():
    print(str(d.metadata["Name"]) + "==" + str(d.version))' 2> /dev/null)" || return 1
    fi
    awk -F'==' 'NF == 2 && $1 != "None" {
        n = tolower($1); gsub(/[-_.]+/, "-", n)
        if (!(n in s)) { s[n] = 1; print n "\t" $2 }
    }' <<< "${out}" | LC_ALL=C sort
}

# The status installed lines of the dpkg log and its rotated copies.
_manifest_dpkg_log() {
    local f
    local -a logs=()
    for f in "${SKYDROID_ROOT:-}"/var/log/dpkg.log*; do
        [[ -r "${f}" ]] && logs+=("${f}")
    done
    (( ${#logs[@]} )) || return 0
    zcat -f -- "${logs[@]}" 2> /dev/null | grep -F ' status installed ' || true
}

_manifest_ex_path() { printf '%s\n' "${SKYDROID_ROOT:-}/var/lib/apt/extended_states"; }

_manifest_ex_ok() { [[ -e "$(_manifest_ex_path)" ]] && echo 1 || echo 0; }

_manifest_states() {
    local table="$1"
    shift
    awk -v want="$*" "${_SDM_AWK_DPKG}"'
        BEGIN { FS = OFS = "\t" }
        { dpkg_line("ld") }
        END { n = split(want, w, " "); for (i = 1; i <= n; i++) print w[i], state("ld", w[i]) }' <<< "${table}"
}

# UUIDs of the NetworkManager connections; rc 1 when nmcli cannot list them.
_manifest_nm_uuids() {
    _manifest_cmd SKYDROID_NMCLI nmcli || return 1
    "${_SDM_CMD[@]}" -t -f UUID connection show 2> /dev/null
}

# Succeeds when a file holds the begin line of a block, or a line ending in a one-line marker when end is "-".
_manifest_has_marker() {
    [[ -r "$1" ]] || return 1
    _SDM_B="$2" _SDM_E="$3" awk '
        ENVIRON["_SDM_E"] == "-" && length($0) >= length(ENVIRON["_SDM_B"]) && substr($0, length($0) - length(ENVIRON["_SDM_B"]) + 1) == ENVIRON["_SDM_B"] { f = 1; exit }
        ENVIRON["_SDM_E"] != "-" && $0 == ENVIRON["_SDM_B"] { f = 1; exit }
        END { exit !f }' "$1"
}

# An nm record counts as present when nmcli cannot answer, so its profile is still offered for deletion by UUID.
_manifest_present() {
    local mode="$1" k id o f4 f5 rest user root="${SKYDROID_ROOT:-}" home uuids="" asked=0 known=1
    home="$(_manifest_home)"
    user="$(awk -F'\t' '$1 == "meta" && $2 == "user" { u = $3 } END { print u }' <<< "$2")"
    while IFS=$'\t' read -r k id o f4 f5 rest; do
        [[ -n "${k}" && ( "${mode}" == all || "${o}" == pending ) ]] || continue
        case "${k}" in
            file) [[ -e "${id}" || -L "${id}" ]] ;;
            dir) [[ -d "${id}" ]] ;;
            link) [[ -L "${id}" ]] ;;
            unit)
                if [[ "${f4}" == user ]]; then [[ -e "${home}/.config/systemd/user/${id}" ]]
                else [[ -e "${root}/etc/systemd/system/${id}" ]]; fi
                ;;
            block) _manifest_has_marker "${id}" "${f4}" "${f5}" ;;
            nm)
                if (( ! asked )); then
                    asked=1
                    uuids="$(_manifest_nm_uuids)" || known=0
                fi
                (( ! known )) || grep -qixF -- "${f4}" <<< "${uuids}"
                ;;
            setting)
                case "${id}" in
                    linger) [[ -n "${user}" && -e "${root}/var/lib/systemd/linger/${user}" ]] ;;
                    rosdep_init) [[ -e "${root}/etc/ros/rosdep/sources.list.d/20-default.list" ]] ;;
                    rosdep_update) [[ -d "${home}/.ros/rosdep" ]] ;;
                    *) true ;;
                esac
                ;;
            *) false ;;
        esac && printf '%s\t%s\t%s\n' "${k}" "${id}" "${f4}"
    done <<< "$2"
    return 0
}

# Prints kind, path and current target of each recorded link that exists.
_manifest_link_targets() {
    local k p o rest
    while IFS=$'\t' read -r k p o rest; do
        [[ "${k}" == link && -L "${p}" ]] || continue
        printf 'link\t%s\t%s\n' "${p}" "$(readlink -- "${p}")"
    done <<< "$1"
    return 0
}

# Prints the start of the latest open transaction; rc 1 when none is open.
_manifest_open_txn() {
    awk -F'\t' '$1 == "txn" && $3 == "closed" { c[$2] = 1; delete o[$2]; next }
        $1 == "txn" && $3 == "open" && !($2 in c) { o[$2] = 1 }
        END { s = ""; for (x in o) if (x > s) s = x; if (s == "") exit 1; print s }' <<< "$1"
}

# Prints the dpkg list of transaction.dpkg when its header names the transaction start; rc 1 otherwise.
_manifest_snapshot() {
    local file first
    file="$(manifest_path transaction.dpkg)"
    [[ -r "${file}" ]] || return 1
    IFS= read -r first < "${file}" || return 1
    [[ "${first}" == "txn"$'\t'"$1" ]] || return 1
    tail -n +2 -- "${file}"
}

# Prints the records that resolve the open transactions, classes filled in: _manifest_resolve <records> <live dpkg table>.
_manifest_resolve() {
    local recs="$1" live="$2" start td="" td_start="" out line
    local -a f
    start="$(_manifest_open_txn "${recs}")" || return 0
    if td="$(_manifest_snapshot "${start}")"; then td_start="${start}"; fi
    out="$(awk -v now="$(_manifest_local_now)" -v run_start="${_SDM_RUN_START}" -v td_start="${td_start}" \
        -v ex_ok="$(_manifest_ex_ok)" "${_SDM_AWK_DPKG}${_SDM_AWK_RESOLVE}" \
        src=m <(printf '%s\n' "${recs}") \
        src=td <(printf '%s\n' "${td}") \
        src=ld <(printf '%s\n' "${live}") \
        src=dl <(_manifest_dpkg_log) \
        src=ex <(_manifest_cat "$(_manifest_ex_path)"))" || return 1
    # The closing records come last, so a cut run never closes a transaction before its added records.
    while IFS= read -r line; do
        [[ -n "${line}" ]] || continue
        IFS=$'\t' read -r -a f <<< "${line}"
        [[ "${f[0]}" != apt ]] || f[4]="$(manifest_pkg_class "${f[1]}")"
        _manifest_join "${f[@]}"
        printf '\n'
    done <<< "$(LC_ALL=C sort <<< "${out}")"
}

# Every name only this software writes, as records: _manifest_owned_records [workspace].
_manifest_owned_records() {
    local ws="${1:-}" root="${SKYDROID_ROOT:-}" home state u f
    local -a rec
    home="$(_manifest_home)"
    state="${SKYDROID_STATE_DIR:-${home}/.skydroid_setup}"
    {
        for u in skydroid_bridge.service skydroid_ros.service skydroid_mavlink.service skydroid_webui.socket skydroid_webui.service; do
            printf 'unit\t%s\tcreated\tsystem\n' "${u}"
        done
        printf 'unit\t%s\tcreated\tuser\n' skydroid-setup-resume.service
        for f in "${root}/etc/sudoers.d/skydroid_bridge" "${root}/etc/profile.d/skydroid_msgs.sh" \
            "${root}/usr/local/bin/skydroidctl" "${root}/etc/NetworkManager/dispatcher.d/90-skydroid-camera-route" \
            "${home}/.skydroid_bridge_progress"; do
            printf 'file\t%s\tcreated\n' "${f}"
        done
        if [[ "${ws}" == /?* ]]; then
            printf 'file\t%s\tcreated\n' "${ws}/install/skydroid_msgs/local_setup.sh" "${ws}/install/skydroid_msgs/local_setup.bash"
        fi
        for f in "${root}/usr/local/lib/skydroid_bridge" "${root}/etc/systemd/system/skydroid_webui.socket.d" \
            "${root}/opt/skydroid_msgs" "${state}"; do
            printf 'dir\t%s\tcreated\n' "${f}"
        done
        printf 'block\t%s\tadded\t%s\t%s\n' "${home}/.bashrc" "${MANIFEST_BLOCK_BEGIN}" "${MANIFEST_BLOCK_END}"
        for f in .bash_profile .bash_login .profile; do
            printf 'block\t%s\tadded\t%s\n' "${home}/${f}" "${MANIFEST_GUARD_MARK}"
        done
    } | while IFS=$'\t' read -r -a rec; do
        _manifest_record "${rec[@]}" 2> /dev/null && printf '\n'
    done
    return 0
}

# Usage: manifest_plan [kind...]; actions remove, purge, leave, keep, manual, changed (live pip version appended).
manifest_plan() {
    local recs dir ws owned ld="" lp="" resolved=""
    recs="$(manifest_records)" || return 1
    dir="$(manifest_dir)"
    ws="$(awk -F'\t' '$1 == "meta" && $2 == "workspace" { w = $3 } END { print w }' <<< "${recs}")"
    owned="$(_manifest_owned_records "${ws}")"
    if [[ $'\n'"${recs}" == *$'\n'apt$'\t'* || $'\n'"${recs}" == *$'\n'txn$'\t'* ]]; then
        ld="$(_manifest_dpkg_table)" || { _manifest_err "dpkg package list unreadable"; return 1; }
        resolved="$(_manifest_resolve "${recs}" "${ld}")" || return 1
    fi
    if [[ $'\n'"${recs}" == *$'\n'pip$'\t'* ]]; then
        lp="$(_manifest_pip_table)" || { _manifest_err "Python package list unreadable"; return 1; }
    fi
    awk -v kinds="$*" -v ex_ok="$(_manifest_ex_ok)" "${_SDM_AWK_DPKG}${_SDM_AWK_FOLD}" \
        src=m <(printf '%s\n' "${recs}" "${resolved}") \
        src=pr <(_manifest_present pending "${recs}"; _manifest_present all "${owned}") \
        src=ow <(printf '%s\n' "${owned}") \
        src=lt <(_manifest_link_targets "${recs}") \
        src=bd <(_manifest_cat "${dir}/baseline.dpkg") \
        src=ld <(printf '%s\n' "${ld}") \
        src=bp <(_manifest_cat "${dir}/baseline.pip") \
        src=lp <(printf '%s\n' "${lp}") \
        src=ex <(_manifest_cat "$(_manifest_ex_path)")
}

manifest_dir() { printf '%s\n' "${SKYDROID_MANIFEST_DIR:-${SKYDROID_ROOT:-}/var/lib/skydroid_bridge}"; }

# Prints the path of a file in the manifest directory: manifest_path [name], default manifest.
manifest_path() { printf '%s/%s\n' "$(manifest_dir)" "${1:-manifest}"; }

# Prints the class of an apt package, first match wins; uninstall removes only application packages.
manifest_pkg_class() {
    case "${1:-}" in
        lib*|ros-humble-*-vendor) echo library ;;
        *-dev) echo headers ;;
        gstreamer1.0-*|gir1.2-*) echo gstreamer ;;
        python3-colcon-*|python3-rosdep*|python3-pip|python3-pytest*|pkg-config|pkgconf|cmake*|make|gcc*|g++*|build-essential|ros-humble-ament-*|ros-humble-rosidl-*) echo build-tools ;;
        *) echo application ;;
    esac
}

# Prints package, state and detail per package: installed and version, provided and provider, config-files and version, or absent.
manifest_dpkg_state() {
    local table
    (( $# )) || return 0
    table="$(_manifest_dpkg_table)" || { _manifest_err "dpkg package list unreadable"; return 1; }
    _manifest_states "${table}" "$@"
}

# Prints name and version per Python distribution of the system site, or name and absent: manifest_pip_state <name>...
manifest_pip_state() {
    local table n v
    (( $# )) || return 0
    table="$(_manifest_pip_table)" || { _manifest_err "Python package list unreadable"; return 1; }
    for n in "$@"; do
        n="$(_manifest_pip_name "${n}")"
        v="$(awk -F'\t' -v n="${n}" '$1 == n { print $2; exit }' <<< "${table}")"
        printf '%s\t%s\n' "${n}" "${v:-absent}"
    done
}

# Prints name and requirer per installed distribution, system sites and the service user's user site, that requires a name: manifest_pip_requirers <name>...
manifest_pip_requirers() {
    local out home
    (( $# )) || return 0
    _manifest_cmd SKYDROID_PIP "python3 -m pip" || return 1
    home="$(_manifest_home)"
    out="$(cd / && env -u PYTHONNOUSERSITE HOME="${home}" "${_SDM_CMD[@]}" show "$@" 2>&1)"
    if [[ $'\n'"${out}" != *$'\n'Name:* && "${out}" != *"not found"* ]]; then
        _manifest_err "pip show failed: ${out%%$'\n'*}"
        return 1
    fi
    awk -F': ' '
        function norm(x) { x = tolower(x); gsub(/[-_.]+/, "-", x); gsub(/^ +| +$/, "", x); return x }
        /^Name: / { name = norm($2) }
        /^Required-by: / {
            n = split(substr($0, 14), r, ",")
            for (i = 1; i <= n; i++) { x = norm(r[i]); if (x != "") print name "\t" x }
        }' <<< "${out}"
}

# Prints the complete records, oldest first, each ending in the terminator: manifest_records [kind...]; rc 1 without a manifest.
manifest_records() {
    local file n
    file="$(manifest_path)"
    [[ -r "${file}" ]] || return 1
    n="$(wc -l < "${file}")"
    head -n "${n}" -- "${file}" | _manifest_valid "$@"
}

# Succeeds when a manifest of this format exists; rc 1 without one, 2 for another format.
manifest_exists() {
    local f
    f="$(manifest_meta format)" || return 1
    [[ "${f}" == "${MANIFEST_FORMAT}" ]] || return 2
}

# Prints the recorded value of a meta key, the latest record winning: manifest_meta <key>; rc 1 when unrecorded.
manifest_meta() {
    local recs
    recs="$(manifest_records meta)" || return 1
    awk -F'\t' -v k="${1:-}" '$2 == k { v = $3; f = 1 } END { if (f) print v; exit !f }' <<< "${recs}"
}

# Prints the user and workspace of the recorded install, tab-separated; rc 1 when none is recorded.
manifest_owner() {
    local u w
    u="$(manifest_meta user)" || return 1
    w="$(manifest_meta workspace)" || return 1
    printf '%s\t%s\n' "${u}" "${w}"
}

manifest_installed() { manifest_meta installed > /dev/null; }

# Preexisting or adopted decides an item over later records: manifest_origin <kind> <id> [key]; key is the unit scope, nm UUID or block begin marker.
manifest_origin() {
    local recs
    [[ -n "${1:-}" ]] || return 1
    recs="$(manifest_records "$1")" || return 1
    _SDM_ID="$(_manifest_norm_id "$1" "${2:-}")" _SDM_KEY="${3:-}" awk -F'\t' '
        $2 == ENVIRON["_SDM_ID"] && (ENVIRON["_SDM_KEY"] == "" || $4 == ENVIRON["_SDM_KEY"]) {
            if ($3 == "preexisting" || $3 == "adopted") p = $3
            o = $3
            f = 1
        }
        END { if (p != "") print p; else if (f) print o; exit !f }' <<< "${recs}"
}

# Succeeds for a name only this software writes, which counts as the installer's even when present before: manifest_owned <kind> <id> [key] [workspace].
manifest_owned() {
    local ws="${4:-}"
    [[ -n "${ws}" ]] || ws="$(manifest_meta workspace 2> /dev/null)" || ws=""
    _SDM_K="${1:-}" _SDM_ID="$(_manifest_norm_id "${1:-}" "${2:-}")" _SDM_KEY="${3:-}" awk -F'\t' '
        $1 == ENVIRON["_SDM_K"] && $2 == ENVIRON["_SDM_ID"] && (ENVIRON["_SDM_KEY"] == "" || $4 == ENVIRON["_SDM_KEY"]) { f = 1 }
        END { exit !f }' <<< "$(_manifest_owned_records "${ws}")"
}

# Usage: manifest_add <kind> <field>...; rc 2 refused, 3 before manifest_init.
manifest_add() {
    local rec file v cur
    rec="$(_manifest_record "$@")" || return 2
    file="$(manifest_path)"
    if [[ "$1" == meta ]]; then
        IFS=$'\t' read -r _ _ v _ <<< "${rec}"
        if cur="$(manifest_meta "$2")" && [[ "${cur}" == "${v}" ]]; then return 0; fi
    elif [[ -r "${file}" ]] && grep -qxF -- "${rec}" "${file}"; then
        return 0
    fi
    if _manifest_dry; then
        [[ -z "${_SDM_PLANNED["${rec}"]:-}" ]] || return 0
        _SDM_PLANNED["${rec}"]=1
        rec="${rec%$'\t'.}"
        printf '  + manifest %s\n' "${rec//$'\t'/  }"
        return 0
    fi
    [[ -f "${file}" ]] || return 3
    # A torn last line gets its line break first, so it never joins this record.
    if [[ -s "${file}" && -n "$(tail -c 1 -- "${file}")" ]]; then rec=$'\n'"${rec}"; fi
    if ! printf '%s\n' "${rec}" | _manifest_owner_run "${file}" tee -a -- "${file}" > /dev/null; then
        _manifest_err "${file} not appended"
        return 1
    fi
    sync -- "${file}" 2> /dev/null
    _SDM_APPENDED=$(( ${_SDM_APPENDED:-0} + 1 ))
}

# Records an item on its first encounter only; a name only this software writes is recorded as the installer's: manifest_note <kind> <id> <origin> [field...].
manifest_note() {
    local kind="${1:-}" id="${2:-}" origin="${3:-}" key=""
    case "${kind}" in unit|nm|block) key="${4:-}" ;; esac
    manifest_origin "${kind}" "${id}" "${key}" > /dev/null && return 0
    if [[ "${origin}" == preexisting || "${origin}" == adopted ]] && manifest_owned "${kind}" "${id}" "${key}"; then
        origin=created
        [[ "${kind}" != block ]] || origin=added
    fi
    manifest_add "${kind}" "${id}" "${origin}" "${@:4}"
}

# Creates the manifest and records its owner: manifest_init <workspace>; rc 4 printing the recorded user and workspace when another holds it.
manifest_init() {
    local ws="${1:-}" dir file user owner format kv
    if [[ "${ws}" != /?* ]]; then
        _manifest_err "workspace ${ws:-none} refused, expected an absolute path"
        return 2
    fi
    ws="$(cd -P -- "${ws}" 2> /dev/null && pwd -P)" || ws="$1"
    dir="$(manifest_dir)"
    if [[ "${dir}" != /?* ]]; then
        _manifest_err "manifest directory ${dir} refused, expected an absolute path"
        return 2
    fi
    file="${dir}/manifest"
    user="$(id -un)"
    if owner="$(manifest_owner)" && [[ "${owner}" != "${user}"$'\t'"${ws}" ]]; then
        printf '%s\n' "${owner}"
        return 4
    fi
    if format="$(manifest_meta format)" && [[ "${format}" != "${MANIFEST_FORMAT}" ]]; then
        _manifest_err "${file} format ${format}, expected ${MANIFEST_FORMAT}"
        return 2
    fi
    _manifest_mkdir "${dir}" || return 1
    if [[ ! -f "${file}" ]] && ! _manifest_put "${file}" 0644 < /dev/null; then
        _manifest_err "${file} not created"
        return 1
    fi
    for kv in "format=${MANIFEST_FORMAT}" "user=${user}" "home=$(_manifest_home)" "workspace=${ws}"; do
        manifest_add meta "${kv%%=*}" "${kv#*=}" || return 1
    done
}

# Records the end of a run: installed after the first complete run, updated after a later one that appended records.
manifest_complete() {
    if ! manifest_installed; then
        manifest_add meta installed "$(_manifest_now)" || return $?
    elif (( ${_SDM_APPENDED:-0} > 0 )); then
        manifest_add meta updated "$(_manifest_now)" || return $?
    fi
    _SDM_APPENDED=0
}

# Writes baseline.dpkg and baseline.pip once, before the first package change; rc 1 when a list is unreadable.
manifest_baseline() {
    local dir name table
    dir="$(manifest_dir)"
    for name in dpkg pip; do
        [[ -e "${dir}/baseline.${name}" ]] && continue
        if ! table="$("_manifest_${name}_table")"; then
            _manifest_err "baseline.${name} not written, package list unreadable"
            return 1
        fi
        if _manifest_dry; then
            printf '  + manifest baseline.%s  %s packages\n' "${name}" "$(_manifest_count "${table}")"
            continue
        fi
        if ! { [[ -z "${table}" ]] || printf '%s\n' "${table}"; } | _manifest_put "${dir}/baseline.${name}" 0644; then
            _manifest_err "${dir}/baseline.${name} not written"
            return 1
        fi
    done
}

# Records the open transactions an earlier run left: what dpkg logged installed inside the window, then the closing records.
manifest_apt_settle() {
    local recs live out rec
    local -a f
    recs="$(manifest_records apt txn)" || return 0
    _manifest_open_txn "${recs}" > /dev/null || return 0
    live="$(_manifest_dpkg_table)" || { _manifest_err "dpkg package list unreadable"; return 1; }
    out="$(_manifest_resolve "${recs}" "${live}")" || return 1
    while IFS= read -r rec; do
        [[ -n "${rec}" ]] || continue
        IFS=$'\t' read -r -a f <<< "${rec}"
        manifest_add "${f[@]:0:${#f[@]}-1}" || return $?
    done <<< "${out}"
}

# Records preexisting each package installed or provided now that carries no record: manifest_apt_present <package>...
manifest_apt_present() {
    local states recs p state detail
    local -A known=()
    (( $# )) || return 0
    manifest_apt_settle || return $?
    states="$(manifest_dpkg_state "$@")" || return 1
    recs="$(manifest_records apt)" || recs=""
    while IFS= read -r p; do
        [[ -z "${p}" ]] || known["${p}"]=1
    done <<< "$(awk -F'\t' '$3 != "pending" { print $2 }' <<< "${recs}")"
    while IFS=$'\t' read -r p state detail; do
        [[ -z "${known["${p}"]:-}" ]] || continue
        case "${state}" in
            installed) manifest_add apt "${p}" preexisting "${detail}" "$(manifest_pkg_class "${p}")" installed - || return $? ;;
            provided) manifest_add apt "${p}" preexisting - "$(manifest_pkg_class "${p}")" "provided:${detail}" - || return $? ;;
        esac
    done <<< "${states}"
}

# Opens a transaction for the requested packages: settles earlier ones, appends the txn and a pending record per absent package, then writes transaction.dpkg: manifest_apt_begin <package>...
manifest_apt_begin() {
    local table p state detail start recs tries=0
    # shellcheck disable=SC2119
    if [[ -n "${_SDM_TXID:-}" ]]; then manifest_apt_end || return $?; fi
    manifest_apt_settle || return $?
    _SDM_APT_REQ=" $* "
    _SDM_TXID=""
    (( $# )) || return 0
    table="$(_manifest_dpkg_table)" || { _manifest_err "transaction.dpkg not written, package list unreadable"; return 1; }
    recs="$(manifest_records txn)" || recs=""
    start="$(_manifest_local_now)"
    # Two transactions with one start would share their records.
    while grep -qF -- "txn"$'\t'"${start}"$'\t' <<< "${recs}" && (( tries++ < 3 )); do
        sleep 1
        start="$(_manifest_local_now)"
    done
    _SDM_TXID="${start}"
    manifest_add txn "${start}" open || return $?
    while IFS=$'\t' read -r p state detail; do
        case "${state}" in
            absent|config-files) manifest_add apt "${p}" pending "${start}" "$(manifest_pkg_class "${p}")" "${state}" request || return $? ;;
        esac
    done <<< "$(_manifest_states "${table}" "$@")"
    if _manifest_dry; then
        printf '  + manifest transaction.dpkg  %s packages\n' "$(_manifest_count "${table}")"
    elif ! { printf 'txn\t%s\n' "${start}"; printf '%s\n' "${table}"; } | _manifest_put "$(manifest_path transaction.dpkg)" 0644; then
        _manifest_err "$(manifest_path transaction.dpkg) not written"
        return 1
    fi
}

# Records what the transaction since manifest_apt_begin installed and closes it; in a dry run, --sim prints what the apt-get -s output on stdin plans.
# shellcheck disable=SC2120
manifest_apt_end() {
    local sim=0 simtext="" table td diff p what v prior cause mark rc=0 ex start="${_SDM_TXID:-}"
    local -A auto=()
    if [[ "${1:-}" == --sim ]]; then
        sim=1
        simtext="$(cat)"
    fi
    [[ -n "${start}" ]] || return 0
    table="$(_manifest_dpkg_table)" || { _manifest_err "dpkg package list unreadable"; return 1; }
    diff=""
    if _manifest_dry; then
        (( ! sim )) || diff="$(awk "${_SDM_AWK_DPKG}${_SDM_AWK_SIM}" src=ld <(printf '%s\n' "${table}") src=sim <(printf '%s\n' "${simtext}"))"
    elif td="$(_manifest_snapshot "${start}")"; then
        diff="$(awk "${_SDM_AWK_DPKG}${_SDM_AWK_DIFF}" src=td <(printf '%s\n' "${td}") src=ld <(printf '%s\n' "${table}"))"
    else
        _manifest_err "$(manifest_path transaction.dpkg) not from the transaction of ${start}; packages unrecorded"
        rc=1
    fi
    # A simulated transaction installed nothing yet, so extended_states cannot know its marks.
    ex="$(_manifest_ex_path)"
    _manifest_dry && ex=/nonexistent
    if [[ -e "${ex}" ]]; then
        while IFS= read -r p; do
            [[ -z "${p}" ]] || auto["${p}"]=1
        done <<< "$(awk '/^Package: / { p = substr($0, 10) } /^Auto-Installed: *1/ { print p }' "${ex}")"
    fi
    while IFS=$'\t' read -r p what v prior; do
        [[ -n "${p}" ]] || continue
        if [[ "${what}" == removed ]]; then
            _manifest_err "apt  ${p} removed by the transaction, was ${prior}"
            continue
        fi
        cause=dependency
        [[ "${_SDM_APT_REQ:-}" != *" ${p} "* ]] || cause=request
        if [[ -e "${ex}" ]]; then
            mark=manual
            [[ -z "${auto["${p}"]:-}" ]] || mark=auto
        elif [[ "${cause}" == request ]]; then
            mark=manual
        else
            mark=auto
        fi
        manifest_add apt "${p}" added "${v}" "$(manifest_pkg_class "${p}")" "${prior}" "${cause}" "${mark}" || rc=1
    done <<< "$(LC_ALL=C sort <<< "${diff}")"
    manifest_add txn "${start}" closed "$(_manifest_local_now)" || rc=1
    _SDM_TXID=""
    return "${rc}"
}

# Prints a remove plan line per name only this software writes that exists, for the uninstall without a manifest: manifest_owned_names [workspace].
manifest_owned_names() {
    local ws="${1:-}" owned
    if [[ "${ws}" == /?* ]]; then ws="$(cd -P -- "${ws}" 2> /dev/null && pwd -P)" || ws="$1"; fi
    owned="$(_manifest_owned_records "${ws}")"
    awk -F'\t' '
        function item_id(k, f2, f4) { return (k == "unit" || k == "nm" || k == "block") ? f2 SUBSEP f4 : f2 }
        NF < 2 { next }
        src == "pr" { present[$1, item_id($1, $2, $3)] = 1; next }
        (($1, item_id($1, $2, $4)) in present) { print "remove\t" $0 }' \
        src=pr <(_manifest_present all "${owned}") src=ow <(printf '%s\n' "${owned}")
}

# Replaces a file of the manifest directory from stdin, creating the directory: manifest_write <name> [mode].
manifest_write() {
    local name="${1:-}" mode="${2:-0644}" dir
    _manifest_bare_name "${name}" || return 2
    dir="$(manifest_dir)"
    _manifest_mkdir "${dir}" || return 1
    ! _manifest_dry || printf '  + manifest %s\n' "${name}"
    _manifest_put "${dir}/${name}" "${mode}"
}

# Deletes one file of the manifest directory, such as the uninstall record: manifest_unlink <name>.
manifest_unlink() {
    local name="${1:-}" path
    _manifest_bare_name "${name}" || return 2
    path="$(manifest_path "${name}")"
    [[ -e "${path}" ]] || return 0
    if _manifest_dry; then
        _manifest_show "${path}" rm -f -- "${path}"
        return 0
    fi
    _manifest_owner_run "${path%/*}" rm -f -- "${path}" < /dev/null
}

# Fields after a record's terminator, such as the version of a changed line, are dropped.
manifest_retain() {
    local file recs content
    file="$(manifest_path)"
    recs="$(awk -F'\t' 'NF { out = $1; for (i = 2; i <= NF; i++) { out = out "\t" $i; if ($i == ".") break } print out }')"
    [[ -f "${file}" ]] || return 3
    content="$({ manifest_records meta; _manifest_valid <<< "${recs}"; } | awk '!seen[$0]++')"
    if _manifest_dry; then
        printf '  + manifest rewrite  %s records\n' "$(_manifest_count "${content}")"
        return 0
    fi
    printf '%s\n' "${content}" | _manifest_put "${file}" 0644
}

# Deletes the manifest directory, after an uninstall that removed every item.
manifest_delete() {
    local dir
    dir="$(manifest_dir)"
    if [[ "${dir}" != /?*/?* || "${dir}/" == *//* || "${dir}/" == */./* || "${dir}/" == */../* || "${dir##*/}" != *skydroid* ]]; then
        _manifest_err "delete of ${dir} refused, expected an absolute path at least two levels deep whose last folder name contains skydroid"
        return 2
    fi
    [[ -e "${dir}" ]] || return 0
    if _manifest_dry; then
        _manifest_show "${dir}" rm -rf -- "${dir}"
        return 0
    fi
    _manifest_owner_run "${dir}" rm -rf -- "${dir}" < /dev/null
}

# Prints a file without its begin-to-end block, or with end "-" without lines ending in begin; rc 2 keeps an unterminated block: manifest_block_strip <file> <begin> [end].
manifest_block_strip() {
    local file="${1:-}" begin="${2:-}" end="${3:--}" line nl inside=0 held=""
    [[ -r "${file}" && -n "${begin}" ]] || return 1
    while :; do
        nl=$'\n'
        if ! IFS= read -r line; then
            [[ -n "${line}" ]] || break
            nl=""
        fi
        if [[ "${end}" == - ]]; then
            [[ "${line}" == *"${begin}" ]] || printf '%s%s' "${line}" "${nl}"
        elif (( inside )); then
            held+="${line}${nl}"
            if [[ "${line}" == "${end}" ]]; then
                inside=0
                held=""
            fi
        elif [[ "${line}" == "${begin}" ]]; then
            inside=1
            held="${line}${nl}"
        else
            printf '%s%s' "${line}" "${nl}"
        fi
        [[ -n "${nl}" ]] || break
    done < "${file}"
    if (( inside )); then
        printf '%s' "${held}"
        return 2
    fi
}

_manifest_usage() {
    cat << EOF
Usage: ${0##*/} <query> [argument...]
  plan [kind...]       uninstall action per item, then its record
  records [kind...]    complete records, oldest first
  owned [workspace]    names only this software writes that exist, as plan lines
  class <package>...   apt class: library, headers, gstreamer, build-tools or application
  state <package>...   dpkg state: installed, provided, config-files or absent
  pip <name>...        system site version, or absent
  meta <key>           recorded value of a meta key
  dir                  manifest directory
Exit codes: 0 answered, 1 no manifest, an unrecorded meta key or a list unreadable, 2 usage error, 4 refused.
EOF
}

_manifest_main() {
    local a cmd
    local -a args=()
    for a in "$@"; do
        case "${a}" in
            --dry-run) ;;
            -h|--help) _manifest_usage; return 0 ;;
            *) args+=("${a}") ;;
        esac
    done
    _manifest_overrides_ok || return 4
    if (( ${#args[@]} == 0 )); then
        _manifest_usage >&2
        return 2
    fi
    cmd="${args[0]}"
    args=("${args[@]:1}")
    case "${cmd}" in
        plan) manifest_plan "${args[@]}" ;;
        records) manifest_records "${args[@]}" ;;
        owned) manifest_owned_names "${args[0]:-}" ;;
        class) for a in "${args[@]}"; do printf '%s\t%s\n' "${a}" "$(manifest_pkg_class "${a}")"; done ;;
        state) manifest_dpkg_state "${args[@]}" ;;
        pip) manifest_pip_state "${args[@]}" ;;
        meta) manifest_meta "${args[0]:-}" ;;
        dir) manifest_dir ;;
        *)
            printf 'argument  %s unknown. Run %s --help.\n' "${cmd}" "${0##*/}" >&2
            return 2
            ;;
    esac
}

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
    _manifest_main "$@"
    exit $?
fi
