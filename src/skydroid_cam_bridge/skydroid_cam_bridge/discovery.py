"""This module finds Skydroid cameras on IPv4 subnets: discover probes with MOD r then VER r, sweep with VER r alone."""

from __future__ import annotations

import ipaddress
import select
import socket
import time
from typing import Optional

from . import top_protocol as tp

MAX_HOSTS = 4096
# A send to an unresolved on-link address occupies the send buffer for about 3 s; this size takes both rounds of a /24.
SEND_BUFFER_BYTES = 1 << 20
READS = {'VER': tp.version_get, 'MOD': tp.model_get}
# Vendor app: hosts it refuses for a camera on 192.168.144.0/24, several of them radio and air-unit addresses.
RESERVED_HOSTS = frozenset(f'192.168.144.{n}' for n in (10, 11, 19, 66, 100, 101, 110))


def hosts_of(subnets, extra_hosts=()) -> list[str]:
    """Every host of the IPv4 subnets, then each valid extra address not yet listed, less the reserved hosts.

    ValueError past limit.
    """
    nets = []
    for s in subnets:
        try:
            nets.append(ipaddress.IPv4Network(str(s).strip(), strict=False))
        except ValueError:
            raise ValueError(f'subnet  {s!r} is not an IPv4 subnet. Enter a subnet such as 192.168.144.0/24.') from None
    total = sum(n.num_addresses for n in nets)
    if total > MAX_HOSTS:
        raise ValueError(f'sweep  {total} addresses, limit {MAX_HOSTS}. Use a /20 or smaller.')
    seen: dict[str, None] = {}
    for n in nets:
        for h in n.hosts():
            seen.setdefault(str(h), None)
    for a in extra_hosts:
        try:
            seen.setdefault(str(ipaddress.IPv4Address(str(a).strip())), None)
        except ValueError:
            continue
    return [h for h in seen if h not in RESERVED_HOSTS]


def query(hosts, port: int, tags, timeout_s: float) -> dict[str, dict[str, tp.Frame]]:
    """First reply frame per host and tag to a read of each tag, resent once at half time while unanswered.

    A host that sent any valid frame has an entry; an ERE reply is kept under 'ERE'.
    """
    return _exchange(hosts, port, tags, timeout_s, every=False)


def query_all(hosts, port: int, tags, timeout_s: float) -> dict[str, dict[str, list[tp.Frame]]]:
    """Every distinct reply frame per host and tag within timeout_s, in arrival order.

    Waits the whole timeout: two units on one address answer one read with two different frames.
    """
    return _exchange(hosts, port, tags, timeout_s, every=True)


def _exchange(hosts, port: int, tags, timeout_s: float, every: bool) -> dict:
    hosts = list(dict.fromkeys(str(h) for h in hosts))
    unknown = [t for t in tags if t not in READS]
    if unknown:
        raise ValueError(f'query  tags {unknown}, allowed {sorted(READS)}')
    requests = {t: READS[t]().encode() for t in tags}
    pending = {(ip, t) for ip in hosts for t in requests}
    replies: dict = {}
    if not pending:
        return replies
    probed = set(hosts)
    bufs: dict[str, bytes] = {}
    with _sweep_socket() as sock:
        start = time.monotonic()
        deadline = start + max(0.0, timeout_s)
        resend_at = start + max(0.0, timeout_s) / 2.0
        resent = False
        for payload in requests.values():
            _send_all(sock, hosts, port, payload)
        while pending or every:
            now = time.monotonic()
            if now >= deadline:
                break
            if not resent and now >= resend_at:
                resent = True
                for ip, t in sorted(pending):
                    _send_all(sock, [ip], port, requests[t])
            wake = deadline if resent else resend_at
            ready, _, _ = select.select([sock], [], [], max(0.0, wake - now))
            if not ready:
                continue
            for ip, frames in _drain(sock, probed, bufs):
                for f in frames:
                    got = replies.setdefault(ip, {})
                    tag = 'ERE' if tp.is_error_reply(f) else f.tag
                    if tag != 'ERE' and (f.rw != 'r' or tag not in requests):
                        continue
                    if not every:
                        got.setdefault(tag, f)
                    elif all(g.data != f.data for g in got.get(tag, ())):
                        got.setdefault(tag, []).append(f)
                    pending.discard((ip, tag))
    return replies


def _sweep_socket() -> socket.socket:
    """Non-blocking UDP socket on an ephemeral port with the buffers of a sweep."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, SEND_BUFFER_BYTES)
        sock.setblocking(False)
        sock.bind(('', 0))
    except OSError:
        sock.close()
        raise
    return sock


def _drain(sock: socket.socket, probed: set, bufs: dict, skip=()):
    """(address, frames) of each queued datagram from a probed address not in skip; bufs holds partial frames."""
    while True:
        try:
            data, (ip, _) = sock.recvfrom(4096)
        except OSError:
            return
        if ip not in probed or ip in skip:
            continue
        try:
            frames, bufs[ip] = tp.parse_stream(bufs.get(ip, b'') + data)
        except ValueError:
            bufs[ip] = b''
            continue
        yield ip, frames


def sweep(subnets, port: int = 5000, timeout_s: float = 0.3, extra_hosts=()) -> dict[str, str]:
    """Address to decoded VER text of every host that answers the VER probe, in address order; '' without a VER."""
    hosts = hosts_of(subnets, extra_hosts)
    found: dict[str, str] = {}
    replies = query(hosts, port, ('VER',), timeout_s)
    for ip in sorted(replies, key=ipaddress.IPv4Address):
        f = replies[ip].get('VER')
        try:
            found[ip] = tp.parse_version(f).decoded if f is not None else ''
        except ValueError:
            found[ip] = ''
    return found


def read(host: str, port: int, frame: tp.Frame, timeout_s: float, kind: str = 'udp',
         header: Optional[str] = None) -> Optional[tp.Frame]:
    """The reply to one read request on a UDP or TCP link, the UDP request resent once at half time; None without one.

    header HEADER_FIXED or HEADER_VARIABLE overrides the frame's header case. An ERE reply counts as none.
    """
    payload = frame.encode(header)
    if kind == 'tcp':
        return _tcp_read(str(host), int(port), payload, frame.tag, timeout_s)
    return _udp_read(str(host), int(port), payload, frame.tag, timeout_s)


def _reply_of(frames, tag: str):
    """(found, frame): found once a frame answers tag; the frame is None for an ERE reply."""
    for f in frames:
        if tp.is_error_reply(f):
            return True, None
        if f.rw == 'r' and f.tag == tag:
            return True, f
    return False, None


def _udp_read(host: str, port: int, payload: bytes, tag: str, timeout_s: float) -> Optional[tp.Frame]:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(('', 0))
        start = time.monotonic()
        deadline = start + max(0.0, timeout_s)
        resend_at = start + max(0.0, timeout_s) / 2.0
        resent = False
        buf = b''
        _send_all(sock, [host], port, payload)
        while True:
            now = time.monotonic()
            if now >= deadline:
                return None
            if not resent and now >= resend_at:
                resent = True
                _send_all(sock, [host], port, payload)
            wake = deadline if resent else resend_at
            ready, _, _ = select.select([sock], [], [], max(0.0, wake - now))
            if not ready:
                continue
            try:
                data, (ip, _) = sock.recvfrom(4096)
            except OSError:
                continue
            if ip != host:
                continue
            try:
                frames, buf = tp.parse_stream(buf + data)
            except ValueError:
                buf = b''
                continue
            found, frame = _reply_of(frames, tag)
            if found:
                return frame
    finally:
        sock.close()


def _tcp_read(host: str, port: int, payload: bytes, tag: str, timeout_s: float) -> Optional[tp.Frame]:
    deadline = time.monotonic() + max(0.0, timeout_s)
    try:
        sock = socket.create_connection((host, port), timeout=max(0.05, timeout_s))
    except OSError:
        return None
    with sock:
        buf = b''
        try:
            sock.sendall(payload)
            while True:
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                sock.settimeout(left)
                data = sock.recv(4096)
                if not data:
                    return None
                frames, buf = tp.parse_stream(buf + data)
                found, frame = _reply_of(frames, tag)
                if found:
                    return frame
        except (OSError, ValueError):
            return None


def _send_all(sock: socket.socket, ips, port: int, payload: bytes) -> None:
    for ip in ips:
        try:
            sock.sendto(payload, (ip, port))
        except OSError:
            continue


def discover(subnets: list[str], port: int = 5000, timeout_s: float = 0.3) -> list[tuple[str, str]]:
    """(address, MOD text) of every host that answers, in address order; '' when only VER answered.

    ValueError for a subnet that is not IPv4 or a sweep past MAX_HOSTS, before any send.
    """
    ips = hosts_of(subnets)
    if not ips:
        return []
    probed = set(ips)
    mod_req = tp.model_get().encode()
    ver_req = tp.version_get().encode()
    found: dict[str, str] = {}
    ver_sent: set[str] = set()
    bufs: dict[str, bytes] = {}
    with _sweep_socket() as sock:
        start = time.monotonic()
        deadline = start + max(0.0, timeout_s)
        # VER goes out at half time to hosts that have not answered MOD, so both rounds fit the bound.
        ver_at = start + max(0.0, timeout_s) / 2.0
        _send_all(sock, ips, port, mod_req)
        while len(found) < len(probed):
            now = time.monotonic()
            if now >= deadline:
                break
            if now >= ver_at:
                late = [ip for ip in ips if ip not in found and ip not in ver_sent]
                ver_sent.update(late)
                _send_all(sock, late, port, ver_req)
                wake = deadline
            else:
                wake = ver_at
            ready, _, _ = select.select([sock], [], [], max(0.0, wake - now))
            if not ready:
                continue
            for ip, frames in _drain(sock, probed, bufs, found):
                for f in frames:
                    if tp.is_error_reply(f):
                        if ip not in ver_sent:
                            ver_sent.add(ip)
                            _send_all(sock, [ip], port, ver_req)
                        continue
                    if f.rw != 'r':
                        continue
                    if f.tag == 'MOD':
                        try:
                            found[ip] = tp.parse_model(f).strip()
                        except ValueError:
                            found[ip] = f.data.strip()
                        break
                    if f.tag == 'VER':
                        found[ip] = ''
                        break
    return sorted(found.items(), key=lambda kv: ipaddress.ip_address(kv[0]))
