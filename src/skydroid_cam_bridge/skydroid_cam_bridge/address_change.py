"""This module changes the address of a camera and verifies it at the new address.

A TOP camera takes the gateway write, then the address write 0.5 s later, both in the upper-case header on its
control link. A camera whose profile lists the AT network function takes the AT network command on its AT link, then
the network restart. The change succeeds only when the camera answers a model read at the new address within
VERIFY_S, and fails when another camera answered there before the writes.
"""

from __future__ import annotations

import ipaddress
import socket
import time
from typing import Callable, NamedTuple, Optional

from . import discovery
from . import identity
from . import top_protocol as tp

GATEWAY_PAUSE_S = 0.5           # pause between the gateway write and the address write
VERIFY_S = 30.0                 # window for the camera to answer at the new address
VERIFY_PERIOD_S = 1.0           # one model read at the new address per period
READ_TIMEOUT_S = 2.5            # reply timeout for the gateway and model reads at the old address
AT_RESTART_DELAY_S = 1.0        # pause between the AT network command and the network restart
AT_CONNECT_S = 3.0
GATEWAY_HOST = 11               # default gateway: host 11 of the camera subnet
# Longest change_address blocks: the reads at both addresses, the connect, the longer pause and the window.
LONGEST_S = 3 * READ_TIMEOUT_S + AT_CONNECT_S + max(GATEWAY_PAUSE_S, AT_RESTART_DELAY_S) + VERIFY_S
NEXT_STEP = 'Find cameras, then add the camera at the address it answers on.'


class AddressChangeError(RuntimeError):
    """A refused or failed address change; str(e) is the printed line, sent is True once a write left the bridge."""

    def __init__(self, text: str, sent: bool = False):
        super().__init__(text)
        self.sent = sent


class Route(NamedTuple):
    """How a model changes its address: method top or at, the link of the writes and the link of the model read."""

    method: str
    kind: str
    port: int
    gateway: bool
    read: tuple


class AddressChange(NamedTuple):
    """A verified change: the gateway written ('' where the model takes none) and the model read at new_ip."""

    ip: str
    new_ip: str
    gateway: str
    model: str
    method: str
    seconds: float


def _profile(profile, model: Optional[str] = None):
    """The Profile of a profile name, with the variant of the model reply where the file has one."""
    if isinstance(profile, str):
        from . import profiles
        return profiles.load_profile(profile, model=model or None)
    return profile


def route_for(profile, port: Optional[int] = None, kind: Optional[str] = None) -> Optional[Route]:
    """The route of a profile or profile name; port and kind are the camera file's control link. None without one."""
    p = _profile(profile)
    kind, port = kind or p.transport_kind, int(port or p.port)
    read = identity.model_link(p, port=port, kind=kind)
    at = getattr(p, 'at', None) or {}
    if 'network' in at.get('functions', ()):
        if 'port' in at:
            kind, port = at['kind'], int(at['port'])
        return Route('at', kind, port, True, read)
    if 'IPV' in (getattr(p, 'supports', None) or ()):
        return Route('top', kind, port, 'GTW' in p.supports, read)
    return None


def can_change(profile) -> bool:
    """True when the model takes an address change and answers the model read that verifies it."""
    route = route_for(profile)
    return route is not None and bool(route.read)


def gateway_for(new_ip: str, current: str = '') -> str:
    """The gateway written with new_ip: current when it lies in the /24 of new_ip, else host 11 of that /24."""
    net = ipaddress.IPv4Network(f'{new_ip}/24', strict=False)
    try:
        if ipaddress.IPv4Address(current) in net:
            return str(ipaddress.IPv4Address(current))
    except ValueError:
        pass
    return str(net.network_address + GATEWAY_HOST)


def _no_answer(ip: str, sent: bool = False) -> AddressChangeError:
    return AddressChangeError(f'No answer from {ip}. Check the camera link, then try again.', sent)


def _address(value, what: str = 'Address') -> str:
    ip = identity.normalize_address(value)
    if not ip:
        raise AddressChangeError(f'{what} {value!r} is not an IPv4 address. Enter an address such as 192.168.144.25.')
    return ip


def change_address(ip: str, new_ip: str, profile, *, gateway: str = '', model: Optional[str] = None,
                   port: Optional[int] = None, kind: Optional[str] = None, verify_s: Optional[float] = None,
                   clock: Callable[[], float] = time.monotonic,
                   sleep: Callable[[float], None] = time.sleep) -> AddressChange:
    """Moves the camera at ip to new_ip and verifies it there; raises AddressChangeError.

    profile is a Profile or a profile name; port and kind are the camera file's control link. gateway '' keeps the
    camera's own gateway where the model reads one in the new subnet, else host 11 of that subnet. model is the model
    the camera answers; None reads it at ip first, and no answer there fails before any write. Blocks for up to
    verify_s, VERIFY_S when None, after the last write.
    """
    verify_s = VERIFY_S if verify_s is None else float(verify_s)
    ip, new_ip = _address(ip), _address(new_ip)
    if new_ip == ip:
        raise AddressChangeError(f'{ip} is the camera address already.')
    p = _profile(profile, model)
    route = route_for(p, port=port, kind=kind)
    if route is None:
        raise AddressChangeError(f'{p.model} takes no address change.')
    if not route.read:
        raise AddressChangeError(f'{p.model} answers no model read.')
    if gateway:
        gateway = _address(gateway, 'Gateway')
    if model is None:
        model = identity.read_model(ip, route.read, READ_TIMEOUT_S)
        if not model:
            raise _no_answer(ip)
    # A camera that answers at new_ip before the writes would pass the verify read in place of this one.
    held = identity.read_model(new_ip, route.read, READ_TIMEOUT_S)
    if not route.gateway:
        gateway = ''
    elif not gateway:
        gateway = gateway_for(new_ip, _read_gateway(ip, route) if route.method == 'top' else '')
    (_send_at if route.method == 'at' else _send_top)(ip, route, new_ip, gateway, sleep)
    if held:
        raise AddressChangeError(f'{new_ip}  in use by {held}. {NEXT_STEP}', sent=True)
    return _verify(ip, new_ip, route, gateway, model, verify_s, clock, sleep)


def _read_gateway(ip: str, route: Route) -> str:
    frame = discovery.read(ip, route.port, tp.gateway_get(), READ_TIMEOUT_S, kind=route.kind, header=tp.HEADER_FIXED)
    return frame.data if frame is not None else ''


def _send_top(ip: str, route: Route, new_ip: str, gateway: str, sleep) -> None:
    frames = ([tp.gateway_set(gateway)] if gateway else []) + [tp.ip_set(new_ip)]
    payloads = [f.encode(tp.HEADER_FIXED) for f in frames]
    try:
        if route.kind == 'tcp':
            sock = socket.create_connection((ip, route.port), timeout=AT_CONNECT_S)
            send = sock.sendall
        else:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind(('', 0))
            send = lambda data: sock.sendto(data, (ip, route.port))  # noqa: E731
    except OSError:
        raise _no_answer(ip) from None
    with sock:
        for n, payload in enumerate(payloads):
            if n:
                sleep(GATEWAY_PAUSE_S)
            try:
                send(payload)
            except OSError:
                raise _no_answer(ip, sent=n > 0) from None


def _send_at(ip: str, route: Route, new_ip: str, gateway: str, sleep) -> None:
    text = f'No answer from {ip} to the network command. Check the camera link, then try again.'
    try:
        sock = socket.create_connection((ip, route.port), timeout=AT_CONNECT_S)
    except OSError:
        raise AddressChangeError(text) from None
    with sock:
        try:
            sock.sendall(f'AT+NET -a{new_ip} -g{gateway}\r\n'.encode('ascii'))
            sleep(AT_RESTART_DELAY_S)
            sock.sendall(b'AT+RSTNET -f1\r\n')
        except OSError:
            raise AddressChangeError(text, sent=True) from None


def _verify(ip: str, new_ip: str, route: Route, gateway: str, model: str, verify_s: float, clock,
            sleep) -> AddressChange:
    want = identity.model_key(model)
    sent = clock()
    deadline = sent + verify_s
    other = ''
    while True:
        started = clock()
        left = deadline - started
        if left <= 0:
            break
        got = identity.read_model(new_ip, route.read, min(VERIFY_PERIOD_S, left))
        if got and (not want or identity.model_key(got) == want):
            return AddressChange(ip, new_ip, gateway, got, route.method, clock() - sent)
        other = got or other
        rest = min(VERIFY_PERIOD_S - (clock() - started), deadline - clock())
        if rest > 0:
            sleep(rest)
    if other:
        raise AddressChangeError(f'{new_ip}  in use by {other}. {NEXT_STEP}', sent=True)
    raise AddressChangeError(f'No answer from {new_ip} within {verify_s:g} s of the address change. {NEXT_STEP}',
                             sent=True)
