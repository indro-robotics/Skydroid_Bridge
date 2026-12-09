"""The IPv4 address of this host that the bridge gives to other machines."""

import fcntl
import socket
import struct


def first_ipv4() -> str:
    """First non-loopback IPv4 address of the host, link-local only when nothing else is up, or ''."""
    link_local = ''
    for _, ifname in socket.if_nameindex():
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                packed = fcntl.ioctl(s.fileno(), 0x8915, struct.pack('256s', ifname[:15].encode()))
        except OSError:
            continue
        ip = socket.inet_ntoa(packed[20:24])
        if ip.startswith('127.'):
            continue
        # A 169.254 address has no route from the GCS subnet.
        if ip.startswith('169.254.'):
            link_local = link_local or ip
            continue
        return ip
    return link_local
