"""One local gateway plus listeners that follow private LAN and USB addresses."""
from __future__ import annotations

import ctypes
import logging
import os
import socket
import sys
import threading

from ._errors import OmoError

_log = logging.getLogger(__name__)
_IFF_UP = 0x1
_IFF_LOOPBACK = 0x8
_IFF_RUNNING = 0x40


class _IfAddrs(ctypes.Structure):
    """Only the common prefix of struct ifaddrs is needed."""


_IfAddrs._fields_ = [
    ("next", ctypes.POINTER(_IfAddrs)),
    ("name", ctypes.c_char_p),
    ("flags", ctypes.c_uint),
    ("addr", ctypes.c_void_p),
]


def private_addresses() -> tuple[str, ...]:
    """All active, non-loopback, private IPv4 addresses, including aliases.

    getifaddrs doesn't require iproute2 or DNS. SIOCGIFADDR alone would only
    return the first address on an interface. Don't guess on unsupported ABIs.
    """
    if sys.platform not in ("linux", "darwin"):
        return ()
    from botlab.hil.gateway import valid_direct_host

    libc = ctypes.CDLL(None, use_errno=True)
    head = ctypes.POINTER(_IfAddrs)()
    if libc.getifaddrs(ctypes.byref(head)) != 0:
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error))
    addresses = set()
    try:
        current = head
        while current:
            item = current.contents
            current = item.next
            flags = item.flags
            if not item.addr or not flags & _IFF_UP or not flags & _IFF_RUNNING or flags & _IFF_LOOPBACK:
                continue
            # sockaddr_in begins with family (length + family on macOS),
            # port and the four network-order bytes of the IPv4 address.
            family = (ctypes.c_ubyte.from_address(item.addr + 1) if sys.platform == "darwin"
                      else ctypes.c_ushort.from_address(item.addr))
            if family.value == socket.AF_INET:
                host = socket.inet_ntoa(ctypes.string_at(item.addr + 4, 4))
                if valid_direct_host(host):
                    addresses.add(host)
    finally:
        libc.freeifaddrs(head)
    return tuple(sorted(addresses))


class MultiServer:
    """Keep the SSH listener alive independently of optional network interfaces."""

    def __init__(self, loopback, bind, *, interval=2.0):
        self.socket = loopback.socket
        self._loopback = loopback
        self._bind = bind
        self._interval = interval
        self._stop = threading.Event()
        self._watcher = threading.Thread(target=self._watch, name="omo-network", daemon=True)

    def serve_forever(self):
        if self._stop.is_set():
            return
        try:
            self._watcher.start()
            self._loopback.serve_forever()
        finally:
            self.shutdown()

    def shutdown(self):
        self._stop.set()
        try:
            self._loopback.shutdown()
        finally:
            if self._watcher.ident is not None:
                self._watcher.join()

    def _watch(self):
        # Only this thread owns the private listeners. Shutdown closes both the
        # accept socket and the existing connections on the removed interface.
        listeners = {}
        failed = set()
        try:
            while not self._stop.is_set():
                try:
                    addresses = set(private_addresses())
                except OSError as exc:
                    _log.warning("Cannot enumerate private interfaces: %s", exc)
                    self._stop.wait(self._interval)
                    continue
                for host, (server, thread) in list(listeners.items()):
                    if host not in addresses or not thread.is_alive():
                        server.shutdown()
                        thread.join()
                        del listeners[host]
                failed.intersection_update(addresses)
                for host in sorted(addresses - listeners.keys()):
                    if self._stop.is_set():
                        break
                    try:
                        server = self._bind(host)
                    except (OSError, OmoError) as exc:
                        if host not in failed:
                            _log.warning("Cannot listen on %s. Will retry: %s", host, exc)
                            failed.add(host)
                        continue
                    failed.discard(host)
                    thread = threading.Thread(target=server.serve_forever,
                                              name=f"omo-network-{host}", daemon=True)
                    thread.start()
                    listeners[host] = server, thread
                self._stop.wait(self._interval)
        finally:
            for server, thread in listeners.values():
                server.shutdown()
                thread.join()
