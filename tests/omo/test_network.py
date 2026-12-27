"""Exercise private interface changes without exposing a real network socket."""
from __future__ import annotations

import ctypes
import queue
import socket
import threading
from contextlib import closing
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from botlab.hil.gateway import Gateway, make_server

from omo import network

from .gateway_support import DEVICE, TOKEN, dial, expect_close

LAN = "10.0.0.12"
USB = "169.254.33.48"


@pytest.mark.parametrize("platform", ["linux", "darwin"])
def test_interface_addresses_are_filtered_and_deduplicated(monkeypatch, platform):
    monkeypatch.setattr(network, "sys", SimpleNamespace(platform=platform))
    live = network._IFF_UP | network._IFF_RUNNING
    entries = [
        (None, live),
        (LAN, live),
        (USB, live),
        (LAN, live),
        ("192.168.3.20", live),
        ("0.0.0.0", live),
        ("8.8.8.8", live),
        ("127.0.0.1", live),
        ("10.2.3.4", network._IFF_UP),
        ("10.2.3.5", network._IFF_RUNNING),
        ("10.2.3.6", live | network._IFF_LOOPBACK),
        ("10.2.3.7", live, socket.AF_INET6),
    ]
    buffers = []
    head = ctypes.POINTER(network._IfAddrs)()
    for host, flags, *other in entries:
        address = None
        if host:
            family = other[0] if other else socket.AF_INET
            prefix = bytes([16, family]) if platform == "darwin" else bytes(ctypes.c_ushort(family))
            buffers.append(ctypes.create_string_buffer(prefix + b"\0\0" + socket.inet_aton(host)))
            address = ctypes.addressof(buffers[-1])
        head = ctypes.pointer(network._IfAddrs(head, b"usb0", flags, address))

    def getifaddrs(output):
        ctypes.cast(output, ctypes.POINTER(type(head)))[0] = head
        return 0

    libc = Mock(getifaddrs=getifaddrs)
    monkeypatch.setattr(ctypes, "CDLL", lambda *a, **kw: libc)
    assert network.private_addresses() == (LAN, USB, "192.168.3.20")
    libc.freeifaddrs.assert_called_once()


def test_enumeration_failure(monkeypatch):
    monkeypatch.setattr(network, "sys", SimpleNamespace(platform="linux"))
    libc = Mock()
    libc.getifaddrs.return_value = -1
    monkeypatch.setattr(ctypes, "CDLL", lambda *a, **kw: libc)
    with pytest.raises(OSError):
        network.private_addresses()
    libc.freeifaddrs.assert_not_called()


def _listener():
    def echo(stream):
        while True:
            stream.sendall(stream.recv(1))

    return make_server(Gateway(TOKEN, local=(DEVICE, echo)), "127.0.0.1", 0)


def _client(server):
    peer = dial(f"ws://127.0.0.1:{server.socket.getsockname()[1]}", DEVICE)
    peer.settimeout(5)
    return closing(peer)


def _ping(peer):
    peer.sendall(b"x")
    assert peer.recv(1) == b"x"


def test_usb_hotplug_and_binding_retry_leave_ssh_running(monkeypatch):
    changes = queue.Queue()
    addresses = (LAN, LAN)
    scans = 0

    def scan():
        nonlocal scans
        scans += 1
        if scans == 1:
            raise OSError("try again")
        return addresses

    def bind(host):
        if host == LAN and scans == 2:
            raise OSError("port busy")
        listener = _listener()
        changes.put((host, listener))
        return listener

    monkeypatch.setattr(network, "private_addresses", scan)
    ssh = _listener()
    group = network.MultiServer(ssh, bind, interval=0.01)
    assert group.socket is ssh.socket
    worker = threading.Thread(target=group.serve_forever, daemon=True)
    worker.start()
    try:
        with _client(group) as session:
            _ping(session)
            host, lan = changes.get(timeout=5)
            assert host == LAN and scans >= 3
            with _client(lan) as first:
                _ping(first)
                addresses = (LAN, USB)
                host, usb = changes.get(timeout=5)
                assert host == USB
                with _client(usb) as second:
                    _ping(second)
                    addresses = (USB,)
                    assert expect_close(first.websocket)[0] == 1001
                    _ping(session)
                    _ping(second)
                    addresses = (LAN, USB)
                    host, replacement = changes.get(timeout=5)
                    assert host == LAN
                    assert lan.socket.fileno() == -1
                    with _client(replacement) as third:
                        _ping(third)
                        group.shutdown()
                        for peer in session, second, third:
                            assert expect_close(peer.websocket)[0] == 1001
    finally:
        group.shutdown()
        worker.join(timeout=5)
    assert changes.empty()
    assert not worker.is_alive()
    assert all(server.socket.fileno() == -1 for server in (ssh, usb, replacement))


def test_shutdown_before_start_does_not_open_interfaces(monkeypatch):
    monkeypatch.setattr(network, "private_addresses", lambda: (LAN,))
    bind = Mock()
    group = network.MultiServer(_listener(), bind)
    group.shutdown()
    group.serve_forever()
    bind.assert_not_called()
    assert group.socket.fileno() == -1


def test_keyboard_interrupt_cleans_up_private_listeners(monkeypatch):
    monkeypatch.setattr(network, "private_addresses", lambda: (LAN,))
    started = threading.Event()
    stopped = threading.Event()
    listener = Mock()
    listener.serve_forever.side_effect = lambda: (started.set(), stopped.wait(5))
    listener.shutdown.side_effect = stopped.set

    def interrupt():
        assert started.wait(5)
        raise KeyboardInterrupt

    ssh = Mock()
    ssh.serve_forever.side_effect = interrupt
    group = network.MultiServer(ssh, lambda host: listener, interval=30)
    with pytest.raises(KeyboardInterrupt):
        group.serve_forever()
    assert stopped.is_set()
    ssh.shutdown.assert_called_once()
    listener.shutdown.assert_called_once()
