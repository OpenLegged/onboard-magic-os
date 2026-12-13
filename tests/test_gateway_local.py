"""Pair the gateway directly with the agent dispatch loop on the same board."""

import threading
import time
from contextlib import ExitStack, contextmanager

import pytest

from botlab.hil import gateway
from botlab.hil.agent import AgentState, serve_stream
from botlab.hil.protocol import HilError, receive, send
from botlab.hil.wsstream import WebSocketStream
from omo.ros import serve
from omo.wire.bus import WireBus
from tests.test_hil_gateway import (
    DEVICE,
    ORIGIN,
    TOKEN,
    EchoBackend,
    browser_socket,
    expect_close,
    session_socket,
)

AUTH = [("Authorization", f"Bearer {TOKEN}")]


@contextmanager
def local_server(callback):
    service = gateway.Gateway(TOKEN, local=(DEVICE, callback))
    server = gateway.make_server(service, "127.0.0.1", 0)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield f"ws://127.0.0.1:{server.socket.getsockname()[1]}", service
    finally:
        server.shutdown()
        thread.join(timeout=5)
        assert not thread.is_alive()


def wait_released(service):
    deadline = time.monotonic() + 5
    while service.agents[DEVICE].host is not None:
        assert time.monotonic() < deadline, "local pairing wasn't released"
        time.sleep(0.01)


def test_local_registration_is_fixed_and_requires_authorization():
    calls = []
    with local_server(calls.append) as (url, service):
        for channel in ("device", "session"):
            with browser_socket(url, device="other", channel=channel, headers=AUTH) as ws:
                assert expect_close(ws) == (1008, "unknown device")
        with browser_socket(url, channel="agent", headers=AUTH) as ws:
            assert expect_close(ws) == (1008, "agent registration disabled")
        with browser_socket(url, headers=[("Authorization", "Bearer wrong")]) as ws:
            assert expect_close(ws) == (1008, "invalid gateway token")
        with browser_socket(url) as ws:
            assert expect_close(ws) == (1008, "browser session unavailable")
        with session_socket(url), browser_socket(url, ORIGIN + ".other.example") as ws:
            assert expect_close(ws) == (1008, "browser session unavailable")
        assert not calls
        assert list(service.agents) == [DEVICE]


def test_local_serves_agent_exclusively_and_reconnects_without_registration(tmp_path):
    state = AgentState(tmp_path / "models", EchoBackend())

    def handle(stream):
        try:
            serve_stream(state, stream)
        finally:
            state.disconnect(stream)

    with local_server(handle) as (url, service), session_socket(url) as owner:
        for _ in range(2):
            with browser_socket(url) as ws:
                stream = WebSocketStream(ws)
                stream.settimeout(5)
                send(stream, {"op": "hello"})
                assert receive(stream)["device"]["backend"] == "echo"
                send(stream, {"op": "start"})
                assert receive(stream)["ok"]
                with browser_socket(url, headers=AUTH) as second:
                    assert expect_close(second) == (1008, "device busy")
            wait_released(service)
            assert state.owner is None
        with browser_socket(url, None, headers=AUTH) as ws:
            stream = WebSocketStream(ws)
            stream.settimeout(5)
            owner.close()
            send(stream, {"op": "hello"})
            assert receive(stream)["ok"]


def test_shutdown_closes_ssh_session_and_idle_native_device_before_pipe_open():
    with ExitStack() as clients:
        with local_server(lambda stream: stream.recv(1)) as (url, service):
            session = clients.enter_context(session_socket(url))
            host = clients.enter_context(browser_socket(url, None, headers=AUTH))
            deadline = time.monotonic() + 5
            while service.agents[DEVICE].host is None:
                assert time.monotonic() < deadline
                time.sleep(0.01)
        assert expect_close(session)[0] == 1001
        assert expect_close(host)[0] == 1001
        wait_released(service)


def test_local_shutdown_can_precede_serve_forever():
    service = gateway.Gateway(TOKEN, local=(DEVICE, lambda _: None))
    server = gateway.make_server(service, "127.0.0.1", 0)
    stop = threading.Thread(target=server.shutdown, daemon=True)
    stop.start()
    stop.join(timeout=5)
    assert not stop.is_alive()
    assert server.socket.fileno() == -1
    server.serve_forever()
    server.shutdown()


def test_service_reports_early_simulation_failure_without_waiting_for_gateway(tmp_path, monkeypatch):
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    bus = WireBus()
    errors = []

    def fail():
        raise RuntimeError("simulation failed at startup")

    def run():
        try:
            serve._run_service(bus, WireBus(), tmp_path, namespace="/omo", timeout=5,
                               inspection=None, device=DEVICE, port=0)
        except Exception as error:
            errors.append(str(error))

    monkeypatch.setattr(bus, "spin_forever", fail)
    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    thread.join(timeout=5)
    assert not thread.is_alive()
    assert errors == ["simulation failed at startup"]


def test_local_revocation_discards_partial_stream_and_queued_messages():
    first, resume = threading.Event(), threading.Event()
    received = []

    def handle(stream):
        received.append(stream.recv(1))
        first.set()
        if resume.wait(5):
            received.append(stream.recv(1))

    with local_server(handle) as (url, service), session_socket(url) as owner:
        with browser_socket(url) as ws:
            ws.send(b"ab")
            ws.send(b"c")
            assert first.wait(5)
            owner.close()
            assert expect_close(ws) == (1008, "gateway session ended")
            resume.set()
            wait_released(service)
            assert received == [b"a"]
        with session_socket(url), browser_socket(url) as ws:
            ws.send(b"de")
            assert expect_close(ws)[0] == 1000
        assert received == [b"a", b"d", b"e"]


def test_local_grant_is_checked_after_a_blocking_receive():
    grant = gateway._Grant()
    grant.owners = 1

    class Socket:
        def recv(self, timeout):
            grant.owners = 0
            return b"stale"

    stream = gateway._LocalStream(Socket(), grant, threading.Event())
    with pytest.raises(OSError, match="session ended"):
        stream.recv(5)
    with pytest.raises(OSError, match="session ended"):
        stream.check_lease()
    with pytest.raises(OSError, match="session ended"):
        stream.sendall(b"stale")


def test_websocket_partial_reads_share_the_unread_tail_but_return_bytes():
    payload = bytes(range(256)) * 8192
    messages = iter((payload, b"next"))

    class Socket:
        def recv(self, timeout):
            return next(messages)

    stream = WebSocketStream(Socket())
    for offset in range(0, len(payload), 65535):
        chunk = stream.recv(65535)
        assert type(chunk) is bytes
        assert chunk == payload[offset:offset + 65535]
        if offset + len(chunk) < len(payload):
            assert stream._buffer.obj is payload
    assert stream._buffer is None
    assert stream.recv(65535) == b"next"


def test_local_websocket_limits_in_both_directions(monkeypatch):
    assert gateway.MAX_FRAME_BYTES == 48 * 1024 * 1024
    monkeypatch.setattr(gateway, "MAX_FRAME_BYTES", 128)

    def echo(stream):
        stream.sendall(stream.recv(128))
        stream.sendall(b"x" * 129)

    with local_server(echo) as (url, service):
        with browser_socket(url, None, headers=AUTH) as ws:
            ws.send(b"x" * 128)
            assert ws.recv(timeout=5) == b"x" * 128
            assert expect_close(ws)[0] == 1000
        wait_released(service)
        with browser_socket(url, None, headers=AUTH) as ws:
            ws.send(b"x" * 129)
            assert expect_close(ws)[0] == 1009


def test_make_server_requires_loopback():
    with pytest.raises(HilError, match="loopback"):
        gateway.make_server(gateway.Gateway(TOKEN), "0.0.0.0", 0)
