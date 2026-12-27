"""Paired gateway security: browser sessions, local device bridge, loopback binding and management."""

from __future__ import annotations

import queue
import socket
import sys
import threading
import time
from contextlib import ExitStack, contextmanager

import pytest
from botlab.hil import gateway as botlab_gateway
from botlab.hil import protocol
from botlab.hil.agent import AgentState, serve_stream
from botlab.hil.protocol import HilError, receive, send

from omo import transport, wire
from omo._cli import main
from omo._errors import OmoError
from omo.bus import INFO, STATE
from omo.gateway import serve_controller
from omo.hil import gateway as omo_gateway
from omo.hil.agent import BoardAgent
from omo.hil.gateway import valid_browser_origin
from omo.manage import REPLY, REQUEST, Keeper
from omo.ros import serve
from omo.wire.bus import WireBus
from tests.omo.support import BROWSER, INITIAL

from .gateway_support import (
    DEVICE,
    ORIGIN,
    TOKEN,
    AgentThread,
    EchoBackend,
    InvalidStatus,
    WebSocketStream,
    browser_socket,
    dial_agent,
    expect_close,
    open_pipe,
    session_socket,
    status,
    wait_owners,
    wait_registered,
    wait_replaced,
)
from .gateway_support import gateway as gateway

# -- paired gateway sessions ------------------------------------------


def test_valid_browser_origin():
    for origin in (ORIGIN, "http://127.0.0.1:5177", "http://localhost:3000",
                   "http://[::1]", "https://192.0.2.1:8443", "https://[2001:db8::1]:8443"):
        assert valid_browser_origin(origin)
    for origin in ("", "null", "*", "file://", "http://example.org", "http://192.0.2.1",
                   "http://localhost.example", "http://[::]", "http://127.1", "https://127.0.0.999",
                   "https://*.example.org", "https://user:secret@example.org", "https://@example.org",
                   "https://bad..example", "https://-bad.example", "https://[::1%lo0]",
                   "https://localhost:0", "https://localhost:65536", "https://localhost:",
                   ORIGIN + "/", ORIGIN + "/app", ORIGIN + "?", ORIGIN + "#", ORIGIN + "\n",
                   ORIGIN + " " + ORIGIN, ORIGIN + "," + ORIGIN):
        assert not valid_browser_origin(origin)


@pytest.fixture
def board(request, tmp_path, monkeypatch, gateway):
    """Registered device bound to the test gateway."""
    endpoint, server_gateway = gateway
    monkeypatch.setenv("BOTLAB_HIL_TOKEN", TOKEN)
    # Exercise the same two-argument dispatch override used on the board.
    monkeypatch.setattr(protocol, "TIMING", getattr(request, "param", False))
    models = tmp_path / "models"
    agent = AgentThread(endpoint, DEVICE, models, state=BoardAgent(models, EchoBackend(), root=tmp_path))
    wait_registered(server_gateway)
    yield agent
    agent.close()


def test_session_allows_binary_hello_again_after_browser_refresh(gateway, board):
    endpoint, server = gateway
    with session_socket(endpoint) as owner:
        for _ in range(2):
            previous = server.agents[DEVICE]
            with browser_socket(endpoint) as raw:
                stream = WebSocketStream(raw)
                send(stream, {"op": "hello"})
                assert receive(stream)["ok"] is True
            wait_replaced(server, previous)
        owner.close()
        wait_owners(server, 0)
        with browser_socket(endpoint) as raw:
            assert expect_close(raw) == (1008, "browser session unavailable")


def test_gateway_browser_is_bound_and_revoked_before_any_data(gateway):
    endpoint, server = gateway
    with dial_agent(endpoint), session_socket(endpoint) as owner:
        wait_registered(server)
        with browser_socket(endpoint) as browser:
            deadline = time.monotonic() + 5
            while server.agents[DEVICE].host is None:
                assert time.monotonic() < deadline, "browser did not claim its device on connection"
                time.sleep(0.01)
            with browser_socket(endpoint) as other:
                assert expect_close(other) == (1008, "device busy")
            owner.close()
            assert expect_close(browser) == (1008, "gateway session ended")


@pytest.mark.parametrize("ending", ["close", "drop", "extra"])
def test_gateway_session_end_closes_only_its_coordinator(gateway, ending):
    endpoint, server = gateway
    with dial_agent(endpoint) as agent, session_socket(endpoint) as owner:
        wait_registered(server)
        with browser_socket(endpoint) as browser:
            browser.send(b"opaque hello")
            assert agent.recv(timeout=5) == b"opaque hello"
            if ending == "drop":
                owner.socket.shutdown(socket.SHUT_RDWR)
            elif ending == "extra":
                owner.send("https://other.example")
                assert expect_close(owner) == (1008, "unexpected session data")
            else:
                owner.close()
            assert expect_close(browser) == (1008, "gateway session ended")
            wait_owners(server, 0)


def test_gateway_overlapping_origins_and_duplicate_owners(gateway):
    endpoint, server = gateway
    with dial_agent(endpoint) as agent, session_socket(endpoint) as first, \
            session_socket(endpoint) as second, session_socket(endpoint, "http://localhost:1234") as other:
        wait_registered(server)
        with browser_socket(endpoint) as browser:
            browser.send(b"first")
            assert agent.recv(timeout=5) == b"first"
            first.close()
            other.close()
            wait_owners(server, 1)
            browser.send(b"still paired")
            assert agent.recv(timeout=5) == b"still paired"
            with browser_socket(endpoint, "http://localhost:1234") as unpaired:
                assert expect_close(unpaired) == (1008, "browser session unavailable")
            second.close()
            assert expect_close(browser) == (1008, "gateway session ended")


def test_gateway_origin_revocation_does_not_close_native_clients(gateway):
    endpoint, server = gateway
    headers = [("Authorization", f"Bearer {TOKEN}")]
    with dial_agent(endpoint) as agent, session_socket(endpoint) as owner:
        wait_registered(server)
        with browser_socket(endpoint, headers=headers) as client:
            client.send(b"first")
            assert agent.recv(timeout=5) == b"first"
            owner.close()
            wait_owners(server, 0)
            client.send(b"still paired")
            assert agent.recv(timeout=5) == b"still paired"


def test_gateway_origin_grant_requires_exact_device_origin_and_route(gateway):
    endpoint, server = gateway
    with dial_agent(endpoint) as agent:
        wait_registered(server)
        with browser_socket(endpoint) as ordinary:
            assert expect_close(ordinary) == (1008, "browser session unavailable")
        with session_socket(endpoint):
            previous = server.agents[DEVICE]
            for options in ({"device": "different"}, {"origin": ORIGIN + ".other.example"},
                            {"origin": ORIGIN + ":443"}):
                with browser_socket(endpoint, **options) as raw:
                    assert expect_close(raw) == (1008, "browser session unavailable")
            for options in ({"channel": "agent"}, {"headers": [("Authorization", "Bearer wrong")]}):
                with browser_socket(endpoint, **options) as raw:
                    assert expect_close(raw) == (1008, "invalid gateway token")
            for origin in (None, "null", ORIGIN + " " + ORIGIN, "http://example.org"):
                with browser_socket(endpoint, origin) as raw:
                    assert expect_close(raw) == (1008, "invalid browser origin")
            with pytest.raises(InvalidStatus):
                browser_socket(endpoint, headers=[("Origin", ORIGIN)])
            assert server.agents[DEVICE] is previous
            with browser_socket(endpoint) as raw:
                raw.send(b"permitted")
                assert agent.recv(timeout=5) == b"permitted"


def test_gateway_session_only_accepts_master_header(gateway):
    endpoint, server = gateway
    with session_socket(endpoint):
        for headers in (None, [("Authorization", "Bearer wrong")],
                        [("Authorization", f"Bearer {TOKEN}")] * 2):
            with browser_socket(endpoint, channel="session", headers=headers) as raw:
                assert expect_close(raw) == (1008, "invalid gateway token")
        wait_owners(server, 1)


def test_gateway_session_rejects_missing_or_malformed_origin(gateway, monkeypatch):
    endpoint, server = gateway
    monkeypatch.setattr("omo.hil.gateway.AUTH_TIMEOUT", 0.1)
    for value in (None, "null", "*", ORIGIN + "/", ORIGIN + " " + ORIGIN, ORIGIN.encode()):
        with browser_socket(endpoint, None, channel="session",
                            headers=[("Authorization", f"Bearer {TOKEN}")]) as raw:
            if value is None:
                assert expect_close(raw) == (1008, "gateway authentication timeout")
            else:
                raw.send(value)
                assert expect_close(raw) == (1008, "invalid browser origin")
    wait_owners(server, 0)


def test_gateway_browser_session_allows_control_and_rejects_legacy_load(board, gateway):
    """An authorized browser connection can handshake, start a session, and list projects;
    legacy standalone model-service ``load`` is rejected."""
    endpoint, _ = gateway
    with session_socket(endpoint), browser_socket(endpoint) as raw:
        stream = WebSocketStream(raw)
        send(stream, {"op": "hello"})
        assert receive(stream)["ok"] is True
        send(stream, {"op": "start"})
        started = receive(stream)
        assert started["ok"] is True and isinstance(started["session"], str)
        send(stream, {"op": "projects.list"})
        listed = receive(stream)
        assert listed["ok"] is True and listed["projects"] == []
        send(stream, {"op": "load", "session": started["session"], "sha256": "0" * 64, "data": ""})
        loaded = receive(stream)
        assert loaded["ok"] is False


@pytest.mark.parametrize("before_hello", [True, False])
def test_gateway_browser_rejects_text_frames(board, gateway, before_hello):
    endpoint, _ = gateway
    with session_socket(endpoint), browser_socket(endpoint) as raw:
        if not before_hello:
            stream = WebSocketStream(raw)
            send(stream, {"op": "hello"})
            assert receive(stream)["ok"] is True
        raw.send('{"op":"hello"}')
        assert expect_close(raw) == (1008, "binary frames required")

# -- board gateway ----------------------------------------------------


def test_board_gateway_requires_local_authorization(monkeypatch, tmp_path):
    monkeypatch.delenv("BOTLAB_HIL_GATEWAY_TOKEN", raising=False)
    for address, device, reason in [
        ("0.0.0.0", DEVICE, "loopback"),
        ("127.0.0.1", "device/id", "device ID"),
        ("127.0.0.1", DEVICE, "BOTLAB_HIL_GATEWAY_TOKEN"),
    ]:
        with pytest.raises(OmoError, match=reason):
            serve.run((address, 0), tmp_path, local=True, device=device)


def test_single_service_keeps_project_management_and_forgets_disconnected_page(tmp_path, monkeypatch):
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    # The local service doesn't use ROS, even if the launching shell advertises it.
    monkeypatch.setenv("ROS_DISTRO", "humble")
    monkeypatch.setenv("ROS_VERSION", "2")
    started = queue.Queue()
    create = serve._gateway
    released = threading.Event()

    def capture(device, port, root, page, **options):
        handle = page.serve_peer

        def paired(stream):
            try:
                handle(stream)
            finally:
                released.set()

        page.serve_peer = paired
        server = create(device, port, root, page, **options)
        started.put(server)
        return server

    monkeypatch.setattr(serve, "_gateway", capture)
    service = threading.Thread(
        target=serve.run, args=(("127.0.0.1", 0), tmp_path), kwargs={"local": True, "device": DEVICE}, daemon=True,
    )
    service.start()
    server = started.get(timeout=5)
    url = f"ws://127.0.0.1:{server.socket.getsockname()[1]}"
    try:
        with session_socket(url) as owner, browser_socket(url) as ws:
            open_pipe(ws)
            assert not status(ws, 1)["ready"]
            ws.send(wire.encode(INFO, transport.encode_info(BROWSER))
                    + wire.encode(STATE, transport.encode_state(INITIAL)))
            assert status(ws, 2)["ready"]
            # Disconnect in the middle of another envelope.
            ws.send(wire.encode(REQUEST, '{"id":3,"op":"status"}')[:7])
            owner.close()
            assert expect_close(ws)[0] == 1008
        assert released.wait(5)
        with session_socket(url), browser_socket(url) as ws:
            open_pipe(ws)
            assert not status(ws, 4)["ready"]
            ws.send(wire.encode(INFO, transport.encode_info(BROWSER)))
            ws.send(wire.encode(STATE, transport.encode_state(INITIAL)))
            assert status(ws, 5)["generation"] == 2
    finally:
        server.shutdown()
        service.join(timeout=5)
        assert not service.is_alive()


def test_revocation_discards_another_envelope_in_the_same_read():
    bus = wire.WireBus()
    seen = []

    class Stream:
        def settimeout(self, value):
            pass

        def recv(self, size):
            return wire.encode(REQUEST, "first") + wire.encode(REQUEST, "next")

        def check_lease(self):
            if seen:
                raise OSError("revoked")

        def close(self):
            pass

    bus.subscribe(REQUEST, seen.append)
    with pytest.raises(OSError, match="revoked"):
        bus.serve_peer(Stream())
    assert seen == ["first"] and not bus.connected


@pytest.mark.parametrize("end", ["revoked", "disconnected"])
def test_queued_management_does_not_survive_its_page(tmp_path, end):
    bus = wire.WireBus()
    keeper = Keeper(bus, tmp_path)
    seen, writes = [], []
    started, proceed, revoked = threading.Event(), threading.Event(), threading.Event()

    class Stream:
        def check_lease(self):
            if revoked.is_set():
                raise OSError("revoked")

        def sendall(self, frame):
            writes.append(frame)

        def close(self):
            pass

    def blocking(request):
        seen.append(request["id"])
        started.set()
        proceed.wait(5)
        return {}

    bus.attach(Stream())
    keeper._ops["wait"] = blocking
    keeper.start()
    try:
        keeper._asked('{"id":1,"op":"wait"}')
        assert started.wait(5)
        keeper._asked('{"id":2,"op":"wait"}')
        if end == "revoked":
            revoked.set()
        else:
            bus.close()
    finally:
        proceed.set()
        keeper.close()
        bus.close()
    assert seen == [1]
    assert not writes


def test_slow_reply_cannot_follow_reused_request_id_to_another_page(monkeypatch):
    bus = wire.WireBus()
    old, first = socket.socketpair()
    new, second = socket.socketpair()
    bus.attach(old)
    request_connection = bus.connection

    def encode_during_reconnect(*args, **kwargs):
        bus._lost("first page gone")
        bus._connected(new)
        return wire.encode(*args, **kwargs)

    monkeypatch.setattr("omo.wire.bus.encode", encode_during_reconnect)
    with first, second:
        try:
            bus.publish(REPLY, '{"id":1}', expected_connection=request_connection)
            assert bus.connection != request_connection
            second.setblocking(False)
            with pytest.raises(BlockingIOError):
                second.recv(1)
        finally:
            bus.close()


@pytest.mark.parametrize("operation", [
    {"op": "start"}, {"op": "infer"}, {"op": "load"}, {"op": "projects.stage"},
    {"op": "projects.list"}, {"op": "blob.get"}, {"op": "pipe.open", "name": "other"},
])
def test_only_the_controller_pipe_is_available_after_hello(operation):
    page, server = socket.socketpair()
    with page, server:
        send(page, {"op": "hello"})
        send(page, operation)
        serve_controller(server, None)
        assert receive(page)["device"]["pipes"] == ["omo"]
        assert receive(page)["ok"] is False


@pytest.mark.parametrize("message", [{"op": "hello"}, {"op": "pipe.open", "name": "omo"}])
def test_no_tensor_payload_on_control_handshake(message):
    page, server = socket.socketpair()
    with page, server:
        if message["op"] == "pipe.open":
            send(page, {"op": "hello"})
        send(page, message, sections=[b"1234"])
        serve_controller(server, None)
        if message["op"] == "pipe.open":
            assert receive(page)["ok"]
        assert not receive(page)["ok"]


def test_pipe_cannot_skip_discovery():
    page, server = socket.socketpair()
    with page, server:
        send(page, {"op": "pipe.open", "name": "omo"})
        serve_controller(server, None)
        assert not receive(page)["ok"]


def test_local_pipe_failure_never_sends_gateway_errors_after_handover():
    class Broken:
        def serve_peer(self, stream):
            raise OSError("lost controller")

    page, server = socket.socketpair()
    with page, server:
        send(page, {"op": "hello"})
        send(page, {"op": "pipe.open", "name": "omo"})
        with pytest.raises(OSError, match="lost controller"):
            serve_controller(server, Broken())
        assert receive(page)["ok"]
        assert receive(page)["pipe"] == "omo"
        server.close()
        assert page.recv(1) == b""

# -- local device gateway ---------------------------------------------


AUTH = [("Authorization", f"Bearer {TOKEN}")]


@contextmanager
def local_server(callback):
    service = omo_gateway.BoardGateway(TOKEN, local=(DEVICE, callback))
    server = omo_gateway.make_server(service, "127.0.0.1", 0)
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
    grant = omo_gateway._Grant()
    grant.owners = 1

    class Socket:
        def recv(self, timeout):
            grant.owners = 0
            return b"stale"

    stream = omo_gateway._LocalStream(Socket(), grant, threading.Event())
    with pytest.raises(OSError, match="session ended"):
        stream.recv(5)
    with pytest.raises(OSError, match="session ended"):
        stream.check_lease()
    with pytest.raises(OSError, match="session ended"):
        stream.sendall(b"stale")


def test_local_stream_holds_the_device_to_the_frame_limit(monkeypatch):
    """The gateway does not parse what it relays, but what the built-in device
    writes to an authorized browser is held to the gateway's frame limit; a
    frame over it ends the connection. (The limit on what a browser sends is
    the websocket server's, botlab-python's ``make_server``.)"""
    assert omo_gateway.MAX_FRAME_BYTES == 48 * 1024 * 1024
    monkeypatch.setattr(omo_gateway, "MAX_FRAME_BYTES", 128)

    def echo(stream):
        stream.sendall(stream.recv(128))
        stream.sendall(b"x" * 129)

    with local_server(echo) as (url, service):
        with browser_socket(url, None, headers=AUTH) as ws:
            ws.send(b"x" * 128)
            assert ws.recv(timeout=5) == b"x" * 128
            assert expect_close(ws)[0] == 1000
        wait_released(service)

# -- gateway loopback binding -----------------------------------------


HOST = "192.168.42.5"


def test_a_device_gateway_binds_loopback_only():
    service = botlab_gateway.Gateway(TOKEN, local=(DEVICE, lambda stream: None))
    for host in ("0.0.0.0", "::", "board.local", "8.8.8.8", "172.32.0.1", "192.0.2.1",
                 "192.168.1.1/24", HOST):
        with pytest.raises(HilError, match="loopback"):
            omo_gateway.make_server(service, host, 0)
    server = omo_gateway.make_server(service, "127.0.0.1", 0)
    try:
        assert server.socket.getsockname()[0] == "127.0.0.1"
    finally:
        server.shutdown()


def test_management_refuses_a_lan_address_and_the_removed_option(tmp_path):
    with pytest.raises(OmoError, match="loopback"):
        serve.run((HOST, 0), tmp_path, local=True, device=DEVICE)
    with pytest.raises(OmoError, match="--direct-token-file requires --device"):
        serve.run(("127.0.0.1", 0), tmp_path, local=True, direct_token_file=tmp_path / "direct.token")
    with pytest.raises(SystemExit) as stopped:
        main(["serve", "--device", DEVICE, "--direct", "--listen", f"{HOST}:50060"])
    assert stopped.value.code == 2


def test_a_terminal_never_generates_a_gateway_token(tmp_path, monkeypatch):
    monkeypatch.delenv("BOTLAB_HIL_GATEWAY_TOKEN", raising=False)
    monkeypatch.setattr(sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(sys.stderr, "isatty", lambda: True)
    with pytest.raises(OmoError, match="BOTLAB_HIL_GATEWAY_TOKEN"):
        serve._gateway(DEVICE, 0, tmp_path, None)
