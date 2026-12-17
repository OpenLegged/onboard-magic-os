"""HIL device-gateway flows: outbound agent registration, transparent relay,
exclusive pairing, device-restart takeover and stale-session rejection.

These cover the *functional* acceptance tier only: the model executes
correctly through the gateway. The wall-clock tier (loop rate at the
project's control_hz) is measured on real hardware via `botlab target bench`.
"""

from __future__ import annotations

import base64
import errno
import gc
import hashlib
import inspect
import json
import os
import socket
import struct
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from botlab.hil.agent import AgentState, serve_stream
from botlab.hil.agent import main as agent_main
from botlab.hil.gateway import Gateway, valid_browser_origin
from botlab.hil.host import HilHost
from botlab.hil.protocol import (
    LEASE_RELEASE_CLOSE_CODE,
    HilError,
    decode_tensors,
    encode_tensors,
    gateway_endpoint,
    receive,
    send,
)
from botlab.hil.service import gateway_main
from botlab.hil.targets import save_target
from botlab.hil.wsstream import WebSocketStream, connect_gateway

pytest.importorskip("websockets")
from websockets.exceptions import ConnectionClosed, InvalidStatus  # noqa: E402
from websockets.sync.client import connect as ws_connect  # noqa: E402

from botlab._websocket import serve as ws_serve  # noqa: E402

TOKEN = "gateway-test-token"
DEVICE = "bench-board"
ORIGIN = "https://botlab.enkeebot.com"
# websockets 17.1+ gates the historical connect (a plain connection object)
# behind legacy=True; 16.x, the Python 3.10 line, has only that behavior.
DIRECT = {"proxy": None} if "proxy" in inspect.signature(ws_connect).parameters else {}
LEGACY = {"legacy": True} if "legacy" in inspect.signature(ws_connect).parameters else {}


def test_legacy_keepalive_closes_an_unresponsive_connection():
    from botlab._websocket import start_keepalive

    closed = threading.Event()
    calls = []

    class SilentPeer:
        def ping(self):
            return threading.Event()

        def close(self, code, reason):
            calls.append((code, reason))
            closed.set()

    stopped = start_keepalive(SilentPeer(), interval=0.01, timeout=0.03)
    try:
        assert closed.wait(2)
        assert calls == [(1011, "keepalive ping timeout")]
    finally:
        stopped.set()


def test_server_shutdown_releases_wakeup_pipe():
    with ws_serve(lambda ws: None, "127.0.0.1", 0) as server:
        handles = [getattr(server, name, None) for name in ("shutdown_watcher", "shutdown_notifier")]
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        with ws_connect(f"ws://127.0.0.1:{server.socket.getsockname()[1]}", **DIRECT):
            pass
    thread.join(timeout=2)
    assert not thread.is_alive()
    del server
    gc.collect()
    for handle in handles:
        if isinstance(handle, int):  # POSIX pipe in websockets 13.1
            with pytest.raises(OSError) as error:
                os.fstat(handle)
            assert error.value.errno == errno.EBADF


class EchoBackend:
    """Deterministic stand-in backend: doubles every input port."""

    def describe(self):
        return {"backend": "echo", "provider": "test", "dtypes": ["float32"]}

    def load(self, path):
        spec = [{"name": "x", "dtype": "float32", "shape": [2]}]
        return object(), spec, spec

    def infer(self, handle, inputs):
        return {name: value * 2 for name, value in inputs.items()}

    def close(self, handle):
        pass


class AgentThread:
    """Resident board agent mirroring `botlab-agent connect`: one AgentState,
    redialing the gateway whenever a lease terminates or the link drops."""

    def __init__(self, endpoint: str, device: str, models_dir: Path, token: str = TOKEN,
                 pipes=None):
        self.endpoint, self.device, self.token = endpoint, device, token
        self.state = AgentState(models_dir, EchoBackend(), pipes=pipes)
        self.stop = threading.Event()
        self.stream = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while not self.stop.is_set():
            try:
                self.stream = connect_gateway(self.endpoint, "agent", self.device, self.token)
            except HilError:
                self.stop.wait(0.05)
                continue
            try:
                serve_stream(self.state, self.stream)
            except (OSError, EOFError, ValueError):
                pass
            finally:
                self.state.disconnect(self.stream)
                self.stream.close()
                self.stream = None

    def close(self):
        self.stop.set()
        # The agent may be between two connections: close whichever stream it
        # holds next, until the loop sees `stop`.
        deadline = time.monotonic() + 5
        while self.thread.is_alive() and time.monotonic() < deadline:
            stream = self.stream
            if stream:
                stream.close()
            self.thread.join(timeout=0.05)


def wait_registered(server_gateway: Gateway, device: str = DEVICE, timeout: float = 5) -> None:
    deadline = time.monotonic() + timeout
    while device not in server_gateway.agents:
        assert time.monotonic() < deadline, f"device {device} never registered"
        time.sleep(0.02)


def wait_unregistered(server_gateway: Gateway, device: str = DEVICE) -> None:
    deadline = time.monotonic() + 5
    while device in server_gateway.agents:
        assert time.monotonic() < deadline, f"device {device} never deregistered"
        time.sleep(0.02)


def wait_replaced(server_gateway: Gateway, previous, device: str = DEVICE) -> None:
    """Wait until `previous`'s registration has been displaced by a new one.

    The resident agent redials within milliseconds of a terminated lease, so
    polling for an empty registry races the re-registration; comparing the
    registered `_Agent` object is deterministic.
    """
    deadline = time.monotonic() + 5
    while server_gateway.agents.get(device) is previous or device not in server_gateway.agents:
        assert time.monotonic() < deadline, f"device {device} registration never replaced"
        time.sleep(0.02)


@pytest.fixture
def gateway():
    server_gateway = Gateway(TOKEN)
    server = ws_serve(server_gateway.handler, "127.0.0.1", 0,
                      max_size=64 * 1024 * 1024, ping_interval=5, ping_timeout=5)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    yield f"ws://127.0.0.1:{server.socket.getsockname()[1]}", server_gateway
    server.shutdown()
    thread.join(timeout=5)


@pytest.fixture
def board(tmp_path, monkeypatch, gateway):
    """Registered device plus a gateway target the HilHost can connect to."""
    endpoint, server_gateway = gateway
    monkeypatch.setenv("BOTLAB_TARGETS_FILE", str(tmp_path / "targets.json"))
    monkeypatch.setenv("BOTLAB_HIL_TOKEN", TOKEN)
    agent = AgentThread(endpoint, DEVICE, tmp_path / "models")
    wait_registered(server_gateway)
    save_target({"id": "gw", "name": "Gateway board", "transport": "gateway",
                 "endpoint": endpoint, "device": DEVICE, "backend": "echo"})
    yield agent
    agent.close()


def load_echo_model(host: HilHost) -> str:
    content = b"echo-model-bytes"
    digest = hashlib.sha256(content).hexdigest()
    host.handle("POST", "/hil/models", {"session": host.session,
                                        "sha256": digest,
                                        "data": base64.b64encode(content).decode()})
    return digest


def run_inference(host: HilHost, digest: str, seq: int):
    return host.handle("POST", "/hil/infer", {
        "session": host.session, "seq": seq, "model": digest,
        "inputs": {"x": {"dtype": "float32", "shape": [2], "data": [1.0, 2.5]}}})


def dial(endpoint: str, device: str = DEVICE, token: str = TOKEN) -> WebSocketStream:
    return WebSocketStream(ws_connect(
        f"{endpoint}/device/{device}",
        additional_headers=[("Authorization", f"Bearer {token}")],
        open_timeout=5, max_size=64 * 1024 * 1024, **LEGACY))


def test_gateway_end_to_end(board, tmp_path):
    host = HilHost(tmp_path / "project", selected_target="gw")
    try:
        state = host.handle("POST", "/hil/connect", {"target": "gw"})
        assert state["connected"] is True
        assert state["device"]["backend"] == "echo"
        session = host.handle("POST", "/hil/start", {})["session"]
        digest = load_echo_model(host)
        result = run_inference(host, digest, 0)
        assert result["outputs"]["x"]["data"] == [2.0, 5.0]
        assert result["rtt_ms"] >= 0 and result["inference_ms"] >= 0

        # Serial multi-model loop stands in for the functional in-loop tier.
        for seq in range(1, 25):
            run_inference(host, digest, seq)
        host.handle("POST", "/hil/stop", {"session": session})
        assert host.handle("GET", "/hil/state")["session"] is None
    finally:
        host.close()


def test_gateway_unknown_device(gateway, tmp_path, monkeypatch):
    endpoint, _ = gateway
    monkeypatch.setenv("BOTLAB_TARGETS_FILE", str(tmp_path / "targets.json"))
    monkeypatch.setenv("BOTLAB_HIL_TOKEN", TOKEN)
    save_target({"id": "ghost", "name": "Ghost", "transport": "gateway",
                 "endpoint": endpoint, "device": "nobody-registered", "backend": "echo"})
    host = HilHost(tmp_path / "project", selected_target="ghost")
    try:
        with pytest.raises(HilError, match="unknown device"):
            host.handle("POST", "/hil/connect", {"target": "ghost"})
    finally:
        host.close()


def test_gateway_exclusive_pairing(board, tmp_path):
    first = HilHost(tmp_path / "project", selected_target="gw")
    second = HilHost(tmp_path / "project2", selected_target="gw")
    try:
        assert first.handle("POST", "/hil/connect", {"target": "gw"})["connected"] is True
        with pytest.raises(HilError, match="device busy"):
            second.handle("POST", "/hil/connect", {"target": "gw"})
        # The first coordinator keeps its exclusive link.
        first.handle("POST", "/hil/start", {})
        digest = load_echo_model(first)
        assert run_inference(first, digest, 0)["outputs"]["x"]["data"] == [2.0, 5.0]
    finally:
        first.close()
        second.close()


def dial_agent(endpoint: str, device: str = DEVICE):
    """Board-side channel with header auth, mirroring `botlab-agent connect`."""
    return ws_connect(f"{endpoint}/agent/{device}",
                      additional_headers=[("Authorization", f"Bearer {TOKEN}")],
                      open_timeout=5, max_size=64 * 1024 * 1024, **LEGACY)


class AgentReplies:
    """Minimal board side for pairing tests: acknowledge every HIL frame with
    ok, and record how the gateway ended the channel. The thread owns recv for
    the socket's lifetime — websockets forbids concurrent recv — so tests wait
    on ``expect`` instead of reading the socket themselves."""

    def __init__(self, raw):
        self.close = None
        self.done = threading.Event()

        def run():
            while True:
                try:
                    message = raw.recv(timeout=5)
                except TimeoutError:
                    continue
                except Exception as exc:
                    frame = getattr(exc, "rcvd", None)
                    self.close = (getattr(frame, "code", None),
                                  getattr(frame, "reason", None))
                    self.done.set()
                    return
                if not isinstance(message, bytes):
                    self.done.set()
                    return
                payload = json.dumps({"ok": True, "version": 2}).encode()
                raw.send(struct.pack("!I", len(payload)) + payload)

        threading.Thread(target=run, daemon=True).start()

    def expect(self, code: int, reason: str) -> None:
        assert self.done.wait(5), "gateway never closed the agent channel"
        assert self.close == (code, reason)


def test_gateway_coordinator_release_signals_instant_redial(gateway):
    """A coordinator that completes its close handshake releases the device
    with LEASE_RELEASE_CLOSE_CODE, so the resident agent redials at once and
    the next coordinator pairs without waiting out a retry interval."""
    endpoint, server_gateway = gateway
    agent = dial_agent(endpoint)
    board = AgentReplies(agent)
    wait_registered(server_gateway)
    coordinator = dial(endpoint)
    try:
        send(coordinator, {"op": "hello"})
        assert receive(coordinator)["ok"] is True
    finally:
        coordinator.close()  # clean 1000: the browser's deliberate disconnect
    board.expect(LEASE_RELEASE_CLOSE_CODE, "coordinator disconnected")

    # The redial is immediate and the next coordinator pairs against it.
    agent = dial_agent(endpoint)
    board = AgentReplies(agent)
    wait_registered(server_gateway)
    coordinator = dial(endpoint)
    try:
        send(coordinator, {"op": "hello"})
        assert receive(coordinator)["ok"] is True
    finally:
        coordinator.close()
        agent.close()


def test_gateway_abnormal_coordinator_drop_keeps_agent_backoff(gateway):
    """An abrupt coordinator death (no close frame) keeps today's semantics:
    the agent channel closes 1011 and the resident agent waits out its full
    retry interval before re-registering."""
    endpoint, server_gateway = gateway
    agent = dial_agent(endpoint)
    board = AgentReplies(agent)
    wait_registered(server_gateway)
    coordinator = dial(endpoint)
    try:
        send(coordinator, {"op": "hello"})
        assert receive(coordinator)["ok"] is True
        coordinator.websocket.socket.close()  # TCP drop: crash, not goodbye
    finally:
        coordinator.close()
    board.expect(1011, "coordinator disconnected")
    agent.close()


def test_wsstream_records_gateway_close_code():
    """The stream keeps the gateway's close code: the resident agent skips its
    retry backoff only for a delivered LEASE_RELEASE_CLOSE_CODE, never for an
    abrupt drop."""
    def closer(websocket):
        websocket.close(LEASE_RELEASE_CLOSE_CODE, "coordinator disconnected")

    def dropper(websocket):
        websocket.socket.close()

    for behavior, expected in ((closer, LEASE_RELEASE_CLOSE_CODE), (dropper, None)):
        server = ws_serve(behavior, "127.0.0.1", 0)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        stream = WebSocketStream(ws_connect(
            f"ws://127.0.0.1:{server.socket.getsockname()[1]}",
            open_timeout=5, **LEGACY))
        try:
            with pytest.raises(OSError):
                stream.recv(1)
            assert stream.close_code == expected
        finally:
            stream.close()
            server.shutdown()
            thread.join(timeout=5)


def test_gateway_bad_token(gateway, tmp_path, monkeypatch):
    endpoint, _ = gateway
    monkeypatch.setenv("BOTLAB_TARGETS_FILE", str(tmp_path / "targets.json"))
    monkeypatch.setenv("BOTLAB_HIL_TOKEN", "wrong-token")
    save_target({"id": "gw", "name": "Gateway board", "transport": "gateway",
                 "endpoint": endpoint, "device": DEVICE, "backend": "echo"})
    host = HilHost(tmp_path / "project", selected_target="gw")
    try:
        with pytest.raises(HilError, match="invalid gateway token"):
            host.handle("POST", "/hil/connect", {"target": "gw"})
    finally:
        host.close()


def expect_close(raw) -> tuple[int, str]:
    with pytest.raises(ConnectionClosed) as exc:
        raw.recv(timeout=5)
    close = exc.value.rcvd
    assert close is not None, "peer closed without a close frame"
    return close.code, close.reason


def browser_socket(endpoint, origin=ORIGIN, *, device=DEVICE, channel="device", headers=None):
    return ws_connect(f"{endpoint}/{channel}/{device}", origin=origin, **DIRECT,
                      additional_headers=headers, open_timeout=5, **LEGACY)


def session_socket(endpoint, origin=ORIGIN):
    owner = browser_socket(endpoint, None, channel="session",
                           headers=[("Authorization", f"Bearer {TOKEN}")])
    owner.send(origin)
    assert owner.recv(timeout=5) == "ready"
    return owner


def wait_owners(server, count):
    deadline = time.monotonic() + 5
    while True:
        with server.lock:
            if sum(grant.owners for grant in server.grants.values()) == count:
                return
        assert time.monotonic() < deadline, "session owner count did not settle"
        time.sleep(0.01)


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
    with dial_agent(endpoint) as agent, session_socket(endpoint) as first, session_socket(
        endpoint
    ) as second, session_socket(endpoint, "http://localhost:1234") as other:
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
    monkeypatch.setattr("botlab.hil.gateway.AUTH_TIMEOUT", 0.1)
    for value in (None, "null", "*", ORIGIN + "/", ORIGIN + " " + ORIGIN, ORIGIN.encode()):
        with browser_socket(endpoint, None, channel="session",
                            headers=[("Authorization", f"Bearer {TOKEN}")]) as raw:
            if value is None:
                assert expect_close(raw) == (1008, "gateway authentication timeout")
            else:
                raw.send(value)
                assert expect_close(raw) == (1008, "invalid browser origin")
    wait_owners(server, 0)


def test_gateway_browser_inference_over_ssh_session(board, gateway):
    endpoint, _ = gateway
    with session_socket(endpoint), browser_socket(endpoint) as raw:
        stream = WebSocketStream(raw)
        send(stream, {"op": "hello"})
        assert receive(stream)["ok"] is True
        send(stream, {"op": "start"})
        session = receive(stream)["session"]
        content = b"echo-model-bytes"
        digest = hashlib.sha256(content).hexdigest()
        send(stream, {"op": "load", "session": session, "sha256": digest,
                      "data": base64.b64encode(content).decode()})
        loaded = receive(stream)
        assert loaded["ok"] is True
        descriptors, sections = encode_tensors(
            {"x": np.array([1.0, 2.5], dtype=np.float32)}, loaded["inputs"])
        send(stream, {"op": "infer", "session": session, "seq": 0, "model": digest,
                      "inputs": descriptors}, sections=sections)
        reply = receive(stream)
        outputs = decode_tensors(reply["outputs"], reply.binary, loaded["outputs"])
        assert outputs["x"].tolist() == [2.0, 5.0]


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


def test_gateway_missing_token_refused_before_dial(board, tmp_path, monkeypatch):
    monkeypatch.delenv("BOTLAB_HIL_TOKEN")
    host = HilHost(tmp_path / "project", selected_target="gw")
    try:
        with pytest.raises(HilError, match="BOTLAB_HIL_TOKEN"):
            host.handle("POST", "/hil/connect", {"target": "gw"})
    finally:
        host.close()


def test_gateway_device_restart_discards_stale_results(board, gateway, tmp_path):
    endpoint, server_gateway = gateway
    host = HilHost(tmp_path / "project", selected_target="gw")
    try:
        host.handle("POST", "/hil/connect", {"target": "gw"})
        stale_session = host.handle("POST", "/hil/start", {})["session"]

        # Device restart: the old agent is replaced by a fresh process whose
        # AgentState knows nothing about the old session. Re-registration
        # displaces the paired coordinator connection as well.
        board.close()
        wait_unregistered(server_gateway)
        fresh = AgentThread(endpoint, DEVICE, tmp_path / "models2")
        wait_registered(server_gateway)
        deadline = time.monotonic() + 5
        while True:
            try:
                host.handle("POST", "/hil/start", {})
            except HilError:
                break  # old link is gone, as intended
            assert time.monotonic() < deadline, "old link stayed usable after device restart"

        # A new coordinator pairing starts clean, rejects stale inference and
        # terminates the lease — exactly like the TCP transport would.
        replaced = server_gateway.agents[DEVICE]
        stream = dial(endpoint)
        try:
            send(stream, {"op": "hello"})
            assert receive(stream)["ok"] is True
            send(stream, {"op": "start"})
            session = receive(stream)["session"]
            assert session != stale_session
            content = b"echo-model-bytes"
            digest = hashlib.sha256(content).hexdigest()
            send(stream, {"op": "load", "session": session, "sha256": digest,
                          "data": base64.b64encode(content).decode()})
            loaded = receive(stream)
            assert loaded["ok"] is True
            descriptors, sections = encode_tensors(
                {"x": np.array([0, 0], dtype=np.float32)}, loaded["inputs"])
            send(stream, {"op": "infer", "session": stale_session, "seq": 99,
                          "model": digest, "inputs": descriptors}, sections=sections)
            result = receive(stream)
            assert result["ok"] is False and "Stale" in result["error"]
        finally:
            stream.close()

        # The rejection killed the device link; the resident agent redials and
        # serves a clean pairing again.
        wait_replaced(server_gateway, replaced)
        stream = dial(endpoint)
        try:
            send(stream, {"op": "hello"})
            assert receive(stream)["ok"] is True
            send(stream, {"op": "start"})
            session = receive(stream)["session"]
            assert session != stale_session
            content = b"echo-model-bytes"
            digest = hashlib.sha256(content).hexdigest()
            send(stream, {"op": "load", "session": session, "sha256": digest,
                          "data": base64.b64encode(content).decode()})
            loaded = receive(stream)
            assert loaded["ok"] is True
            descriptors, sections = encode_tensors(
                {"x": np.array([1, 1], dtype=np.float32)}, loaded["inputs"])
            send(stream, {"op": "infer", "session": session, "seq": 0,
                          "model": digest, "inputs": descriptors}, sections=sections)
            reply = receive(stream)
            outputs = decode_tensors(reply["outputs"], reply.binary, loaded["outputs"])
            assert outputs["x"].tolist() == [2.0, 2.0]
        finally:
            stream.close()
            fresh.close()
    finally:
        host.close()


def test_gateway_endpoint_rules():
    assert gateway_endpoint("ws://127.0.0.1:50060") == "ws://127.0.0.1:50060"
    assert gateway_endpoint("ws://LOCALHOST:50060/") == "ws://localhost:50060"
    assert gateway_endpoint("ws://[::1]:50060") == "ws://[::1]:50060"
    for rejected in ("ws://10.0.0.5:50060", "wss://boards.example.com",
                     "wss://localhost:50060", "wss://gw.example.com/device/x",
                     "http://127.0.0.1:50060", "ws://127.0.0.1",
                     "wss://user:pw@gw.example.com", "ftp://gw.example.com",
                     "wss://gw.example.com:99999", "ws://[::1]:50060/x", ""):
        with pytest.raises(HilError):
            gateway_endpoint(rejected)


def test_gateway_target_roundtrip(tmp_path, monkeypatch):
    monkeypatch.setenv("BOTLAB_TARGETS_FILE", str(tmp_path / "targets.json"))
    target = save_target({"id": "x5", "name": "Desk X5", "transport": "gateway",
                          "endpoint": "ws://LOCALHOST:50060/", "device": "rdk-x5-desk"})
    assert target["endpoint"] == "ws://localhost:50060"
    assert target["device"] == "rdk-x5-desk"
    # Credentials never persist in target settings.
    assert "password" not in target and "token" not in target
    with pytest.raises(HilError):
        save_target({"id": "bad", "name": "Bad", "transport": "gateway",
                     "endpoint": "ws://192.168.1.10:50060", "device": "x"})
    with pytest.raises(HilError):
        save_target({"id": "bad2", "name": "Bad", "transport": "gateway",
                     "endpoint": "ws://127.0.0.1:50060", "device": "no spaces!"})


@pytest.mark.parametrize("endpoint", ["wss://localhost:50060", "wss://boards.example.com",
                                      "ws://192.168.1.10:50060"])
def test_gateway_connect_rejects_remote_endpoints_before_dial(endpoint, monkeypatch):
    def unexpected_dial(*args, **kwargs):
        pytest.fail("unsupported gateway endpoint reached the network")

    monkeypatch.setattr("websockets.sync.client.connect", unexpected_dial)
    with pytest.raises(HilError, match="loopback"):
        connect_gateway(endpoint, "agent", DEVICE, TOKEN)


@pytest.mark.parametrize("endpoint", ["wss://localhost:50060", "wss://boards.example.com",
                                      "ws://192.168.1.10:50060"])
def test_agent_connect_rejects_remote_configuration_before_starting(endpoint, monkeypatch, capsys):
    monkeypatch.setattr("botlab.hil.agent._connect",
                        lambda *a: pytest.fail("invalid configuration entered agent retry loop"))
    assert agent_main(["connect", "--gateway", endpoint, "--device", DEVICE]) == 1
    assert "SSH forwarding" in capsys.readouterr().err


@pytest.mark.parametrize("command", [[], ["install"]], ids=["foreground", "service"])
@pytest.mark.parametrize("host", ["0.0.0.0", "::", "192.168.1.10"])
def test_gateway_cli_rejects_non_loopback_bind(command, host, monkeypatch):
    monkeypatch.setattr("websockets.sync.server.serve",
                        lambda *a, **kw: pytest.fail("unexpected network listener"))
    monkeypatch.setattr("botlab.hil.service.install_service",
                        lambda *a, **kw: pytest.fail("unexpected service install"))
    with pytest.raises(SystemExit) as raised:
        gateway_main([*command, "--host", host])
    assert raised.value.code == 2


@pytest.mark.parametrize("command", [[], ["install"]], ids=["foreground", "service"])
@pytest.mark.parametrize("flag", ["--tls-cert", "--tls-key"])
def test_gateway_cli_rejects_removed_tls_options(command, flag):
    with pytest.raises(SystemExit) as raised:
        gateway_main([*command, flag, "unused.pem"])
    assert raised.value.code == 2
