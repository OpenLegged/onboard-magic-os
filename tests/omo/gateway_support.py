"""Sockets and stand-ins for the paired gateway's tests.

The gateway under test is :class:`omo.hil.gateway.BoardGateway`; the agent on
the other side is botlab-python's ``AgentState`` with an echo backend, dialed
in like a resident agent.
"""
from __future__ import annotations

import inspect
import json
import secrets
import threading
import time

import pytest
from botlab.hil.agent import AgentState, serve_stream
from botlab.hil.protocol import HilError, receive, send
from botlab.hil.wsstream import WebSocketStream, connect_gateway
from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

from omo import wire
from omo.contract import WEB_PROTOCOL
from omo.hil.gateway import BoardGateway, make_server
from omo.manage import REPLY, REQUEST

pytest.importorskip("websockets")
from websockets.exceptions import ConnectionClosed, InvalidStatus  # noqa: E402
from websockets.sync.client import connect as ws_connect  # noqa: E402

TOKEN = "gateway-test-token"
DEVICE = "bench-board"
ORIGIN = "https://botlab.enkeebot.com"
BOARD_TOKEN = "omo1." + "A" * 43
# Dial loopback directly. Older clients already default to a direct, persistent connection.
CONNECT_OPTIONS = {name: value for name, value in {"proxy": None, "legacy": True}.items()
                   if name in inspect.signature(ws_connect).parameters}


class Client:
    """Independent browser peer. Record boundaries stay outside HIL."""

    def __init__(self, socket, token=BOARD_TOKEN, origin=ORIGIN, challenge=None):
        self.raw = socket
        self.challenge = challenge or secrets.token_bytes(32)
        socket.send(self.challenge)
        reply = socket.recv(timeout=5)
        assert len(reply) == 32
        material = HKDF(algorithm=hashes.SHA256(), length=64, salt=self.challenge + reply,
                        info=f"BotLab OMO direct v1\0{DEVICE}\0{origin}".encode()).derive(token.encode())
        self.write, self.read = AESGCM(material[:32]), AESGCM(material[32:])
        self.sent = self.received = 0

    def close(self):
        self.raw.close()

    def send(self, data):
        self.last = self.write.encrypt(self.sent.to_bytes(12, "big"), data, None)
        self.raw.send(self.last)
        self.sent += 1

    def recv(self, timeout=5):
        body = self.read.decrypt(self.received.to_bytes(12, "big"), self.raw.recv(timeout=timeout), None)
        self.received += 1
        return body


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

    def __init__(self, endpoint: str, device: str, models_dir, token: str = TOKEN, state=None):
        self.endpoint, self.device, self.token = endpoint, device, token
        self.state = state if state is not None else AgentState(models_dir, EchoBackend())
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


def wait_registered(server_gateway: BoardGateway, device: str = DEVICE, timeout: float = 5) -> None:
    deadline = time.monotonic() + timeout
    while device not in server_gateway.agents:
        assert time.monotonic() < deadline, f"device {device} never registered"
        time.sleep(0.02)


def wait_unregistered(server_gateway: BoardGateway, device: str = DEVICE) -> None:
    deadline = time.monotonic() + 5
    while device in server_gateway.agents:
        assert time.monotonic() < deadline, f"device {device} never deregistered"
        time.sleep(0.02)


def wait_replaced(server_gateway: BoardGateway, previous, device: str = DEVICE) -> None:
    """Wait until `previous`'s registration has been displaced by a new one.

    The resident agent redials within milliseconds of a terminated lease, so
    polling for an empty registry races the re-registration; comparing the
    registered agent object is deterministic.
    """
    deadline = time.monotonic() + 5
    while server_gateway.agents.get(device) is previous or device not in server_gateway.agents:
        assert time.monotonic() < deadline, f"device {device} registration never replaced"
        time.sleep(0.02)


@pytest.fixture
def gateway():
    """A relay BoardGateway on a loopback port: ``(endpoint, server)``."""
    server_gateway = BoardGateway(TOKEN)
    server = make_server(server_gateway, "127.0.0.1", 0)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    yield f"ws://127.0.0.1:{server.socket.getsockname()[1]}", server_gateway
    server.shutdown()
    thread.join(timeout=5)


def dial(endpoint: str, device: str = DEVICE, token: str = TOKEN) -> WebSocketStream:
    """A native coordinator: the token in the header, on the device channel."""
    return WebSocketStream(ws_connect(
        f"{endpoint}/device/{device}",
        additional_headers=[("Authorization", f"Bearer {token}")],
        open_timeout=5, max_size=64 * 1024 * 1024, **CONNECT_OPTIONS))


def dial_agent(endpoint: str, device: str = DEVICE):
    """Board-side channel with header auth, mirroring the resident agent's dial."""
    return ws_connect(f"{endpoint}/agent/{device}",
                      additional_headers=[("Authorization", f"Bearer {TOKEN}")],
                      open_timeout=5, max_size=64 * 1024 * 1024, **CONNECT_OPTIONS)


def expect_close(raw) -> tuple[int, str]:
    with pytest.raises(ConnectionClosed) as exc:
        raw.recv(timeout=5)
    close = exc.value.rcvd
    assert close is not None, "peer closed without a close frame"
    return close.code, close.reason


def browser_socket(endpoint, origin=ORIGIN, *, device=DEVICE, channel="device", headers=None):
    return ws_connect(f"{endpoint}/{channel}/{device}", origin=origin,
                      additional_headers=headers, open_timeout=5, **CONNECT_OPTIONS)


def session_socket(endpoint, origin=ORIGIN):
    """An SSH helper's connection: authorized for ``origin`` until closed."""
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


def open_pipe(ws):
    stream = WebSocketStream(ws)
    stream.settimeout(4)
    send(stream, {"op": "hello"})
    device = receive(stream)["device"]
    assert device["backend"] == "omo"
    assert device["execution_kind"] == "controller"
    assert device["protocol"] == 2
    assert device["capabilities"] == {"web_hil": WEB_PROTOCOL}
    assert "provider" in device
    assert device["pipes"] == ["omo"]
    send(stream, {"op": "pipe.open", "name": "omo"})
    assert receive(stream) == {"ok": True, "pipe": "omo", "version": 2}


def status(ws, n):
    ws.send(wire.encode(REQUEST, json.dumps({"id": n, "op": "status"})))
    topic, text, _ = wire.decode(bytearray(ws.recv(timeout=5)))
    reply = json.loads(text)
    assert topic == REPLY and reply["ok"] and reply["id"] == n
    assert reply["capabilities"]["hardware_output"] is False
    assert reply["ros_version"] is None and reply["ros"] is None
    return reply["simulation"]


__all__ = [
    "BOARD_TOKEN", "Client", "DEVICE", "EchoBackend", "InvalidStatus", "ORIGIN", "TOKEN", "WebSocketStream",
    "browser_socket", "dial", "dial_agent", "expect_close", "gateway",
    "open_pipe", "session_socket", "status", "wait_owners", "wait_registered", "wait_replaced", "wait_unregistered",
]
