"""Sockets and stand-ins for the paired gateway's tests.

The gateway under test is :class:`omo.hil.gateway.BoardGateway`; the agent on
the other side is botlab-python's ``AgentState`` with an echo backend, dialed
in like a resident agent.
"""
from __future__ import annotations

import inspect
import threading
import time

import pytest
from botlab.hil.agent import AgentState, serve_stream
from botlab.hil.protocol import HilError
from botlab.hil.wsstream import WebSocketStream, connect_gateway

from omo.hil.gateway import BoardGateway

pytest.importorskip("websockets")
from websockets.exceptions import ConnectionClosed, InvalidStatus  # noqa: E402
from websockets.sync.client import connect as ws_connect  # noqa: E402
from websockets.sync.server import serve as ws_serve  # noqa: E402

TOKEN = "gateway-test-token"
DEVICE = "bench-board"
ORIGIN = "https://botlab.enkeebot.com"
# websockets 17.1+ gates the historical connect (a plain connection object)
# behind legacy=True; 16.x, the Python 3.10 line, has only that behavior.
LEGACY = {"legacy": True} if "legacy" in inspect.signature(ws_connect).parameters else {}


class EchoBackend:
    """Deterministic stand-in backend: doubles every input port."""

    def describe(self):
        return {"backend": "echo", "provider": "test", "dtypes": ["float32"]}

    def load(self, path):
        spec = [{"name": "x", "dtype": "float32", "shape": [2]}]
        return object(), spec, spec

    def infer(self, handle, inputs):
        return {name: {"dtype": "float32", "shape": v["shape"],
                       "data": [value * 2 for value in v["data"]]}
                for name, v in inputs.items()}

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
    server = ws_serve(server_gateway.handler, "127.0.0.1", 0,
                      max_size=64 * 1024 * 1024, ping_interval=5, ping_timeout=5)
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
        open_timeout=5, max_size=64 * 1024 * 1024, **LEGACY))


def dial_agent(endpoint: str, device: str = DEVICE):
    """Board-side channel with header auth, mirroring the resident agent's dial."""
    return ws_connect(f"{endpoint}/agent/{device}",
                      additional_headers=[("Authorization", f"Bearer {TOKEN}")],
                      open_timeout=5, max_size=64 * 1024 * 1024, **LEGACY)


def expect_close(raw) -> tuple[int, str]:
    with pytest.raises(ConnectionClosed) as exc:
        raw.recv(timeout=5)
    close = exc.value.rcvd
    assert close is not None, "peer closed without a close frame"
    return close.code, close.reason


def browser_socket(endpoint, origin=ORIGIN, *, device=DEVICE, channel="device", headers=None):
    return ws_connect(f"{endpoint}/{channel}/{device}", origin=origin, proxy=None,
                      additional_headers=headers, open_timeout=5, **LEGACY)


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


__all__ = [
    "DEVICE", "EchoBackend", "InvalidStatus", "ORIGIN", "TOKEN", "WebSocketStream",
    "browser_socket", "dial", "dial_agent", "expect_close", "gateway",
    "session_socket", "wait_owners", "wait_registered", "wait_replaced", "wait_unregistered",
]
