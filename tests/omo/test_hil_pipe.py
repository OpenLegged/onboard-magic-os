"""Byte pipes on the resident agent: the coordinator hands the device channel
to a service on the device — a control host's relay — and the agent carries
the bytes without reading them.

The service here stands in for whatever speaks its own protocol on the
device's loopback. The agent frames nothing, so these tests check order and
connection ends, never messages.
"""

from __future__ import annotations

import argparse
import socket
import threading
import time

import pytest
from botlab.hil.agent import serve_stream
from botlab.hil.protocol import HilError, receive, send

from botlab.hil import wsstream
from omo.hil import agent as agent_module
from omo.hil.agent import PIPE_ENDED, BoardAgent
from omo.hil.agent import main as agent_main

from .gateway_support import (
    DEVICE,
    TOKEN,
    AgentThread,
    EchoBackend,
    dial,
    expect_close,
    wait_registered,
)
from .gateway_support import gateway as gateway

pytest.importorskip("websockets")


class Service:
    """A loopback service with a byte protocol of its own — here an echo —
    serving one connection at a time, as a listening relay does. ``hang_up``
    closes each connection after its first read."""

    def __init__(self, *, hang_up: bool = False):
        self.hang_up = hang_up
        self.open = 0
        self.lock = threading.Lock()
        self.quiet = threading.Event()
        self.quiet.set()
        self._server = socket.socket()
        self._server.bind(("127.0.0.1", 0))
        self._server.listen(4)
        self.address = self._server.getsockname()
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        while True:
            try:
                connection, _ = self._server.accept()
            except OSError:
                return
            with self.lock:
                self.open += 1
                self.quiet.clear()
            threading.Thread(target=self._answer, args=(connection,), daemon=True).start()

    def _answer(self, connection):
        try:
            while chunk := connection.recv(65536):
                connection.sendall(chunk)
                if self.hang_up:
                    break
        except OSError:
            pass
        finally:
            connection.close()
            with self.lock:
                self.open -= 1
                if not self.open:
                    self.quiet.set()

    def wait_closed(self) -> None:
        assert self.quiet.wait(5), "the service still has a connection"

    def close(self):
        self._server.close()


def resident(endpoint, tmp_path, pipes):
    """The board's agent behind a gateway: a BoardAgent, dialed in like a resident one."""
    return AgentThread(endpoint, DEVICE, tmp_path / "models",
                       state=BoardAgent(tmp_path / "models", EchoBackend(), root=tmp_path, pipes=pipes))


def unused_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def read_exactly(stream, size: int) -> bytes:
    data = bytearray()
    while len(data) < size:
        data += stream.recv(size - len(data))
    return bytes(data)


def open_pipe(stream, name: str) -> dict:
    send(stream, {"op": "pipe.open", "name": name})
    return receive(stream)


def test_pipe_carries_bytes_both_ways_without_reading_them(gateway, tmp_path):
    service = Service()
    endpoint, server_gateway = gateway
    resident_ = resident(endpoint, tmp_path, {"relay": service.address})
    wait_registered(server_gateway)
    coordinator = dial(endpoint)
    try:
        assert open_pipe(coordinator, "relay") == {"ok": True, "pipe": "relay", "version": 2}
        # The service's own frame, arriving in two messages.
        frame = b"\x00\x00\x00\x05hello"
        coordinator.sendall(frame[:3])
        coordinator.sendall(frame[3:])
        assert read_exactly(coordinator, len(frame)) == frame
        # Two frames in one message.
        coordinator.sendall(frame * 2)
        assert read_exactly(coordinator, 2 * len(frame)) == frame * 2
        # More than one read's worth of bytes that are no HIL frame at all.
        noise = bytes(range(256)) * 300
        coordinator.sendall(noise)
        assert read_exactly(coordinator, len(noise)) == noise
    finally:
        coordinator.close()
    # The coordinator's goodbye ends the pipe: the service is left alone.
    service.wait_closed()
    resident_.close()
    service.close()


def test_a_quiet_pipe_stays_open(gateway, tmp_path, monkeypatch):
    """Nothing flowing is not an end: the pipe outlives the time its dial
    was allowed, in both directions."""
    monkeypatch.setattr(agent_module, "PIPE_DIAL_TIMEOUT", 0.3)
    monkeypatch.setattr(agent_module, "PIPE_SLICE", 0.05)
    service = Service()
    endpoint, server_gateway = gateway
    resident_ = resident(endpoint, tmp_path, {"relay": service.address})
    wait_registered(server_gateway)
    coordinator = dial(endpoint)
    try:
        assert open_pipe(coordinator, "relay")["ok"] is True
        time.sleep(1.0)
        coordinator.sendall(b"still here")
        assert read_exactly(coordinator, len(b"still here")) == b"still here"
    finally:
        coordinator.close()
    service.wait_closed()
    resident_.close()
    service.close()


def test_pipe_that_cannot_open_keeps_the_connection(gateway, tmp_path):
    service = Service()
    endpoint, server_gateway = gateway
    silent = ("127.0.0.1", unused_port())
    resident_ = resident(endpoint, tmp_path, {"relay": service.address, "silent": silent})
    wait_registered(server_gateway)
    coordinator = dial(endpoint)
    try:
        for name, complaint in (("nope", "No pipe named 'nope' on this device; it offers: relay, silent"),
                                ("silent", "Pipe 'silent' is not answering on 127.0.0.1:")):
            reply = open_pipe(coordinator, name)
            assert reply["ok"] is False and reply["lease_preserved"] is True
            assert complaint in reply["error"]
        send(coordinator, {"op": "hello"})
        assert receive(coordinator)["device"]["pipes"] == ["relay", "silent"]
        assert open_pipe(coordinator, "relay")["ok"] is True
    finally:
        coordinator.close()
    service.wait_closed()
    resident_.close()
    service.close()


def test_pipe_end_closes_the_coordinator_and_frees_the_device(gateway, tmp_path):
    """The service behind the pipe going ends the coordinator's channel — the
    gateway says the device went — and the agent is back at once."""
    service = Service(hang_up=True)
    endpoint, server_gateway = gateway
    resident_ = resident(endpoint, tmp_path, {"relay": service.address})
    wait_registered(server_gateway)
    coordinator = dial(endpoint)
    assert open_pipe(coordinator, "relay")["ok"] is True
    coordinator.sendall(b"go")
    assert read_exactly(coordinator, 2) == b"go"
    assert expect_close(coordinator.websocket) == (1011, "device agent disconnected")
    coordinator.close()

    wait_registered(server_gateway)
    again = dial(endpoint)
    try:
        assert open_pipe(again, "relay")["ok"] is True
    finally:
        again.close()
    service.wait_closed()
    resident_.close()
    service.close()


def test_serve_stream_ends_with_the_pipe(tmp_path):
    """Without the gateway: a pipe that ends ends the dispatch loop, and the
    loop says so instead of answering the coordinator."""
    service = Service(hang_up=True)
    state = BoardAgent(tmp_path / "models", EchoBackend(), root=tmp_path,
                       pipes={"relay": service.address})
    coordinator, agent_end = socket.socketpair()
    coordinator.settimeout(5)
    agent_end.settimeout(5)
    result = []
    serving = threading.Thread(target=lambda: result.append(serve_stream(state, agent_end)), daemon=True)
    serving.start()
    try:
        assert open_pipe(coordinator, "relay")["ok"] is True
        coordinator.sendall(b"go")
        serving.join(5)
        service.wait_closed()
        assert result == [PIPE_ENDED]
    finally:
        coordinator.close()
        agent_end.close()
        service.close()


def test_connect_redials_at_once_when_a_pipe_ended(gateway, tmp_path, monkeypatch, capsys):
    """The retry interval guards against a gateway that is down. A pipe that
    ended says nothing about the gateway, so the agent must not wait it out."""
    service = Service(hang_up=True)
    endpoint, server_gateway = gateway
    monkeypatch.setenv("BOTLAB_HIL_TOKEN", TOKEN)
    monkeypatch.setattr("botlab.hil.worker.WorkerBackend", lambda name, inference_timeout: EchoBackend())
    options = argparse.Namespace(
        gateway=endpoint, device=DEVICE, root=tmp_path, models_dir=None, backend="echo",
        inference_timeout=3.0, retry_interval=30.0, pipes={"relay": service.address})
    dials = []
    dial_gateway = wsstream.connect_gateway

    def counting_connect(*args):
        dials.append(time.monotonic())
        if len(dials) > 2:  # the redial was seen; let the loop end
            options.retry_interval = 0
        if len(dials) > 2:
            raise HilError("the test is over")
        return dial_gateway(*args)

    monkeypatch.setattr(wsstream, "connect_gateway", counting_connect)
    exit_code = []
    resident = threading.Thread(target=lambda: exit_code.append(agent_module._connect(options)), daemon=True)
    resident.start()
    try:
        wait_registered(server_gateway)
        coordinator = dial(endpoint)
        assert open_pipe(coordinator, "relay")["ok"] is True
        coordinator.sendall(b"go")
        assert read_exactly(coordinator, 2) == b"go"
        assert expect_close(coordinator.websocket) == (1011, "device agent disconnected")
        coordinator.close()
        deadline = time.monotonic() + 5
        while len(dials) < 2:
            assert time.monotonic() < deadline, "the agent waited out its retry interval"
        assert dials[1] - dials[0] < 5
        # Back in service: a coordinator pairs, and its goodbye is the last
        # connection this agent makes.
        wait_registered(server_gateway)
        last = dial(endpoint)
        last.close()
        resident.join(5)
        assert exit_code == [1]
        assert "a pipe closed on this device; dialing again" in capsys.readouterr().err
    finally:
        resident.join(5)
        service.close()


def test_pipe_configuration():
    assert agent_module.parse_pipes(None) == {}
    assert agent_module.parse_pipes([
        "relay=127.0.0.1:7401", "sim=[::1]:7402", "x=tcp://localhost:7403",
    ]) == {"relay": ("127.0.0.1", 7401), "sim": ("::1", 7402), "x": ("localhost", 7403)}
    with pytest.raises(HilError, match="once each"):
        agent_module.parse_pipes(["a=127.0.0.1:1", "a=127.0.0.1:2"])


@pytest.mark.parametrize("value", [
    "relay=192.168.1.10:7401", "relay=example.com:7401", "relay=127.0.0.1",
    "relay", "=127.0.0.1:7401", "bad name=127.0.0.1:7401", "relay=127.0.0.1:99999",
])
def test_pipe_configuration_is_refused_before_dialing(value, monkeypatch, capsys):
    monkeypatch.setattr(agent_module, "_connect",
                        lambda options: pytest.fail("an invalid pipe reached the agent retry loop"))
    assert agent_main(["connect", "--gateway", "ws://127.0.0.1:50060", "--device", DEVICE,
                       "--pipe", value]) == 1
    assert "Pipe" in capsys.readouterr().err


def test_device_says_which_pipes_it_offers(tmp_path):
    state = BoardAgent(tmp_path / "models", EchoBackend(), root=tmp_path,
                       pipes={"relay": ("127.0.0.1", 7401), "sim": ("::1", 7402)})
    assert state.device()["pipes"] == ["relay", "sim"]
    assert BoardAgent(tmp_path / "models", EchoBackend(), root=tmp_path).device()["pipes"] == []
