"""The SSH browser session of the paired gateway: one origin per device, for
as long as the helper that authorized it stays connected.

botlab-python's own gateway tests cover pairing, relay and agent takeover.
These cover what ``omo.hil.gateway.BoardGateway`` adds on top: the
``/session/<device>`` authorization and its revocation.
"""

from __future__ import annotations

import base64
import hashlib
import socket
import time

import pytest
from botlab.hil import protocol
from botlab.hil.protocol import decode_tensors, encode_tensors, receive, send
from botlab.hil.targets import save_target

from omo.hil.agent import BoardAgent
from omo.hil.gateway import valid_browser_origin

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
    session_socket,
    wait_owners,
    wait_registered,
    wait_replaced,
)
from .gateway_support import gateway as gateway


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
    """Registered device plus a gateway target the HilHost can connect to."""
    endpoint, server_gateway = gateway
    monkeypatch.setenv("BOTLAB_TARGETS_FILE", str(tmp_path / "targets.json"))
    monkeypatch.setenv("BOTLAB_HIL_TOKEN", TOKEN)
    # Exercise the same two-argument dispatch override used on the board.
    monkeypatch.setattr(protocol, "TIMING", getattr(request, "param", False))
    models = tmp_path / "models"
    agent = AgentThread(endpoint, DEVICE, models, state=BoardAgent(models, EchoBackend(), root=tmp_path))
    wait_registered(server_gateway)
    save_target({"id": "gw", "name": "Gateway board", "transport": "gateway",
                 "endpoint": endpoint, "device": DEVICE, "backend": "echo"})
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


@pytest.mark.parametrize("board", [False, True], indirect=True, ids=["default", "timing"])
def test_gateway_browser_inference_over_ssh_session(board, gateway):
    """A coordinator BotLab's host management drives, through an authorized browser connection."""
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
        import numpy as np
        loaded = receive(stream)
        assert loaded["ok"] is True
        descriptors, sections = encode_tensors({"x": np.array([1.0, 2.5], dtype=np.float32)}, loaded["inputs"])
        send(stream, {"op": "infer", "session": session, "seq": 0, "model": digest,
                      "inputs": descriptors}, sections=sections)
        reply = receive(stream)
        assert reply["ok"], reply.get("error")
        assert ("timing" in reply) == protocol.TIMING
        if protocol.TIMING:
            assert reply["timing"]["ipc_ms"] >= 0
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
