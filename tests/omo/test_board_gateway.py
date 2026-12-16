"""The installed board goes straight from its paired WebSocket to the OMO service."""

import json
import queue
import socket
import threading

import pytest
from botlab.hil import worker
from botlab.hil.agent import serve_stream
from botlab.hil.protocol import receive, send
from botlab.hil.wsstream import WebSocketStream

from omo import transport, wire
from omo._errors import OmoError
from omo.bus import INFO, STATE
from omo.hil import agent
from omo.manage import REPLY, REQUEST, Keeper
from omo.ros import serve
from tests.omo.gateway_support import DEVICE, TOKEN, browser_socket, expect_close, session_socket
from tests.omo.test_web_sim import BROWSER, INITIAL


def test_board_gateway_requires_local_authorization(monkeypatch, tmp_path):
    monkeypatch.delenv("BOTLAB_HIL_GATEWAY_TOKEN", raising=False)
    for address, device, reason in [
        ("0.0.0.0", DEVICE, "loopback"),
        ("127.0.0.1", "device/id", "device ID"),
        ("127.0.0.1", DEVICE, "BOTLAB_HIL_GATEWAY_TOKEN"),
    ]:
        with pytest.raises(OmoError, match=reason):
            serve.run((address, 0), tmp_path, local=True, device=device)


def open_pipe(ws):
    stream = WebSocketStream(ws)
    stream.settimeout(4)
    send(stream, {"op": "hello"})
    device = receive(stream)["device"]
    assert device["backend"] == "onnxruntime"
    assert device["pipes"] == ["omo"]
    send(stream, {"op": "pipe.open", "name": "omo"})
    assert receive(stream) == {"ok": True, "pipe": "omo", "version": 1}


def status(ws, n):
    ws.send(wire.encode(REQUEST, json.dumps({"id": n, "op": "status"})))
    topic, text, _ = wire.decode(bytearray(ws.recv(timeout=5)))
    reply = json.loads(text)
    assert topic == REPLY and reply["ok"] and reply["id"] == n
    assert reply["capabilities"]["hardware_output"] is False
    return reply["simulation"]


def test_single_service_keeps_project_management_and_forgets_disconnected_page(tmp_path, monkeypatch):
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    monkeypatch.setattr(agent, "carry", lambda *_: pytest.fail("local pipe dialed TCP"))
    monkeypatch.setattr(worker.WorkerBackend, "_start", lambda *_: pytest.fail("unexpected inference worker"))
    started = queue.Queue()
    create = serve._gateway
    released = threading.Event()

    def capture(device, port, root, page):
        handle = page.serve_peer

        def paired(stream):
            try:
                handle(stream)
            finally:
                released.set()

        page.serve_peer = paired
        server = create(device, port, root, page)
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


def test_local_pipe_failure_never_sends_agent_errors_after_handover(tmp_path):
    def broken(_):
        raise KeyError("unexpected payload")

    state = agent.BoardAgent(tmp_path / "models", object(), root=tmp_path, pipes={"omo": broken})
    page, server = socket.socketpair()
    with page, server:
        send(page, {"op": "pipe.open", "name": "omo"})
        assert serve_stream(state, server) == agent.PIPE_ENDED
        assert receive(page)["ok"]
        server.close()
        assert page.recv(1) == b""
