"""The installed board goes straight from its paired WebSocket to the OMO service."""

import json
import queue
import socket
import threading

import pytest
from botlab.hil.protocol import receive, send
from botlab.hil.wsstream import WebSocketStream

from omo import transport, wire
from omo._errors import OmoError
from omo.bus import INFO, STATE
from omo.contract import WEB_PROTOCOL
from omo.gateway import serve_controller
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
