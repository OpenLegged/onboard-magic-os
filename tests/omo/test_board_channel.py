"""Both managed WebSocket listeners use one controller. Never bind a real LAN in tests."""

import json
import os
import queue
import secrets
import sys
import threading
import time
from base64 import b64decode
from contextlib import closing
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from botlab import _websocket
from botlab.hil import protocol
from botlab.hil.wsstream import WebSocketStream
from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

from omo import authority, board_channel, network, wire
from omo._cli import main
from omo._errors import OmoError
from omo.manage import Keeper
from omo.ros import runtime, serve
from tests.omo.gateway_support import (
    DEVICE,
    ORIGIN,
    TOKEN,
    browser_socket,
    expect_close,
    session_socket,
)
from tests.omo.test_board_gateway import open_pipe
from tests.omo.test_browser_ownership import ask, review
from tests.omo.test_local_hil_run import check_controller_restart

ADDRESS = "192.168.42.10"
BOARD_TOKEN = "omo1." + "A" * 43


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


@pytest.fixture
def token_file(tmp_path, request):
    """The board's direct token: the older random one unless a test names its own."""
    path = tmp_path / "direct.token"
    path.write_text(getattr(request, "param", BOARD_TOKEN) + "\n")
    path.chmod(0o600)
    return path


@pytest.fixture
def board(tmp_path, monkeypatch, token_file):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    monkeypatch.setattr(network, "private_addresses", lambda: (ADDRESS,))
    execute = Mock(side_effect=AssertionError("unexpected hardware command"))
    launch = Mock(side_effect=AssertionError("unexpected process launch"))
    monkeypatch.setattr(authority, "run_command", execute)
    monkeypatch.setattr(Keeper, "_launch", launch)
    ready = queue.Queue()
    bind = _websocket.serve

    def loopback(handler, host, port, **options):
        if host == "127.0.0.1":
            return bind(handler, host, port, **options)
        assert host == ADDRESS and port == server.socket.getsockname()[1]
        listener = bind(handler, "127.0.0.1", 0, **options)
        ready.put(listener.socket.getsockname()[1])
        return listener

    monkeypatch.setattr(_websocket, "serve", loopback)
    bus = wire.WireBus()
    keeper = Keeper(bus, tmp_path, channel=Mock(), device=DEVICE)
    server = serve._gateway(DEVICE, 0, tmp_path, bus, direct_token_file=token_file)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    keeper.start()
    thread.start()
    try:
        yield SimpleNamespace(ssh=f"ws://127.0.0.1:{server.socket.getsockname()[1]}",
                              direct=f"ws://127.0.0.1:{ready.get(timeout=5)}", bus=bus)
    finally:
        server.shutdown()
        thread.join(timeout=5)
        keeper.close()
        bus.close()
        assert not thread.is_alive()
        execute.assert_not_called()
        launch.assert_not_called()


def released(bus):
    end = time.monotonic() + 5
    while bus.connected:
        assert time.monotonic() < end
        time.sleep(0.01)


def test_one_device_across_both_routes(board, tmp_path):
    with session_socket(board.ssh) as owner, browser_socket(board.direct) as raw:
        direct = Client(raw)
        open_pipe(direct)
        capabilities = ask(direct, "status")["capabilities"]
        assert capabilities["robot_debug"] and not capabilities["hardware_output"]
        fields, _ = review(direct, tmp_path)
        target = {k: fields[k] for k in ("project_id", "build_id")}
        assert not ask(direct, "start", mode="real", **target)["ok"]
        with browser_socket(board.ssh) as other:
            assert expect_close(other) == (1008, "device busy")
        owner.close()  # Revoking SSH must not revoke the direct session.
        assert ask(direct, "projects.list")["projects"]
        old = board.bus.connection
        assert board.bus.paired_browser(old)
    released(board.bus)
    assert not board.bus.paired_browser(old)
    with session_socket(board.ssh), browser_socket(board.ssh) as page:
        open_pipe(page)
        assert ask(page, "status")["capabilities"] == capabilities
        assert fields["build_id"] in json.dumps(ask(page, "projects.list")["projects"])
        assert not ask(page, "ownership.approve", **fields)["ok"]
        with browser_socket(board.direct) as second:
            other = Client(second)
            protocol.send(WebSocketStream(other), {"op": "hello"})
            assert expect_close(second) == (1008, "device busy")
        assert ask(page, "status")["ok"]


def test_direct_review_is_bound_to_the_authenticated_session(board, tmp_path):
    with browser_socket(board.direct) as raw:
        page = Client(raw)
        open_pipe(page)
        fields, _ = review(page, tmp_path)
        assert ask(page, "ownership.approve", **fields)["ok"]
        assert not ask(page, "ownership.approve", **fields)["ok"]
        assert not ask(page, "start", mode="real", confirm_motion=True,
                       project_id=fields["project_id"], build_id=fields["build_id"])["ok"]


def test_no_plaintext_or_privileged_routes(board):
    for kwargs in ({"channel": "session"}, {"channel": "agent"}, {"device": "wrong"},
                   {"origin": None}, {"origin": "null"}, {"headers": [("Authorization", f"Bearer {TOKEN}")]}):
        with browser_socket(board.direct, **kwargs) as raw:
            assert expect_close(raw)[0] == 1008
    with browser_socket(board.direct) as raw:
        raw.send(json.dumps({"type": "gateway-auth", "token": BOARD_TOKEN}))
        assert expect_close(raw)[0] == 1008
    for kwargs in ({"token": TOKEN}, {"origin": "https://other.test"}):
        with browser_socket(board.direct) as raw:
            peer = Client(raw, **kwargs)
            protocol.send(WebSocketStream(peer), {"op": "hello"})
            assert expect_close(raw)[0] == 1008
    assert board.bus.connection == 0


def test_replay_and_changed_records_cannot_reach_the_keeper(board):
    with browser_socket(board.direct) as raw:
        peer = Client(raw)
        open_pipe(peer)
        assert ask(peer, "status")["ok"]
        raw.send(peer.last)
        assert expect_close(raw)[0] == 1008
    released(board.bus)
    with browser_socket(board.direct) as raw:
        Client(raw, challenge=peer.challenge)
        raw.send(peer.last)
        assert expect_close(raw)[0] == 1008
    with browser_socket(board.direct) as raw:
        peer = Client(raw)
        open_pipe(peer)
        raw.send(b"\0" * 37)
        assert expect_close(raw)[0] == 1008


def test_missing_or_untrusted_credential_fails_closed(tmp_path, token_file, monkeypatch):
    for path in (tmp_path / "missing", tmp_path / "link"):
        if path.name == "link":
            path.symlink_to(token_file)
        with pytest.raises(OmoError, match="owner-only"):
            board_channel.read_token(path)
    if os.name == "posix":
        token_file.chmod(0o644)
        with pytest.raises(OmoError, match="owner-only"):
            board_channel.read_token(token_file)
        token_file.chmod(0o600)
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", BOARD_TOKEN[5:])
    with pytest.raises(OmoError, match="differ"):
        serve._gateway(DEVICE, 0, tmp_path, None, direct_token_file=token_file)
    # Any text of the installer's choosing is a token. Only its character set and length are fixed.
    for invalid in ("with space", "a" * 129, "令牌", ""):
        token_file.write_text(invalid)
        with pytest.raises(OmoError, match="owner-only"):
            board_channel.read_token(token_file)


@pytest.mark.parametrize("token_file", ["botworld", "lab-robot.2026+X"], indirect=True)
def test_the_default_and_a_named_token_pair_like_the_older_random_one(board, token_file):
    with browser_socket(board.direct) as raw:
        page = Client(raw, token=token_file.read_text().strip())
        open_pipe(page)
        assert ask(page, "status")["ok"]
        assert ask(page, "status")["capabilities"]["robot_debug"]
        old = board.bus.connection
    released(board.bus)
    assert not board.bus.paired_browser(old)
    with browser_socket(board.direct) as raw:
        # A wrong guess is refused like any other, and the plaintext route stays closed.
        peer = Client(raw, token="botworld1")
        protocol.send(WebSocketStream(peer), {"op": "hello"})
        assert expect_close(raw)[0] == 1008
    with browser_socket(board.direct) as raw:
        raw.send(json.dumps({"type": "gateway-auth", "token": token_file.read_text().strip()}))
        assert expect_close(raw)[0] == 1008
    assert not board.bus.connected


def test_credential_survives_ros_environment_selection(monkeypatch, tmp_path, token_file):
    setup = tmp_path / "setup.bash"
    setup.touch()
    monkeypatch.setenv("OMO_ROS_SETUP", str(setup))
    monkeypatch.setitem(sys.modules, "rclpy", None)
    restart = Mock(side_effect=SystemExit(0))
    monkeypatch.setattr(runtime.os, "execv", restart)
    monkeypatch.setattr(serve, "run", Mock(return_value=0))
    with pytest.raises(SystemExit):
        main(["serve", "--device", DEVICE, "--direct-token-file", str(token_file)])
    cmd = restart.call_args.args[1]
    assert BOARD_TOKEN not in " ".join(cmd)
    assert main(cmd[cmd.index(sys.executable) + 3:]) == 0
    assert serve.run.call_args.kwargs["direct_token_file"] == token_file
    assert not serve.run.call_args.kwargs["direct"]

def test_botlab_record_vectors(monkeypatch):
    # Keep these in sync with BotLab src/platform/boardChannel.test.ts.
    raw = Mock()
    reply = bytes(range(32, 64))
    monkeypatch.setattr(board_channel.secrets, "token_bytes", lambda size: reply)
    channel = board_channel._Records(raw, BOARD_TOKEN, "board", "https://botlab.example", bytes(range(32)))
    raw.send.assert_called_once_with(reply)
    for request, response in [
        ("ONTxzDZotwt6Ar6SmO6WXS+Xm6g=", "ue1DhyQV6xyQa/Jc8Tu8LLLsb/c="),
        ("TBDEQuXC3IsKjioDuUweJZDDf+A=", "AjgK+YEKpqf3dNugsKEq17Cci0w="),
    ]:
        raw.recv.return_value = b64decode(request)
        data = channel.recv()
        assert data == bytes(range(1, 5))
        channel.send(data)
        assert raw.send.call_args.args == (b64decode(response),)


def test_revoked_lease_blocks_buffered_and_inflight_data():
    stopped = threading.Event()
    records = Mock()
    records.socket.protocol.state = board_channel.State.OPEN
    stream = board_channel._PairedStream(records, b"first", stopped)
    assert stream.recv(1) == b"f"
    stopped.set()
    with pytest.raises(OSError, match="session ended"):
        stream.recv(4)
    with pytest.raises(OSError, match="session ended"):
        stream.sendall(b"late")
    records.send.assert_not_called()
    stopped.clear()
    assert stream.recv(4) == b"irst"

    def revoke(timeout):
        stopped.set()
        return b"stale"

    records.recv.side_effect = revoke
    with pytest.raises(OSError, match="session ended"):
        stream.recv(5)


@pytest.mark.skipif(os.name != "posix", reason="board lifecycle requires a POSIX lock")
def test_deploy_restart_and_handoff_over_encrypted_channel(tmp_path, monkeypatch, token_file):
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    monkeypatch.setattr(network, "private_addresses", lambda: (ADDRESS,))
    started, ready = queue.Queue(), queue.Queue()
    create, bind = serve._gateway, _websocket.serve

    def capture(*args, **kwargs):
        server = create(*args, **kwargs)
        started.put(server)
        return server

    def loopback(handler, host, port, **options):
        if host == "127.0.0.1":
            return bind(handler, host, port, **options)
        assert host == ADDRESS
        listener = bind(handler, "127.0.0.1", 0, **options)
        ready.put(listener.socket.getsockname()[1])
        return listener

    monkeypatch.setattr(serve, "_gateway", capture)
    monkeypatch.setattr(_websocket, "serve", loopback)
    service = threading.Thread(target=serve.run, args=(("127.0.0.1", 0), tmp_path / "store"),
                               kwargs={"device": DEVICE, "local": True, "direct_token_file": token_file},
                               daemon=True)
    service.start()
    server = started.get(timeout=5)
    try:
        url = f"ws://127.0.0.1:{ready.get(timeout=5)}"
        with browser_socket(url) as raw, closing(wire.WireBus()) as bus:
            client = Client(raw)
            open_pipe(client)
            bus.attach(WebSocketStream(client))
            check_controller_restart(tmp_path, bus, monkeypatch, handoff=True)
    finally:
        server.shutdown()
        service.join(timeout=10)
        assert not service.is_alive()
