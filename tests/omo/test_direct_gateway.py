"""Opt-in token pairing on private interfaces. All real test traffic stays on loopback."""

import json
import os
import queue
import re
import sys
import threading
from contextlib import closing
from unittest.mock import Mock

import pytest
from botlab.hil import gateway
from botlab.hil.protocol import HilError
from botlab.hil.wsstream import WebSocketStream

from omo import authority, transport, wire
from omo._cli import main
from omo._errors import OmoError
from omo.adapter import validate_manifest
from omo.bus import INFO, STATE
from omo.hil import gateway as omo_gateway
from omo.ownership_approval import fingerprint
from omo.ros import runtime, serve
from tests.omo.conftest import complete_document
from tests.omo.gateway_support import DEVICE, TOKEN, browser_socket, expect_close
from tests.omo.test_board_gateway import open_pipe
from tests.omo.test_browser_ownership import ask
from tests.omo.test_local_hil_run import check_controller_restart
from tests.omo.test_ownership_approval import ID, cli, deploy
from tests.omo.test_web_sim import BROWSER, INITIAL

HOST = "192.168.42.5"
AUTH = json.dumps({"type": "gateway-auth", "token": TOKEN})
BEARER = [("Authorization", f"Bearer {TOKEN}")]


@pytest.fixture
def direct(monkeypatch, tmp_path):
    from botlab import _websocket as ws

    bind = ws.serve

    def loopback(handler, host, port, **options):
        assert host == HOST and port == 0
        return bind(handler, "127.0.0.1", port, **options)

    started = queue.Queue()
    create = serve._gateway

    def capture(*args, **kwargs):
        server = create(*args, **kwargs)
        started.put(server)
        return server

    monkeypatch.setattr(ws, "serve", loopback)
    monkeypatch.setattr(serve, "_gateway", capture)
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", TOKEN)
    thread = threading.Thread(
        target=serve.run, args=((HOST, 0), tmp_path),
        kwargs={"device": DEVICE, "local": True, "direct": True}, daemon=True,
    )
    thread.start()
    server = started.get(timeout=5)
    try:
        assert "BOTLAB_HIL_GATEWAY_TOKEN" not in os.environ
        yield f"ws://127.0.0.1:{server.socket.getsockname()[1]}"
    finally:
        server.shutdown()
        thread.join(timeout=5)
        assert not thread.is_alive()


def test_direct_browser_opens_controller_without_ssh_privileges(direct, capsys):
    assert TOKEN not in capsys.readouterr().err
    with browser_socket(direct) as page:
        page.send(AUTH)
        open_pipe(page)
        capabilities = ask(page, "status")["capabilities"]
        assert capabilities["simulation"] and "robot_debug" not in capabilities
        assert "paired browser" in ask(page, "robot.observe")["error"]
        assert not ask(page, "ownership.approve")["ok"]
        with browser_socket(direct, None, headers=BEARER) as other:
            assert expect_close(other) == (1008, "device busy")


def test_direct_native_bearer_is_supported_without_a_browser_grant(direct):
    with browser_socket(direct, None, headers=BEARER) as client:
        open_pipe(client)
        assert ask(client, "status")["ok"]
        assert not ask(client, "robot.observe")["ok"]


@pytest.mark.skipif(os.name != "posix", reason="board ownership approval requires POSIX")
def test_direct_deploys_runs_and_restarts_complete_controller(direct, tmp_path, monkeypatch):
    with browser_socket(direct) as page, closing(wire.WireBus()) as bus:
        page.send(AUTH)
        open_pipe(page)
        bus.attach(WebSocketStream(page))
        check_controller_restart(tmp_path, bus, monkeypatch)


def test_direct_cannot_reuse_a_stored_hardware_handoff_approval(direct, tmp_path, monkeypatch):
    doc = complete_document()
    target = {"project_id": ID, "build_id": deploy(tmp_path, doc)["build_id"]}
    assert cli(tmp_path, "--approve", fingerprint(ID, validate_manifest(doc).lifecycle)) == 0
    execute = Mock(side_effect=AssertionError("direct link executed a handoff command"))
    monkeypatch.setattr(authority, "run_command", execute)
    with browser_socket(direct) as page:
        page.send(AUTH)
        open_pipe(page)
        page.send(wire.encode(INFO, transport.encode_info(BROWSER)) +
                  wire.encode(STATE, transport.encode_state(INITIAL)))
        assert ask(page, "status")["simulation"]["ready"]
        assert "paired board" in ask(page, "start", **target)["error"]
        assert not ask(page, "start", mode="real", **target)["ok"]
        execute.assert_not_called()


def test_direct_only_admits_the_declared_device(direct):
    for options in ({"channel": "session"}, {"channel": "agent"}, {"device": "other"}):
        with browser_socket(direct, None, headers=BEARER, **options) as ws:
            assert expect_close(ws) == (1008, "unknown gateway path")
    for origin in (None, "null"):
        with browser_socket(direct, origin) as ws:
            assert expect_close(ws) == (1008, "invalid browser origin")


def test_direct_token_precedes_hello_and_claiming_device(direct, monkeypatch):
    for data in (b"hello", "not JSON", "null", AUTH.replace(TOKEN, "bad"),
                 AUTH.replace("gateway-auth", "session"), AUTH + (" " * 2048)):
        with browser_socket(direct) as page:
            page.send(data)
            assert expect_close(page) == (1008, "invalid gateway token")
    monkeypatch.setattr(gateway, "AUTH_TIMEOUT", 0.1)
    with browser_socket(direct) as page:
        assert expect_close(page) == (1008, "gateway token timeout")
    with browser_socket(direct) as page:
        page.send(AUTH)
        open_pipe(page)


@pytest.mark.parametrize("host", ["0.0.0.0", "127.0.0.1", "localhost", "::", "board.local",
                                  "8.8.8.8", "172.32.0.1", "192.0.2.1", "192.168.1.1/24"])
def test_direct_never_binds_wildcard_public_or_hostname(host, tmp_path):
    with pytest.raises(OmoError, match="private LAN"):
        serve.run((host, 0), tmp_path, local=True, device=DEVICE, direct=True)
    service = gateway.Gateway(TOKEN, local=(DEVICE, lambda stream: None), direct=True)
    with pytest.raises(HilError, match="private LAN"):
        gateway.make_server(service, host, 0)


def test_network_binding_requires_explicit_mode_device_and_token(tmp_path, monkeypatch):
    assert all(map(gateway.valid_direct_host, ("10.42.0.1", "172.31.255.1", HOST, "169.254.42.1")))
    with pytest.raises(OmoError, match="--device"):
        serve.run((HOST, 0), tmp_path, local=True, direct=True)
    with pytest.raises(OmoError, match="loopback"):
        serve.run((HOST, 0), tmp_path, local=True, device=DEVICE)
    # botlab-python also lets a token-authenticated relay bind a private LAN address;
    # a device OMO exposes gets a network listener only through --direct.
    with pytest.raises(HilError, match="loopback"):
        omo_gateway.make_server(gateway.Gateway(TOKEN, local=(DEVICE, lambda stream: None)), HOST, 0)
    with pytest.raises(HilError, match="built-in"):
        gateway.Gateway(TOKEN, direct=True)
    for token in ("", " ", "short", " " + TOKEN, "X" * 513):
        with pytest.raises(HilError, match="token"):
            gateway.Gateway(token, local=(DEVICE, lambda stream: None), direct=True)
    monkeypatch.delenv("BOTLAB_HIL_GATEWAY_TOKEN", raising=False)
    monkeypatch.setattr(sys.stderr, "isatty", lambda: False)
    with pytest.raises(OmoError, match="BOTLAB_HIL_GATEWAY_TOKEN"):
        serve._gateway(DEVICE, 0, tmp_path, None, direct_host=HOST)


def test_interactive_token_is_generated_only_for_direct_mode(monkeypatch, tmp_path, capsys):
    monkeypatch.delenv("BOTLAB_HIL_GATEWAY_TOKEN", raising=False)
    monkeypatch.setattr(sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(sys.stderr, "isatty", lambda: True)
    bind = Mock()
    bind.return_value.socket.getsockname.return_value = (HOST, 4567)
    monkeypatch.setattr(gateway, "make_server", bind)
    with pytest.raises(OmoError, match="BOTLAB_HIL_GATEWAY_TOKEN"):
        serve._gateway(DEVICE, 0, tmp_path, None)
    bind.assert_not_called()
    serve._gateway(DEVICE, 0, tmp_path, None, direct_host=HOST)
    one = bind.call_args.args[0].token
    assert re.fullmatch(r"[A-Za-z0-9_-]{43}", one)
    output = capsys.readouterr()
    assert one not in output.out and output.err.count(one) == 1
    assert f"Endpoint: ws://{HOST}:4567" in output.err and f"Device: {DEVICE}" in output.err
    serve._gateway(DEVICE, 0, tmp_path, None, direct_host=HOST)
    assert one != bind.call_args.args[0].token


def test_direct_flag_survives_ros_environment_selection(monkeypatch, tmp_path):
    setup = tmp_path / "setup.bash"
    setup.touch()
    monkeypatch.setenv("OMO_ROS_SETUP", str(setup))
    monkeypatch.setitem(sys.modules, "rclpy", None)
    restart = Mock(side_effect=SystemExit(0))
    monkeypatch.setattr(runtime.os, "execv", restart)
    monkeypatch.setattr(serve, "run", Mock(return_value=0))
    with pytest.raises(SystemExit):
        main(["serve", "--device", DEVICE, "--direct", "--listen", f"{HOST}:50060"])
    cmd = restart.call_args.args[1]
    assert main(cmd[cmd.index(sys.executable) + 3:]) == 0
    assert serve.run.call_args.args[0] == (HOST, 50060)
    assert serve.run.call_args.kwargs["direct"]
    assert not serve.run.call_args.kwargs["local"]
