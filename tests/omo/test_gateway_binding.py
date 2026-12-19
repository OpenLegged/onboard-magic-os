"""The device gateway binds loopback only.

LAN and USB reach a board through the managed encrypted listener
(``tests/omo/test_board_channel.py``), never through a token sent in plain
text: that standalone service and its ``--direct`` option were removed.
"""

from __future__ import annotations

import sys

import pytest
from botlab.hil import gateway
from botlab.hil.protocol import HilError

from omo._cli import main
from omo._errors import OmoError
from omo.hil import gateway as omo_gateway
from omo.ros import serve

from .gateway_support import DEVICE, TOKEN

HOST = "192.168.42.5"


def test_a_device_gateway_binds_loopback_only():
    service = gateway.Gateway(TOKEN, local=(DEVICE, lambda stream: None))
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
