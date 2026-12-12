"""Exercise board installation with a fake systemd manager and local files only."""
from __future__ import annotations

import hashlib
import json
import stat
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from scripts import board_services as board

INSTALL = ["install", "--device", "omo-lab"]
PREFLIGHT = ["preflight", "--device", "omo-lab", "--sha256", "a" * 64,
             "--wheelhouse-sha256", "b" * 64]
AUTO_PREFLIGHT = ["preflight", *PREFLIGHT[3:]]


@pytest.fixture()
def rig(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setattr(board, "PROC", tmp_path / "proc")
    monkeypatch.setattr(board.subprocess, "run", lambda *_a, **_kw: pytest.fail("real service"))
    monkeypatch.setattr(board.socket, "socket", lambda *_a, **_kw: pytest.fail("real socket"))
    root = tmp_path / ".omo/runtime"
    key = f"{sys.implementation.cache_tag}/{'a' * 64}/{'b' * 64}"
    release = root / "releases" / hashlib.sha256(key.encode()).hexdigest()
    (release / "bin").mkdir(parents=True)
    for cmd in ("omo", "botlab-hil-gateway", "botlab-agent"):
        path = release / "bin" / cmd
        path.touch(mode=0o700)
    (release / "release.json").write_text("{}")
    (root / "current").symlink_to(release)
    folder = tmp_path / ".config/systemd/user"
    services = {}
    commands, ports = [], []

    def systemctl(op, *args):
        if op == "show":
            unit = services.get(args[0], {"LoadState": "not-found", "ActiveState": "inactive"})
            return "".join(f"{key}={value}\n" for key, value in unit.items())
        commands.append((op, *args))
        if op == "enable":
            for file in folder.iterdir():
                services[file.name] = {"LoadState": "loaded", "ActiveState": "active",
                                       "UnitFileState": "enabled",
                                       "FragmentPath": str(file), "MainPID": len(services) + 100}
        return ""

    def proc_sockets():
        net = board.PROC / "net"
        net.mkdir(parents=True)
        lines = ["header"]
        for name, port in [(board.CONTROLLER, 8766), (board.GATEWAY, 50060), (board.AGENT, 50060)]:
            pid = str(services[name]["MainPID"])
            fds = board.PROC / pid / "fd"
            fds.mkdir(parents=True)
            (fds / "4").symlink_to(f"socket:[{pid}]")
            addr = f"0100007F:{port:04X}"
            row = f"local {addr} 01" if name == board.AGENT else f"{addr} remote 0A"
            lines.append(f"0: {row} - - - - - {pid}")
        (net / "tcp").write_text("\n".join(lines))

    original_ready = board.ready
    monkeypatch.setattr(board, "systemctl", systemctl)
    monkeypatch.setattr(board, "check_free", ports.append)
    monkeypatch.setattr(board, "ready", lambda: True)
    monkeypatch.setattr(board, "linger", lambda: False)
    return SimpleNamespace(root=root, folder=folder, release=release, services=services,
                           commands=commands, ports=ports, env=root / "board.env",
                           entry=root / "board_services.py", ready=original_ready,
                           proc_sockets=proc_sockets)


def test_preflight_then_repeat_install_does_not_restart_or_rotate(rig, capsys):
    assert board.main(PREFLIGHT) == 0
    assert json.loads(capsys.readouterr().out)["release"] == rig.release.name
    assert not rig.folder.exists() and not rig.commands and not rig.env.exists()
    assert rig.ports == [8766, 50060]
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["changed"] and report["device"] == "omo-lab" and not report["linger"]
    assert report["gateway"] == "ws://127.0.0.1:50060"
    assert report["token_file"] == str(rig.env)
    assert rig.entry.read_bytes() == Path(board.__file__).read_bytes()
    assert stat.S_IMODE(rig.env.stat().st_mode) == 0o600
    _, token = board.credentials(rig.env)
    assert token not in output.out + output.err + str(rig.commands)
    assert rig.commands == [("daemon-reload",), ("enable", "--now", board.TARGET)]
    units = {file.name: file.read_text() for file in rig.folder.iterdir()}
    assert set(units) == {board.TARGET, board.CONTROLLER, board.GATEWAY, board.AGENT}
    assert all(token not in unit and "--print-token" not in unit for unit in units.values())
    for name in (board.CONTROLLER, board.GATEWAY, board.AGENT):
        assert name in units[board.TARGET]
        assert "PartOf=omo-hil.target" in units[name]
        assert str(rig.release / "bin") in units[name]
        assert (f"EnvironmentFile={rig.env}" in units[name]) == (name != board.CONTROLLER)
        assert (str(Path.home() / "botlab") in units[name]) == (name != board.GATEWAY)
    assert '"serve" "--listen" "127.0.0.1:8766"' in units[board.CONTROLLER]
    assert '"ros"' not in units[board.CONTROLLER]
    assert '"--host" "127.0.0.1" "--port" "50060"' in units[board.GATEWAY]
    assert '"--pipe" "omo=127.0.0.1:8766"' in units[board.AGENT]
    rig.commands.clear()
    rig.ports.clear()
    for argv in (PREFLIGHT, INSTALL):
        assert board.main(argv) == 0
        assert not json.loads(capsys.readouterr().out)["changed"]
    assert token == board.credentials(rig.env)[1]
    assert not rig.commands and not rig.ports


def test_automatic_device_allocated_only_on_install_and_reused(rig, monkeypatch, capsys):
    calls = []

    def token_hex(size):
        calls.append(size)
        return "0123456789abcdef"

    monkeypatch.setattr(board.secrets, "token_hex", token_hex)
    assert board.main(AUTO_PREFLIGHT) == 0
    assert json.loads(capsys.readouterr().out)["device"] is None
    assert not calls and not rig.env.exists()
    assert board.main(["install"]) == 0
    device, token = board.credentials(rig.env)
    assert json.loads(capsys.readouterr().out)["device"] == device == "omo-0123456789abcdef"
    assert f'"--device" "{device}"' in (rig.folder / board.AGENT).read_text()
    assert len(token) == 43
    rig.commands.clear()
    for argv in (AUTO_PREFLIGHT, ["install"], ["install", "--device", device]):
        assert board.main(argv) == 0
        assert json.loads(capsys.readouterr().out)["device"] == device
    assert calls == [8] and not rig.commands
    assert board.credentials(rig.env) == (device, token)


def test_previous_omo_lab_credentials_survive_implicit_upgrade(rig, capsys):
    token = "old_credential-" + "A" * 28
    assert len(token) == 43
    env = f"# device=omo-lab\nBOTLAB_HIL_GATEWAY_TOKEN={token}\nBOTLAB_HIL_TOKEN={token}\n"
    rig.env.write_text(env)
    rig.env.chmod(0o600)
    for argv in (AUTO_PREFLIGHT, ["install"]):
        assert board.main(argv) == 0
        assert json.loads(capsys.readouterr().out)["device"] == "omo-lab"
    assert rig.env.read_text() == env


def test_info_only_in_private_tty(rig, monkeypatch, capsys):
    board.main(INSTALL)
    token = board.credentials(rig.env)[1]
    monkeypatch.setattr(sys.stdout, "isatty", lambda: False)
    with pytest.raises(SystemExit):
        board.main(["info"])
    output = capsys.readouterr()
    assert token not in output.out + output.err
    assert "private terminal" in output.err
    monkeypatch.setattr(sys.stdout, "isatty", lambda: True)
    board.main(["info", "--root", str(rig.root)])
    assert capsys.readouterr().out == (
        f"Device ID: omo-lab\nGateway: ws://127.0.0.1:50060\nToken: {token}\n")


def test_active_but_disabled_target_is_enabled_without_restart(rig):
    board.main(INSTALL)
    rig.services[board.TARGET]["UnitFileState"] = "disabled"
    rig.commands.clear()
    board.main(INSTALL)
    assert rig.commands == [("enable", board.TARGET)]


def test_upgrade_requires_stopped_target_and_keeps_token(rig, capsys):
    board.main(INSTALL)
    rig.commands.clear()
    token = board.credentials(rig.env)[1]
    candidate = [*PREFLIGHT[:-1], "c" * 64]
    with pytest.raises(SystemExit):
        board.main(candidate)
    assert "systemctl --user stop omo-hil.target" in capsys.readouterr().err
    assert (rig.root / "current").resolve() == rig.release
    for unit in rig.services.values():
        unit["ActiveState"] = "inactive"
    board.main(candidate)
    release = rig.release.parent / json.loads(capsys.readouterr().out)["release"]
    rig.release.rename(release)
    with pytest.raises(SystemExit):
        board.main(INSTALL)  # broken current link
    (rig.root / "current").unlink()
    (rig.root / "current").symlink_to(release)
    assert not rig.commands
    board.main(INSTALL)
    assert str(release) in (rig.folder / board.AGENT).read_text()
    assert token == board.credentials(rig.env)[1]
    assert rig.commands == [("daemon-reload",), ("enable", "--now", board.TARGET)]


@pytest.mark.parametrize("conflict", ["unit", "drop-in", "legacy", "port", "script", "token"])
def test_conflicts_cannot_be_taken_over(rig, monkeypatch, conflict):
    rig.folder.mkdir(parents=True)
    if conflict == "unit":
        (rig.folder / board.AGENT).write_text("user service")
    if conflict == "drop-in":
        rig.services[board.AGENT] = {"DropInPaths": "/user/override.conf"}
    if conflict == "legacy":
        rig.services["botlab-hil-gateway.service"] = {"ActiveState": "active"}
    if conflict == "port":
        def busy(port):
            raise ValueError(f"{port} unavailable")

        monkeypatch.setattr(board, "check_free", busy)
    if conflict == "script":
        rig.entry.write_text("# user's script")
    if conflict == "token":
        rig.env.symlink_to(rig.release / "release.json")
    for argv in (PREFLIGHT, INSTALL):
        with pytest.raises(SystemExit):
            board.main(argv)
    assert not rig.commands
    assert not (rig.folder / board.TARGET).exists()
    assert rig.env.is_symlink() if conflict == "token" else not rig.env.exists()


@pytest.mark.parametrize("change", ["mode", "contents", "device", "unit", "missing"])
def test_reject_credential_or_unit_drift_without_restart_or_disclosure(rig, capsys, change):
    argv = INSTALL
    board.main(argv)
    token = board.credentials(rig.env)[1]
    rig.commands.clear()
    if change == "mode":
        rig.env.chmod(0o644)
    if change == "contents":
        rig.env.write_text(rig.env.read_text() + "BAD=1")
    if change == "missing":
        rig.env.unlink()
    if change == "device":
        argv = ["install", "--device", "another-board"]
    if change == "unit":
        unit = rig.folder / board.AGENT
        unit.write_text(unit.read_text() + "# edited")
    with pytest.raises(SystemExit):
        board.main(argv)
    output = capsys.readouterr()
    assert token not in output.out + output.err
    assert not rig.commands


def test_conflicting_manual_agent_can_be_retrying_with_free_ports(rig, capsys):
    pid = board.PROC / "321"
    pid.mkdir(parents=True)
    argv = ["python3", "-m", "botlab.hil.agent", "connect", "--device=omo-lab",
            "--root", "/other", "--gateway", board.ENDPOINT]
    (pid / "cmdline").write_bytes("\0".join(argv).encode())
    with pytest.raises(SystemExit):
        board.main(PREFLIGHT)
    assert "Another BotLab Agent" in capsys.readouterr().err
    argv[4] = "--device=lab2"
    (pid / "cmdline").write_bytes("\0".join(argv).encode())
    assert board.main(PREFLIGHT) == 0
    assert not rig.commands


def test_readiness_checks_service_socket_owners_without_requesting_a_lease(rig):
    board.main(INSTALL)
    rig.proc_sockets()
    assert rig.ready()
    rig.services[board.AGENT]["MainPID"] = rig.services[board.CONTROLLER]["MainPID"]
    assert not rig.ready()


def test_missing_systemd_reports_error_without_token_or_process_fallback(rig, monkeypatch, capsys):
    def unavailable(*args):
        raise FileNotFoundError("systemctl missing")

    monkeypatch.setattr(board, "systemctl", unavailable)
    with pytest.raises(SystemExit):
        board.main(INSTALL)
    assert "systemctl missing" in capsys.readouterr().err
    assert not rig.env.exists() and not rig.entry.exists() and not rig.folder.exists()


def test_no_info_entry_on_startup_failure(rig, monkeypatch, capsys):
    monkeypatch.setattr(board, "ready", lambda: False)
    times = iter([0, 21])
    monkeypatch.setattr(board.time, "monotonic", lambda: next(times))
    with pytest.raises(SystemExit):
        board.main(INSTALL)
    assert not rig.entry.exists()
    output = capsys.readouterr()
    assert "not ready" in output.err
    assert board.credentials(rig.env)[1] not in output.out + output.err


@pytest.mark.parametrize("reply", ["ready", "unexpected"])
def test_ssh_connect_keeps_access_in_the_terminal_without_printing_token(rig, capsys, monkeypatch, reply):
    from botlab.hil import wsstream

    board.main(INSTALL)
    capsys.readouterr()
    device, token = board.credentials(rig.env)
    origin = "http://127.0.0.1:5177"
    sent = []
    closed = []

    def recv(timeout=None):
        if timeout is not None:
            assert timeout == 5
            return reply
        raise KeyboardInterrupt

    def connect(endpoint, channel, identifier, secret):
        assert (endpoint, channel, identifier, secret) == (board.ENDPOINT, "session", device, token)
        return SimpleNamespace(websocket=SimpleNamespace(send=sent.append, recv=recv),
                               close=lambda: closed.append(True))

    monkeypatch.setattr(wsstream, "connect_gateway", connect)
    args = ["connect", "--origin", origin]
    if reply == "ready":
        assert board.main(args) == 0
    else:
        with pytest.raises(SystemExit):
            board.main(args)
    output = capsys.readouterr()
    assert sent == [origin] and closed == [True]
    assert token not in output.out + output.err
    if reply == "ready":
        assert f"Device ID: {device}\nGateway: {board.ENDPOINT}\nBotLab: {origin}" in output.out
    else:
        assert not output.out


def test_ssh_connect_rejects_untrusted_origin_before_dialing(rig, capsys):
    with pytest.raises(SystemExit):
        board.main(["connect", "--origin", "http://example.com"])
    assert "exact HTTPS origin" in capsys.readouterr().err
