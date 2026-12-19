"""Exercise board installation with a fake systemd manager and local files only."""
from __future__ import annotations

import hashlib
import json
import os
import shutil
import stat
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from scripts import board_services as board

INSTALL = ["install", "--device", "omo-lab"]
PREFLIGHT = ["preflight", "--device", "omo-lab", "--sha256", "a" * 64,
             "--wheelhouse-sha256", "b" * 64]
AUTO_PREFLIGHT = ["preflight", *PREFLIGHT[3:]]
CONNECT = ["connect", "--origin", "http://127.0.0.1:5177"]


@pytest.fixture()
def rig(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setattr(board, "PROC", tmp_path / "proc")
    monkeypatch.setattr(board, "ROS_ROOTS", ())
    original_usable, original_ready = board.ros_usable, board.ready
    monkeypatch.setattr(board, "ros_usable", lambda *_: None)
    monkeypatch.setattr(board.subprocess, "run", lambda *_a, **_kw: pytest.fail("real service"))
    monkeypatch.setattr(board.socket, "socket", lambda *_a, **_kw: pytest.fail("real socket"))
    root = tmp_path / ".omo/runtime"
    key = f"{sys.implementation.cache_tag}/{'a' * 64}/{'b' * 64}"
    release = root / "releases" / hashlib.sha256(key.encode()).hexdigest()
    (release / "bin").mkdir(parents=True)
    (release / "bin/omo").touch(mode=0o700)
    (release / "release.json").write_text("{}")
    (root / "current").symlink_to(release)
    folder = tmp_path / ".config/systemd/user"
    services = {}
    commands, ports = [], []
    session = SimpleNamespace(ros=None)

    def systemctl(op, *args, timeout=25):
        if op == "show-environment":
            return "" if session.ros is None else f"PATH=/usr/bin\nOMO_ROS_SETUP={session.ros}\n"
        if op == "show":
            unit = services.get(args[0], {"LoadState": "not-found", "ActiveState": "inactive"})
            return "".join(f"{key}={value}\n" for key, value in unit.items())
        commands.append((op, *args))
        if op == "daemon-reload":
            for name in list(services):
                if services[name].get("FragmentPath") == str(folder / name) and not (folder / name).exists():
                    del services[name]
            for file in folder.iterdir():
                services.setdefault(file.name, {"LoadState": "loaded", "ActiveState": "inactive",
                                                "UnitFileState": "disabled",
                                                "FragmentPath": str(file), "MainPID": 0})
        elif op == "disable":
            services[args[-1]]["UnitFileState"] = "disabled"
        elif op == "start":
            for name in args:
                services[name].update(ActiveState="active", MainPID=list(services).index(name) + 100)
        else:
            pytest.fail(f"unexpected systemctl {op}")
        return ""

    def proc_sockets(port=50060, address="0100007F", state="0A", inode=12):
        net = board.PROC / "net"
        net.mkdir(parents=True, exist_ok=True)
        pid = str(services[board.CONTROLLER]["MainPID"])
        fds = board.PROC / pid / "fd"
        if not fds.exists():
            fds.mkdir(parents=True)
            (fds / "4").symlink_to("socket:[12]")
        (net / "tcp").write_text(f"header\n0: {address}:{port:04X} remote {state} - - - - - {inode}\n")

    original_ready = board.ready
    monkeypatch.setattr(board, "systemctl", systemctl)
    monkeypatch.setattr(board, "check_free", ports.append)
    monkeypatch.setattr(board, "ready", lambda: True)
    return SimpleNamespace(root=root, folder=folder, release=release, services=services,
                           commands=commands, ports=ports, env=root / "board.env",
                           entry=root / "board_services.py", direct=root / "direct.token", ready=original_ready,
                           proc_sockets=proc_sockets, session=session, ros=root / board.ROS_RECORD,
                           home=tmp_path, usable=original_usable)


def test_cli_link_follows_current_and_can_be_restored_without_a_restart(rig, capsys):
    launcher = Path.home() / ".local/bin/omo"
    assert board.main(PREFLIGHT) == 0
    assert not launcher.parent.exists()
    board.main(INSTALL)
    assert launcher.is_symlink() and launcher.samefile(rig.release / "bin/omo")
    assert os.readlink(launcher) == str(rig.root / "current/bin/omo")
    first = launcher.lstat().st_ino
    board.main(INSTALL)
    assert launcher.lstat().st_ino == first
    board.ensure_services(rig.root, "omo-lab")
    rig.commands.clear()
    launcher.unlink()
    capsys.readouterr()
    board.main(INSTALL)
    assert json.loads(capsys.readouterr().out)["changed"]
    assert not rig.commands and launcher.samefile(rig.release / "bin/omo")
    assert not (Path.home() / ".profile").exists()


@pytest.mark.parametrize("conflict", ["file", "dangling", "directory", "parent-link"])
def test_cli_link_conflict_rejected_before_install(rig, conflict):
    launcher = Path.home() / ".local/bin/omo"
    target = Path.home() / "untouched"
    target.mkdir()
    if conflict == "parent-link":
        launcher.parent.parent.mkdir()
        launcher.parent.symlink_to(target)
    else:
        launcher.parent.mkdir(parents=True)
        if conflict == "dangling":
            launcher.symlink_to(target / "missing")
        elif conflict == "directory":
            launcher.mkdir()
        else:
            launcher.write_text("my command")
    for args in (PREFLIGHT, INSTALL):
        with pytest.raises(SystemExit):
            board.main(args)
        assert not rig.env.exists() and not rig.entry.exists() and not rig.commands
        assert not list(target.iterdir())
        if conflict == "file":
            assert launcher.read_text() == "my command"
        elif conflict == "dangling":
            assert os.readlink(launcher) == str(target / "missing")


def test_custom_install_root_does_not_claim_login_command(rig):
    assert board.board_launcher(Path.home() / "staging") is None


def test_preflight_then_repeat_install_does_not_restart_or_rotate(rig, capsys):
    assert board.main(PREFLIGHT) == 0
    assert json.loads(capsys.readouterr().out)["release"] == rig.release.name
    assert not rig.folder.exists() and not rig.commands and not rig.env.exists() and not rig.direct.exists()
    assert rig.ports == [50060]
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["changed"] and report["device"] == "omo-lab"
    assert report["gateway"] == "ws://127.0.0.1:50060"
    assert report["token_file"] == str(rig.env)
    assert report["direct_token_file"] == str(rig.direct)
    assert stat.S_IMODE(rig.direct.stat().st_mode) == 0o600
    assert rig.entry.read_bytes() == Path(board.__file__).read_bytes()
    assert stat.S_IMODE(rig.env.stat().st_mode) == 0o600
    _, token = board.credentials(rig.env)
    direct = board.direct_token(rig.direct, token)
    assert direct.startswith("omo1.") and len(direct) == 48 and token not in direct
    assert token not in output.out + output.err + str(rig.commands)
    assert direct not in output.out + output.err + str(rig.commands)
    assert rig.commands == [("daemon-reload",)]
    assert all(unit["ActiveState"] == "inactive" for unit in rig.services.values())
    units = {file.name: file.read_text() for file in rig.folder.iterdir()}
    assert set(units) == {board.TARGET, board.CONTROLLER}
    assert all(token not in unit and direct not in unit and "--print-token" not in unit for unit in units.values())
    assert f"Wants={board.CONTROLLER}\n" in units[board.TARGET]
    service = units[board.CONTROLLER]
    assert "PartOf=omo-hil.target" in service
    assert f"EnvironmentFile={rig.env}" in service
    assert "UnsetEnvironment=PYTHONPATH PYTHONHOME" in service
    assert "UnsetEnvironment=BOTLAB_HIL_TOKEN" in service
    assert "BOTLAB_HIL_GATEWAY_TOKEN" not in service
    assert (f'ExecStart="{rig.release}/bin/omo" "serve" "--device" "omo-lab" '
            f'"--listen" "127.0.0.1:50060" "--root" "{Path.home()}/botlab" '
            f'"--direct-token-file" "{rig.direct}"\n') in service
    assert all(word not in service for word in ("8766", "--pipe", '"ros"'))
    rig.commands.clear()
    rig.ports.clear()
    for argv in (PREFLIGHT, INSTALL):
        assert board.main(argv) == 0
        assert not json.loads(capsys.readouterr().out)["changed"]
    assert token == board.credentials(rig.env)[1]
    assert direct == board.direct_token(rig.direct, token)
    assert not rig.commands and rig.ports == [50060] * 2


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
    assert f'"--device" "{device}"' in (rig.folder / board.CONTROLLER).read_text()
    assert len(token) == 43
    rig.commands.clear()
    for argv in (AUTO_PREFLIGHT, ["install"], ["install", "--device", device]):
        assert board.main(argv) == 0
        assert json.loads(capsys.readouterr().out)["device"] == device
    assert calls == [8] and not rig.commands
    assert board.credentials(rig.env) == (device, token)


@pytest.mark.parametrize("setting", ["disabled", "enabled"])
def test_active_install_and_reconnect_preserve_autostart_without_restart(rig, setting):
    board.main(INSTALL)
    rig.services[board.TARGET]["UnitFileState"] = setting
    board.ensure_services(rig.root, "omo-lab")
    rig.commands.clear()
    rig.ports.clear()
    board.main(INSTALL)
    board.ensure_services(rig.root, "omo-lab")
    assert not rig.commands and not rig.ports
    assert rig.services[board.TARGET]["UnitFileState"] == setting


def test_upgrade_requires_stopped_target_and_keeps_token(rig, capsys):
    board.main(INSTALL)
    board.ensure_services(rig.root, "omo-lab")
    rig.services[board.TARGET]["UnitFileState"] = "enabled"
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
    assert str(release) in (rig.folder / board.CONTROLLER).read_text()
    assert token == board.credentials(rig.env)[1]
    assert rig.commands == [("daemon-reload",)]
    assert rig.services[board.TARGET]["UnitFileState"] == "enabled"
    assert all(unit["ActiveState"] == "inactive" for unit in rig.services.values())


@pytest.fixture()
def three_services(rig):
    board.main(INSTALL)
    bodies = {
        board.TARGET: f"[Unit]\nWants={board.CONTROLLER} {board.GATEWAY} {board.AGENT}\n",
        board.CONTROLLER: "[Service]\nExecStart=/old/omo serve --listen 127.0.0.1:8766\n",
        board.GATEWAY: "[Service]\nExecStart=/old/botlab-hil-gateway --port 50060\n",
        board.AGENT: "[Service]\nExecStart=/old/botlab-agent connect --device omo-lab\n",
    }
    for name, body in bodies.items():
        marker = f"# OMO {board.digest(str(rig.root))} {board.digest(body)}"
        (rig.folder / name).write_text(f"{marker}\n{body}")
    board.systemctl("daemon-reload")
    rig.services[board.TARGET]["UnitFileState"] = "enabled"
    rig.commands.clear()
    rig.ports.clear()
    return rig


@pytest.mark.parametrize("enabled", [False, True])
def test_migrate_stopped_services_preserving_id_credentials_and_target(three_services, enabled, capsys):
    rig = three_services
    saved = rig.env.read_bytes()
    rig.services[board.GATEWAY]["UnitFileState"] = "enabled" if enabled else "static"
    rig.services[board.AGENT]["UnitFileState"] = "enabled-runtime" if enabled else "static"
    assert board.main(AUTO_PREFLIGHT) == 0
    assert not rig.commands and len(list(rig.folder.iterdir())) == 4
    assert board.main(["install"]) == 0
    expected = [("disable", "--no-reload", board.GATEWAY),
                ("disable", "--no-reload", "--runtime", board.AGENT)] if enabled else []
    assert rig.commands == [*expected, ("daemon-reload",)]
    assert rig.ports == [50060, 50060]
    assert set(rig.services) == {board.TARGET, board.CONTROLLER}
    assert rig.services[board.TARGET]["UnitFileState"] == "enabled"
    assert all(unit["ActiveState"] == "inactive" for unit in rig.services.values())
    assert f"Wants={board.CONTROLLER}\n" in (rig.folder / board.TARGET).read_text()
    assert '"--device" "omo-lab"' in (rig.folder / board.CONTROLLER).read_text()
    assert rig.env.read_bytes() == saved
    output = capsys.readouterr()
    assert board.credentials(rig.env)[1] not in output.out + output.err
    rig.commands.clear()
    assert board.main(["install"]) == 0
    board.ensure_services(rig.root, "omo-lab")
    assert rig.commands == [("start", board.TARGET, board.CONTROLLER)]


@pytest.mark.parametrize("conflict", ["active", "transition", "edited", "external", "drop-in", "symlink"])
def test_refuse_unsafe_migration_before_changing_any_service(three_services, conflict):
    rig = three_services
    agent = rig.services[board.AGENT]
    path = rig.folder / board.AGENT
    rig.services[board.GATEWAY]["UnitFileState"] = "enabled"
    if conflict == "active":
        agent["ActiveState"] = "active"
    elif conflict == "transition":
        agent["ActiveState"] = "activating"
    elif conflict == "edited":
        path.write_text(path.read_text() + "# user edits")
    elif conflict == "external":
        agent["FragmentPath"] = "/etc/systemd/user/" + board.AGENT
    elif conflict == "drop-in":
        agent["DropInPaths"] = "/user/override.conf"
    else:
        path.unlink()
        path.symlink_to(rig.folder / board.GATEWAY)
    saved = {file: file.read_bytes() for file in [*rig.folder.iterdir(), rig.env, rig.entry]}
    for argv in (PREFLIGHT, INSTALL, CONNECT):
        with pytest.raises(SystemExit):
            board.main(argv)
    assert not rig.commands and not rig.ports
    assert all(file.read_bytes() == value for file, value in saved.items())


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
        unit = rig.folder / board.CONTROLLER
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
    board.ensure_services(rig.root, "omo-lab")
    for change in (dict(port=8766), dict(address="00000000"), dict(state="01"), dict(inode=42)):
        rig.proc_sockets(**change)
        assert not rig.ready()
    rig.proc_sockets()
    assert rig.ready()
    rig.services[board.CONTROLLER]["MainPID"] += 1
    assert not rig.ready()


def test_missing_systemd_reports_error_without_token_or_process_fallback(rig, monkeypatch, capsys):
    def unavailable(*args, **kwargs):
        raise FileNotFoundError("systemctl missing")

    monkeypatch.setattr(board, "systemctl", unavailable)
    with pytest.raises(SystemExit):
        board.main(INSTALL)
    assert "systemctl missing" in capsys.readouterr().err
    assert not rig.env.exists() and not rig.entry.exists() and not rig.folder.exists()


def test_startup_timeout_blocks_authorization_and_keeps_installed_helper(rig, monkeypatch, capsys):
    from botlab.hil import wsstream

    monkeypatch.setattr(wsstream, "connect_gateway", lambda *args: pytest.fail("early grant"))
    monkeypatch.setattr(board, "ready", lambda: False)
    times = iter([0, 21])
    monkeypatch.setattr(board.time, "monotonic", lambda: next(times))
    assert board.main(INSTALL) == 0
    with pytest.raises(SystemExit):
        board.main(CONNECT)
    assert rig.entry.exists()
    output = capsys.readouterr()
    assert "not ready" in output.err
    assert board.credentials(rig.env)[1] not in output.out + output.err


@pytest.mark.parametrize(("name", "ports"), [
    (board.CONTROLLER, [50060]), (board.TARGET, []),
])
def test_only_start_missing_member_of_active_target(rig, name, ports):
    board.main(INSTALL)
    board.ensure_services(rig.root, "omo-lab")
    rig.services[name]["ActiveState"] = "failed"
    rig.commands.clear()
    rig.ports.clear()
    with pytest.raises(SystemExit):
        board.main(INSTALL)  # still unsafe to upgrade a partly active service set
    board.ensure_services(rig.root, "omo-lab")
    assert rig.commands == [("start", name)]
    assert rig.ports == ports


def test_connect_waits_for_stopping_members_then_rechecks_all_units(rig, monkeypatch):
    board.main(INSTALL)
    rig.services[board.TARGET]["ActiveState"] = "deactivating"
    rig.services[board.CONTROLLER]["ActiveState"] = "active"
    rig.commands.clear()

    def finish_stopping(_):
        assert not rig.commands
        rig.services[board.CONTROLLER]["ActiveState"] = "inactive"
        rig.services[board.TARGET]["ActiveState"] = "inactive"

    monkeypatch.setattr(board.time, "sleep", finish_stopping)
    board.ensure_services(rig.root, "omo-lab")
    assert rig.commands == [("start", board.TARGET, board.CONTROLLER)]


@pytest.mark.parametrize("conflict", ["unit", "port", "credentials", "missing", "transition"])
def test_connect_checks_install_before_starting_or_authorizing(rig, monkeypatch, conflict):
    from botlab.hil import wsstream

    monkeypatch.setattr(wsstream, "connect_gateway", lambda *args: pytest.fail("unexpected grant"))
    board.main(INSTALL)
    rig.commands.clear()
    if conflict == "unit":
        rig.services[board.CONTROLLER]["DropInPaths"] = "/user/override.conf"
    elif conflict == "port":
        def busy(port):
            raise ValueError(f"{port} unavailable")

        monkeypatch.setattr(board, "check_free", busy)
    elif conflict == "credentials":
        rig.env.chmod(0o644)
    elif conflict == "missing":
        (rig.folder / board.CONTROLLER).unlink()
        del rig.services[board.CONTROLLER]
    else:
        rig.services[board.TARGET]["ActiveState"] = "deactivating"
        times = iter([0, 21])
        monkeypatch.setattr(board.time, "monotonic", lambda: next(times))
    with pytest.raises(SystemExit):
        board.main(CONNECT)
    assert not rig.commands


@pytest.mark.parametrize("reply", ["ready", "unexpected", "disconnected"])
def test_ssh_connect_keeps_access_in_the_terminal_without_printing_token(rig, capsys, monkeypatch, reply):
    from botlab.hil import wsstream

    board.main(INSTALL)
    capsys.readouterr()
    device, token = board.credentials(rig.env)
    origin = CONNECT[-1]
    sent = []
    closed = []
    events = []

    def ready():
        events.append("check")
        assert all(unit["ActiveState"] == "active" for unit in rig.services.values())
        return len(events) > 1

    monkeypatch.setattr(board, "ready", ready)
    monkeypatch.setattr(board.time, "sleep", lambda _: events.append("wait"))

    def recv(timeout=None):
        if timeout is not None:
            assert timeout == 5
            return "unexpected" if reply == "unexpected" else "ready"
        if reply == "disconnected":
            raise OSError(token)
        raise KeyboardInterrupt

    def connect(endpoint, channel, identifier, secret):
        events.append("grant")
        assert (endpoint, channel, identifier, secret) == (board.ENDPOINT, "session", device, token)
        return SimpleNamespace(websocket=SimpleNamespace(send=sent.append, recv=recv),
                               close=lambda: closed.append(True))

    monkeypatch.setattr(wsstream, "connect_gateway", connect)
    if reply == "ready":
        assert board.main(CONNECT) == 0
    else:
        with pytest.raises(SystemExit):
            board.main(CONNECT)
    output = capsys.readouterr()
    assert events == ["check", "wait", "check", "grant"]
    assert rig.commands == [("daemon-reload",), ("start", board.TARGET, board.CONTROLLER)]
    assert sent == [origin] and closed == [True]
    assert token not in output.out + output.err
    assert "usage:" not in output.err
    if reply != "unexpected":
        assert f"Device ID: {device}\nGateway: {board.ENDPOINT}\nBotLab: {origin}" in output.out
        if reply == "disconnected":
            assert "Run step 2 to reconnect" in output.err
    else:
        assert not output.out
        assert "Could not authorize" in output.err


def test_ssh_connect_rejects_untrusted_origin_before_dialing(rig, capsys):
    board.main(INSTALL)
    rig.commands.clear()
    with pytest.raises(SystemExit):
        board.main(["connect", "--origin", "http://example.com"])
    assert "exact HTTPS origin" in capsys.readouterr().err
    assert not rig.commands


def test_existing_ssh_install_gains_direct_credential_without_changing_identity(rig, capsys):
    # Older managed installations only have board.env and listen on loopback.
    board.main(INSTALL)
    rig.direct.unlink()
    original = rig.env.read_bytes()
    unit = rig.folder / board.CONTROLLER
    body = unit.read_text().partition("\n")[2].replace(f' "--direct-token-file" "{rig.direct}"', "")
    unit.write_text(f"# OMO {board.digest(str(rig.root))} {board.digest(body)}\n{body}")
    rig.commands.clear()
    assert board.main(AUTO_PREFLIGHT) == 0
    assert not rig.direct.exists() and not rig.commands
    board.main(["install"])
    direct = board.direct_token(rig.direct, board.credentials(rig.env)[1])
    assert rig.env.read_bytes() == original
    assert str(rig.direct) in unit.read_text()
    assert direct not in capsys.readouterr().out
    assert rig.commands == [("daemon-reload",)]


@pytest.mark.parametrize("issue", ["mode", "hardlink", "symlink", "missing-target", "invalid", "reused"])
def test_unsafe_direct_credential_never_overwritten_or_disclosed(rig, issue, capsys, monkeypatch):
    board.main(INSTALL)
    _, internal = board.credentials(rig.env)
    token = board.direct_token(rig.direct, internal)
    rig.commands.clear()
    if issue == "mode":
        rig.direct.chmod(0o644)
    elif issue == "hardlink":
        os.link(rig.direct, rig.root / "link")
    elif issue in ("symlink", "missing-target"):
        rig.direct.unlink()
        rig.direct.symlink_to(rig.env if issue == "symlink" else rig.root / "missing")
    else:
        rig.direct.write_text(f"omo1.{internal}" if issue == "reused" else token + "!invalid")
    inode = rig.direct.lstat().st_ino
    monkeypatch.setattr(sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(sys.stdout, "isatty", lambda: True)
    for command in (PREFLIGHT, INSTALL, ["start"], CONNECT, ["token"]):
        with pytest.raises(SystemExit):
            board.main(command)
        assert rig.direct.lstat().st_ino == inode
    output = capsys.readouterr()
    assert token not in output.out + output.err and internal not in output.out + output.err
    assert not rig.commands


def test_start_reuses_one_service_before_and_after_ssh_without_disclosing_secrets(rig, monkeypatch, capsys):
    from botlab.hil import wsstream

    from omo import network

    monkeypatch.setattr(network, "private_addresses", lambda: ("192.168.7.2", "169.254.4.5"))
    board.main(INSTALL)
    device, internal = board.credentials(rig.env)
    direct = board.direct_token(rig.direct, internal)
    rig.commands.clear()
    capsys.readouterr()
    assert board.main(["start"]) == 0
    output = capsys.readouterr()
    assert f"Device ID: {device}" in output.out and board.ENDPOINT in output.out
    assert "ws://192.168.7.2:50060" in output.out and "ws://169.254.4.5:50060" in output.out
    assert str(rig.direct) in output.out
    assert "OMO: running" in output.out and "omo token" in output.out
    assert "--show-token" not in output.out
    assert direct not in output.out + output.err and internal not in output.out + output.err
    assert rig.commands == [("start", board.TARGET, board.CONTROLLER)]
    rig.commands.clear()

    def connect(endpoint, channel, identifier, secret):
        assert (endpoint, channel, identifier, secret) == (board.ENDPOINT, "session", device, internal)

        def recv(timeout=None):
            if timeout is not None:
                return "ready"
            raise KeyboardInterrupt

        return SimpleNamespace(websocket=SimpleNamespace(send=lambda _: None, recv=recv),
                               close=lambda: None)

    monkeypatch.setattr(wsstream, "connect_gateway", connect)
    assert board.main(CONNECT) == 0
    monkeypatch.setattr(network, "private_addresses", lambda: ())
    assert board.main(["start"]) == 0
    output = capsys.readouterr()
    assert "No private" in output.out
    assert direct not in output.out + output.err and internal not in output.out + output.err
    assert not rig.commands


@pytest.mark.parametrize(("stdin", "stdout"), [(False, False), (False, True), (True, False), (True, True)])
@pytest.mark.parametrize("argv", [["start", "--show-token"], ["token"]])
def test_show_direct_token_requires_interactive_terminal(rig, monkeypatch, capsys, stdin, stdout, argv):
    from omo import network

    monkeypatch.setattr(network, "private_addresses", lambda: ("192.168.7.2",))
    board.main(INSTALL)
    _, internal = board.credentials(rig.env)
    direct = board.direct_token(rig.direct, internal)
    rig.commands.clear()
    monkeypatch.setattr(sys.stdin, "isatty", lambda: stdin)
    monkeypatch.setattr(sys.stdout, "isatty", lambda: stdout)
    if stdin and stdout:
        assert board.main(argv) == 0
    else:
        monkeypatch.setattr(board, "read_private", lambda *_: pytest.fail("read before terminal check"))
        with pytest.raises(SystemExit):
            board.main(argv)
    if not (stdin and stdout) or argv == ["token"]:
        assert not rig.commands
    output = capsys.readouterr()
    assert internal not in output.out + output.err
    assert direct not in output.err
    assert output.out.count(direct) == int(stdin and stdout)


@pytest.mark.parametrize(("active_state", "label"), [
    ("inactive", "stopped"), ("active", "running"), ("activating", "starting"),
    ("deactivating", "stopping"), ("failed", "failed"),
])
def test_status_is_one_read_only_snapshot_without_credentials_or_lock(rig, monkeypatch, capsys, active_state, label):
    from omo import network

    board.main(INSTALL)
    capsys.readouterr()
    rig.services[board.CONTROLLER]["ActiveState"] = active_state
    rig.commands.clear()
    rig.ports.clear()
    lock = rig.root / ".install.lock"
    lock.unlink()
    # Neither missing credential should prevent looking up the public device ID.
    rig.direct.unlink()
    rig.env.unlink()
    monkeypatch.setattr(board, "read_private", lambda *_: pytest.fail("read credential"))
    monkeypatch.setattr(board, "ready", lambda: pytest.fail("readiness probe"))
    monkeypatch.setattr(board.time, "sleep", lambda *_: pytest.fail("unexpected wait"))
    monkeypatch.setattr(network, "private_addresses", lambda: ("192.168.7.2", "169.254.4.5"))
    calls = []
    systemctl = board.systemctl

    def snapshot(*args, timeout):
        calls.append((args, timeout))
        return systemctl(*args, timeout=timeout)

    monkeypatch.setattr(board, "systemctl", snapshot)
    assert board.main(["status"]) == 0
    output = capsys.readouterr()
    assert not output.err and f"OMO: {label}" in output.out
    assert ("omo start" in output.out) == (active_state in ("inactive", "failed"))
    assert "Device ID: omo-lab" in output.out and board.ENDPOINT in output.out
    assert "ws://192.168.7.2:50060" in output.out and "ws://169.254.4.5:50060" in output.out
    assert "omo token" in output.out and "Direct token:" not in output.out
    assert len(calls) == 1 and calls[0][0][:2] == ("show", board.CONTROLLER) and calls[0][1] <= 3
    assert not rig.commands and not rig.ports and not lock.exists()
    assert not rig.direct.exists() and not rig.env.exists()


@pytest.mark.parametrize("change", ["external", "modified", "symlink", "hardlink", "fifo"])
def test_status_refuses_untrusted_units_without_echoing_content(rig, capsys, change):
    board.main(INSTALL)
    rig.commands.clear()
    capsys.readouterr()
    path = rig.folder / board.CONTROLLER
    token = rig.direct.read_text().strip()
    if change == "external":
        rig.services[board.CONTROLLER]["FragmentPath"] = "/other/" + board.CONTROLLER
    elif change == "modified":
        path.write_text(path.read_text() + token)
    else:
        path.unlink()
        if change == "symlink":
            path.symlink_to(rig.direct)
        elif change == "hardlink":
            os.link(rig.direct, path)
        else:
            os.mkfifo(path)
    with pytest.raises(SystemExit):
        board.main(["status"])
    output = capsys.readouterr()
    assert not output.out and token not in output.err and not rig.commands


def test_token_works_while_stopped_and_never_starts_or_writes(rig, capsys, monkeypatch):
    board.main(INSTALL)
    capsys.readouterr()
    device, internal = board.credentials(rig.env)
    token = board.direct_token(rig.direct, internal)
    rig.commands.clear()
    lock = rig.root / ".install.lock"
    lock.unlink()
    monkeypatch.setattr(sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(sys.stdout, "isatty", lambda: True)
    monkeypatch.setattr(board, "systemctl", lambda *_a, **_kw: pytest.fail("queried service"))
    before = rig.direct.stat()
    assert board.main(["token"]) == 0
    output = capsys.readouterr()
    assert output.out == f"Device ID: {device}\nDirect token: {token}\n"
    assert not output.err and internal not in output.out
    assert not lock.exists() and not rig.commands
    assert before.st_ino == rig.direct.stat().st_ino and before.st_mtime_ns == rig.direct.stat().st_mtime_ns
    rig.direct.unlink()
    with pytest.raises(SystemExit):
        board.main(["token"])
    output = capsys.readouterr()
    assert not rig.direct.exists() and not output.out and internal not in output.err


# -- the ROS environment of the service -----------------------------------------------------


def workspace(home: Path, name: str, space: str = "install", files=("share/vendor_msgs/msg/State.msg",)):
    """A catkin or colcon result space two levels below home at most."""
    base = home / name / space
    for name in files:
        (base / name).parent.mkdir(parents=True, exist_ok=True)
        (base / name).write_text("# generated\n")
    base.mkdir(parents=True, exist_ok=True)
    (base / "setup.bash").write_text("# generated\n")
    return str(base / "setup.bash")


def unit(rig) -> str:
    return (rig.folder / board.CONTROLLER).read_text()


def process(rig, pid, comm, **environment):
    """A process on the fake board: its name and what it was started with."""
    task = board.PROC / str(pid)
    task.mkdir(parents=True)
    (task / "comm").write_text(comm + "\n")
    (task / "environ").write_bytes(
        b"".join(f"{name}={value}".encode() + b"\0" for name, value in environment.items()))


def space(setup: str) -> str:
    return str(Path(setup).parent)


def test_the_only_message_workspace_is_taken_once_and_kept_over_upgrades(rig, capsys):
    found = workspace(rig.home, "vendor_ws")
    workspace(rig.home, "vendor_ws", "devel",
              files=("lib/python3/dist-packages/vendor_msgs/msg/_State.py",))
    assert board.ros_workspaces() == [found]  # an installed space wins over the devel space beside it
    assert board.main(PREFLIGHT) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["ros_setup"] == found and report["ros_setup_source"] == "detected"
    assert not rig.ros.exists() and not rig.commands
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["ros_setup"] == found and report["ros_setup_source"] == "detected"
    assert f"OMO: ROS environment set to {found}, the only ROS message workspace" in output.err
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={found}\n"
    assert stat.S_IMODE(rig.ros.stat().st_mode) == 0o600
    assert f'EnvironmentFile={rig.env}\nEnvironment=OMO_ROS_SETUP="{found}"\n' in unit(rig)
    assert rig.commands == [("daemon-reload",)]
    record = rig.ros.stat().st_ino
    rig.commands.clear()
    for argv in (PREFLIGHT, INSTALL):
        assert board.main(argv) == 0
        output = capsys.readouterr()
        report = json.loads(output.out)
        assert not report["changed"] and not output.err
        assert report["ros_setup"] == found and report["ros_setup_source"] == "recorded"
        assert report["ros_candidates"] == []
    assert not rig.commands and rig.ros.stat().st_ino == record
    board.ensure_services(rig.root, "omo-lab")
    assert board.main(["status"]) == 0
    assert f"ROS environment: {found}\n" in capsys.readouterr().out


def test_several_workspaces_take_the_first_when_no_process_loaded_one(rig, capsys):
    factory = workspace(rig.home, "factory", files=("vendor_msgs/share/vendor_msgs/msg/State.msg",))
    device = workspace(rig.home, "robot/cpp_ws", "devel",
                       files=("local/lib/python3.10/dist-packages/vendor_msgs/msg/_State.py",))
    # A terminal that sourced one is not the running system.
    process(rig, 7, "bash", CMAKE_PREFIX_PATH=f"{space(device)}:/opt/ros/noetic")
    assert board.main(PREFLIGHT) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["ros_setup"] == factory and report["ros_setup_source"] == "detected"
    assert report["ros_candidates"] == [factory, device]
    assert not rig.ros.exists() and not rig.commands
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["ros_setup"] == factory and report["ros_candidates"] == [factory, device]
    notice = (f"OMO: ROS environment set to {factory}, the first in alphabetical order, "
              "among several found:\n"
              f"  {factory}\n  {device}\n"
              "To use another one, install again with --ros-setup followed by its path.")
    assert notice in output.err
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={factory}\n"
    assert f'Environment=OMO_ROS_SETUP="{factory}"\n' in unit(rig)
    assert rig.commands == [("daemon-reload",)]
    rig.commands.clear()
    assert board.main([*INSTALL, "--ros-setup", device]) == 0
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup_source"] == "option"
    assert output.err == f"OMO: ROS environment set to {device}.\n"
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={device}\n"
    assert rig.commands == [("daemon-reload",)]
    rig.commands.clear()
    assert board.main(INSTALL) == 0  # The operator's choice stays. It is not picked anew.
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert not report["changed"] and not output.err and not rig.commands
    assert report["ros_setup"] == device and report["ros_setup_source"] == "recorded"
    assert report["ros_candidates"] == []
    for argv in (PREFLIGHT, INSTALL):  # A missing script changes nothing.
        with pytest.raises(SystemExit):
            board.main([*argv, "--ros-setup", "/nowhere/setup.bash"])
    assert board.recorded_ros(rig.root) == device and not rig.commands


def test_several_workspaces_take_the_one_that_processes_loaded(rig, capsys):
    old = workspace(rig.home, "0-backup_ws")  # First in alphabetical order.
    factory = workspace(rig.home, "factory")
    device = workspace(rig.home, "lab_ws")
    for pid, name in ((11, "rosmaster"), (12, "vendor_node")):
        process(rig, pid, name, CMAKE_PREFIX_PATH=f"{space(factory)}:/opt/ros/noetic",
                ROS_PACKAGE_PATH=f"{space(factory)}/share:/opt/ros/noetic/share")
    process(rig, 13, "bash", CMAKE_PREFIX_PATH=f"{space(device)}:{space(factory)}:/opt/ros/noetic")
    assert board.main(PREFLIGHT) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["ros_setup"] == factory and report["ros_setup_source"] == "detected"
    assert report["ros_candidates"] == [old, factory, device]
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] == factory
    notice = (f"OMO: ROS environment set to {factory}, the one in use on the board, among several found:\n"
              f"  {old}\n  {factory}\n  {device}\n"
              "To use another one, install again with --ros-setup followed by its path.")
    assert notice in output.err
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={factory}\n"
    assert f'Environment=OMO_ROS_SETUP="{factory}"\n' in unit(rig)


def test_active_workspace_follows_running_processes_not_terminals(rig):
    first = workspace(rig.home, "aaa_ws")
    second = workspace(rig.home, "bbb_ws")
    nested = workspace(rig.home, "nested/ccc_ws")
    candidates = [first, second, nested]
    assert board.active_workspace(candidates) is None
    process(rig, 10, "bash", CMAKE_PREFIX_PATH=f"{space(second)}:/opt/ros/noetic")
    process(rig, 11, "zsh", AMENT_PREFIX_PATH=space(second))
    (board.PROC / "99").mkdir()
    (board.PROC / "99/environ").symlink_to(rig.root / "gone")  # Another user's, or just exited.
    process(rig, 98, "editor", CMAKE_PREFIX_PATH="/somewhere/else:/opt/ros/noetic")
    assert board.active_workspace(candidates) is None
    # The overlay sourced last comes first in the path, whatever else is behind it.
    chained = f"{space(nested)}:{space(first)}:/opt/ros/noetic"
    process(rig, 12, "roslaunch", CMAKE_PREFIX_PATH=chained)
    assert board.active_workspace(candidates) == nested
    # One process each is a tie: the alphabetical order decides. Most processes win.
    process(rig, 13, "vendor_node", CMAKE_PREFIX_PATH=f"{space(second)}:{space(first)}:/opt/ros/noetic")
    assert board.active_workspace(candidates) == second
    process(rig, 14, "driver", CMAKE_PREFIX_PATH=chained)
    process(rig, 15, "imu_node", CMAKE_PREFIX_PATH=chained)
    assert board.active_workspace(candidates) == nested
    # An isolated install lists one prefix per package, all below the workspace.
    for pid in (12, 14, 15):
        (board.PROC / str(pid) / "environ").write_bytes(
            f"AMENT_PREFIX_PATH={space(second)}/one_pkg:{space(second)}/another_pkg\0".encode())
        (board.PROC / str(pid) / "comm").write_text("node\n")
    assert board.active_workspace(candidates) == second
    for pid in (12, 13, 14, 15):
        shutil.rmtree(board.PROC / str(pid))
    assert board.active_workspace(candidates) is None
    process(rig, os.getpid(), "python3", CMAKE_PREFIX_PATH=f"{space(first)}:/opt/ros/noetic")
    assert board.active_workspace(candidates) == first  # The installer run by hand, from that shell.


@pytest.mark.skipif(not Path("/proc/self/comm").is_file(), reason="needs the Linux process table")
def test_active_workspace_reads_the_real_process_table(rig, monkeypatch):
    monkeypatch.setattr(board, "PROC", Path("/proc"))
    other = workspace(rig.home, "aaa_ws")
    running = workspace(rig.home, "zzz_ws")  # Last in alphabetical order.
    base = {"PATH": os.environ["PATH"], "HOME": str(Path.home())}

    def start(args, setup, **options):
        return subprocess.Popen(args, env={**base, "CMAKE_PREFIX_PATH": f"{space(setup)}:/opt/ros/noetic"},
                                **options)

    node = start(["sleep", "30"], running)
    terminal = start(["bash"], other, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                     stderr=subprocess.DEVNULL)
    try:
        # The node counts. The terminal that sourced the other one does not.
        assert board.active_workspace([other, running]) == running
    finally:
        for child in (terminal, node):
            child.kill()
            child.wait()
    assert board.active_workspace([other, running]) is None


def test_a_workspace_is_also_found_from_what_processes_loaded(rig, capsys):
    # The software needing the workspace need not keep it below the home directory or
    # /opt, nor name its result space install, install_isolated or devel.
    loaded = workspace(rig.home, "vendor/sdk/proxy", space="bin",
                       files=("vendor_msgs/share/vendor_msgs/msg/State.msg",))
    assert board.ros_workspaces() == [] and board.loaded_workspaces() == []
    process(rig, 21, "hal", AMENT_PREFIX_PATH="/opt/ros/humble")  # The ROS installation alone.
    (board.PROC / "20").mkdir()  # Another user's process: nothing to read.
    process(rig, 22, "bash", COLCON_PREFIX_PATH=space(loaded))  # A terminal that sourced it.
    assert board.loaded_workspaces() == []
    # An isolated install lists one prefix per package, below the result space.
    process(rig, 23, "proxy", COLCON_PREFIX_PATH=space(loaded),
            AMENT_PREFIX_PATH=f"{space(loaded)}/vendor_msgs:/opt/ros/humble")
    assert board.loaded_workspaces() == [loaded]
    assert board.main(PREFLIGHT) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["ros_setup"] == loaded and report["ros_setup_source"] == "detected"
    assert report["ros_candidates"] == [loaded]
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    assert (f"OMO: ROS environment set to {loaded}, the only ROS message workspace found on the board."
            in output.err)
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={loaded}\n"
    assert f'Environment=OMO_ROS_SETUP="{loaded}"\n' in unit(rig)


def test_of_the_workspaces_processes_loaded_the_one_most_of_them_run_is_taken(rig, capsys):
    proxy = workspace(rig.home, "vendor/sdk/proxy", space="bin")
    keeper = workspace(rig.home, "vendor/sdk/keeper", space="bin")
    stream = workspace(rig.home, "vendor/sdk/stream")
    for pid in (31, 32, 33):
        process(rig, pid, "node", AMENT_PREFIX_PATH=f"{space(proxy)}/vendor_msgs:/opt/ros/humble")
    for pid in (41, 42):
        process(rig, pid, "node", COLCON_PREFIX_PATH=space(keeper))
    process(rig, 51, "node", COLCON_PREFIX_PATH=space(stream))
    process(rig, 52, "bash", COLCON_PREFIX_PATH=space(stream))  # A terminal does not count.
    assert board.ros_workspaces() == []
    assert board.loaded_workspaces() == sorted((proxy, keeper, stream))
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["ros_setup"] == proxy and report["ros_setup_source"] == "detected"
    assert report["ros_candidates"] == sorted((proxy, keeper, stream))
    assert (f"OMO: ROS environment set to {proxy}, the one in use on the board, among several found:\n  "
            + "\n  ".join(sorted((proxy, keeper, stream)))
            + "\nTo use another one, install again with --ros-setup followed by its path.") in output.err
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={proxy}\n"


@pytest.mark.skipif(not Path("/proc/self/comm").is_file(), reason="needs the Linux process table")
def test_loaded_workspaces_reads_the_real_process_table(rig, monkeypatch):
    monkeypatch.setattr(board, "PROC", Path("/proc"))
    loaded = workspace(rig.home, "vendor/sdk/proxy", space="bin")
    node = subprocess.Popen(["sleep", "30"], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                            env={"PATH": os.environ["PATH"], "HOME": str(Path.home()),
                                 "COLCON_PREFIX_PATH": space(loaded)})
    try:
        assert board.loaded_workspaces() == [loaded]
    finally:
        node.kill()
        node.wait()
    assert loaded not in board.loaded_workspaces()


def test_the_ros_probe_loads_a_message_as_well_as_ros():
    assert "require_ros()" in board.ROS_PROBE and board.ROS_PROBE.count("std_msgs") == 2
    compile(board.ROS_PROBE, "ROS_PROBE", "exec")  # It is what the release interpreter runs.


def test_only_result_spaces_with_messages_are_candidates(rig, monkeypatch):
    opt = rig.home / "opt"
    monkeypatch.setattr(board, "ROS_ROOTS", (opt,))
    merged = workspace(opt, "vendor_ws")
    services = workspace(rig.home, "robot/cpp_ws", files=("cpp/share/cpp/srv/Stop.srv",))
    ros1 = workspace(rig.home, "old_ws", "devel", files=("lib/python3/dist-packages/pkg/msg/_State.py",))
    ros2 = workspace(rig.home, "humble_ws", "install_isolated",
                     files=("pkg/local/lib/python3.10/dist-packages/pkg/msg/_state.py",))
    workspace(rig.home, "tools", files=())  # No messages: OMO needs nothing from it.
    workspace(rig.home, "robot/vendor/deeper_ws")  # Three levels down is not looked at.
    workspace(rig.home, "backup.tar", space="", files=())  # Nor is an arbitrary directory.
    (opt / "ros/humble").mkdir(parents=True)
    (opt / "ros/humble/setup.bash").write_text("# the ROS installation itself\n")
    (opt / "ros/noetic/lib/python3/dist-packages/rospy").mkdir(parents=True)
    assert board.ros_workspaces() == sorted((merged, services, ros1, ros2))


def test_a_session_variable_is_never_overridden(rig, capsys):
    workspace(rig.home, "vendor_ws")
    rig.session.ros = "/srv/vendor/env/setup.bash"
    assert board.main(PREFLIGHT) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["ros_setup"] is None and report["ros_setup_source"] == "environment"
    assert report["ros_candidates"] == []
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] is None
    assert f"OMO: ROS environment {rig.session.ros} is set for user sessions" in output.err
    assert "install again with --ros-setup." in output.err
    assert not rig.ros.exists() and "OMO_ROS_SETUP" not in unit(rig)


def test_a_vanished_record_is_replaced_by_a_new_detection(rig, capsys):
    first = workspace(rig.home, "vendor_ws")
    board.main(INSTALL)
    capsys.readouterr()
    Path(first).unlink()
    second = workspace(rig.home, "dev_ws")
    rig.commands.clear()
    assert board.main(PREFLIGHT) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["ros_setup"] == second and report["ros_setup_source"] == "detected"
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] == second
    assert f"OMO: the ROS environment recorded earlier, {first}, no longer exists." in output.err
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={second}\n"
    assert rig.commands == [("daemon-reload",)]
    # The recorded one is gone and there are several again: the first is taken anew.
    Path(second).unlink()
    third, fourth = (workspace(rig.home, name) for name in ("factory_ws", "lab_ws"))
    rig.commands.clear()
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["ros_setup"] == third and report["ros_candidates"] == [third, fourth]
    assert f"recorded earlier, {second}, no longer exists" in output.err
    assert f"set to {third}, the first in alphabetical order, among several found" in output.err
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={third}\n"
    assert rig.commands == [("daemon-reload",)]
    Path(third).unlink()  # One left: that one.
    rig.commands.clear()
    assert board.main(INSTALL) == 0
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={fourth}\n"
    assert rig.commands == [("daemon-reload",)]
    Path(fourth).unlink()  # With nothing left to load, a record goes with it.
    rig.commands.clear()
    assert board.main(INSTALL) == 0
    assert not rig.ros.exists() and "OMO_ROS_SETUP" not in unit(rig)
    assert rig.commands == [("daemon-reload",)]


def test_an_environment_without_a_ros_runtime_is_not_recorded(rig, monkeypatch, capsys):
    found = workspace(rig.home, "vendor_ws")
    monkeypatch.setattr(board, "ros_usable", lambda *_: "No module named 'rclpy'")
    assert board.main(PREFLIGHT) == 0  # Preflight reads only.
    assert json.loads(capsys.readouterr().out)["ros_setup"] == found
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] is None and json.loads(output.out)["ros_candidates"] == [found]
    assert output.err == (f"OMO: ROS workspace {found} was skipped: No module named 'rclpy'\n"
                          "OMO: no ROS message workspace on the board gives this OMO a ROS runtime, "
                          "none was selected.\n")
    assert not rig.ros.exists() and "OMO_ROS_SETUP" not in unit(rig)
    named = workspace(rig.home, "dev_ws")
    rig.commands.clear()
    saved = {file: file.read_bytes() for file in (rig.env, rig.direct, rig.folder / board.CONTROLLER)}
    assert board.main([*PREFLIGHT, "--ros-setup", named]) == 0
    capsys.readouterr()
    with pytest.raises(SystemExit):
        board.main([*INSTALL, "--ros-setup", named])
    assert f"ROS setup {named} gives this OMO no ROS runtime: No module named 'rclpy'" in capsys.readouterr().err
    assert not rig.commands and not rig.ros.exists()
    assert all(file.read_bytes() == value for file, value in saved.items())
    # Of several, the first that gives OMO a ROS runtime is taken.
    rig.commands.clear()
    skipped = workspace(rig.home, "aaa_ws")  # Sorts before the other two.
    monkeypatch.setattr(board, "ros_usable",
                        lambda _, setup: None if setup == named else "No module named 'rclpy'")
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] == named
    assert json.loads(output.out)["ros_candidates"] == [skipped, named, found]
    assert output.err == (f"OMO: ROS workspace {skipped} was skipped: No module named 'rclpy'\n"
                          f"OMO: ROS environment set to {named}, the first in alphabetical order, "
                          f"among several found:\n  {skipped}\n  {named}\n  {found}\n"
                          "To use another one, install again with --ros-setup followed by its path.\n")
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={named}\n"
    monkeypatch.setattr(board, "ros_usable", lambda *_: "exit code 3")  # None of them works.
    rig.commands.clear()
    assert board.main(INSTALL) == 0  # A record is kept. It is never tried anew.
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={named}\n" and not rig.commands
    assert not capsys.readouterr().err
    rig.ros.unlink()
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] is None
    assert output.err.count("was skipped: exit code 3") == 3
    assert output.err.endswith("runtime, none was selected.\n")
    assert not rig.ros.exists() and "OMO_ROS_SETUP" not in unit(rig)


@pytest.mark.parametrize("value", ["ws/install/setup.bash", "~/ws/install/setup.bash",
                                   "/missing/setup.bash", "/ws/setup\n.bash", ""])
def test_ros_setup_must_be_an_existing_absolute_path(rig, value, capsys):
    for argv in (PREFLIGHT, INSTALL):
        with pytest.raises(SystemExit):
            board.main([*argv, "--ros-setup", value])
    assert "ROS setup must be an existing absolute file path on the board" in capsys.readouterr().err
    assert not rig.env.exists() and not rig.ros.exists() and not rig.commands


@pytest.mark.parametrize("change", ["mode", "contents", "relative", "symlink", "hardlink"])
def test_record_drift_is_refused_without_being_replaced(rig, change, capsys):
    workspace(rig.home, "vendor_ws")
    board.main(INSTALL)
    capsys.readouterr()
    rig.commands.clear()
    if change == "mode":
        rig.ros.chmod(0o644)
    elif change == "contents":
        rig.ros.write_text("OMO_ROS_SETUP=/other/setup.bash\nOTHER=1\n")
    elif change == "relative":
        rig.ros.write_text("OMO_ROS_SETUP=relative/setup.bash\n")
    else:
        rig.ros.unlink()
        if change == "symlink":
            rig.ros.symlink_to(rig.release / "release.json")
        else:
            os.link(rig.entry, rig.ros)
    saved = {file: file.read_bytes() for file in (rig.env, rig.entry, rig.folder / board.CONTROLLER)}
    for argv in (PREFLIGHT, INSTALL):
        with pytest.raises(SystemExit):
            board.main(argv)
    output = capsys.readouterr()
    assert ("Invalid OMO ROS environment record" in output.err) == (change in ("contents", "relative"))
    assert not rig.commands
    assert all(file.read_bytes() == value for file, value in saved.items())


def test_unit_quotes_the_recorded_path_the_way_systemd_reads_it(rig, capsys):
    special = workspace(rig.home, "vendor ws 100%", files=("share/vendor_msgs/msg/State.msg",))
    assert board.main(INSTALL) == 0
    capsys.readouterr()
    line = next(part for part in unit(rig).splitlines() if part.startswith("Environment=OMO_ROS_SETUP="))
    assert line == 'Environment=OMO_ROS_SETUP=' + json.dumps(special.replace("%", "%%"), ensure_ascii=False)
    assert json.loads(line.partition("OMO_ROS_SETUP=")[2].replace("%%", "%")) == special
    assert board.recorded_ros(rig.root) == special
    rig.commands.clear()
    assert board.main(["status"]) == 0
    assert f"ROS environment: {special}\n" in capsys.readouterr().out


def test_ros_usable_sources_the_script_for_the_release_interpreter(rig, monkeypatch):
    calls = []

    def failing(args, **options):
        calls.append((args, options))
        return subprocess.CompletedProcess(args, 1, "", "bash: line 1: x\n\n  ROS 2 is not available  \n")

    monkeypatch.setattr(board.subprocess, "run", failing)
    setup = "/home/user/ws/install/setup.bash"
    assert rig.usable(rig.release, setup) == "ROS 2 is not available"
    args, options = calls[0]
    assert args[:6] == ["/bin/bash", "--noprofile", "--norc", "-c", board.ROS_SCRIPT, "omo-ros"]
    assert args[6:] == [setup, str(rig.release / "bin/python"), "-c", board.ROS_PROBE]
    assert set(options["env"]) == {"PATH", "HOME", "PYTHONNOUSERSITE"}
    assert options["env"]["HOME"] == str(Path.home()) and options["env"]["PYTHONNOUSERSITE"] == "1"
    assert options["stdin"] == subprocess.DEVNULL and options["timeout"] >= 60
    monkeypatch.setattr(board.subprocess, "run", lambda args, **_: subprocess.CompletedProcess(args, 0, "", ""))
    assert rig.usable(rig.release, setup) is None
    monkeypatch.setattr(board.subprocess, "run", lambda args, **_: subprocess.CompletedProcess(args, 2, "", ""))
    assert rig.usable(rig.release, setup) == "exit code 2"

    def slow(args, **_):
        raise subprocess.TimeoutExpired(args, 30)

    monkeypatch.setattr(board.subprocess, "run", slow)
    assert "timed out" in rig.usable(rig.release, setup)
