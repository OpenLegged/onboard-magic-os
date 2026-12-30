"""Exercise board installation with a fake systemd manager and local files only."""
from __future__ import annotations

import gzip
import hashlib
import io
import json
import os
import shutil
import stat
import subprocess
import sys
import tarfile
from pathlib import Path
from types import SimpleNamespace

import pytest

from scripts import board_services as board
from scripts import install_board

INSTALL = ["install", "--device", "omo-lab"]
PREFLIGHT = ["preflight", "--device", "omo-lab", "--sha256", "a" * 64,
             "--wheelhouse-sha256", "b" * 64]
AUTO_PREFLIGHT = ["preflight", *PREFLIGHT[3:]]
CONNECT = ["connect", "--origin", "http://127.0.0.1:5177"]


@pytest.fixture()
def rig(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setattr(board, "PROC", tmp_path / "proc")
    original_usable, original_ready = board.ros_usable, board.ready
    monkeypatch.setattr(board, "ros_usable", lambda *_: None)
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
    session = SimpleNamespace(ros=None, linger="no", logins=[])

    def systemctl(op, *args, timeout=25):
        if op == "show-environment":
            return "" if session.ros is None else f"PATH=/usr/bin\nOMO_ROS_SETUP={session.ros}\n"
        if op == "show":
            units = [services.get(name, {"LoadState": "not-found", "ActiveState": "inactive"})
                     for name in args if not name.startswith("--")]
            return "\n".join("".join(f"{key}={value}\n" for key, value in unit.items())
                             for unit in units)
        commands.append((op, *args))
        if op == "daemon-reload":
            for name in list(services):
                if services[name].get("FragmentPath") == str(folder / name) and not (folder / name).exists():
                    del services[name]
            for file in folder.iterdir():
                services.setdefault(file.name, {"LoadState": "loaded", "ActiveState": "inactive",
                                                "UnitFileState": "disabled",
                                                "FragmentPath": str(file), "MainPID": 0})
            services[board.TARGET]["Wants"] = board.CONTROLLER
        elif op == "disable":
            services[args[-1]]["UnitFileState"] = "disabled"
        elif op == "enable":
            assert args == (board.TARGET,)
            services[board.TARGET]["UnitFileState"] = "enabled"
        elif op == "start":
            for name in args:
                services[name].update(ActiveState="active", MainPID=list(services).index(name) + 100)
        elif op == "stop":
            for name in args:
                services[name].update(ActiveState="inactive", MainPID=0)
        else:
            pytest.fail(f"unexpected systemctl {op}")
        return ""

    def loginctl(argv, *, stdin, capture_output, timeout, **kwargs):
        assert stdin == subprocess.DEVNULL and capture_output and timeout <= 5
        session.logins.append(argv)
        uid = str(os.getuid())
        if argv == ["loginctl", "show-user", uid, "--property=Linger"]:
            return subprocess.CompletedProcess(argv, 0, f"Linger={session.linger}\n")
        assert argv == ["loginctl", "--no-ask-password", "enable-linger", uid]
        session.linger = "yes"
        return subprocess.CompletedProcess(argv, 0)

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
    monkeypatch.setattr(board.subprocess, "run", loginctl)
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
    # A new board gets the public default. The installer never prints the SSH credential.
    direct = board.direct_token(rig.direct, token)
    assert direct == board.DEFAULT_DIRECT_TOKEN and token not in direct
    assert token not in output.out + output.err + str(rig.commands)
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


def test_upgrade_stops_the_running_service_itself_and_keeps_token(rig, capsys):
    board.main(INSTALL)
    board.ensure_services(rig.root, "omo-lab")
    rig.services[board.TARGET]["UnitFileState"] = "enabled"
    rig.commands.clear()
    rig.ports.clear()
    token = board.credentials(rig.env)[1]
    candidate = [*PREFLIGHT[:-1], "c" * 64]
    capsys.readouterr()
    # Preflight only reads: the service keeps running, and the report says so.
    assert board.main(candidate) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["changed"] and report["stops_service"]
    assert report["active"] == [board.CONTROLLER, board.TARGET]
    assert not rig.commands and rig.ports == []
    assert all(unit["ActiveState"] == "active" for unit in rig.services.values())
    assert (rig.root / "current").resolve() == rig.release
    release = rig.release.parent / report["release"]
    rig.release.rename(release)
    with pytest.raises(SystemExit):
        board.main(INSTALL)  # broken current link: stopped for nothing
    assert not rig.commands
    (rig.root / "current").unlink()
    (rig.root / "current").symlink_to(release)
    capsys.readouterr()
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["stops_service"] and report["active"] == [board.CONTROLLER, board.TARGET]
    assert str(release) in (rig.folder / board.CONTROLLER).read_text()
    assert token == board.credentials(rig.env)[1]
    assert token not in output.out + output.err
    # Stopped through systemd, then rewritten once; the boot setting is kept.
    assert rig.commands == [("stop", board.TARGET, board.CONTROLLER), ("daemon-reload",)]
    assert rig.services[board.TARGET]["UnitFileState"] == "enabled"
    assert all(unit["ActiveState"] == "inactive" for unit in rig.services.values())
    assert "OMO: the running OMO service was stopped for this installation" in output.err


@pytest.mark.parametrize("failure", ["refused", "timeout", "stuck", "failed", "pid"])
def test_upgrade_changes_nothing_when_the_service_cannot_stop(rig, capsys, monkeypatch, failure):
    board.main(INSTALL)
    board.ensure_services(rig.root, "omo-lab")
    new = rig.root / "releases/new"
    (new / "bin").mkdir(parents=True)
    (new / "bin/omo").touch(mode=0o700)
    (new / "release.json").write_text("{}")
    (rig.root / "current").unlink()
    (rig.root / "current").symlink_to(new)
    saved = {file: file.read_bytes()
             for file in (rig.env, rig.direct, rig.entry, rig.folder / board.TARGET, rig.folder / board.CONTROLLER)}
    token = board.credentials(rig.env)[1]
    systemctl = board.systemctl

    def stopping(op, *args, timeout=25):
        if op != "stop":
            return systemctl(op, *args, timeout=timeout)
        rig.commands.append((op, *args))
        if failure in ("failed", "pid"):
            rig.services[board.TARGET]["ActiveState"] = "inactive"
            rig.services[board.CONTROLLER]["ActiveState"] = "failed" if failure == "failed" else "inactive"
            return ""
        if failure == "stuck":  # The stop job returned, but a member is still going.
            rig.services[board.CONTROLLER]["ActiveState"] = "deactivating"
            return ""
        raise (subprocess.TimeoutExpired(args, timeout) if failure == "timeout"
               else ValueError("systemctl --user stop failed. Check the systemd user manager."))

    monkeypatch.setattr(board, "systemctl", stopping)
    monkeypatch.setattr(board.time, "sleep", lambda _: None)
    times = iter([0, 21])
    monkeypatch.setattr(board.time, "monotonic", lambda: next(times))
    rig.commands.clear()
    capsys.readouterr()
    with pytest.raises(SystemExit) as error:
        board.main(INSTALL)
    assert error.value.code == 2
    output = capsys.readouterr()
    assert "No unit was changed" in output.err and token not in output.err
    # One stop attempt, nothing rewritten: the previous release keeps its units and may start.
    assert rig.commands == [("stop", board.TARGET, board.CONTROLLER)]
    assert all(file.read_bytes() == value for file, value in saved.items())
    assert (rig.root / "current").resolve() == new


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


@pytest.mark.parametrize("change", ["mode", "contents", "unit", "missing"])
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
    if change == "unit":
        unit = rig.folder / board.CONTROLLER
        unit.write_text(unit.read_text() + "# edited")
    with pytest.raises(SystemExit):
        board.main(argv)
    output = capsys.readouterr()
    assert token not in output.out + output.err
    assert not rig.commands


RENAMED = ["--device", "go2-lab"]


def test_a_named_device_id_replaces_the_stored_one_and_keeps_the_credentials(rig, capsys):
    board.main(OWN_TOKEN)
    _, token = board.credentials(rig.env)
    direct = rig.direct.read_bytes()
    rig.commands.clear()
    capsys.readouterr()
    assert board.main([*PREFLIGHT[:1], *RENAMED, *PREFLIGHT[3:]]) == 0
    report = json.loads(capsys.readouterr().out)
    # Preflight reports the coming change and writes nothing.
    assert report["device"] == "go2-lab" and report["previous_device"] == "omo-lab" and report["changed"]
    assert not report["stops_service"] and not report["active"]
    assert board.credentials(rig.env)[0] == "omo-lab" and rig.direct.read_bytes() == direct
    assert not rig.commands and not (Path.home() / "botlab").exists()
    assert board.main(["install", *RENAMED]) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["device"] == "go2-lab" and report["previous_device"] == "omo-lab"
    assert not report["stops_service"]
    assert '"--device" "go2-lab"' in (rig.folder / board.CONTROLLER).read_text()
    assert board.credentials(rig.env) == ("go2-lab", token) and rig.direct.read_bytes() == direct
    assert "OMO: device ID changed from omo-lab to go2-lab" in output.err
    assert token not in output.out + output.err and direct.decode().strip() not in output.out
    assert rig.commands == [("daemon-reload",)]
    assert not (Path.home() / "botlab").exists()
    # Omitted, or the same ID again: kept as before, with nothing to change.
    rig.commands.clear()
    for argv in (AUTO_PREFLIGHT, ["install"], [*PREFLIGHT[:1], *RENAMED, *PREFLIGHT[3:]], ["install", *RENAMED]):
        assert board.main(argv) == 0
        report = json.loads(capsys.readouterr().out)
        assert report["device"] == "go2-lab" and report["previous_device"] is None
        assert not report["changed"]
    assert not rig.commands and board.credentials(rig.env) == ("go2-lab", token)


def test_changing_the_device_id_while_running_still_needs_a_manual_stop(rig, capsys):
    board.main(INSTALL)
    board.ensure_services(rig.root, "omo-lab")
    saved = {file: file.read_bytes() for file in (rig.env, rig.folder / board.CONTROLLER)}
    rig.commands.clear()
    for argv in ([*PREFLIGHT[:1], *RENAMED, *PREFLIGHT[3:]], ["install", *RENAMED]):
        with pytest.raises(SystemExit):
            board.main(argv)
        output = capsys.readouterr()
        assert ("OMO is active and this installation changes the device ID from omo-lab to go2-lab"
                in output.err)
        assert "systemctl --user stop omo-hil.target" in output.err
    assert not rig.commands
    assert all(unit["ActiveState"] == "active" for unit in rig.services.values())
    assert all(file.read_bytes() == value for file, value in saved.items())
    # Stopped by hand, the same installation goes through.
    for unit in rig.services.values():
        unit["ActiveState"] = "inactive"
    assert board.main(["install", *RENAMED]) == 0
    assert board.credentials(rig.env)[0] == "go2-lab" and rig.commands == [("daemon-reload",)]


def test_a_new_device_id_that_another_agent_uses_is_refused(rig, capsys):
    board.main(INSTALL)
    rig.commands.clear()
    pid = board.PROC / "321"
    pid.mkdir(parents=True)
    argv = ["python3", "-m", "botlab.hil.agent", "connect", "--device=go2-lab",
            "--root", "/other", "--gateway", board.ENDPOINT]
    (pid / "cmdline").write_bytes("\0".join(argv).encode())
    for command in ([*PREFLIGHT[:1], *RENAMED, *PREFLIGHT[3:]], ["install", *RENAMED]):
        with pytest.raises(SystemExit):
            board.main(command)
        assert "Another BotLab Agent" in capsys.readouterr().err
    assert board.credentials(rig.env)[0] == "omo-lab" and not rig.commands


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
        rig.direct.write_text(f"omo1.{internal}" if issue == "reused" else "two words")
    inode = rig.direct.lstat().st_ino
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
    assert not rig.commands and not rig.session.logins


@pytest.mark.parametrize("setting", ["disabled", "enabled-runtime", "enabled"])
@pytest.mark.parametrize("linger", ["no", "yes"])
def test_autostart_persists_both_settings_once_and_reuses_the_service(
        rig, monkeypatch, capsys, setting, linger):
    from omo import network

    monkeypatch.setattr(network, "private_addresses", lambda: ("192.168.7.2",))
    board.main(INSTALL)
    assert not rig.session.logins
    rig.session.linger = linger
    rig.services[board.TARGET]["UnitFileState"] = setting
    rig.commands.clear()
    capsys.readouterr()
    assert board.main(["start", "--autostart"]) == 0
    assert rig.commands == [("start", board.TARGET, board.CONTROLLER)] + (
        [] if setting == "enabled" else [("enable", board.TARGET)])
    assert rig.services[board.TARGET]["UnitFileState"] == "enabled"
    assert rig.session.linger == "yes"
    assert sum("enable-linger" in cmd for cmd in rig.session.logins) == (linger == "no")
    rig.commands.clear()
    rig.session.logins.clear()
    assert board.main(["start", "--autostart"]) == 0
    assert board.main(["status"]) == 0
    assert not rig.commands and all("show-user" in cmd for cmd in rig.session.logins)
    output = capsys.readouterr()
    for line in ("OMO: running", "Linger: yes", "omo-hil.target: enabled", "Boot autostart: yes",
                 "Device ID: omo-lab", "ws://192.168.7.2:50060"):
        assert output.out.count(line) == 3
    assert board.credentials(rig.env)[1] not in output.out + output.err
    assert rig.direct.read_text().strip() not in output.out + output.err


def test_linger_fallback_only_tries_noninteractive_sudo_for_installing_uid(monkeypatch):
    calls = []

    def denied(argv, *, stdin, capture_output, timeout):
        assert stdin == subprocess.DEVNULL and capture_output and timeout <= 5
        calls.append(argv)
        return subprocess.CompletedProcess(argv, 1)

    monkeypatch.setattr(board.os, "getuid", lambda: 1234)
    monkeypatch.setattr(board.subprocess, "run", denied)
    board.enable_linger()
    command = ["loginctl", "--no-ask-password", "enable-linger", "1234"]
    assert calls == [command, ["sudo", "-n", *command]]


@pytest.mark.parametrize("failure", ["denied", "ineffective", "missing", "timeout", "malformed"])
def test_autostart_never_claims_success_on_unverified_linger(rig, capsys, monkeypatch, failure):
    from omo import network

    monkeypatch.setattr(network, "private_addresses", lambda: ())
    board.main(INSTALL)
    capsys.readouterr()

    def loginctl(argv, **kwargs):
        if failure == "missing":
            raise FileNotFoundError()
        if failure == "timeout":
            raise subprocess.TimeoutExpired(argv, 3)
        if "show-user" in argv:
            return subprocess.CompletedProcess(argv, 0, "garbage" if failure == "malformed" else "Linger=no\n")
        return subprocess.CompletedProcess(argv, int(failure == "denied"), stderr="private error")

    monkeypatch.setattr(board.subprocess, "run", loginctl)
    with pytest.raises(SystemExit) as error:
        board.main(["start", "--autostart"])
    assert error.value.code == 1
    assert rig.services[board.CONTROLLER]["ActiveState"] == "active"
    output = capsys.readouterr()
    assert "private error" not in output.err and "Boot autostart: yes" not in output.out
    if failure in ("denied", "ineffective"):
        assert f"sudo loginctl enable-linger {os.getuid()}" in output.err
        expected = "no"
    else:
        assert "loginctl show-user" in output.err
        expected = "unknown"
    # Still show a usable, read-only snapshot when logind cannot be queried.
    rig.commands.clear()
    assert board.main(["status"]) == 0
    output = capsys.readouterr()
    assert "OMO: running" in output.out and f"Boot autostart: {expected}" in output.out
    assert not rig.commands


def test_autostart_rejects_runtime_only_enablement(rig, capsys, monkeypatch):
    board.main(INSTALL)
    systemctl = board.systemctl

    def temporary(op, *args, **kwargs):
        result = systemctl(op, *args, **kwargs)
        if op == "enable":
            rig.services[board.TARGET]["UnitFileState"] = "enabled-runtime"
        return result

    monkeypatch.setattr(board, "systemctl", temporary)
    with pytest.raises(SystemExit):
        board.main(["start", "--autostart"])
    output = capsys.readouterr()
    assert "is-enabled omo-hil.target" in output.err and "Boot autostart: no" in output.out
    assert not any("enable-linger" in cmd for cmd in rig.session.logins)


@pytest.mark.parametrize("override", [{"Wants": ""}, {"DropInPaths": "/override.conf"},
                                      {"FragmentPath": "/other/omo-hil.target"}])
def test_status_cannot_confirm_boot_for_overridden_target(rig, monkeypatch, capsys, override):
    from omo import network

    monkeypatch.setattr(network, "private_addresses", lambda: ())
    board.main(INSTALL)
    rig.commands.clear()
    rig.services[board.TARGET].update(UnitFileState="enabled", **override)
    rig.session.linger = "yes"
    assert board.main(["status"]) == 0
    assert "Boot autostart: unknown" in capsys.readouterr().out
    assert not rig.commands


def test_autostart_never_persists_a_service_that_failed_readiness(rig, monkeypatch):
    board.main(INSTALL)
    rig.commands.clear()
    monkeypatch.setattr(board, "ready", lambda: False)
    times = iter([0, 21])
    monkeypatch.setattr(board.time, "monotonic", lambda: next(times))
    with pytest.raises(SystemExit):
        board.main(["start", "--autostart"])
    assert rig.commands == [("start", board.TARGET, board.CONTROLLER)]
    assert not rig.session.logins


TUNNEL = ["connect", "--autostart", "--origin", "https://botlab.example.com"]


def test_connect_autostart_enables_both_settings_before_authorizing_the_origin(rig, capsys, monkeypatch):
    from botlab.hil import wsstream

    board.main(INSTALL)
    device, token = board.credentials(rig.env)
    rig.commands.clear()
    capsys.readouterr()
    events = []
    origin = TUNNEL[-1]

    def connect(endpoint, channel, identifier, secret):
        # The grant comes only after both settings were verified.
        events.append("grant")
        assert (endpoint, channel, identifier, secret) == (board.ENDPOINT, "session", device, token)
        assert all(unit["ActiveState"] == "active" for unit in rig.services.values())
        assert rig.services[board.TARGET]["UnitFileState"] == "enabled" and rig.session.linger == "yes"

        def recv(timeout=None):
            if timeout is not None:
                return "ready"
            raise KeyboardInterrupt

        return SimpleNamespace(websocket=SimpleNamespace(send=events.append, recv=recv),
                               close=lambda: events.append("close"))

    monkeypatch.setattr(wsstream, "connect_gateway", connect)
    # Nothing is enabled and nobody may be asked for a password: the installing UID gets linger.
    assert board.main(TUNNEL) == 0
    output = capsys.readouterr()
    assert events == ["grant", origin, "close"]
    assert rig.commands == [("start", board.TARGET, board.CONTROLLER), ("enable", board.TARGET)]
    assert sum("enable-linger" in cmd for cmd in rig.session.logins) == 1
    assert all("--no-ask-password" in cmd for cmd in rig.session.logins if "enable-linger" in cmd)
    for line in ("Linger: yes", "omo-hil.target: enabled", "Boot autostart: yes", f"Device ID: {device}",
                 f"Gateway: {board.ENDPOINT}", f"BotLab: {origin}"):
        assert line in output.out
    assert token not in output.out + output.err
    # Repeated on an enabled board: no restart, no change, the tunnel as usual.
    rig.commands.clear()
    rig.session.logins.clear()
    events.clear()
    capsys.readouterr()
    assert board.main(TUNNEL) == 0
    assert events == ["grant", origin, "close"]
    assert not rig.commands and all("show-user" in cmd for cmd in rig.session.logins)
    output = capsys.readouterr()
    assert "Boot autostart: yes" in output.out and f"BotLab: {origin}" in output.out
    # Without the option nothing is enabled, as before.
    rig.services[board.TARGET]["UnitFileState"] = "disabled"
    rig.session.linger = "no"
    rig.session.logins.clear()
    capsys.readouterr()

    def plain(endpoint, channel, identifier, secret):
        def recv(timeout=None):
            if timeout is not None:
                return "ready"
            raise KeyboardInterrupt

        return SimpleNamespace(websocket=SimpleNamespace(send=lambda _: None, recv=recv), close=lambda: None)

    monkeypatch.setattr(wsstream, "connect_gateway", plain)
    assert board.main(CONNECT) == 0
    assert rig.session.linger == "no" and rig.services[board.TARGET]["UnitFileState"] == "disabled"
    assert not rig.commands and all("show-user" in cmd for cmd in rig.session.logins)
    output = capsys.readouterr()
    assert "Boot autostart" not in output.out and f"BotLab: {CONNECT[-1]}" in output.out


@pytest.mark.parametrize("failure", ["denied", "ineffective", "missing", "timeout", "malformed"])
def test_connect_autostart_never_authorizes_without_verified_boot_settings(rig, capsys, monkeypatch, failure):
    from botlab.hil import wsstream

    monkeypatch.setattr(wsstream, "connect_gateway", lambda *args: pytest.fail("authorized anyway"))
    board.main(INSTALL)
    capsys.readouterr()

    def loginctl(argv, **kwargs):
        if failure == "missing":
            raise FileNotFoundError()
        if failure == "timeout":
            raise subprocess.TimeoutExpired(argv, 3)
        if "show-user" in argv:
            return subprocess.CompletedProcess(argv, 0, "garbage" if failure == "malformed" else "Linger=no\n")
        return subprocess.CompletedProcess(argv, int(failure == "denied"), stderr="private error")

    monkeypatch.setattr(board.subprocess, "run", loginctl)
    # The same failure, reported the way omo start --autostart reports it.
    with pytest.raises(SystemExit) as started:
        board.main(["start", "--autostart"])
    expected = capsys.readouterr().err
    assert started.value.code == 1
    with pytest.raises(SystemExit) as error:
        board.main(TUNNEL)
    assert error.value.code == 1
    output = capsys.readouterr()
    assert output.err == expected
    assert "private error" not in output.err
    assert "BotLab:" not in output.out and "Device ID" not in output.out
    assert "Boot autostart: yes" not in output.out
    if failure in ("denied", "ineffective"):
        assert f"sudo loginctl enable-linger {os.getuid()}" in output.err
    else:
        assert "loginctl show-user" in output.err
    # The service is up, as omo start --autostart leaves it, but nothing was authorized.
    assert rig.services[board.CONTROLLER]["ActiveState"] == "active"
    assert rig.session.linger == "no" and rig.services[board.TARGET]["UnitFileState"] == "enabled"


@pytest.mark.parametrize(("stdin", "stdout"), [(False, False), (False, True), (True, False), (True, True)])
@pytest.mark.parametrize("argv", [["start", "--show-token"], ["token"]])
def test_show_direct_token_needs_no_interactive_terminal(rig, monkeypatch, capsys, stdin, stdout, argv):
    # An AI assistant reads the token over plain SSH, with no terminal on either end.
    from omo import network

    monkeypatch.setattr(network, "private_addresses", lambda: ("192.168.7.2",))
    board.main(INSTALL)
    _, internal = board.credentials(rig.env)
    direct = board.direct_token(rig.direct, internal)
    rig.commands.clear()
    monkeypatch.setattr(sys.stdin, "isatty", lambda: stdin)
    monkeypatch.setattr(sys.stdout, "isatty", lambda: stdout)
    assert board.main(argv) == 0
    assert rig.commands == ([("start", board.TARGET, board.CONTROLLER)] if argv[0] == "start" else [])
    output = capsys.readouterr()
    assert internal not in output.out + output.err
    assert direct not in output.err
    assert output.out.count(direct) == 1


OWN_TOKEN = ["install", "--device", "omo-lab", "--token", "lab-robot.2026+X"]


def test_a_named_direct_token_replaces_the_default_and_is_never_echoed(rig, capsys):
    assert board.main([*PREFLIGHT, "--token", "lab-robot.2026+X"]) == 0
    assert not rig.direct.exists()
    assert board.main(OWN_TOKEN) == 0
    output = capsys.readouterr()
    token = board.direct_token(rig.direct, board.credentials(rig.env)[1])
    assert rig.direct.read_text() == "lab-robot.2026+X\n"
    assert stat.S_IMODE(rig.direct.stat().st_mode) == 0o600
    assert "--token" in output.err and "replaced" not in output.err
    assert token not in output.out + output.err + str(rig.commands)
    assert token not in "".join(path.read_text() for path in rig.folder.iterdir())
    rig.commands.clear()
    for argv in (PREFLIGHT, INSTALL):
        # Omitted, the option keeps the installed token: neither the default nor a new value.
        assert board.main(argv) == 0
        assert not json.loads(capsys.readouterr().out)["changed"]
    assert board.main([*OWN_TOKEN]) == 0 and not rig.commands  # The same value changes nothing.
    assert rig.direct.read_text() == "lab-robot.2026+X\n"


@pytest.mark.parametrize("value", ["", "two words", ".lead", "a" * 129, "lab;rm", "令牌", "lab\nnext"])
def test_an_unusable_direct_token_is_refused_before_anything_changes(rig, capsys, value):
    for argv in (PREFLIGHT, INSTALL):
        with pytest.raises(SystemExit):
            board.main([*argv, "--token", value])
        assert "direct token" in capsys.readouterr().err
    # A leading hyphen is an option to the argument parser, never a token.
    with pytest.raises(SystemExit):
        board.main([*PREFLIGHT, "--token", "-lead"])
    assert capsys.readouterr().err
    assert not rig.direct.exists() and not rig.env.exists() and not rig.commands


def test_a_different_direct_token_replaces_the_installed_one_only_while_stopped(rig, capsys):
    board.main(OWN_TOKEN)
    board.ensure_services(rig.root, "omo-lab")
    before = rig.direct.read_bytes()
    for argv in (PREFLIGHT, INSTALL):
        with pytest.raises(SystemExit):
            board.main([*argv, "--token", "lab-robot.new"])
        assert "systemctl --user stop omo-hil.target" in capsys.readouterr().err
        assert rig.direct.read_bytes() == before
    for unit in rig.services.values():
        unit["ActiveState"] = "inactive"
    rig.commands.clear()
    # The same token is also accepted behind the prefix an earlier installer added.
    rig.direct.write_text("omo1." + "A" * 43 + "\n")
    assert board.direct_token(rig.direct, None) == "omo1." + "A" * 43
    assert board.main(["install", "--token", "lab-robot.new"]) == 0
    output = capsys.readouterr()
    assert rig.direct.read_text() == "lab-robot.new\n"
    assert "--token" in output.err and "lab-robot.new" not in output.out + output.err
    # The unit files do not name the token, so replacing it rewrites none of them.
    assert not rig.commands and board.direct_token(rig.direct, None) == "lab-robot.new"


def test_the_direct_token_is_never_the_ssh_credential(rig, capsys, monkeypatch):
    # A random leading "-" or "_" would fail --token parsing or validation before the reuse check.
    monkeypatch.setattr(board.secrets, "token_urlsafe", lambda _: "A" * 43)
    board.main(INSTALL)
    internal = board.credentials(rig.env)[1]
    for value in (internal, "omo1." + internal):
        with pytest.raises(SystemExit):
            board.main(["install", "--token", value])
        assert "SSH credential" in capsys.readouterr().err
    assert board.direct_token(rig.direct, internal) == board.DEFAULT_DIRECT_TOKEN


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
    assert "Linger: no\nomo-hil.target: disabled\nBoot autostart: no" in output.out
    assert ("omo start" in output.out) == (active_state in ("inactive", "failed"))
    assert "Device ID: omo-lab" in output.out and board.ENDPOINT in output.out
    assert "ws://192.168.7.2:50060" in output.out and "ws://169.254.4.5:50060" in output.out
    assert "omo token" in output.out and "Direct token:" not in output.out
    assert len(calls) == 1 and calls[0][0][:3] == ("show", board.CONTROLLER, board.TARGET) and calls[0][1] <= 3
    assert len(rig.session.logins) == 1 and "show-user" in rig.session.logins[0]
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

# The robot's ROS environment is never looked for: whoever installs names its script.
NO_ROS = ("OMO: no ROS environment is set. Web HIL works without one. When the board has ROS, "
          "install again with --ros-setup followed by the absolute path of the setup.bash the "
          "robot's software loads.\n")


def script(rig, name: str = "vendor_ws/install/setup.bash") -> str:
    """A ROS environment script somewhere on the fake board, outside any usual place."""
    path = rig.home / "opt/robot" / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("# generated\n")
    return str(path)


def unit(rig) -> str:
    return (rig.folder / board.CONTROLLER).read_text()


def test_a_named_ros_setup_is_recorded_once_and_kept_over_upgrades(rig, capsys):
    named = script(rig)
    assert board.main([*PREFLIGHT, "--ros-setup", named]) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["ros_setup"] == named and report["ros_setup_source"] == "option"
    assert not output.err and not rig.ros.exists() and not rig.commands
    assert board.main([*INSTALL, "--ros-setup", named]) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["ros_setup"] == named and report["ros_setup_source"] == "option"
    assert "ros_candidates" not in report
    assert output.err == f"OMO: ROS environment set to {named}.\n"
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={named}\n"
    assert stat.S_IMODE(rig.ros.stat().st_mode) == 0o600
    assert f'EnvironmentFile={rig.env}\nEnvironment=OMO_ROS_SETUP="{named}"\n' in unit(rig)
    assert rig.commands == [("daemon-reload",)]
    record = rig.ros.stat().st_ino
    rig.commands.clear()
    for argv in (PREFLIGHT, INSTALL):  # An upgrade keeps it and does not ask again.
        assert board.main(argv) == 0
        output = capsys.readouterr()
        report = json.loads(output.out)
        assert not report["changed"] and not output.err
        assert report["ros_setup"] == named and report["ros_setup_source"] == "recorded"
    assert not rig.commands and rig.ros.stat().st_ino == record
    other = script(rig, "lab_ws/install/setup.bash")  # Replaced only when another one is named.
    rig.commands.clear()
    assert board.main([*INSTALL, "--ros-setup", other]) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["ros_setup"] == other and report["changed"]
    assert output.err == f"OMO: ROS environment set to {other}.\n"
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={other}\n" and rig.commands == [("daemon-reload",)]
    board.ensure_services(rig.root, "omo-lab")
    assert board.main(["status"]) == 0
    assert f"ROS environment: {other}\n" in capsys.readouterr().out


def test_the_ros_environment_is_never_looked_for(rig, capsys):
    # Where an installer once looked, and a process that loaded it: neither counts.
    found = rig.home / "vendor_ws/install"
    (found / "share/vendor_msgs/msg").mkdir(parents=True)
    (found / "share/vendor_msgs/msg/State.msg").write_text("# generated\n")
    (found / "setup.bash").write_text("# generated\n")
    task = board.PROC / "7"
    task.mkdir(parents=True)
    (task / "comm").write_text("vendor_node\n")
    (task / "environ").write_bytes(f"CMAKE_PREFIX_PATH={found}:/opt/ros/noetic\0".encode())
    assert board.main(PREFLIGHT) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["ros_setup"] is None and report["ros_setup_source"] is None and not output.err
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["ros_setup"] is None and report["ros_setup_source"] is None
    assert output.err == NO_ROS
    assert not rig.ros.exists() and "OMO_ROS_SETUP" not in unit(rig)
    shutil.rmtree(task)


def test_a_session_variable_is_never_overridden(rig, capsys):
    rig.session.ros = "/srv/vendor/env/setup.bash"
    assert board.main(PREFLIGHT) == 0
    output = capsys.readouterr()
    report = json.loads(output.out)
    assert report["ros_setup"] is None and report["ros_setup_source"] == "environment"
    assert not output.err
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] is None
    assert output.err == (f"OMO: ROS environment {rig.session.ros} is set for user sessions, not by "
                          "the installer, and was left unchanged. To keep it over reboots, install "
                          "again with --ros-setup.\n")
    assert not rig.ros.exists() and "OMO_ROS_SETUP" not in unit(rig)
    named = script(rig)  # Naming one is the installer's user asking for it.
    rig.commands.clear()
    assert board.main([*INSTALL, "--ros-setup", named]) == 0
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] == named
    assert output.err == f"OMO: ROS environment set to {named}.\n"
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={named}\n"


def test_a_vanished_record_is_reported_and_never_replaced_on_its_own(rig, capsys):
    first = script(rig)
    assert board.main([*INSTALL, "--ros-setup", first]) == 0
    capsys.readouterr()
    Path(first).unlink()
    rig.commands.clear()
    assert board.main(PREFLIGHT) == 0
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] is None and not output.err
    assert board.main(INSTALL) == 0
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] is None
    assert output.err == f"OMO: the ROS environment recorded earlier, {first}, no longer exists.\n" + NO_ROS
    assert not rig.ros.exists() and "OMO_ROS_SETUP" not in unit(rig)
    assert rig.commands == [("daemon-reload",)]
    second = script(rig, "new_ws/install/setup.bash")
    rig.commands.clear()
    assert board.main([*INSTALL, "--ros-setup", second]) == 0
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] == second
    assert output.err == f"OMO: ROS environment set to {second}.\n"
    assert rig.ros.read_text() == f"OMO_ROS_SETUP={second}\n"


def test_a_ros_setup_that_gives_no_ros_runtime_is_refused(rig, monkeypatch, capsys):
    named = script(rig)
    monkeypatch.setattr(board, "ros_usable", lambda *_: "No module named 'rclpy'")
    assert board.main([*PREFLIGHT, "--ros-setup", named]) == 0  # Preflight only reads.
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] == named and not output.err
    with pytest.raises(SystemExit):
        board.main([*INSTALL, "--ros-setup", named])
    assert (f"ROS setup {named} gives this OMO no ROS runtime: No module named 'rclpy'"
            in capsys.readouterr().err)
    assert not rig.commands and not rig.ros.exists() and not rig.env.exists()
    monkeypatch.setattr(board, "ros_usable", lambda *_: None)
    assert board.main([*INSTALL, "--ros-setup", named]) == 0
    capsys.readouterr()
    # On an installed board a refused one changes nothing: the earlier record stays.
    other = script(rig, "lab_ws/install/setup.bash")
    monkeypatch.setattr(board, "ros_usable", lambda _, setup: None if setup == named else "exit code 3")
    rig.commands.clear()
    saved = {file: file.read_bytes()
             for file in (rig.env, rig.direct, rig.folder / board.CONTROLLER, rig.ros)}
    with pytest.raises(SystemExit):
        board.main([*INSTALL, "--ros-setup", other])
    assert f"ROS setup {other} gives this OMO no ROS runtime: exit code 3" in capsys.readouterr().err
    assert not rig.commands
    assert all(file.read_bytes() == value for file, value in saved.items())
    monkeypatch.setattr(board, "ros_usable", lambda *_: "exit code 3")
    assert board.main(INSTALL) == 0  # The record is never tried anew.
    output = capsys.readouterr()
    assert json.loads(output.out)["ros_setup"] == named and not output.err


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
    named = script(rig)
    assert board.main([*INSTALL, "--ros-setup", named]) == 0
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
    for argv in (PREFLIGHT, INSTALL, [*INSTALL, "--ros-setup", named]):
        with pytest.raises(SystemExit):
            board.main(argv)
    output = capsys.readouterr()
    assert ("Invalid OMO ROS environment record" in output.err) == (change in ("contents", "relative"))
    assert not rig.commands
    assert all(file.read_bytes() == value for file, value in saved.items())


def test_unit_quotes_the_recorded_path_the_way_systemd_reads_it(rig, capsys):
    special = script(rig, "vendor ws 100%/install/setup.bash")
    assert board.main([*INSTALL, "--ros-setup", special]) == 0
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


def test_initialization_waits_for_this_service_even_when_reinstalling(rig, monkeypatch):
    from omo.upgrade import Upgrade

    board.main(INSTALL)
    board.ensure_services(rig.root, "omo-lab")
    service = rig.services[board.CONTROLLER]
    service["InvocationID"] = "second"
    rig.proc_sockets()
    monkeypatch.setattr(board, "ready", rig.ready)
    assert not board.ready(invocation="first")
    monkeypatch.setattr(sys, "prefix", str(rig.release))
    upgrade = Upgrade(rig.root)
    monkeypatch.setenv("INVOCATION_ID", "first")
    upgrade.report_initialization(None)
    with pytest.raises(ValueError, match="Timed out"):
        board.wait_for_initialization(rig.root, timeout=0)

    monkeypatch.setenv("INVOCATION_ID", "second")
    monkeypatch.setattr(board.time, "sleep", lambda _: upgrade.report_initialization(None))
    board.wait_for_initialization(rig.root, timeout=1)
    upgrade.report_initialization("no space left")
    with pytest.raises(ValueError, match="no space left"):
        board.wait_for_initialization(rig.root)
    upgrade.report_initialization(None)
    rig.proc_sockets(port=8766)
    with pytest.raises(ValueError, match="listener"):
        board.wait_for_initialization(rig.root)
    service["ActiveState"] = "failed"
    with pytest.raises(ValueError, match="stopped"):
        board.wait_for_initialization(rig.root)


@pytest.mark.parametrize("fails", [None, "install_release", "start", "compile"])
def test_upgrade_restarts_on_the_new_release_or_restores_the_old_one(rig, monkeypatch, fails):
    package = rig.root / "upgrade/package"
    (package / "wheels").mkdir(parents=True)
    (package / "wheels/pip-25-py3-none-any.whl").touch()
    (package / "omo-upgrade.json").write_text(json.dumps(
        {"revision": "dev-2", "wheel": "omo.whl", "sha256": "a" * 64, "wheelhouse_sha256": "b" * 64}))
    rig.entry.write_text(board.HEADER + "old")
    new = rig.root / "releases/new"
    (new / "bin").mkdir(parents=True)
    (new / "bin/omo").touch(mode=0o700)
    (new / "release.json").write_text("{}")
    (rig.root / "upgrade.json").write_text('{"state": "installing"}')
    steps, states = [], []

    def point(release):
        (rig.root / "current").unlink()
        (rig.root / "current").symlink_to(release)

    def run_step(command, timeout=None):
        script, words = Path(command[2]).name, [str(item) for item in command[3:]]
        op = next(word for word in ("rollback", "install", "start") if word in words)
        steps.append((script, op))
        states.append(json.loads((rig.root / "upgrade.json").read_text())["state"])
        if script == "install_release.py":
            if op == "install" and fails == "install_release":
                raise ValueError("no compiler")
            point(new if op == "install" else rig.release)
        elif op == "start":
            assert Path(command[0]) == board.installed_release(rig.root) / "bin/python"
            if fails == "start" and board.installed_release(rig.root) == new:
                raise ValueError("not ready")

    stops = []

    def initialize(root):
        state = json.loads((root / "upgrade.json").read_text())
        assert state["state"] == "restarting" and state["phase"] == "initializing"
        assert board.installed_release(root) == new
        states.append(state["phase"])
        if fails == "compile":
            raise ValueError("compilation failed")

    monkeypatch.setattr(board, "wait_for_initialization", initialize)
    monkeypatch.setattr(board, "run_step", run_step)
    monkeypatch.setattr(board, "systemctl", lambda *args, **kw: stops.append(args))
    code = None
    try:
        code = board.main(["upgrade", "--root", str(rig.root), "--package", str(package), "--id", "f" * 64])
    except SystemExit as exit_:
        code = exit_.code
    state = json.loads((rig.root / "upgrade.json").read_text())
    assert not package.parent.exists()
    assert state["id"] == "f" * 64 and state["revision"] == "dev-2"
    if fails is None:
        assert code == 0 and state["state"] == "done" and board.installed_release(rig.root) == new
        assert steps == [("install_release.py", "install"), ("board_services.py", "install"),
                         ("board_services.py", "start")]
        assert states == ["installing", "restarting", "restarting", "initializing"] and len(stops) == 1
        assert "phase" not in state
        return
    assert code and state["state"] == "failed" and state["restored"]
    assert board.installed_release(rig.root) == rig.release
    if fails == "install_release":
        # The running service was never touched.
        assert not stops and steps == [("install_release.py", "install")]
        assert state["error"] == "no compiler"
    else:
        assert steps[3:] == [("install_release.py", "rollback"), ("previous_services.py", "install"),
                             ("board_services.py", "start")]
        assert state["error"] == ("compilation failed" if fails == "compile" else "not ready")
        assert "phase" not in state and len(stops) == 2


VERSION = "rknn 2.5.0 python 3.10"


def npu_tools(tmp_path, name="tools"):
    """NPU tools as install_board.py packs them: what the manifest says of them, and the archive."""
    folder = tmp_path / name
    (folder / "compiler").mkdir(parents=True)
    (folder / "compiler/librknn.so").write_bytes(b"\0rknn")
    (folder / "version").write_text(VERSION, encoding="ascii")
    archive = tmp_path / f"{name}.tar.gz"
    return install_board.pack_npu(folder, archive, VERSION), archive.read_bytes()


def installed_tools(home, version=None):
    """What an earlier installation left under ~/.omo/npu, and a conversion it gave up on."""
    if version is not None:
        npu = home / ".omo/npu"
        (npu / "compiler").mkdir(parents=True)
        (npu / "compiler/librknn.so").write_bytes(b"\0old")
        (npu / "version").write_text(version, encoding="ascii")
    failed = home / ".omo/accelerators/rk3588/abc.failed"
    failed.parent.mkdir(parents=True, exist_ok=True)
    failed.touch()
    return failed


def upgrade_with_tools(rig, monkeypatch, *, fails=None, npu=None, blob=None):
    """The package the service leaves for the unit, and a recording stand-in for the release switch."""
    monkeypatch.setattr(board, "wait_for_initialization", lambda root: None)
    package = rig.root / "upgrade/package"
    (package / "wheels").mkdir(parents=True)
    (package / "wheels/pip-25-py3-none-any.whl").touch()
    info = {"revision": "dev-2", "wheel": "omo.whl", "sha256": "a" * 64, "wheelhouse_sha256": "b" * 64}
    if npu is not None:
        info["npu"] = npu
        (package / board.NPU_ARCHIVE).write_bytes(blob)
    (package / "omo-upgrade.json").write_text(json.dumps(info))
    (rig.root / "upgrade.json").write_text('{"state": "installing"}')
    rig.entry.write_text(board.HEADER + "old")
    new = rig.root / "releases/new"
    (new / "bin").mkdir(parents=True, exist_ok=True)
    (new / "bin/omo").touch(mode=0o700)
    (new / "release.json").write_text("{}")
    events = []

    def point(release):
        (rig.root / "current").unlink()
        (rig.root / "current").symlink_to(release)

    def run_step(command, timeout=None):
        script, words = Path(command[2]).name, [str(item) for item in command[3:]]
        op = next(word for word in ("rollback", "install", "start") if word in words)
        events.append(op)
        if script == "install_release.py":
            if op == "install" and fails == "install":
                raise ValueError("no compiler")
            point(new if op == "install" else rig.release)
        elif op == "start":
            assert Path(command[0]) == board.installed_release(rig.root) / "bin/python"
            if fails == "start" and board.installed_release(rig.root) == new:
                raise ValueError("not ready")

    monkeypatch.setattr(board, "run_step", run_step)
    monkeypatch.setattr(board, "systemctl", lambda *args, **kw: events.append("stop"))
    switch = board.NpuTools.switch

    def switching(self):
        # The upgrade calls switch() either way; it switches only once the tools were checked.
        if self._checked:
            events.append("switch")
        switch(self)

    monkeypatch.setattr(board.NpuTools, "switch", switching)
    code = None
    try:
        code = board.main(["upgrade", "--root", str(rig.root), "--package", str(package), "--id", "f" * 64])
    except SystemExit as exit_:
        code = exit_.code
    state = json.loads((rig.root / "upgrade.json").read_text())
    home = Path.home() / ".omo"
    return SimpleNamespace(code=code, state=state, events=events, home=home, npu=home / "npu")


@pytest.mark.parametrize("previous", [None, "rknn 2.4.0 python 3.10"])
def test_upgrade_installs_the_npu_tools_before_the_new_release_starts(rig, monkeypatch, tmp_path, previous):
    failed = installed_tools(rig.home, previous)
    info, blob = npu_tools(tmp_path)
    done = upgrade_with_tools(rig, monkeypatch, npu=info, blob=blob)
    assert done.code == 0 and done.state["state"] == "done"
    assert board.installed_release(rig.root).name == "new"
    # In place before the service stops, so that no release starts with half of either set.
    assert done.events == ["install", "switch", "stop", "install", "start"]
    assert (done.npu / "version").read_text(encoding="ascii") == VERSION
    assert (done.npu / "compiler/librknn.so").read_bytes() == b"\0rknn"
    assert not (done.home / "npu.new").exists() and not (done.home / "npu.old").exists()
    assert not (rig.root / "upgrade").exists()
    if previous:  # What they replaced is gone, and with it the conversion failures it caused.
        assert not failed.exists()
        assert sorted(path.name for path in done.npu.iterdir()) == ["compiler", "version"]


@pytest.mark.parametrize("previous", ["rknn 2.4.0 python 3.10", None])
@pytest.mark.parametrize("fails", ["install", "start"])
def test_upgrade_puts_the_previous_npu_tools_back_with_the_previous_release(
        rig, monkeypatch, tmp_path, fails, previous):
    failed = installed_tools(rig.home, previous)
    info, blob = npu_tools(tmp_path)
    done = upgrade_with_tools(rig, monkeypatch, fails=fails, npu=info, blob=blob)
    assert done.code and done.state["state"] == "failed" and done.state["restored"]
    assert board.installed_release(rig.root) == rig.release
    assert not (done.home / "npu.new").exists() and not (done.home / "npu.old").exists()
    assert not (rig.root / "upgrade").exists()
    if fails == "install":  # The new release never became current: the running one was never touched.
        assert done.events == ["install"]
    else:
        assert done.events == ["install", "switch", "stop", "install", "start", "rollback", "stop", "install", "start"]
    if previous:
        assert (done.npu / "version").read_text(encoding="ascii") == previous
        assert (done.npu / "compiler/librknn.so").read_bytes() == b"\0old" and failed.exists()
    else:
        assert not done.npu.exists()


def test_upgrade_leaves_npu_tools_of_the_same_version_alone(rig, monkeypatch, tmp_path):
    failed = installed_tools(rig.home, VERSION)
    (rig.home / ".omo/npu/stray").touch()
    info, blob = npu_tools(tmp_path)
    done = upgrade_with_tools(rig, monkeypatch, npu=info, blob=blob)
    assert done.code == 0 and done.state["state"] == "done"
    assert done.events == ["install", "stop", "install", "start"]
    assert (done.npu / "compiler/librknn.so").read_bytes() == b"\0old" and (done.npu / "stray").exists()
    assert failed.exists()


def test_upgrade_refuses_npu_tools_that_are_not_what_the_package_says(rig, monkeypatch, tmp_path):
    failed = installed_tools(rig.home, "rknn 2.4.0 python 3.10")
    info, blob = npu_tools(tmp_path)

    def signed(entry, content=b""):
        """The tools' archive around one entry, and the digest the package would give it."""
        out = io.BytesIO()
        with gzip.GzipFile(fileobj=out, mode="wb", mtime=0) as packed, \
                tarfile.open(fileobj=packed, mode="w|") as files:
            entry.size = len(content)
            files.addfile(entry, io.BytesIO(content) if content else None)
        return {**info, "sha256": hashlib.sha256(out.getvalue()).hexdigest()}, out.getvalue()

    outside = tarfile.TarInfo("../outside")
    link = tarfile.TarInfo("compiler/link")
    link.type, link.linkname = tarfile.SYMTYPE, "/etc"
    cases = [
        ({**info, "sha256": "0" * 64}, blob, "damaged"),
        ({**info, "sha256": hashlib.sha256(b"not an archive").hexdigest()}, b"not an archive", "damaged"),
        ({**info, "tree_sha256": "0" * 64}, blob, "differ from their manifest"),
        ({**info, "version": "rknn 2.5.0 python 3.11"}, blob, "differ from their manifest"),
        (*signed(outside, b"evil"), "Unexpected entry"),
        (*signed(link), "Unexpected entry"),
        ({"version": VERSION}, blob, "does not say"),
    ]
    for npu, blob, reason in cases:
        done = upgrade_with_tools(rig, monkeypatch, npu=npu, blob=blob)
        assert done.code and done.state["state"] == "failed", done.state
        assert reason in done.state["error"], done.state
        # Nothing was put in place or stopped: the running release keeps the tools it started with.
        assert "switch" not in done.events and "stop" not in done.events
        assert (done.npu / "version").read_text(encoding="ascii") == "rknn 2.4.0 python 3.10"
        assert (done.npu / "compiler/librknn.so").read_bytes() == b"\0old" and failed.exists()
        assert not (done.home / "npu.new").exists() and not (done.home / "npu.old").exists()
        assert not (rig.root / "upgrade").exists()
        assert board.installed_release(rig.root) == rig.release
    assert not (rig.home / "outside").exists()


def test_step_failure_keeps_the_last_line_as_the_reason():
    board.run_step([sys.executable, "-I", "-c", "pass"])
    with pytest.raises(ValueError, match="^why$"):
        board.run_step([sys.executable, "-I", "-c", "import sys; sys.exit('noise\\nwhy')"])


def test_install_plugin_switches_atomically_and_rolls_back_on_restart_failure(rig, monkeypatch):
    failed = installed_tools(rig.home, "rknn 2.4.0 python 3.10")
    restarts = []

    def fake_download(root, accelerator, staged):
        assert accelerator == "rknn"
        (staged / "version").write_text("rknn 2.5.0 python 3.10", encoding="ascii")
        return "rknn 2.5.0 python 3.10"

    def initialize(root):
        state = json.loads((root / "upgrade.json").read_text())
        assert state["state"] == "restarting" and state["phase"] == "initializing"
        restarts.append("initialized")

    monkeypatch.setattr(board, "wait_for_initialization", initialize)
    monkeypatch.setattr(board, "_download_online_plugin", fake_download)
    monkeypatch.setattr(board, "restart_release", lambda root, helper: restarts.append(helper))
    assert board.main(["install-plugin", "--root", str(rig.root), "--accelerator", "rknn", "--id", "e" * 64]) == 0
    state = json.loads((rig.root / "upgrade.json").read_text())
    assert state == {"id": "e" * 64, "revision": "plugin:rknn", "state": "done"}
    assert (rig.home / ".omo/npu/version").read_text(encoding="ascii") == "rknn 2.5.0 python 3.10"
    assert not failed.exists() and restarts == [rig.root / "board_services.py", "initialized"]

    # Rollback when restart fails: previous version stays intact.
    def fake_download_next(root, accelerator, staged):
        (staged / "version").write_text("rknn 2.6.0 python 3.10", encoding="ascii")
        return "rknn 2.6.0 python 3.10"

    calls = {"n": 0}

    def flaky_restart(root, helper):
        calls["n"] += 1
        if calls["n"] == 1:
            raise ValueError("service did not start")

    monkeypatch.setattr(board, "_download_online_plugin", fake_download_next)
    monkeypatch.setattr(board, "restart_release", flaky_restart)
    with pytest.raises(SystemExit):
        board.main(["install-plugin", "--root", str(rig.root), "--accelerator", "rknn", "--id", "d" * 64])
    state = json.loads((rig.root / "upgrade.json").read_text())
    assert state["state"] == "failed" and state["restored"] is True
    assert "service did not start" in state["error"]
    assert (rig.home / ".omo/npu/version").read_text(encoding="ascii") == "rknn 2.5.0 python 3.10"

