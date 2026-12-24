"""Upgrade the installed OMO over its paired connection, with a fake systemd."""
from __future__ import annotations

import base64
import hashlib
import platform
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from omo import upgrade as module
from omo.manage import CHUNK, Keeper, Refused
from omo.upgrade import Upgrade
from scripts import install_board

HERE = {"machine": platform.machine(), "python": list(sys.version_info[:2])}


def package(tmp_path, name="p", *, drop=(), **board) -> bytes:
    """The archive install_board.py --pack writes, around empty wheels."""
    folder = tmp_path / name
    (folder / "wheels").mkdir(parents=True)
    (folder / "onboard_magic_os-0.1-py3-none-any.whl").write_bytes(b"omo")
    (folder / "wheels/pip-25-py3-none-any.whl").write_bytes(b"pip")
    for helper in module.HELPERS:
        if helper not in drop:
            (folder / helper).write_text(helper)
    out = tmp_path / f"{name}.tar"
    install_board.write_package(folder, out, {**HERE, **board}, "dev-1")
    assert not list(tmp_path.glob("*.part"))
    return out.read_bytes()


@pytest.fixture
def rig(tmp_path, monkeypatch):
    root = tmp_path / "runtime"
    root.mkdir()
    calls, unit = [], SimpleNamespace(state="inactive", code=0)

    def systemd(command, timeout):
        calls.append(command)
        if command[0] == "systemctl":
            return subprocess.CompletedProcess(command, 0, unit.state + "\n", "")
        if not unit.code:
            unit.state = "active"
        return subprocess.CompletedProcess(command, unit.code, "", "no manager" if unit.code else "")

    monkeypatch.setattr(module, "_systemd", systemd)
    return SimpleNamespace(root=root, calls=calls, unit=unit, upgrade=Upgrade(root))


def send(upgrade, data, *, digest=None, chunk=CHUNK):
    upgrade.stage({"size": len(data), "sha256": digest or hashlib.sha256(data).hexdigest()})
    for offset in range(0, len(data), chunk):
        upgrade.put({"offset": offset, "data": base64.b64encode(data[offset:offset + chunk]).decode()})


def test_a_package_is_checked_then_installed_outside_this_service(rig, tmp_path):
    data = package(tmp_path)
    send(rig.upgrade, data, chunk=1000)
    assert rig.upgrade.status() is None
    identifier = hashlib.sha256(data).hexdigest()
    state = {"id": identifier, "state": "installing", "revision": "dev-1"}
    assert rig.upgrade.install() == {"upgrade": state}
    command = rig.calls[-1]
    assert command[:2] == ["systemd-run", "--user"] and f"--unit={module.UNIT}" in command
    folder = rig.root / "upgrade/package"
    assert command[-7:] == [str(folder / "board_services.py"), "upgrade", "--root", str(rig.root),
                            "--package", str(folder), "--id", identifier][-7:]
    assert str(Path(sys.executable).resolve()) in command
    assert (folder / "wheels/pip-25-py3-none-any.whl").read_bytes() == b"pip"
    assert not (rig.root / "upgrade/package.tar").exists()
    # A dropped link must not remove what the unit is installing.
    rig.upgrade.cancel()
    assert folder.is_dir() and rig.upgrade.active
    with pytest.raises(Refused, match="in progress"):
        rig.upgrade.stage({"size": 1, "sha256": "0" * 64})
    # The unit died without an outcome, e.g. after a power cut.
    rig.unit.state = "inactive"
    assert rig.upgrade.status()["state"] == "failed" and not rig.upgrade.active
    rig.upgrade.stage({"size": 1, "sha256": "0" * 64})


def test_a_damaged_or_foreign_package_never_reaches_systemd(rig, tmp_path):
    good = package(tmp_path)
    cases = [
        (good, "0" * 64, "incomplete or damaged"),
        (b"\0" * 10240, None, "not an OMO upgrade package"),
        (package(tmp_path, "h", drop=("board_services.py",)), None, "not an OMO upgrade package"),
        (package(tmp_path, "m", machine="sparc"), None, "this package is for sparc"),
        (package(tmp_path, "v", python=[3, 1]), None, r"Python \[3, 1\]"),
    ]
    for data, digest, reason in cases:
        send(rig.upgrade, data, digest=digest)
        with pytest.raises(Refused, match=reason):
            rig.upgrade.install()
        assert not (rig.root / "upgrade").exists() and rig.upgrade.status() is None
        with pytest.raises(Refused, match="no upgrade upload"):
            rig.upgrade.install()
    assert not any(call[0] == "systemd-run" for call in rig.calls)


def test_an_upload_continues_only_where_it_stopped(rig):
    piece = base64.b64encode(b"12").decode()
    for wrong in ({"offset": 1, "data": piece}, {"offset": 0, "data": base64.b64encode(b"12345").decode()},
                  {"offset": 0, "data": ""}, {"offset": None, "data": piece}):
        rig.upgrade.stage({"size": 4, "sha256": "0" * 64})
        with pytest.raises(Refused, match="out of order"):
            rig.upgrade.put(wrong)
        with pytest.raises(Refused, match="no upgrade upload"):
            rig.upgrade.put({"offset": 0, "data": piece})
    for wrong in ({"size": True, "sha256": "0" * 64}, {"size": 0, "sha256": "0" * 64},
                  {"size": module.MAX_ARCHIVE + 1, "sha256": "0" * 64}, {"size": 4, "sha256": "A" * 64}):
        with pytest.raises(Refused):
            rig.upgrade.stage(wrong)


def test_a_refused_unit_is_reported_and_can_be_retried(rig, tmp_path):
    rig.unit.code = 1
    send(rig.upgrade, package(tmp_path))
    with pytest.raises(Refused, match="no manager"):
        rig.upgrade.install()
    assert rig.upgrade.status()["state"] == "failed" and not (rig.root / "upgrade").exists()


def test_only_a_paired_idle_connection_upgrades_and_nothing_starts_meanwhile(rig, tmp_path):
    bus = Mock()
    keeper = Keeper(bus, tmp_path / "store", channel=Mock(), device="dev", upgrade=rig.upgrade)
    keeper._thread = Mock()
    bus.paired_browser.return_value = False
    assert "upgrade" not in keeper._status({})["capabilities"]
    for op in ("system.stage", "system.put", "system.install"):
        with pytest.raises(Refused, match="paired browser"):
            keeper._system({"op": op})
    bus.paired_browser.return_value = True
    assert keeper._status({})["capabilities"]["upgrade"]["machine"] == platform.machine()
    data = package(tmp_path)
    keeper._system({"op": "system.stage", "size": len(data), "sha256": hashlib.sha256(data).hexdigest()})
    keeper._system({"op": "system.put", "offset": 0, "data": base64.b64encode(data).decode()})
    keeper._run = Mock()
    with pytest.raises(Refused, match="Stop the active controller"):
        keeper._system({"op": "system.install"})
    keeper._run = None
    assert keeper._system({"op": "system.install"})["upgrade"]["state"] == "installing"
    build = {"project_id": "p", "build_id": "a" * 64}
    for request in (keeper._start, keeper._observe):
        with pytest.raises(Refused, match="upgrade is in progress"):
            request(build)
    keeper._upgrade = None
    with pytest.raises(Refused, match="cannot upgrade itself"):
        keeper._system({"op": "system.stage"})


def test_only_the_managed_service_offers_upgrades(tmp_path, monkeypatch):
    release = tmp_path / "releases/abc"
    release.mkdir(parents=True)
    monkeypatch.setattr(sys, "prefix", str(release))
    monkeypatch.setattr(module.shutil, "which", lambda name: name)
    monkeypatch.setenv("INVOCATION_ID", "1")
    assert module.installed() is None
    for path in (release / "release.json", tmp_path / "board_services.py", tmp_path / "board.env"):
        path.touch()
    assert isinstance(module.installed(), Upgrade)
    monkeypatch.delenv("INVOCATION_ID")
    assert module.installed() is None


def test_wheel_names_longer_than_a_ustar_field_are_packed(rig, tmp_path):
    """PyPI's multi-platform aarch64 wheel names exceed the 100 bytes USTAR holds."""
    folder = tmp_path / "long"
    (folder / "wheels").mkdir(parents=True)
    (folder / "onboard_magic_os-0.1-py3-none-any.whl").write_bytes(b"omo")
    name = ("wheels/websockets-16.1.1-cp310-cp310-manylinux2014_aarch64"
            ".manylinux_2_17_aarch64.manylinux_2_28_aarch64.whl")
    (folder / name).write_bytes(b"long")
    for helper in module.HELPERS:
        (folder / helper).write_text(helper)
    out = tmp_path / "long.tar"
    install_board.write_package(folder, out, HERE, "dev-1")
    send(rig.upgrade, out.read_bytes())
    rig.upgrade.install()
    assert (rig.root / "upgrade/package" / name).read_bytes() == b"long"
