"""Upgrade the installed OMO over its paired connection, with a fake systemd."""
from __future__ import annotations

import base64
import hashlib
import json
import platform
import subprocess
import sys
import tarfile
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from omo import control_loop, manage
from omo import upgrade as module
from omo._errors import OmoError
from omo.manage import CHUNK, Keeper, Refused
from omo.upgrade import Upgrade
from scripts import board_services, install_board

HERE = {"machine": platform.machine(), "python": list(sys.version_info[:2])}
VERSION = "rknn 2.5.0 python 3.10"
HELPER = Path(board_services.__file__).read_text(encoding="utf-8")


def package(tmp_path, name="p", *, drop=(), npu=None, blob=None, helper=HELPER, **board) -> bytes:
    """The archive install_board.py --pack writes, around empty wheels, with or without NPU tools."""
    folder = tmp_path / name
    (folder / "wheels").mkdir(parents=True)
    (folder / "onboard_magic_os-0.1-py3-none-any.whl").write_bytes(b"omo")
    (folder / "wheels/pip-25-py3-none-any.whl").write_bytes(b"pip")
    for name in module.HELPERS:
        if name not in drop:
            (folder / name).write_text(helper if name == "board_services.py" else name)
    if blob is not None:
        (folder / module.NPU_ARCHIVE).write_bytes(blob)
    out = tmp_path / f"{name}.tar"
    install_board.write_package(folder, out, {**HERE, **board}, "dev-1", npu)
    assert not list(tmp_path.glob("*.part"))
    return out.read_bytes()


def npu_tools(tmp_path, name="tools", version=VERSION):
    """NPU tools as install_board.py packs them: the archive and what the manifest says of it."""
    folder = tmp_path / name
    (folder / "compiler").mkdir(parents=True)
    (folder / "compiler/librknn.so").write_bytes(b"\0rknn")
    (folder / "version").write_text(version, encoding="ascii")
    archive = tmp_path / f"{name}.tar.gz"
    info = install_board.pack_npu(folder, archive, version)
    return info, archive.read_bytes()


def declared(tmp_path, name, manifest: dict, files: dict, helper: str = HELPER) -> bytes:
    """A package around a manifest written by hand, to say what install_board.py never would."""
    folder = tmp_path / name
    (folder / "wheels").mkdir(parents=True)
    (folder / "onboard_magic_os-0.1-py3-none-any.whl").write_bytes(b"omo")
    for name in module.HELPERS:
        (folder / name).write_text(helper if name == "board_services.py" else name)
    for path, content in {**files, module.MANIFEST: json.dumps(manifest).encode()}.items():
        (folder / path).write_bytes(content)
    out = tmp_path / f"{name}.tar"
    with tarfile.open(out, "w", format=tarfile.USTAR_FORMAT) as archive:
        for path in sorted(folder.rglob("*")):
            if path.is_file():
                entry = tarfile.TarInfo(path.relative_to(folder).as_posix())
                entry.size = path.stat().st_size
                with path.open("rb") as source:
                    archive.addfile(entry, source)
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


@pytest.mark.parametrize("failure", [None, "compile", "status"])
def test_restart_needs_compilation_and_a_responsive_management_thread(rig, tmp_path, monkeypatch, failure):
    rig.unit.state = "active"
    progress = {"id": "f" * 64, "revision": "dev", "state": "restarting", "phase": "initializing"}
    (rig.root / "upgrade.json").write_text(json.dumps(progress))
    monkeypatch.setenv("INVOCATION_ID", "new-service")
    monkeypatch.setattr(manage, "converts", lambda: False)
    compiling, release, reported = threading.Event(), threading.Event(), threading.Event()
    bus = Mock()
    keeper = Keeper(bus, tmp_path / "store", upgrade=rig.upgrade)
    report = rig.upgrade.report_initialization

    def notify(error):
        assert threading.current_thread() is keeper._thread
        report(error)
        reported.set()

    def compile_loop(cancelled):
        compiling.set()
        assert release.wait(10)
        return "finished"

    def require():
        if failure == "compile":
            raise OmoError("compiler failed")

    monkeypatch.setattr(control_loop, "compile_once", compile_loop)
    monkeypatch.setattr(control_loop, "require", require)
    monkeypatch.setattr(rig.upgrade, "report_initialization", notify)
    keeper.start()
    try:
        keeper.prepare()
        assert compiling.wait(5)
        assert keeper._status({})["upgrade"] == progress
        assert rig.upgrade.active and not (rig.root / "initialization.json").exists()
        if failure == "status":
            monkeypatch.setattr(keeper, "_status", Mock(side_effect=ValueError("status failed")))
        release.set()
        assert reported.wait(5)
        result = json.loads((rig.root / "initialization.json").read_text())
        assert result["invocation"] == "new-service" and result["ready"] == (failure is None)
        if failure:
            assert failure in result["error"]
        # The unit owns the final transition and any rollback, not the management thread.
        assert rig.upgrade.status() == progress
        rig.unit.state = "inactive"
        assert rig.upgrade.status()["state"] == "failed" and "phase" not in rig.upgrade.status()
    finally:
        release.set()
        keeper.close()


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


@pytest.fixture
def rockchip(monkeypatch):
    """An aarch64 board with Python 3.10 whose device tree names a Rockchip NPU."""
    monkeypatch.setattr(module, "target", lambda: ("rknn", "rk3588"))
    monkeypatch.setattr(module, "platform", SimpleNamespace(machine=lambda: "aarch64"))
    monkeypatch.setattr(module, "sys", SimpleNamespace(version_info=(3, 10, 12), executable=sys.executable))
    monkeypatch.setattr(module, "_accelerators", lambda: [{"id": "rknn", "label": "Rockchip RKNN (RK3588)"}])
    monkeypatch.setattr(module, "detect_board_name", lambda **kwargs: None)
    return {"machine": "aarch64", "python": [3, 10]}


def test_the_capability_names_the_tools_a_package_may_carry(rig, monkeypatch):
    def board(target, machine, python):
        monkeypatch.setattr(module, "target", lambda: target)
        monkeypatch.setattr(module, "platform", SimpleNamespace(machine=lambda: machine))
        monkeypatch.setattr(module, "sys", SimpleNamespace(version_info=python, executable=sys.executable))
        monkeypatch.setattr(module, "detect_board_name", lambda **kwargs: None)

        def detect(**kwargs):
            if target is None or machine != "aarch64" or python[:2] > (3, 12):
                return []
            return [{"id": target[0], "label": "test", "installed": False, "online_install": False}]

        monkeypatch.setattr(module, "detect_accelerators", detect)
        return rig.upgrade.capability()

    # The page reads version 1 and the platform as before; only a board whose detected
    # accelerator works with this Python is offered it.
    for none in (board(None, "aarch64", (3, 10, 12)),
                 board(("rknn", "rk3588"), "x86_64", (3, 10, 12)),
                 board(("rknn", "rk3588"), "aarch64", (3, 13, 0))):
        assert "accelerator" not in none and "accelerators" not in none
        assert none["version"] == 1 and none["libc"] == module._libc()
    rknn_entry = {"id": "rknn", "label": "test", "installed": False, "online_install": False}
    rknn = board(("rknn", "rk3588"), "aarch64", (3, 10, 12))
    assert rknn == {"version": 1, "machine": "aarch64", "python": [3, 10, 12], "libc": module._libc(),
                    "accelerator": "rknn", "accelerators": [rknn_entry]}
    assert board(("rknn", "rk3576"), "aarch64", (3, 8, 20))["accelerator"] == "rknn"
    bpu = board(("bpu", "bpu"), "aarch64", (3, 10, 12))
    assert bpu["accelerator"] == "bpu"
    assert bpu["accelerators"] == [{"id": "bpu", "label": "test", "installed": False, "online_install": False}]
    board(("rknn", "rk3588"), "aarch64", (3, 10, 12))
    # The page shows it to a paired browser only, with the rest of the upgrade capability.
    bus = Mock()
    keeper = Keeper(bus, rig.root / "store", channel=Mock(), device="dev", upgrade=rig.upgrade)
    bus.paired_browser.return_value = False
    assert "upgrade" not in keeper._status({})["capabilities"]
    bus.paired_browser.return_value = True
    monkeypatch.setattr(module, "target", lambda: ("rknn", "rk3588"))
    monkeypatch.setattr(module, "platform", SimpleNamespace(machine=lambda: "aarch64"))
    monkeypatch.setattr(module, "sys", SimpleNamespace(version_info=(3, 10, 12), executable=sys.executable))
    assert keeper._status({})["capabilities"]["upgrade"]["accelerator"] == "rknn"


def test_a_package_with_npu_tools_reaches_the_unit_whole(rig, tmp_path, rockchip):
    info, blob = npu_tools(tmp_path)
    data = package(tmp_path, "n", npu=info, blob=blob, **rockchip)
    send(rig.upgrade, data, chunk=1000)
    assert rig.upgrade.install() == {"upgrade": {"id": hashlib.sha256(data).hexdigest(),
                                                 "state": "installing", "revision": "dev-1"}}
    assert (rig.root / "upgrade/package" / module.NPU_ARCHIVE).read_bytes() == blob
    # The format every OMO installs stays welcome on a board that can carry the tools too.
    rig.unit.state = "inactive"
    send(rig.upgrade, package(tmp_path, "plain", **rockchip))
    assert rig.upgrade.install()["upgrade"]["state"] == "installing"


def test_a_package_with_npu_tools_is_refused_unless_whole_and_for_this_board(rig, monkeypatch, tmp_path, rockchip):
    info, blob = npu_tools(tmp_path)
    base = {"format": module.NPU_FORMAT, "revision": "dev-1", "wheel": "onboard_magic_os-0.1-py3-none-any.whl",
            "sha256": "a" * 64, "wheelhouse_sha256": "b" * 64, **rockchip}
    cases = [
        (declared(tmp_path, "bare", {**base, "npu": info}, {}), "not described"),
        (declared(tmp_path, "half", {**base, "npu": {key: info[key] for key in ("version", "sha256")}},
                  {module.NPU_ARCHIVE: blob}), "not described"),
        (declared(tmp_path, "digest", {**base, "npu": {**info, "tree_sha256": "not a digest"}},
                  {module.NPU_ARCHIVE: blob}), "not described"),
        (declared(tmp_path, "list", {**base, "npu": [info]}, {module.NPU_ARCHIVE: blob}), "not described"),
        (declared(tmp_path, "novel", {**base, "npu": {**info, "version": 2}}, {module.NPU_ARCHIVE: blob}),
         "not described"),
        (declared(tmp_path, "next", {**base, "format": 3, "npu": info}, {module.NPU_ARCHIVE: blob}),
         r"unsupported upgrade package format 3"),
        (declared(tmp_path, "flag", {**base, "format": True, "npu": info}, {module.NPU_ARCHIVE: blob}),
         r"unsupported upgrade package format True"),
        # Whole, but with the manager of a release from before the tools rode along: it would
        # install OMO, drop them, and say done.
        (declared(tmp_path, "old", {**base, "npu": info}, {module.NPU_ARCHIVE: blob},
                  helper="import sys\n"), "its own installer cannot install"),
    ]
    # Whole, but for a board without the NPU the tools are for: refused by name, as a wheel for
    # another machine is.
    for index, other in enumerate((None, ("bpu", "bpu"))):
        rig.unit.state = "inactive"
        monkeypatch.setattr(module, "target", lambda other=other: other)
        monkeypatch.setattr(
            module, "_accelerators",
            lambda other=other: [] if other is None else [{"id": other[0], "label": "test"}],
        )
        send(rig.upgrade, package(tmp_path, f"elsewhere{index}", npu=info, blob=blob, **rockchip))
        with pytest.raises(Refused, match="no Rockchip NPU"):
            rig.upgrade.install()
        assert not (rig.root / "upgrade").exists() and rig.upgrade.status() is None
    monkeypatch.setattr(module, "target", lambda: ("rknn", "rk3588"))
    monkeypatch.setattr(module, "_accelerators", lambda: [{"id": "rknn", "label": "test"}])
    for data, reason in cases:
        rig.unit.state = "inactive"
        send(rig.upgrade, data)
        with pytest.raises(Refused, match=reason):
            rig.upgrade.install()
        assert not (rig.root / "upgrade").exists() and rig.upgrade.status() is None
        with pytest.raises(Refused, match="no upgrade upload"):
            rig.upgrade.install()
    assert not any(call[0] == "systemd-run" for call in rig.calls)


def test_online_plugin_install_validates_and_launches_unit(rig, tmp_path, monkeypatch):
    monkeypatch.setattr(
        module,
        "_accelerators",
        lambda: [
            {"id": "rknn", "label": "Rockchip RKNN", "installed": False, "online_install": True},
            {"id": "bpu", "label": "RDK BPU", "installed": False, "online_install": False},
        ],
    )
    for bad in (None, "", "RKNN", "rknn;rm"):
        with pytest.raises(Refused, match="valid accelerator id"):
            rig.upgrade.install_plugin({"accelerator": bad})
    with pytest.raises(Refused, match="does not report"):
        rig.upgrade.install_plugin({"accelerator": "tensorrt"})
    with pytest.raises(Refused, match="cannot be installed online"):
        rig.upgrade.install_plugin({"accelerator": "bpu"})

    bus = Mock()
    bus.paired_browser.return_value = True
    keeper = Keeper(bus, tmp_path / "store", channel=Mock(), device="dev", upgrade=rig.upgrade)
    keeper._thread = Mock()
    keeper._run = Mock()
    with pytest.raises(Refused, match="Stop the active controller"):
        keeper._system({"op": "system.install_plugin", "accelerator": "rknn"})
    keeper._run = None

    reply = keeper._system({"op": "system.install_plugin", "accelerator": "rknn"})
    state = reply["upgrade"]
    assert state["state"] == "installing"
    assert state["revision"] == "plugin:rknn"
    assert module._SHA256.fullmatch(state["id"])
    assert rig.upgrade.status() == state
    run_calls = [call for call in rig.calls if call[0] == "systemd-run"]
    assert len(run_calls) == 1
    assert "install-plugin" in run_calls[0]
    assert "--accelerator" in run_calls[0] and "rknn" in run_calls[0]
    assert "--id" in run_calls[0] and state["id"] in run_calls[0]

    # GitHub Release URL + sha256 passes through to board_services install-plugin.
    rig.unit.state = "inactive"
    gh_url = "https://github.com/OpenLegged/onboard-magic-os/releases/download/v1/omo-rknn.tar"
    gh_sha = "b" * 64
    for bad_req in (
        {"accelerator": "rknn", "url": "http://insecure.example/a.tar", "sha256": gh_sha},
        {"accelerator": "rknn", "url": gh_url, "sha256": "not-a-sha"},
        {"accelerator": "rknn", "url": gh_url},
    ):
        with pytest.raises(Refused):
            rig.upgrade.install_plugin(bad_req)
    gh_reply = keeper._system({
        "op": "system.install_plugin",
        "accelerator": "rknn",
        "url": gh_url,
        "sha256": gh_sha,
    })
    assert gh_reply["upgrade"]["id"] == gh_sha
    assert "--url" in rig.calls[-1] and gh_url in rig.calls[-1]
    assert "--sha256" in rig.calls[-1] and gh_sha in rig.calls[-1]




def test_binary_upgrade_continues_at_the_same_offset_as_base64(rig):
    rig.upgrade.stage({"size": 4, "sha256": "0" * 64})
    assert rig.upgrade.put({"offset": 0, "_binary": b"12"}) == {"received": 2}
    assert rig.upgrade.put({"offset": 2, "data": base64.b64encode(b"34").decode()}) == {"received": 4}
