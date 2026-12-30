"""Exercise the two-machine install without a network, a real home, or systemd."""
from __future__ import annotations

import argparse
import hashlib
import io
import json
import os
import shlex
import subprocess
import sys
import tarfile
import zipfile
from pathlib import Path

import pytest

from omo._pin import BOTLAB_TAG, REQUIREMENT
from scripts import board_services, install_release
from scripts import install_board as board

LINUX = dict(os="linux", machine="aarch64", implementation="cpython", python=[3, 10],
             free_threaded=False, libc="glibc 2.35")


@pytest.mark.parametrize("name", ["a@-host", "root@x;y", "a@x:10", "a@x/y", "a@a\n", "a@b@c",
                                  "a@.host", "a b@pc", "-oProxyCommand=x", "host", "a@$(date)"])
def test_bad_destination(name):
    with pytest.raises(argparse.ArgumentTypeError):
        board.destination(name)


def test_probe_uses_target_tags():
    assert board.destination("user-2@board.local") == "user-2@board.local"
    assert board.destination("user@192.0.2.1") == "user@192.0.2.1"
    tags = board.wheel_tags(LINUX)
    assert "cp310" in tags and "manylinux_2_35_aarch64" in tags
    assert "manylinux_2_36_aarch64" not in tags
    assert "manylinux_2_28_aarch64" in tags and "manylinux2014_aarch64" in tags
    assert "3.9.23" in board.wheel_tags(dict(LINUX, python=[3, 9], patch=23))
    x86 = board.wheel_tags(dict(LINUX, machine="x86_64", python=[3, 12]))
    assert "cp312" in x86 and "manylinux_2_17_x86_64" in x86
    for minor in (8, 9):
        tags = board.wheel_tags(dict(LINUX, python=[3, minor], libc="glibc 2.31"))
        assert f"cp3{minor}" in tags and f"3.{minor}" in tags
        assert "manylinux_2_31_aarch64" in tags and "manylinux_2_32_aarch64" not in tags
    for wrong in (dict(os="darwin"), dict(libc=None), dict(libc="glibc 2.12"),
                  dict(machine="armv7"), dict(python=[3, 7]), dict(free_threaded=True)):
        with pytest.raises(ValueError):
            board.wheel_tags({**LINUX, **wrong})


def _omo_wheel(path: Path, requirement: str | None = None) -> None:
    requirement = requirement or REQUIREMENT
    with zipfile.ZipFile(path, "w") as archive:
        archive.writestr(
            "onboard_magic_os-0.1.dist-info/METADATA",
            "Metadata-Version: 2.1\nName: onboard-magic-os\nVersion: 0.1\n"
            f"Requires-Dist: {requirement}\n",
        )


def test_botlab_source_reads_the_pinned_tag(tmp_path):
    wheel = tmp_path / "onboard_magic_os-0.1-py3-none-any.whl"
    _omo_wheel(wheel)
    assert board.botlab_source(wheel) == (
        "https://github.com/OpenLegged/botlab-python/archive/"
        f"{BOTLAB_TAG}.zip"
    )
    # Wheels built before the pin became a tag name a commit instead.
    commit = "b" * 40
    _omo_wheel(wheel, f"botlab-python @ git+https://github.com/OpenLegged/botlab-python.git@{commit}")
    assert board.botlab_source(wheel) == (
        "https://github.com/OpenLegged/botlab-python/archive/"
        f"{commit}.zip"
    )
    _omo_wheel(wheel, "botlab-python>=0.4.1")
    with pytest.raises(ValueError, match="pin exactly one botlab-python"):
        board.botlab_source(wheel)


@pytest.mark.parametrize("device", [None, "lab-3"])
@pytest.mark.parametrize(("revision", "archive_ref"), [
    (None, "main"), ("a" * 40, "a" * 40), ("dev-20261222", "dev-20261222"),
    ("v0.5.0", "0.5.0"), ("v0.5.0", "v0.5.0"),
])
@pytest.mark.parametrize("ros_setup", [None, "/opt/vendor_ws/install/setup.bash"])
@pytest.mark.parametrize("token", [None, "lab-robot.1"])
def test_download_and_stage_same_revision(monkeypatch, tmp_path, device, revision, archive_ref, ros_setup, token, capsys):
    source = tmp_path / "source.zip"
    with zipfile.ZipFile(source, "w") as archive:
        for name in ("install_release.py", "board_services.py"):
            archive.writestr(f"onboard-magic-os-{archive_ref}/scripts/{name}", name)
    botlab = tmp_path / "botlab.zip"
    botlab.write_bytes(b"botlab source")
    calls = []

    def snapshot(url, timeout):
        if url == f"https://github.com/OpenLegged/onboard-magic-os/archive/{revision or 'refs/heads/main'}.zip":
            return source.open("rb")
        assert url == (
            "https://github.com/OpenLegged/botlab-python/archive/"
            f"{BOTLAB_TAG}.zip"
        )
        return botlab.open("rb")

    def run(args, **kw):
        calls.append(args)
        assert kw["check"]
        if "wheel" in args:
            folder = Path(args[args.index("--wheel-dir") + 1])
            if folder.name == "wheels":
                assert str(args[-1]).endswith("botlab-python.zip")
                (folder / "botlab_python-0.4.1-py3-none-any.whl").write_bytes(b"botlab")
            else:
                _omo_wheel(folder / "onboard_magic_os-0.1-py3-none-any.whl")
        elif "download" in args:
            folder = Path(args[args.index("--dest") + 1])
            assert folder.name == "wheels" and "cp310" in args and "--only-binary=:all:" in args
            botlab_requirement = [
                value for value in args
                if str(value).startswith("botlab-python[runtime] @ file://")
            ]
            assert len(botlab_requirement) == 1
            assert botlab_requirement[0].endswith("botlab_python-0.4.1-py3-none-any.whl")
            assert {"cryptography>=42", "cffi", "typing-extensions>=4.13.2", "Pillow>=10", "numba>=0.58"}.issubset(args)
            assert args[-1] == "pip"
            (folder / "pip-25-py3-none-any.whl").write_bytes(b"pip")
        elif args[0] == "scp":
            folder = Path(kw["cwd"]) / args[-2]
            assert args[-1] == "run@board.local:."
            assert (folder / "board_services.py").read_text() == "board_services.py"
            assert (folder / "install_release.py").read_text() == "install_release.py"
            assert (folder / "wheels/botlab_python-0.4.1-py3-none-any.whl").is_file()
            manifest = install_release.manifest(install_release.dependencies(folder / "wheels"))
            assert "botlab_python-0.4.1" in manifest
            assert hashlib.sha256(manifest.encode()).hexdigest() in board.apply_command(folder)
        else:
            assert args[:3] == ["ssh", "-T", "run@board.local"]
            command = args[-1]
            if device:
                assert command.count(f"--device {device}") == 2
            else:
                assert "--device" not in command
            if ros_setup:
                # The operator's choice reaches preflight and install, quoted for the board shell.
                assert command.count(f"--ros-setup {shlex.quote(ros_setup)}") == 2
                assert command.index("--ros-setup") < command.index("install_release.py")
                assert command.rindex("--ros-setup") > command.index("install_release.py")
            else:
                assert "--ros-setup" not in command
            if token:
                # A named direct token reaches preflight and install the same way.
                assert command.count(f"--token {token}") == 2
                assert command.index("--token") < command.index("install_release.py")
                assert command.rindex("--token") > command.index("install_release.py")
            else:
                assert "--token" not in command
            assert "https:" not in command and "pip install" not in command and " info" not in command
            assert command.index("preflight") < command.index("install_release.py") < command.index("board_services.py install")

    monkeypatch.setattr(board, "urlopen", snapshot)
    monkeypatch.setattr(subprocess, "check_output", lambda *a, **k: json.dumps(LINUX))
    monkeypatch.setattr(subprocess, "run", run)
    board.install("run@board.local", device, revision, ros_setup, token)
    output = capsys.readouterr().out
    assert "ssh run@board.local '~/.local/bin/omo start --autostart'" in output
    assert all(part in output for part in ("lingering", "omo status", "omo token", ".local/bin"))
    assert "board_services.py" not in output and "--show-token" not in output
    assert [c[0] for c in calls] == [sys.executable, sys.executable, sys.executable, "scp", "ssh"]


@pytest.mark.parametrize("roots", [("0.4.1",), ("v0.5.0", "0.5.0")])
def test_prepare_rejects_wrong_or_ambiguous_snapshot(monkeypatch, tmp_path, roots):
    source = tmp_path / "source.zip"
    with zipfile.ZipFile(source, "w") as archive:
        for root in roots:
            for name in ("install_release.py", "board_services.py"):
                archive.writestr(f"onboard-magic-os-{root}/scripts/{name}", name)
    monkeypatch.setattr(board, "urlopen", lambda url, timeout: source.open("rb"))
    monkeypatch.setattr(subprocess, "run", lambda *a, **kw: pytest.fail("unexpected build"))
    folder = tmp_path / "package"
    folder.mkdir()
    with pytest.raises(ValueError, match="archive root.*v0.5.0"):
        board.prepare(folder, [], "v0.5.0")
    assert not list(folder.iterdir())


@pytest.mark.skipif(os.name == "nt", reason="Linux board shell")
@pytest.mark.parametrize("conflict", [False, True])
def test_remote_transaction_order_and_cleanup(tmp_path, conflict):
    folder = tmp_path / ".omo-upload-example"
    folder.mkdir()
    (folder / "wheels").mkdir()
    (folder / "wheels/pip-25-py3-none-any.whl").write_bytes(b"pip")
    (folder / "wheels/botlab_python-0.4.1-py3-none-any.whl").write_bytes(b"botlab")
    (folder / "onboard_magic_os-0.1-py3-none-any.whl").write_bytes(b"omo")
    audit = tmp_path / "calls"
    for name in ("install_release.py", "board_services.py"):
        (folder / name).write_text(
            "import sys\n"
            f"with open({str(audit)!r},'a') as f: print(sys.argv[0],sys.argv[1],file=f)\n"
            f"if {conflict} and sys.argv[1]=='preflight': sys.exit(32)\n"
        )
    result = subprocess.run(["sh", "-c", board.apply_command(folder)], cwd=tmp_path)
    assert not folder.exists()
    assert result.returncode == (32 if conflict else 0)
    assert audit.read_text().splitlines() == ["board_services.py preflight"] + (
        [] if conflict else ["install_release.py install", "board_services.py install"])


def test_refuse_invalid_probe_before_download(monkeypatch):
    monkeypatch.setattr(subprocess, "check_output", lambda *a, **k: json.dumps(dict(LINUX, os="other")))
    monkeypatch.setattr(board, "prepare", lambda *a: pytest.fail("unexpected download"))
    with pytest.raises(ValueError, match="Linux"):
        board.install("user@host")


@pytest.mark.parametrize("revision", ["", "dev/2026", "@main", "a b", "x;y", ".hidden"])
def test_invalid_revision_before_network(monkeypatch, revision):
    monkeypatch.setattr(subprocess, "check_output", lambda *a, **k: pytest.fail("unexpected SSH"))
    with pytest.raises(ValueError, match="complete commit SHA or a tag name"):
        board.install("user@host", revision=revision)


@pytest.mark.parametrize("device", ["", "-bad", "bad id", "A" * 65, "robot;id", "设备"])
def test_invalid_device_before_network(monkeypatch, device):
    monkeypatch.setattr(subprocess, "check_output", lambda *a, **k: pytest.fail("unexpected SSH"))
    with pytest.raises(ValueError, match="1-64"):
        board.install("user@host", device)


@pytest.mark.parametrize("ros_setup", ["", "ws/install/setup.bash", "~/ws/install/setup.bash",
                                       "/ws/setup\n.bash", "$HOME/ws/install/setup.bash"])
def test_invalid_ros_setup_before_network(monkeypatch, ros_setup):
    monkeypatch.setattr(subprocess, "check_output", lambda *a, **k: pytest.fail("unexpected SSH"))
    with pytest.raises(ValueError, match="absolute setup.bash path on the board"):
        board.install("user@host", ros_setup=ros_setup)


@pytest.mark.parametrize("token", ["", "two words", "-lead", "lab;rm", "a" * 129, "令牌"])
def test_invalid_direct_token_before_network(monkeypatch, token):
    monkeypatch.setattr(subprocess, "check_output", lambda *a, **k: pytest.fail("unexpected SSH"))
    with pytest.raises(ValueError, match="direct token"):
        board.install("user@host", token=token)


@pytest.mark.parametrize("change, expected", [
    ({}, "rknn 2.5.0 python 3.10"),
    ({"rknpu": False}, ""),
    ({"machine": "x86_64"}, ""),
    ({"python": [3, 13]}, ""),
])
def test_npu_tools_only_go_to_supported_rockchip_boards(change, expected):
    machine = {"rknpu": True, "machine": "aarch64", "python": [3, 10], **change}
    assert board.npu_version(machine) == expected


def test_npu_tools_replace_the_old_ones_and_clear_remembered_failures(monkeypatch, tmp_path):
    import io

    home = tmp_path / "home"
    (home / ".omo/npu/old").mkdir(parents=True)
    failed = home / ".omo/accelerators/rk3588/abc.failed"
    failed.parent.mkdir(parents=True)
    failed.touch()
    monkeypatch.setenv("HOME", str(home))
    installed = []

    def pip(command, check):
        target = command[command.index("--target") + 1]
        target.mkdir()
        (target / "module.py").touch()
        installed.append(target.name)

    monkeypatch.setattr(subprocess, "run", pip)
    monkeypatch.setattr(board, "urlopen", lambda *a, **k: io.BytesIO(b"library"))
    # Runs the remote script locally: the "ssh" prefix is a shell that evaluates its last argument.
    ssh = [sys.executable, "-c", "import subprocess, sys; sys.exit(subprocess.call(sys.argv[1], shell=True))"]
    with pytest.raises(ValueError, match="librknnrt"):
        board.install_npu(ssh, tmp_path / "bad", [], "v1")
    assert (home / ".omo/npu/old").is_dir() and failed.exists()
    monkeypatch.setattr(board, "RKNN_RUNTIME_SHA256", hashlib.sha256(b"library").hexdigest())
    board.install_npu(ssh, tmp_path / "npu", [], "v1")
    npu = home / ".omo/npu"
    assert sorted(path.name for path in npu.iterdir()) == ["compiler", "lib", "runtime", "version"]
    assert (npu / "lib/librknnrt.so").read_bytes() == b"library" and not failed.exists()
    assert installed == ["compiler", "runtime"] * 2
def test_pack_is_for_the_board_named_and_never_connects(monkeypatch, tmp_path):
    seen = []

    def prepare(folder, tags, revision):
        seen.append((tags, revision))
        (folder / "wheels").mkdir()
        (folder / "wheels/pip-25-py3-none-any.whl").write_bytes(b"pip")
        (folder / "onboard_magic_os-0.1-py3-none-any.whl").write_bytes(b"omo")
        for name in ("install_release.py", "board_services.py"):
            (folder / name).write_text(name)

    monkeypatch.setattr(board, "prepare", prepare)
    monkeypatch.setattr(subprocess, "run", lambda *a, **k: pytest.fail("unexpected SSH"))
    out = tmp_path / "omo.tar"
    monkeypatch.setattr(sys, "argv", ["install_board.py", "--pack", str(out), "--platform",
                                      "aarch64-3.10.12-2.35", "--revision", "dev-1"])
    assert board.main() == 0
    (tags, revision), = seen
    assert "3.10.12" in tags and "manylinux_2_35_aarch64" in tags and revision == "dev-1"
    with tarfile.open(out) as archive:
        info = json.load(archive.extractfile("omo-upgrade.json"))
        assert "wheels/pip-25-py3-none-any.whl" in archive.getnames()
    assert info["machine"] == "aarch64" and info["python"] == [3, 10] and info["revision"] == "dev-1"
    assert info["sha256"] == hashlib.sha256(b"omo").hexdigest()
    # Asked for no accelerator, the package is the format every OMO installs.
    assert info["format"] == 1 and "npu" not in info


def test_pack_keeps_a_wheel_name_past_ustars_name_field(tmp_path):
    from omo.manage import _read_archive

    # A wheel with several platform tags: 101 bytes on its own, too long for ustar's name field.
    long = "websockets-16.1.1-cp310-cp310-manylinux2014_aarch64.manylinux_2_17_aarch64.manylinux_2_28_aarch64.whl"
    assert len(long) == 101
    folder = tmp_path / "package"
    (folder / "wheels").mkdir(parents=True)
    (folder / "onboard_magic_os-0.1-py3-none-any.whl").write_bytes(b"omo")
    (folder / "wheels" / long).write_bytes(b"pip")
    for name in ("install_release.py", "board_services.py"):
        (folder / name).write_text(name)
    out = tmp_path / "omo.tar"
    board.write_package(folder, out, dict(LINUX), "dev-1")
    # What the board's service reads it with.
    files = _read_archive(io.BytesIO(out.read_bytes()), tmp_path / "unpacked")
    assert f"wheels/{long}" in files and "omo-upgrade.json" in files
    assert (tmp_path / "unpacked" / "wheels" / long).read_bytes() == b"pip"
    with tarfile.open(out) as archive:
        members = archive.getmembers()
        # Still regular files only, with nothing of this computer's account or clock.
        assert len(members) == 5 and all(member.isfile() and member.mtime == 0 and member.uid == 0
                                         and member.uname == "" for member in members)


def test_pack_leaves_no_package_the_board_would_refuse(monkeypatch, tmp_path):
    from omo.manage import MAX_ARCHIVE

    # The service refuses an upload past MAX_ARCHIVE; the installer says so first, file unmade.
    assert board.MAX_ARCHIVE == MAX_ARCHIVE
    folder = tmp_path / "package"
    (folder / "wheels").mkdir(parents=True)
    (folder / "onboard_magic_os-0.1-py3-none-any.whl").write_bytes(b"omo")
    (folder / "wheels/pip-25-py3-none-any.whl").write_bytes(b"pip")
    for name in ("install_release.py", "board_services.py"):
        (folder / name).write_text(name)
    out = tmp_path / "omo.tar"
    board.write_package(folder, out, dict(LINUX), "dev-1")
    size = out.stat().st_size
    out.unlink()
    monkeypatch.setattr(board, "MAX_ARCHIVE", size - 1)
    with pytest.raises(ValueError, match="more than the 0 MiB the board accepts"):
        board.write_package(folder, out, dict(LINUX), "dev-1")
    assert not out.exists() and not list(tmp_path.glob("*.part"))
    monkeypatch.setattr(board, "MAX_ARCHIVE", size)
    board.write_package(folder, out, dict(LINUX), "dev-1")
    assert out.stat().st_size == size


VERSION = "rknn 2.5.0 python 3.10"
TOOLS = {"compiler/rknn/api/librknnc.so": bytes(range(256)), "compiler/bin/f2py": b"#!/bin/sh\n",
         "runtime/rknnlite/api/rknn_lite.py": b"import os\n", "lib/librknnrt.so": b"\0so" * 64}


def fake_tools(link=False):
    """download_npu with a small tree in place of the real one's 25 000 files."""

    def download(folder, tags, version):
        for name, content in TOOLS.items():
            (folder / name).parent.mkdir(parents=True, exist_ok=True)
            (folder / name).write_bytes(content)
        (folder / "compiler/bin/f2py").chmod(0o755)
        if link:
            (folder / "runtime/linked").symlink_to("rknnlite")
        (folder / "version").write_text(version, encoding="ascii")

    return download


HELPER = Path(board_services.__file__).read_text(encoding="utf-8")


def prepared(helper: str):
    """prepare() as --pack sees it: the OMO wheel, the wheelhouse and the revision's two helpers."""
    def prepare(folder, tags, revision):
        (folder / "wheels").mkdir()
        (folder / "wheels/pip-25-py3-none-any.whl").write_bytes(b"pip")
        (folder / "onboard_magic_os-0.1-py3-none-any.whl").write_bytes(b"omo")
        (folder / "install_release.py").write_text("install_release.py")
        (folder / "board_services.py").write_text(helper)

    return prepare


R1_PLUGIN = "omo_huixi_r1-0.1.0-py3-none-linux_aarch64.whl"


def test_pack_huixi_puts_only_the_plugin_in_the_release_wheelhouse(monkeypatch, tmp_path):
    def prepare(folder, tags, revision):
        prepared(HELPER)(folder, tags, revision)
        (folder / "install_release.py").write_bytes(Path(install_release.__file__).read_bytes())

    monkeypatch.setattr(board, "prepare", prepare)
    monkeypatch.setattr(board, "download_accelerator", lambda *a, **kw: pytest.fail("unexpected download"))
    wheel = tmp_path / R1_PLUGIN
    wheel.write_bytes(b"local plugin")
    out = tmp_path / "r1.tar"
    monkeypatch.setattr(sys, "argv", ["install_board.py", "--pack", str(out), "--platform",
                                      "aarch64-3.10.12-2.35", "--accelerator", "huixi", "--plugin-wheel", str(wheel)])
    assert board.main() == 0
    with tarfile.open(out) as archive:
        info = json.load(archive.extractfile("omo-upgrade.json"))
        assert info["format"] == 1 and "npu" not in info and board.NPU_ARCHIVE not in archive.getnames()
        assert [name for name in archive.getnames() if "huixi" in name] == [f"wheels/{wheel.name}"]
        links = tmp_path / "wheels"
        links.mkdir()
        for name in archive.getnames():
            if name.startswith("wheels/"):
                (tmp_path / name).write_bytes(archive.extractfile(name).read())
    assert (links / wheel.name).read_bytes() == wheel.read_bytes()
    checks = install_release.manifest(install_release.dependencies(links))
    assert info["wheelhouse_sha256"] == hashlib.sha256(checks.encode()).hexdigest()


def test_pack_huixi_refuses_an_incompatible_installer_and_ambiguous_wheels(monkeypatch, tmp_path):
    wheel = tmp_path / R1_PLUGIN
    wheel.write_bytes(b"local plugin")
    out = tmp_path / "r1.tar"
    monkeypatch.setattr(board, "prepare", prepared(HELPER))
    with pytest.raises(ValueError, match="cannot install the Huixi R1"):
        board.pack(out, LINUX, accelerator="huixi", plugin_wheels=[wheel])
    monkeypatch.setattr(board, "prepare", lambda *a: pytest.fail("unexpected download"))
    for machine, wheels in (("x86_64", [wheel]), ("aarch64", [wheel, wheel]), ("aarch64", [tmp_path / "other.whl"])):
        with pytest.raises(ValueError, match="one local omo_huixi_r1 wheel"):
            board.pack(out, dict(LINUX, machine=machine), accelerator="huixi", plugin_wheels=wheels)
    assert not out.exists()


def test_pack_carries_the_npu_tools_as_one_checked_file(monkeypatch, tmp_path):
    monkeypatch.setattr(board, "prepare", prepared(HELPER))
    monkeypatch.setattr(board, "download_npu", fake_tools())
    monkeypatch.setattr(subprocess, "run", lambda *a, **k: pytest.fail("unexpected SSH"))
    out = tmp_path / "omo.tar"
    monkeypatch.setattr(sys, "argv", ["install_board.py", "--pack", str(out), "--platform",
                                      "aarch64-3.10.12-2.35", "--revision", "dev-1", "--accelerator", "rknn"])
    assert board.main() == 0
    with tarfile.open(out) as archive:
        # The whole tree is one member: a package has a file count and a size limit of its own.
        assert sorted(archive.getnames()) == sorted([
            "omo-upgrade.json", board.NPU_ARCHIVE, "install_release.py", "board_services.py",
            "onboard_magic_os-0.1-py3-none-any.whl", "wheels/pip-25-py3-none-any.whl"])
        info = json.load(archive.extractfile("omo-upgrade.json"))
        blob = archive.extractfile(board.NPU_ARCHIVE).read()
    assert info["format"] == 2 and info["revision"] == "dev-1"
    assert info["npu"]["version"] == VERSION
    assert info["npu"]["sha256"] == hashlib.sha256(blob).hexdigest()
    unpacked = tmp_path / "unpacked"
    unpacked.mkdir()
    with tarfile.open(fileobj=io.BytesIO(blob), mode="r:gz") as tools:
        members = tools.getmembers()
        assert sorted(member.name for member in members) == sorted([*TOOLS, "version"])
        assert all(member.isfile() and member.mtime == 0 and member.uname == "" for member in members)
        tools.extractall(unpacked)
    assert {name: (unpacked / name).read_bytes() for name in TOOLS} == TOOLS
    assert (unpacked / "version").read_text(encoding="ascii") == VERSION
    # Both scripts describe the unpacked tree the same way; the board checks a package against this.
    assert board_services.tree_sha256(unpacked) == info["npu"]["tree_sha256"] == board.tree_sha256(unpacked)
    # What the tools ship executable stays executable on the board; nothing else is.
    assert (unpacked / "compiler/bin/f2py").stat().st_mode & 0o777 == 0o755
    assert (unpacked / "lib/librknnrt.so").stat().st_mode & 0o777 == 0o644


def test_pack_refuses_a_link_among_the_npu_tools(tmp_path):
    folder = tmp_path / "npu"
    fake_tools(link=True)(folder, [], VERSION)
    with pytest.raises(ValueError, match="regular files"):
        board.pack_npu(folder, tmp_path / "npu.tar.gz", VERSION)


@pytest.mark.parametrize("platform", ["x86_64-3.10.12-2.35", "aarch64-3.13.2-2.35"])
def test_pack_refuses_the_npu_tools_for_a_board_they_are_not_built_for(monkeypatch, platform):
    monkeypatch.setattr(board, "prepare", lambda *a: pytest.fail("unexpected download"))
    monkeypatch.setattr(board, "download_npu", lambda *a: pytest.fail("unexpected NPU download"))
    monkeypatch.setattr(sys, "argv", ["install_board.py", "--pack", "x.tar", "--platform", platform,
                                      "--accelerator", "rknn"])
    with pytest.raises(SystemExit) as stopped:
        board.main()
    assert stopped.value.code == 1


def test_pack_leaves_the_npu_tools_out_of_a_revision_that_cannot_install_them(monkeypatch, tmp_path):
    # This repository's manager names the archive; a revision from before the tools rode along
    # would install OMO, drop them, and report success.
    assert board.installs_npu(Path(board_services.__file__))
    monkeypatch.setattr(board, "prepare", prepared("import sys\n"))
    monkeypatch.setattr(board, "download_npu", lambda *a: pytest.fail("unexpected NPU download"))
    monkeypatch.setattr(sys, "argv", ["install_board.py", "--pack", str(tmp_path / "omo.tar"), "--platform",
                                      "aarch64-3.10.12-2.35", "--revision", "dev-1", "--accelerator", "rknn"])
    with pytest.raises(SystemExit) as stopped:
        board.main()
    assert stopped.value.code == 1 and not (tmp_path / "omo.tar").exists()


@pytest.mark.parametrize("args", [["u@h", "--accelerator", "rknn"],
                                  ["--pack", "x", "--platform", "aarch64-3.10.12-2.35", "--accelerator", "Bad"],
                                  ["--pack", "x", "--platform", "aarch64-3.10.12-2.35", "--plugin-wheel", "x.whl"]])
def test_accelerator_names_a_pack_option_only(monkeypatch, args):
    monkeypatch.setattr(sys, "argv", ["install_board.py", *args])
    monkeypatch.setattr(subprocess, "check_output", lambda *a, **k: pytest.fail("unexpected SSH"))
    with pytest.raises(SystemExit) as stopped:
        board.main()
    assert stopped.value.code == 2


@pytest.mark.parametrize("args", [[], ["--pack", "x"], ["u@h", "--platform", "aarch64-3.10.12-2.35"],
                                  ["u@h", "--pack", "x", "--platform", "aarch64-3.10.12-2.35"],
                                  ["--pack", "x", "--platform", "aarch64"]])
def test_pack_and_first_install_are_separate(monkeypatch, args):
    monkeypatch.setattr(sys, "argv", ["install_board.py", *args])
    with pytest.raises(SystemExit) as stopped:
        board.main()
    assert stopped.value.code == 2


@pytest.mark.parametrize("spec,version,replace", [
    ("aarch64-3.8.10-2.31", "1.19.2", True),
    ("aarch64-3.8.10-2.27", "1.19.2", True),
    ("aarch64-3.8.10-2.26", "1.19.2", False),
    ("aarch64-3.10.12-2.35", "1.19.2", False),
    ("x86_64-3.8.10-2.31", "1.19.2", False),
    ("aarch64-3.8.10-2.31", "1.18.1", False),
])
def test_cpu_wheel_selection(tmp_path, monkeypatch, spec, version, replace):
    wheels = tmp_path / "wheels"
    wheels.mkdir()
    original = wheels / f"onnxruntime-{version}-cp38-cp38-manylinux_2_27_aarch64.whl"
    original.write_bytes(b"official")
    local = tmp_path / board.ORT_WHEEL
    local.write_bytes(b"patched")
    monkeypatch.setenv("OMO_ORT_WHEEL", str(local))
    monkeypatch.setattr(board, "ORT_SHA256", board.sha256(local))
    board.stage_cpu_runtime(tmp_path, board.wheel_tags(board.platform_spec(spec)))
    assert original.exists() is not replace
    assert (wheels / board.ORT_WHEEL).exists() is replace
    assert len(list(wheels.glob("*.whl"))) == 1


def test_cpu_wheel_integrity_before_replace(tmp_path, monkeypatch):
    wheels = tmp_path / "wheels"
    wheels.mkdir()
    original = wheels / "onnxruntime-1.19.2-cp38-cp38-manylinux_2_27_aarch64.whl"
    original.write_bytes(b"official")
    tags = board.wheel_tags(board.platform_spec("aarch64-3.8.10-2.31"))
    monkeypatch.setenv("OMO_ORT_WHEEL", str(tmp_path / "missing"))
    with pytest.raises(ValueError, match="Missing"):
        board.stage_cpu_runtime(tmp_path, tags)
    monkeypatch.setenv("OMO_ORT_WHEEL", "https://example.invalid/ort.whl")
    monkeypatch.setattr(board, "urlopen", lambda url, timeout: io.BytesIO(b"bad"))
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        board.stage_cpu_runtime(tmp_path, tags)
    assert list(wheels.iterdir()) == [original]


@pytest.mark.parametrize("ssh,accelerated", [(True, False), (False, False), (True, True), (False, True)])
def test_ort_wheel_in_ssh_and_pack(tmp_path, monkeypatch, ssh, accelerated):
    info = dict(LINUX, python=[3, 8], rknpu=accelerated, npu_tools="rknn 2.5.0 python 3.8")
    original = "onnxruntime-1.19.2-cp38-cp38-manylinux_2_27_aarch64.whl"
    expected = original if accelerated else board.ORT_WHEEL
    monkeypatch.delenv("OMO_ORT_WHEEL", raising=False)
    monkeypatch.setattr(board, "ORT_SHA256", hashlib.sha256(b"patched").hexdigest())

    def download(url, timeout):
        assert not accelerated
        assert url == ("https://github.com/OpenLegged/onboard-magic-os/releases/download/"
                       "ort-1.19.2-omo.1/" + board.ORT_WHEEL.replace("+", "%2B"))
        return io.BytesIO(b"patched")

    monkeypatch.setattr(board, "urlopen", download)

    def prepare(folder, tags, revision):
        prepared(HELPER)(folder, tags, revision)
        (folder / "wheels" / original).write_bytes(b"official")

    monkeypatch.setattr(board, "prepare", prepare)
    if ssh:
        staged = []

        def run(args, **kw):
            if args[0] == "scp":
                wheels = Path(kw["cwd"]) / args[-2] / "wheels"
                assert [p.name for p in wheels.glob("onnxruntime-*.whl")] == [expected]
                staged.append(board.wheelhouse_sha256(wheels))
            else:
                assert staged[0] in args[-1]

        monkeypatch.setattr(subprocess, "check_output", lambda *a, **kw: json.dumps(info))
        monkeypatch.setattr(subprocess, "run", run)
        board.install("user@host")
        assert staged
    else:
        monkeypatch.setattr(board, "download_npu", fake_tools())
        out = tmp_path / "bundle.tar"
        board.pack(out, info, accelerator="rknn" if accelerated else None)
        with tarfile.open(out) as archive:
            assert [n for n in archive.getnames() if n.startswith("wheels/onnxruntime-")] == ["wheels/" + expected]
