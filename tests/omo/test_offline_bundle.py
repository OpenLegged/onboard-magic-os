"""The local static check of an offline upgrade package, against packages install_board.py writes.

Every package here is written by install_board.write_package from wheels with a real layout
(METADATA, WHEEL, a RECORD with every file's digest), so the check is exercised on the format
the board receives. Nothing is installed, uploaded, fetched or run from a package.
"""
from __future__ import annotations

import base64
import csv
import gzip
import hashlib
import io
import json
import shutil
import subprocess
import sys
import tarfile
import zipfile
from pathlib import Path

import botlab
import pytest

from omo import _pin, manage
from scripts import board_services, install_release
from scripts import check_offline_bundle as checker
from scripts import install_board as board

AARCH64 = "aarch64-3.10.12-2.35"
MANYLINUX = "manylinux_2_17_{machine}.manylinux2014_{machine}"
# Mirrors botlab-python 0.5.0: what it needs, and what its ``runtime`` extra adds.
BOTLAB_BASE = ["numpy>=1.24", "onnxruntime>=1.18", "pyyaml>=6.0", "rfc8785<0.2,>=0.1.4",
               "websockets!=14.*,!=15.*,>=13.1"]
BOTLAB_RUNTIME = ["numpy>=1.24; extra == 'runtime'", "onnxruntime>=1.18; extra == 'runtime'",
                  "websockets!=14.*,!=15.*,>=13.1; extra == 'runtime'",
                  "mujoco<3.4,>=3.2; python_version < '3.10' and extra == 'runtime'",
                  "mujoco>=3.2; python_version >= '3.10' and extra == 'runtime'"]
# Mirrors pyproject.toml: OMO's base dependencies and its ``runtime`` extra.
OMO_REQUIREMENT = f"botlab-python @ git+{_pin.BOTLAB_URL}@{_pin.BOTLAB_TAG}"
OMO_BASE = ["pyyaml>=6.0", "rfc8785<0.2,>=0.1.4"]
OMO_RUNTIME = ["cryptography>=42; extra == 'runtime'", "pillow>=10; extra == 'runtime'",
               "numba>=0.58; extra == 'runtime'"]


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def wheel(path: Path, filename: str, *, requires=(), requires_python=None, files=None, tags=None,
          name=None, version=None) -> Path:
    """A wheel with a real layout: a package, METADATA, WHEEL and a RECORD of every file's digest."""
    parsed = checker.parse_wheel_name(filename)
    package = name or parsed["distribution"]
    dist_info = f"{filename.split('-')[0]}-{parsed['version']}.dist-info"
    files = files if files is not None else {f"{package.replace('-', '_')}/__init__.py": b"\n"}
    tags = tags or [f"{py}-{abi}-{plat}" for py in parsed["python"] for abi in parsed["abi"]
                    for plat in parsed["platform"]]
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as archive:
        for member, content in files.items():
            archive.writestr(member, content)
        metadata = f"Metadata-Version: 2.1\nName: {package}\nVersion: {version or parsed['version']}\n"
        if requires_python:
            metadata += f"Requires-Python: {requires_python}\n"
        metadata += "".join(f"Requires-Dist: {item}\n" for item in requires)
        archive.writestr(f"{dist_info}/METADATA", metadata)
        pure = parsed["abi"] == ["none"]
        archive.writestr(f"{dist_info}/WHEEL", "Wheel-Version: 1.0\nRoot-Is-Purelib: "
                          + ("true" if pure else "false") + "\n" + "".join(f"Tag: {tag}\n" for tag in tags))
        record_name = f"{dist_info}/RECORD"
        rows = []
        for info in archive.infolist():
            content = archive.read(info.filename)
            rows.append((info.filename, "sha256=" + base64.urlsafe_b64encode(
                hashlib.sha256(content).digest()).rstrip(b"=").decode(), str(len(content))))
        rows.append((record_name, "", ""))
        text = io.StringIO()
        csv.writer(text, lineterminator="\n").writerows(rows)
        archive.writestr(record_name, text.getvalue())
    return path


def botlab_sources() -> dict:
    """The installed botlab package, as the pinned wheel installs it."""
    root = Path(botlab.__file__).resolve().parent
    return {path.relative_to(root).as_posix(): path.read_bytes() for path in root.rglob("*")
            if path.is_file() and "__pycache__" not in path.parts and path.suffix in (".py", ".typed")}


class Bundle:
    """A package folder laid out as install_board.pack lays one out, before write_package."""

    def __init__(self, root: Path, minor: int = 10, machine: str = "aarch64") -> None:
        self.root, self.minor, self.machine = root, minor, machine
        self.folder = root / "package"
        (self.folder / "wheels").mkdir(parents=True)
        self.helpers()

    @property
    def platform(self) -> str:
        return f"{self.machine}-3.{self.minor}.12-2.35"

    def helpers(self, installer=None, services=None) -> None:
        installer = installer or Path(install_release.__file__).read_bytes()
        services = services or Path(board_services.__file__).read_bytes()
        (self.folder / "install_release.py").write_bytes(installer)
        (self.folder / "board_services.py").write_bytes(services)

    def omo(self, *, requirement=OMO_REQUIREMENT, pin=None, requires=None,
            filename="onboard_magic_os-0.5.0-py3-none-any.whl") -> Path:
        pin = pin if pin is not None else Path(_pin.__file__).read_bytes()
        files = {"omo/__init__.py": b"__version__ = '0.5.0'\n", "omo/_pin.py": pin}
        return wheel(self.folder / filename, filename, name="onboard-magic-os",
                     requires=[requirement, *(requires if requires is not None else OMO_BASE),
                               "botlab-python[runtime]; extra == 'runtime'", *OMO_RUNTIME], files=files)

    def botlab(self, *, version=None, sources=None, filename=None) -> Path:
        version = version or _pin.BOTLAB_VERSION
        filename = filename or f"botlab_python-{version}-py3-none-any.whl"
        sources = sources if sources is not None else botlab_sources()
        files = {f"botlab/{name}": data for name, data in sources.items()}
        files["botlab/docs/component-reference.md"] = b"# docs ride along, outside the digest\n"
        files["botlab/__pycache__/__init__.cpython-310.pyc"] = b"\x00"
        return wheel(self.folder / "wheels" / filename, filename, name="botlab-python", files=files,
                     requires=[*BOTLAB_BASE, *BOTLAB_RUNTIME])

    def add(self, filename: str, **kwargs) -> Path:
        kwargs.setdefault("requires_python", ">=3.8")
        return wheel(self.folder / "wheels" / filename, filename, **kwargs)

    def remove(self, filename: str) -> None:
        (self.folder / "wheels" / filename).unlink()

    def standard(self) -> None:
        """OMO, the pinned botlab-python and a wheelhouse pip resolves for Linux {machine} CPython 3.N."""
        self.omo()
        self.botlab()
        minor, machine, many = self.minor, self.machine, MANYLINUX.format(machine=self.machine)
        # What each package's last release for the older interpreters looks like.
        numpy = ("1.24.4", ">=3.8") if minor == 8 else ("1.26.4", ">=3.9")
        pillow = ("10.4.0", ">=3.8") if minor == 8 else ("11.1.0", ">=3.9")
        numba = {8: "0.58.1", 9: "0.60.0"}.get(minor, "0.61.0")
        crypto = ("43.0.3-cp37-abi3", ">=3.7") if minor == 8 else ("44.0.0-cp39-abi3", "!=3.9.0,!=3.9.1,>=3.7")
        mujoco = ("3.2.4", ">=3.8") if minor < 10 else ("3.3.4", ">=3.10")
        self.add("pip-25.0.1-py3-none-any.whl")
        self.add(f"numpy-{numpy[0]}-cp3{minor}-cp3{minor}-{many}.whl", requires_python=numpy[1])
        self.add(f"onnxruntime-1.19.2-cp3{minor}-cp3{minor}-manylinux_2_27_{machine}.manylinux_2_28_{machine}.whl",
                 requires=["numpy>=1.21.6"])
        self.add(f"mujoco-{mujoco[0]}-py3-none-manylinux_2_17_{machine}.whl", requires=["numpy"],
                 requires_python=mujoco[1])
        self.add(f"websockets-13.1-cp3{minor}-cp3{minor}-{many}.whl")
        self.add(f"pyyaml-6.0.2-cp3{minor}-cp3{minor}-{many}.whl")
        self.add("rfc8785-0.1.4-py3-none-any.whl")
        self.add(f"cryptography-{crypto[0]}-{many}.whl",
                 requires=["cffi>=1.12; platform_python_implementation != 'PyPy'"], requires_python=crypto[1])
        self.add(f"cffi-1.17.1-cp3{minor}-cp3{minor}-{many}.whl", requires=["pycparser"])
        self.add("pycparser-2.22-py3-none-any.whl")
        self.add(f"pillow-{pillow[0]}-cp3{minor}-cp3{minor}-{many}.whl", requires_python=pillow[1])
        # typing-extensions is the dependency a pack on newer Python drops for 3.8-3.10 boards.
        self.add(f"numba-{numba}-cp3{minor}-cp3{minor}-{many}.whl",
                 requires=["llvmlite>=0.44.0dev0,<0.45", "numpy>=1.24,<2.1",
                           "typing-extensions>=4.13.2; python_version < '3.11'"], requires_python=f">=3.{minor}")
        self.add(f"llvmlite-0.44.0-cp3{minor}-cp3{minor}-{many}.whl")
        self.add("typing_extensions-4.13.2-py3-none-any.whl")

    def write(self, name="omo.tar", *, npu=None, revision="dev-20261219") -> Path:
        out = self.root / name
        board.write_package(self.folder, out, board.platform_spec(self.platform), revision, npu)
        return out


def members(out: Path) -> dict:
    with tarfile.open(out) as archive:
        return {member.name: archive.extractfile(member).read() for member in archive}


def rewrite(out: Path, replace: dict = None, drop=(), add=None) -> None:
    """The same package with some members replaced, dropped or added, byte for byte otherwise."""
    replace, add = replace or {}, add or {}
    staged = out.with_name(out.name + ".tmp")
    with tarfile.open(out) as source, tarfile.open(staged, "w", format=tarfile.PAX_FORMAT) as target:
        for member in source:
            if member.name in drop:
                continue
            content = replace.get(member.name, source.extractfile(member).read())
            info = tarfile.TarInfo(member.name)
            info.size = len(content)
            target.addfile(info, io.BytesIO(content))
        for name, content in add.items():
            info = tarfile.TarInfo(name)
            info.size = len(content)
            target.addfile(info, io.BytesIO(content))
    staged.replace(out)


def manifest_of(out: Path) -> dict:
    return json.loads(members(out)["omo-upgrade.json"])


def statuses(report: dict) -> dict:
    return {check["id"]: check["status"] for check in report["checks"]}


def failures(report: dict) -> list:
    return [f"{check['id']}: {check['detail']}" for check in report["checks"] if check["status"] == "fail"]


def warned(report: dict) -> list:
    return [f"{check['id']}: {check['detail']}" for check in report["checks"] if check["status"] == "warn"]


def check(out: Path, platform=AARCH64, **kwargs) -> dict:
    return checker.check_package(out, platform=platform, **kwargs)


def detail(report: dict, identifier: str) -> str:
    return next(c["detail"] for c in report["checks"] if c["id"] == identifier)


def entries(report: dict, identifier: str) -> list:
    """Every check recorded under an id: ids such as wheel.portable are recorded once per wheel."""
    return [c for c in report["checks"] if c["id"] == identifier]


TOOLS = {"lib/librknnrt.so": b"\0so" * 1024, "compiler/rknn/api/librknnc.so": bytes(range(256)),
         "compiler/bin/f2py": b"#!/bin/sh\n", "runtime/rknnlite/api/rknn_lite.py": b"import os\n"}


def npu_tools(folder: Path, version="rknn 2.5.0 python 3.10", *, rknn="2.5.0", setuptools="75.8.0",
              lib=None) -> None:
    """The tree download_npu lays out, with a few files in place of its 25 000."""
    files = dict(TOOLS, **{
        "version": version.encode(),
        f"compiler/rknn_toolkit2-{rknn}.dist-info/METADATA": f"Name: rknn-toolkit2\nVersion: {rknn}\n".encode(),
        f"compiler/setuptools-{setuptools}.dist-info/METADATA": f"Name: setuptools\nVersion: {setuptools}\n".encode(),
        f"runtime/rknn_toolkit_lite2-{rknn}.dist-info/METADATA": f"Name: rknn-toolkit-lite2\nVersion: {rknn}\n".encode()})
    if lib is not None:
        files["lib/librknnrt.so"] = lib
    for name, content in files.items():
        (folder / name).parent.mkdir(parents=True, exist_ok=True)
        (folder / name).write_bytes(content)
    (folder / "compiler/bin/f2py").chmod(0o755)


@pytest.fixture(autouse=True)
def verified_npu_runtime(monkeypatch):
    """The installer's pinned librknnrt.so digest, for the fixture's stand-in."""
    monkeypatch.setattr(board, "RKNN_RUNTIME_SHA256", digest(TOOLS["lib/librknnrt.so"]))


# -- the package the installer writes ------------------------------------------------


def test_installer_package_passes_for_its_board(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    out = bundle.write()
    report = check(out)
    assert report["result"] == "pass", failures(report)
    assert report["mode"] == "local-static" and report["schema"] == 1
    assert report["package"] == {"file": "omo.tar", "size": out.stat().st_size, "sha256": digest(out.read_bytes())}
    assert report["target"] == {
        "machine": "aarch64", "python": [3, 10], "python_full_version": "3.10.12", "abi": "cp310",
        "glibc_minor": 35, "tags": board.wheel_tags(board.platform_spec(AARCH64))}
    assert report["manifest"] == manifest_of(out)
    assert len(report["wheels"]) == 1 + len(list((bundle.folder / "wheels").glob("*.whl")))
    assert all(wheel["problems"] == [] and wheel["tag"] for wheel in report["wheels"])
    numpy = next(wheel for wheel in report["wheels"] if wheel["distribution"] == "numpy")
    assert numpy["tag"] == "cp310-cp310-manylinux_2_17_aarch64" and numpy["notes"] == []
    crypto = next(wheel for wheel in report["wheels"] if wheel["distribution"] == "cryptography")
    assert crypto["tag"] == "cp39-abi3-manylinux_2_17_aarch64"
    state = statuses(report)
    for identifier in ("archive.max_size", "archive.max_files", "package.helpers", "package.manifest",
                       "platform.manifest", "package.wheel", "wheelhouse.contents", "wheelhouse.no_omo",
                       "wheelhouse.pip", "wheelhouse.botlab", "wheel.tags", "digest.wheel", "digest.wheelhouse",
                       "wheel.portable", "pin.requirement", "pin.constants", "pin.version", "pin.source",
                       "deps.closure", "deps.runtime_imports", "ort.patched"):
        assert state[identifier] == "pass", (identifier, failures(report))
    assert _pin.BOTLAB_SOURCE_SHA256 in detail(report, "pin.source")
    assert f"{len(botlab_sources())} files" in detail(report, "pin.source")
    assert "16 distributions" in detail(report, "deps.closure")
    assert "10 runtime distributions" in detail(report, "deps.runtime_imports")
    assert any("omo.upgrade" in item for item in report["not_checked"])
    assert any("web HIL" in item for item in report["not_checked"])
    assert "skip" not in state.values() and "warn" not in state.values()
    # What the board will compare the upload against, and what the installer resolved with.
    assert report["installer"]["MAX_ARCHIVE"] == manage.MAX_ARCHIVE == 512 * 1024 * 1024
    assert report["installer"]["ORT_WHEEL"] == board.ORT_WHEEL
    # The wheelhouse digest is the one install_release recomputes from the unpacked wheels.
    links = tmp_path / "links"
    links.mkdir()
    for name, content in members(out).items():
        if name.startswith("wheels/"):
            (links / name[7:]).write_bytes(content)
    own = install_release.manifest(install_release.dependencies(links))
    assert report["manifest"]["wheelhouse_sha256"] == hashlib.sha256(own.encode()).hexdigest()


def test_cli_writes_a_reproducible_report(tmp_path, capsys):
    first = Bundle(tmp_path / "a")
    first.standard()
    out = first.write()
    recorded = digest(out.read_bytes())
    report_path = tmp_path / "report.json"
    assert checker.main([str(out), "--platform", AARCH64, "--report", str(report_path),
                         "--expect-sha256", recorded]) == 0
    printed = capsys.readouterr().out
    assert "RESULT: PASS" in printed and "[pass] digest.wheelhouse" in printed
    assert "sha256 " + recorded[:16] in printed and "target: aarch64, CPython 3.10.12 (cp310), glibc 2.35" in printed
    written = report_path.read_text(encoding="utf-8")
    assert json.loads(written)["result"] == "pass"
    # Again, from another directory and under another name: every word the same but the file's own name.
    second = tmp_path / "b"
    second.mkdir()
    copy = second / "renamed.tar"
    shutil.copyfile(out, copy)
    assert checker.main([str(copy), "--platform", AARCH64, "--report", str(second / "report.json"),
                         "--expect-sha256", recorded, "--json"]) == 0
    again = (second / "report.json").read_text(encoding="utf-8")
    assert capsys.readouterr().out == again
    left, right = json.loads(written), json.loads(again)
    assert right["package"]["file"] == "renamed.tar" and left["package"]["file"] == "omo.tar"
    right["package"]["file"] = left["package"]["file"] = "same"
    assert left == right
    # A recorded digest tells a replaced package from the one that was checked.
    assert checker.main([str(copy), "--platform", AARCH64, "--expect-sha256", "0" * 64, "--json"]) == 1
    report = json.loads(capsys.readouterr().out)
    assert statuses(report)["package.sha256"] == "fail" and report["summary"]["fail"] == 1
    assert report["summary"]["pass"] == len(report["checks"]) - 1
    # The exit code is the verdict; usage errors are 2.
    for args in ([str(tmp_path / "missing.tar")], [str(copy), "--expect-sha256", "XYZ"],
                 [str(copy), "--platform", "aarch64"], [str(copy), "--platform", "armv7-3.10.12-2.35"]):
        with pytest.raises(SystemExit) as stopped:
            checker.main(args)
        assert stopped.value.code == 2


def test_without_a_platform_the_manifest_is_the_target(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    out = bundle.write()
    report = checker.check_package(out)
    assert report["result"] == "pass", failures(report)
    state = statuses(report)
    assert state["platform.manifest"] == "skip" and state["ort.patched"] == "skip"
    assert state["wheel.tags"] == "warn" and "unstated glibc" in warned(report)[0]
    assert report["target"] == {"machine": "aarch64", "python": [3, 10], "python_full_version": None,
                                "abi": "cp310", "glibc_minor": None, "tags": None}
    assert "for aarch64 with Python [3, 10]" in detail(report, "package.manifest")


def test_a_package_for_another_board_is_refused_by_name(tmp_path):
    bundle = Bundle(tmp_path, machine="x86_64")
    bundle.standard()
    out = bundle.write()
    report = check(out, platform=AARCH64)
    assert report["result"] == "fail"
    assert statuses(report)["platform.manifest"] == "fail"
    assert ("platform.manifest: this package is for x86_64 with Python [3, 10], --platform names aarch64 "
            "with Python [3, 10]") in failures(report)
    numpy = [f for f in failures(report) if f.startswith("wheel.numpy")]
    assert numpy and "is not built for aarch64" in numpy[0]
    assert statuses(report)["wheel.tags"] == "fail"
    # Its own platform still accepts it.
    assert check(out, platform=bundle.platform)["result"] == "pass"


# -- the archive, as the board's reader admits it -----------------------------------


def an_archive(tmp_path: Path, *members: tuple) -> Path:
    out = tmp_path / "hand-made.tar"
    with tarfile.open(out, "w", format=tarfile.PAX_FORMAT) as archive:
        for name, content, kind in members:
            info = tarfile.TarInfo(name)
            info.type = kind
            info.size = len(content) if kind == tarfile.REGTYPE else 0
            info.linkname = content.decode() if kind in (tarfile.SYMTYPE, tarfile.LNKTYPE) else ""
            archive.addfile(info, io.BytesIO(content) if kind == tarfile.REGTYPE else None)
    return out


REG, DIR, LINK, HARD = tarfile.REGTYPE, tarfile.DIRTYPE, tarfile.SYMTYPE, tarfile.LNKTYPE


@pytest.mark.parametrize("members, refused", [
    ([("omo-upgrade.json", b"{}", REG), ("wheels/pip-1-py3-none-any.whl", b"x", REG)], False),
    ([("ok.txt", b"a", REG), ("link", b"ok.txt", LINK)], True),
    ([("ok.txt", b"a", REG), ("hard", b"ok.txt", HARD)], True),
    ([("ok.txt", b"a", REG), ("folder", b"", DIR)], True),
    ([("ok.txt", b"a", REG), ("/etc/passwd", b"x", REG)], True),
    ([("ok.txt", b"a", REG), ("../out", b"x", REG)], True),
    ([("ok.txt", b"a", REG), ("./ok.txt", b"x", REG)], True),
    ([("ok.txt", b"a", REG), ("ok.txt", b"b", REG)], True),
    ([("a", b"a", REG), ("a/b", b"b", REG)], True),
    ([("a/b", b"b", REG), ("a", b"a", REG)], True),
    ([("back\\slash", b"x", REG)], True),
])
def test_the_board_reader_and_the_check_agree_on_every_archive(tmp_path, members, refused):
    out = an_archive(tmp_path, *members)
    files, archive, problems = checker.read_package(out)
    if archive is not None:
        archive.close()
    where = tmp_path / "unpacked"
    where.mkdir()
    stream = io.BytesIO(out.read_bytes())
    if refused:
        with pytest.raises(manage.Refused):
            manage._read_archive(stream, where)
        assert files == {} and problems, problems
    else:
        assert sorted(manage._read_archive(stream, where)) == sorted(files)
        assert problems == []


def test_file_limit_is_the_board_reader_s(tmp_path, monkeypatch):
    assert checker.MAX_FILES == manage.MAX_FILES
    out = an_archive(tmp_path, *[("omo-upgrade.json", b"{}", REG), ("install_release.py", b"", REG),
                                 ("board_services.py", b"", REG)])
    monkeypatch.setattr(checker, "MAX_FILES", 2)
    files, archive, problems = checker.read_package(out)
    assert files == {} and archive is None and problems == ["more than 2 files"]
    monkeypatch.setattr(manage, "MAX_FILES", 2)
    with pytest.raises(manage.Refused, match="more than 2 files"):
        manage._read_archive(io.BytesIO(out.read_bytes()), tmp_path / "x")


def test_not_an_archive_at_all(tmp_path):
    out = tmp_path / "omo.tar"
    out.write_bytes(b"not an archive" * 1000)
    report = check(out)
    assert report["result"] == "fail" and statuses(report)["archive.structure"] == "fail"
    assert "not an archive" in failures(report)[0] and len(report["checks"]) == 2
    truncated = tmp_path / "cut.tar"
    bundle = Bundle(tmp_path / "bundle")
    bundle.standard()
    whole = bundle.write().read_bytes()
    truncated.write_bytes(whole[: len(whole) // 2])
    report = check(truncated)
    assert report["result"] == "fail" and "not an archive" in failures(report)[0]


def test_upload_limit(tmp_path, monkeypatch):
    bundle = Bundle(tmp_path)
    bundle.standard()
    out = bundle.write()
    monkeypatch.setattr(board, "MAX_ARCHIVE", out.stat().st_size - 1)
    report = check(out)
    assert report["result"] == "fail" and statuses(report)["archive.max_size"] == "fail"
    assert "of the 1 MiB the board accepts" in failures(report)[0]
    assert statuses(report)["digest.wheel"] == "pass"  # the rest is still read


# -- the manifest ------------------------------------------------------------------


@pytest.mark.parametrize("change, message", [
    ({"format": 0}, "unsupported upgrade package format 0"),
    ({"format": "1"}, "unsupported upgrade package format '1'"),
    ({"format": 3}, "unsupported upgrade package format 3"),
    ({"revision": "dev/2026"}, "revision 'dev/2026' is not a tag name"),
    ({"revision": 5}, "revision 5 is not a tag name"),
    ({"machine": "armv7l"}, "machine 'armv7l' is not x86_64 or aarch64"),
    ({"python": [3]}, "python [3] is not [3, minor]"),
    ({"python": [3, "10"]}, "python [3, '10'] is not [3, minor]"),
    ({"python": [2, 7]}, "python [2, 7] is not [3, minor]"),
    ({"wheel": "missing.whl"}, "wheel 'missing.whl' is not in the package"),
    ({"wheel": "pip-25.0.1-py3-none-any.whl"}, "is not in the package"),
    ({"sha256": "A" * 64}, "lower-case SHA-256"),
    ({"wheelhouse_sha256": "abc"}, "lower-case SHA-256"),
    ({"npu": {"version": "rknn 2.5.0 python 3.10"}}, "format 1 package carries NPU tools"),
])
def test_manifest_defects_the_board_refuses(tmp_path, change, message):
    bundle = Bundle(tmp_path)
    bundle.standard()
    out = bundle.write()
    manifest = manifest_of(out)
    manifest.update(change)
    rewrite(out, {"omo-upgrade.json": json.dumps(manifest).encode()})
    report = check(out)
    assert report["result"] == "fail" and statuses(report)["package.manifest"] == "fail"
    assert message in " ".join(failures(report))
    assert "deps.closure" not in statuses(report)  # nothing else is read from a refused package


@pytest.mark.parametrize("field", ["format", "revision", "machine", "python", "wheel", "sha256", "wheelhouse_sha256"])
def test_manifest_lacks_a_field(tmp_path, field):
    bundle = Bundle(tmp_path)
    bundle.standard()
    out = bundle.write()
    manifest = manifest_of(out)
    del manifest[field]
    rewrite(out, {"omo-upgrade.json": json.dumps(manifest).encode()})
    report = check(out)
    assert statuses(report)["package.manifest"] == "fail" and f"lacks '{field}'" in failures(report)[0]


def test_manifest_must_be_json(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    out = bundle.write()
    rewrite(out, {"omo-upgrade.json": b"{not json"})
    report = check(out)
    assert "is not JSON" in " ".join(failures(report)) and statuses(report)["package.helpers"] == "pass"
    rewrite(out, {"omo-upgrade.json": b"[]"})
    assert "is not an object" in " ".join(failures(check(out)))


def test_helpers_must_be_in_the_package(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    out = bundle.write()
    rewrite(out, drop=["board_services.py"])
    report = check(out)
    assert statuses(report)["package.helpers"] == "fail" and "missing board_services.py" in failures(report)[0]
    assert len(report["checks"]) == 4


def test_format_2_needs_its_tools_described(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    folder = tmp_path / "npu"
    npu_tools(folder)
    npu = board.pack_npu(folder, bundle.folder / board.NPU_ARCHIVE, "rknn 2.5.0 python 3.10")
    out = bundle.write(npu=npu)
    manifest = manifest_of(out)
    assert manifest["format"] == 2 and set(manifest["npu"]) == {"accelerator", "version", "sha256", "tree_sha256"}
    for npu_field in ({"version": ""}, {"sha256": "0" * 63}, {"tree_sha256": None}, {"accelerator": "Bad"},
                      {"accelerator": None}):
        broken = dict(manifest, npu={**manifest["npu"], **npu_field})
        rewrite(out, {"omo-upgrade.json": json.dumps(broken).encode()})
        assert statuses(check(out))["package.manifest"] == "fail", npu_field
    rewrite(out, {"omo-upgrade.json": json.dumps(manifest).encode()})
    # A format-2 manifest without the archive it names is refused by name.
    rewrite(out, drop=[board.NPU_ARCHIVE])
    report = check(out)
    assert statuses(report)["package.manifest"] == "fail" and "format 2 must describe" in failures(report)[0]


# -- digests -----------------------------------------------------------------------


def test_every_digest_is_recomputed_from_the_package(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    out = bundle.write()
    content = members(out)
    omo = "onboard_magic_os-0.5.0-py3-none-any.whl"
    cffi = "wheels/cffi-1.17.1-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl"
    # Trailing bytes after the zip: every entry still whole, only the digest moved.
    rewrite(out, {cffi: content[cffi] + b"\0"})
    report = check(out)
    state = statuses(report)
    assert state["digest.wheel"] == "pass" and state["digest.wheelhouse"] == "fail" and state["pin.source"] == "pass"
    assert "the wheelhouse digests to" in failures(report)[0]
    assert "differs from RECORD" not in " ".join(failures(report))
    # A changed entry inside the wheel: the digest moves and RECORD says so too.
    buffer = io.BytesIO()
    with zipfile.ZipFile(io.BytesIO(content[cffi])) as source, zipfile.ZipFile(buffer, "w") as target:
        for name in source.namelist():
            target.writestr(name, b"edited" if name == "cffi/__init__.py" else source.read(name))
    rewrite(out, {cffi: buffer.getvalue()})
    report = check(out)
    state = statuses(report)
    assert state["digest.wheelhouse"] == "fail"
    assert "cffi/__init__.py differs from RECORD" in " ".join(failures(report))
    rewrite(out, {cffi: content[cffi], omo: content[omo] + b"\0"})
    report = check(out)
    state = statuses(report)
    assert state["digest.wheel"] == "fail" and "the manifest says" in failures(report)[0]
    assert state["digest.wheelhouse"] == "pass"


# -- platform, ABI and glibc of every wheel -------------------------------------------


@pytest.mark.parametrize("filename, verdict", [
    ("numpy-1.26.4-cp311-cp311-manylinux_2_17_aarch64.whl", "is not an ABI the board's CPython 3.10 loads"),
    ("numpy-1.26.4-cp39-cp39-manylinux_2_17_aarch64.whl", "is not an ABI the board's CPython 3.10 loads"),
    ("numpy-1.26.4-cp310-cp310-manylinux_2_36_aarch64.whl", "needs glibc 2.36, the board has 2.35"),
    ("numpy-1.26.4-cp310-cp310-manylinux_2_35_aarch64.whl", None),
    ("numpy-1.26.4-cp310-cp310-manylinux2014_aarch64.whl", None),
    ("numpy-1.26.4-cp310-cp310-manylinux_2_17_x86_64.whl", "is not built for aarch64"),
    ("numpy-1.26.4-cp310-cp310-musllinux_1_2_aarch64.whl", "musl libc, the board has glibc"),
    ("numpy-1.26.4-cp310-cp310-linux_aarch64.whl", "declares no glibc"),
    ("numpy-1.26.4-cp310-cp310-win_amd64.whl", "is not built for aarch64"),
    ("numpy-1.26.4-cp310-cp310-manylinux_2_17_aarch64.manylinux_2_36_aarch64.whl", None),
    ("numpy-1.26.4-cp310-cp310-manylinux_2_36_aarch64.manylinux_2_17_aarch64.whl", None),
])
def test_binary_wheel_tags(tmp_path, filename, verdict):
    bundle = Bundle(tmp_path)
    bundle.standard()
    bundle.remove("numpy-1.26.4-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl")
    bundle.add(filename, requires_python=">=3.9")
    report = check(bundle.write())
    state = statuses(report)
    entry = next(w for w in report["wheels"] if w["distribution"] == "numpy")
    if verdict is None:
        assert report["result"] == "pass", failures(report)
        assert state["wheel.tags"] == "pass" and entry["notes"] == []
        assert entry["tag"].startswith("cp310-cp310-manylinux") and entry["tag"][12:] in filename
        return
    if verdict == "declares no glibc":
        # pip on the board loads a linux_ wheel; only the glibc claim is missing, said as a warning.
        assert report["result"] == "pass", failures(report)
        assert state["wheel.tags"] == "warn" and entry["tag"] == "cp310-cp310-linux_aarch64"
        assert entry["notes"] == ["linux_aarch64 declares no glibc"]
        return
    assert report["result"] == "fail" and state["wheel.tags"] == "fail"
    assert verdict in " ".join(failures(report)), failures(report)
    assert entry["tag"] == "" and verdict in entry["problems"][0]


@pytest.mark.parametrize("python, verdict", [
    ("py3", None), ("py310", None), ("py39", None), ("py311", "is not a pure wheel"), ("py2.py3", None),
    ("cp310", None), ("cp39", "is not a pure wheel"), ("py3.cp310", None), ("py310.py39", None),
    ("py3.py311", None),
])
def test_pure_wheel_python_tags(tmp_path, python, verdict):
    bundle = Bundle(tmp_path)
    bundle.standard()
    name = f"rfc8785-0.1.4-{python}-none-any.whl"
    bundle.remove("rfc8785-0.1.4-py3-none-any.whl")
    bundle.add(name)
    report = check(bundle.write())
    if verdict is None:
        assert report["result"] == "pass", failures(report)
        return
    assert statuses(report)["wheel.tags"] == "fail" and verdict in " ".join(failures(report))


@pytest.mark.parametrize("abi, python, verdict", [
    ("abi3", "cp39", None), ("abi3", "cp310", None), ("abi3", "cp311", "is not a stable-ABI tag"),
    ("abi3", "py3", "is not a stable-ABI tag"), ("cp38", "cp38", "is not an ABI the board's CPython 3.10 loads"),
    ("none", "cp310", None), ("cp310", "py3", "is not the board's CPython 3.10 ABI"),
])
def test_abi_tags(tmp_path, abi, python, verdict):
    bundle = Bundle(tmp_path)
    bundle.standard()
    name = f"pyyaml-6.0-{python}-{abi}-manylinux_2_17_aarch64.whl"
    bundle.remove("pyyaml-6.0.2-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl")
    wheel(bundle.folder / "wheels" / name, name, name="pyyaml", requires_python=">=3.8")
    report = check(bundle.write())
    if verdict is None:
        assert report["result"] == "pass", failures(report)
        return
    assert statuses(report)["wheel.tags"] == "fail" and verdict in " ".join(failures(report))


def test_wheel_layout_must_be_whole(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    path = bundle.folder / "wheels" / "pycparser-2.22-py3-none-any.whl"
    with zipfile.ZipFile(path) as archive:
        everything = {name: archive.read(name) for name in archive.namelist()}
    files = {name: content for name, content in everything.items() if ".dist-info/" not in name}
    # A file RECORD does not list.
    with zipfile.ZipFile(path, "w") as archive:
        for name, content in {**everything, "pycparser/stray.py": b"x"}.items():
            archive.writestr(name, content)
    report = check(bundle.write())
    assert "files not in RECORD: pycparser/stray.py" in " ".join(failures(report))
    # A file that no longer matches its RECORD hash.
    with zipfile.ZipFile(path, "w") as archive:
        for name, content in {**everything, "pycparser/__init__.py": b"changed"}.items():
            archive.writestr(name, content)
    report = check(bundle.write())
    assert "pycparser/__init__.py differs from RECORD" in " ".join(failures(report))
    # A WHEEL file whose tags differ from the file name's.
    wheel(path, path.name, name="pycparser", files=files, tags=["py3-none-linux_aarch64"])
    assert "WHEEL declares ['py3-none-linux_aarch64']" in " ".join(failures(check(bundle.write())))
    # A renamed wheel.
    wheel(path, path.name, name="pycparser", files=files)
    data = path.read_bytes()
    path.unlink()
    (bundle.folder / "wheels" / "pycparser-2.23-py3-none-any.whl").write_bytes(data)
    assert "METADATA version 2.22 differs from the file name" in " ".join(failures(check(bundle.write())))
    (bundle.folder / "wheels" / "pycparser-2.23-py3-none-any.whl").unlink()
    (bundle.folder / "wheels" / "pycparser-2.22-py3-none-any.whl").write_bytes(b"PK\x03\x04 truncated")
    assert "unreadable wheel" in " ".join(failures(check(bundle.write())))


def test_wheelhouse_must_hold_one_pip_one_botlab_and_no_omo(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    out = bundle.write()
    content = members(out)
    pip, botlab = "wheels/pip-25.0.1-py3-none-any.whl", "wheels/botlab_python-0.5.0-py3-none-any.whl"
    omo = "onboard_magic_os-0.5.0-py3-none-any.whl"
    rewrite(out, drop=[pip])
    report = check(out)
    assert statuses(report)["wheelhouse.pip"] == "fail" and "0 pip wheels" in " ".join(failures(report))
    rewrite(out, add={pip: content[pip], "wheels/pip-25.1.0-py3-none-any.whl": content[pip].replace(b"25.0.1", b"25.1.0")})
    report = check(out)
    assert statuses(report)["wheelhouse.pip"] == "fail" and "two wheels provide pip" in " ".join(failures(report))
    rewrite(out, drop=["wheels/pip-25.1.0-py3-none-any.whl", botlab])
    report = check(out)
    assert statuses(report)["wheelhouse.botlab"] == "fail" and "0 botlab-python wheels" in " ".join(failures(report))
    assert "pin.version" not in statuses(report)
    rewrite(out, add={botlab: content[botlab], "wheels/" + omo: content[omo], "wheels/README.txt": b"stray",
                      "wheels/nested/x.whl": b"x"})
    report = check(out)
    assert statuses(report)["wheelhouse.no_omo"] == "fail" and "must not be in the wheelhouse" in " ".join(
        failures(report))
    assert statuses(report)["wheelhouse.contents"] == "fail" and "must lie directly under wheels/" in " ".join(
        failures(report))
    rewrite(out, drop=["wheels/" + omo, "wheels/nested/x.whl"])
    report = check(out)
    assert statuses(report)["wheelhouse.contents"] == "warn" and "README.txt" in warned(report)[0]


def test_one_omo_wheel_named_by_the_manifest(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    out = bundle.write()
    content = members(out)
    rewrite(out, add={"onboard_magic_os-0.6.0-py3-none-any.whl": content["onboard_magic_os-0.5.0-py3-none-any.whl"]})
    report = check(out)
    assert statuses(report)["package.wheel"] == "fail" and "expected exactly" in " ".join(failures(report))
    assert statuses(report)["pin.source"] == "pass"  # the manifest's wheel is still the one checked


# -- dependencies ------------------------------------------------------------------


def test_dependency_closure_in_the_board_s_environment(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    bundle.remove("cffi-1.17.1-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl")
    report = check(bundle.write())
    assert "onboard-magic-os requires cryptography>=42" not in " ".join(failures(report))
    assert ("deps.closure: cryptography-44.0.0-cp39-abi3-manylinux_2_17_aarch64.manylinux2014_aarch64.whl requires "
            "cffi>=1.12; platform_python_implementation != 'PyPy'; no wheel in the wheelhouse provides cffi"
            ) in failures(report)
    assert statuses(report)["deps.closure"] == "fail"


def test_markers_are_evaluated_for_the_board_not_this_computer(tmp_path):
    # numba needs typing-extensions on Python < 3.11: a pack on a newer interpreter drops it, as the
    # installer's own comment says. For 3.10 the closure fails; for 3.11 it does not.
    for minor, verdict in ((10, "fail"), (11, "pass")):
        bundle = Bundle(tmp_path / f"py{minor}", minor=minor)
        bundle.standard()
        bundle.remove("typing_extensions-4.13.2-py3-none-any.whl")
        report = check(bundle.write(), platform=bundle.platform)
        assert report["result"] == verdict, (minor, failures(report))
        if verdict == "fail":
            assert "numba-0.61.0-cp310" in failures(report)[0] and "typing-extensions>=4.13.2" in failures(report)[0]
    # A dependency for another machine is not missed, and one for this machine is.
    bundle = Bundle(tmp_path / "machines")
    bundle.standard()
    name = "numpy-1.26.4-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl"
    bundle.remove(name)
    bundle.add(name, requires_python=">=3.9",
               requires=["tensorrt; platform_machine == 'x86_64'", "cudnn; platform_machine == 'aarch64'"])
    report = check(bundle.write())
    assert "tensorrt" not in " ".join(failures(report))
    assert "requires cudnn; platform_machine == 'aarch64'; no wheel in the wheelhouse provides cudnn" in " ".join(
        failures(report))


def test_versions_prereleases_and_unused_wheels(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    old = "cryptography-44.0.0-cp39-abi3-manylinux_2_17_aarch64.manylinux2014_aarch64.whl"
    bundle.remove(old)
    bundle.add(old.replace("44.0.0", "41.0.0"), requires=["cffi>=1.12; platform_python_implementation != 'PyPy'"])
    report = check(bundle.write())
    assert ("onboard-magic-os requires cryptography>=42; extra == 'runtime'; the wheelhouse has "
            "cryptography-41.0.0-cp39-abi3-manylinux_2_17_aarch64.manylinux2014_aarch64.whl") in " ".join(
        failures(report))
    bundle = Bundle(tmp_path / "pre")
    bundle.standard()
    pillow = "pillow-11.1.0-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl"
    bundle.remove(pillow)
    bundle.add(pillow.replace("11.1.0", "11.2.0b1"), requires_python=">=3.9")
    report = check(bundle.write())
    assert report["result"] == "pass", failures(report)
    assert "pillow-11.2.0b1-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl is a prerelease that onboard-magic-os's requirement does not name" in warned(report)[0]
    bundle = Bundle(tmp_path / "excluded")
    bundle.standard()
    websockets = "websockets-13.1-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl"
    bundle.remove(websockets)
    bundle.add(websockets.replace("13.1", "14.1"))
    report = check(bundle.write())
    assert ("botlab_python-0.5.0-py3-none-any.whl requires websockets!=14.*,!=15.*,>=13.1; the wheelhouse has "
            "websockets-14.1-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl") in " ".join(
        failures(report))
    bundle = Bundle(tmp_path / "unused")
    bundle.standard()
    bundle.add("setuptools-75.8.0-py3-none-any.whl")
    report = check(bundle.write())
    assert report["result"] == "pass", failures(report)
    assert "deps.unused: no installed requirement names: setuptools-75.8.0-py3-none-any.whl" == warned(report)[0]


def test_two_versions_of_one_distribution_and_url_requirements(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    bundle.add("pycparser-2.21-py3-none-any.whl")
    report = check(bundle.write())
    assert "two wheels provide pycparser: pycparser-2.21-py3-none-any.whl, pycparser-2.22-py3-none-any.whl" in " ".join(
        failures(report))
    bundle = Bundle(tmp_path / "url")
    bundle.standard()
    cffi = "cffi-1.17.1-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl"
    bundle.remove(cffi)
    bundle.add(cffi, requires=["pycparser @ https://example.invalid/pycparser-2.22-py3-none-any.whl"])
    report = check(bundle.write())
    assert "an offline install cannot fetch https://example.invalid/pycparser-2.22-py3-none-any.whl" in " ".join(
        failures(report))


def test_requires_python_follows_the_board(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    name = "llvmlite-0.44.0-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl"
    bundle.remove(name)
    bundle.add(name, requires_python=">=3.11")
    report = check(bundle.write())
    assert "Requires-Python >=3.11, the board has 3.10.12" in " ".join(failures(report))
    assert statuses(report)["wheel." + name + ".requires_python"] == "fail"
    # A patch-level exclusion, as cryptography has for 3.9.0, is read for the board's patch level.
    bundle = Bundle(tmp_path / "patch", minor=9)
    bundle.standard()
    report = check(bundle.write(), platform=bundle.platform.replace("3.9.12", "3.9.0"))
    assert "Requires-Python !=3.9.0,!=3.9.1,>=3.7, the board has 3.9.0" in " ".join(failures(report))
    report = check(bundle.write(), platform=bundle.platform.replace("3.9.12", "3.9.2"))
    assert report["result"] == "pass", failures(report)


def test_what_the_board_imports_after_the_install(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    for name in ("pillow-11.1.0-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl",
                 "llvmlite-0.44.0-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl",
                 "websockets-13.1-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl"):
        bundle.remove(name)
    report = check(bundle.write())
    assert "no wheel provides pillow (imported as PIL), websockets (imported as websockets)" in " ".join(
        failures(report))
    assert statuses(report)["deps.runtime_imports"] == "fail"


def test_markers_on_the_board_s_own_values_are_reported(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    name = "pycparser-2.22-py3-none-any.whl"
    bundle.remove(name)
    bundle.add(name, requires=["setuptools; platform_release >= '5.15'"])
    bundle.add("setuptools-75.8.0-py3-none-any.whl")
    report = check(bundle.write())
    assert report["result"] == "pass", failures(report)
    assert warned(report) == ["deps.notes: pycparser-2.22-py3-none-any.whl: setuptools; platform_release >= '5.15' "
                              "depends on the board's platform_release and is in the wheelhouse"]
    bundle.remove("setuptools-75.8.0-py3-none-any.whl")
    report = check(bundle.write())
    assert report["result"] == "pass", failures(report)
    assert "is NOT in the wheelhouse" in warned(report)[0]


# -- the pinned botlab-python build ---------------------------------------------------


def test_source_digest_is_the_pin_s(tmp_path):
    root = Path(botlab.__file__).resolve().parent
    assert checker.source_digest(botlab_sources()) == _pin.BOTLAB_SOURCE_SHA256 == _pin.source_sha256(root)
    tree = tmp_path / "botlab"
    names = ("__init__.py", "hil/__init__.py", "hil/gateway.py", "py.typed")
    for name in (*names, "docs/reference.md", "__pycache__/__init__.cpython-310.pyc"):
        (tree / name).parent.mkdir(parents=True, exist_ok=True)
        (tree / name).write_bytes(b"# " + name.encode())
    files = {name: (tree / name).read_bytes() for name in names}
    assert checker.source_digest(files) == _pin.source_sha256(tree)


@pytest.mark.parametrize("damage, identifier, message", [
    ("source", "pin.source", "the botlab wheel's sources digest to"),
    ("version", "pin.version", "is version 0.4.1, the pin says " + _pin.BOTLAB_VERSION),
    ("tag", "pin.requirement", "omo/_pin.py names"),
    ("commit", "pin.requirement", "omo/_pin.py names"),
    ("no-pin", "pin.constants", "omo/_pin.py lacks BOTLAB_URL"),
    ("binary", "wheel.portable", "onboard_magic_os-0.5.0-cp310-cp310-manylinux_2_17_aarch64.whl is not py3-none-any"),
    ("botlab-binary", "wheel.portable", "botlab_python-0.5.0-cp310-cp310-manylinux_2_17_aarch64.whl is not py3-none-any"),
])
def test_botlab_python_must_be_the_pinned_build(tmp_path, damage, identifier, message):
    bundle = Bundle(tmp_path)
    pin = Path(_pin.__file__).read_bytes()
    requirement, omo_name = OMO_REQUIREMENT, "onboard_magic_os-0.5.0-py3-none-any.whl"
    botlab_options = {}
    if damage == "source":
        sources = botlab_sources()
        first = sorted(sources)[0]
        botlab_options["sources"] = {**sources, first: sources[first] + b"\n# a local edit\n"}
    elif damage == "version":
        botlab_options["version"] = "0.4.1"
    elif damage == "tag":
        pin = pin.replace(_pin.BOTLAB_TAG.encode(), b"0" * 40)
    elif damage == "commit":
        requirement = f"botlab-python @ git+{_pin.BOTLAB_URL}@{'b' * 40}"
    elif damage == "no-pin":
        pin = b"BOTLAB_TAG = 'x'\n"
    elif damage == "binary":
        omo_name = "onboard_magic_os-0.5.0-cp310-cp310-manylinux_2_17_aarch64.whl"
    elif damage == "botlab-binary":
        botlab_options["filename"] = f"botlab_python-{_pin.BOTLAB_VERSION}-cp310-cp310-manylinux_2_17_aarch64.whl"
    bundle.omo(requirement=requirement, pin=pin, filename=omo_name)
    bundle.botlab(**botlab_options)
    bundle.add("pip-25.0.1-py3-none-any.whl")
    report = check(bundle.write())
    failed = [c for c in entries(report, identifier) if c["status"] == "fail"]
    assert failed and message in failed[0]["detail"], failures(report)


def test_omo_metadata_must_pin_botlab_python(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    (bundle.folder / "onboard_magic_os-0.5.0-py3-none-any.whl").unlink()
    bundle.omo(requirement="botlab-python>=0.4.1")
    report = check(bundle.write())
    assert "must pin exactly one botlab-python tag or commit" in " ".join(failures(report))
    assert statuses(report)["pin.requirement"] == "fail"
    # The pinned tag and the commit it points to are both accepted, as install_board.botlab_source does.
    bundle = Bundle(tmp_path / "commit")
    bundle.standard()
    (bundle.folder / "onboard_magic_os-0.5.0-py3-none-any.whl").unlink()
    bundle.omo(requirement=f"botlab-python @ git+{_pin.BOTLAB_URL}.git@{_pin.BOTLAB_COMMIT}")
    report = check(bundle.write())
    assert report["result"] == "pass", failures(report)
    assert "git+" + _pin.BOTLAB_URL + "@" + _pin.BOTLAB_COMMIT == detail(report, "pin.requirement")


# -- the ONNX Runtime fix for CPython 3.8 on aarch64 ------------------------------------


OFFICIAL = "onnxruntime-1.19.2-cp38-cp38-manylinux_2_27_aarch64.manylinux_2_28_aarch64.whl"


def ort_bundle(root: Path, minor: int, machine: str, ort: str) -> Bundle:
    bundle = Bundle(root, minor=minor, machine=machine)
    bundle.standard()
    for path in (bundle.folder / "wheels").glob("onnxruntime-*.whl"):
        path.unlink()
    bundle.add(ort, requires=["numpy>=1.21.6"])
    return bundle


@pytest.mark.parametrize("platform_, minor, machine, ort, verdict", [
    ("aarch64-3.8.10-2.31", 8, "aarch64", OFFICIAL, "fail"),
    ("aarch64-3.8.10-2.27", 8, "aarch64", OFFICIAL, "fail"),
    ("aarch64-3.8.10-2.26", 8, "aarch64", OFFICIAL, "keep-unfit"),
    ("x86_64-3.8.10-2.31", 8, "x86_64", OFFICIAL.replace("aarch64", "x86_64"), "keep"),
    ("aarch64-3.8.10-2.31", 8, "aarch64", "onnxruntime-1.20.1-cp38-cp38-manylinux_2_27_aarch64.manylinux_2_28_aarch64.whl", "keep"),
    ("aarch64-3.10.12-2.35", 10, "aarch64", OFFICIAL.replace("cp38", "cp310"), "keep"),
    ("aarch64-3.8.10-2.31", 8, "aarch64", board.ORT_WHEEL, "pass"),
])
def test_ort_fix_for_cpython_38_on_aarch64(tmp_path, monkeypatch, platform_, minor, machine, ort, verdict):
    bundle = ort_bundle(tmp_path / platform_, minor, machine, ort)
    if ort == board.ORT_WHEEL:
        monkeypatch.setattr(board, "ORT_SHA256", digest((bundle.folder / "wheels" / ort).read_bytes()))
    report = check(bundle.write(), platform=platform_)
    state = statuses(report)
    if verdict == "fail":
        assert state["ort.patched"] == "fail" and "the installer replaces it with " + board.ORT_WHEEL in " ".join(
            failures(report))
    elif verdict == "keep-unfit":
        # Below glibc 2.27 the installer leaves the resolution alone, and the wheel itself does not fit.
        assert state["ort.patched"] == "pass" and state["wheel.tags"] == "fail"
        assert ("manylinux_2_27_aarch64 needs glibc 2.27, the board has 2.26; manylinux_2_28_aarch64 needs "
                "glibc 2.28, the board has 2.26") in " ".join(failures(report))
    else:
        assert state["ort.patched"] == "pass" and report["result"] == "pass", (platform_, failures(report))
        if verdict == "keep":
            assert ("keeps the resolved onnxruntime" in detail(report, "ort.patched")
                    or "nothing to replace" in detail(report, "ort.patched"))
        else:
            assert board.ORT_WHEEL in detail(report, "ort.patched")


def test_ort_patched_wheel_must_be_the_verified_build(tmp_path, monkeypatch):
    bundle = ort_bundle(tmp_path, 8, "aarch64", board.ORT_WHEEL)
    monkeypatch.setattr(board, "ORT_SHA256", "f" * 64)
    report = check(bundle.write(), platform=bundle.platform)
    assert statuses(report)["ort.patched"] == "fail" and "digests to" in " ".join(failures(report))


# -- the Rockchip NPU tools -----------------------------------------------------------


def npu_bundle(root: Path, *, python="3.10", **tools) -> tuple:
    bundle = Bundle(root, minor=int(python.split(".")[1]))
    bundle.standard()
    folder = root / "npu"
    npu_tools(folder, version=f"rknn 2.5.0 python {python}", **tools)
    return bundle, folder


def test_npu_tools_as_one_checked_file(tmp_path):
    bundle, folder = npu_bundle(tmp_path)
    npu = board.pack_npu(folder, bundle.folder / board.NPU_ARCHIVE, "rknn 2.5.0 python 3.10")
    out = bundle.write(npu=npu)
    report = check(out)
    assert report["result"] == "pass", failures(report)
    state = statuses(report)
    for identifier in ("npu.archive", "npu.sha256", "npu.tree", "npu.version", "npu.installer", "npu.rknn",
                       "npu.plugin"):
        assert (identifier in state) == (identifier != "npu.plugin"), (identifier, failures(report))
        if identifier in state:
            assert state[identifier] == "pass", (identifier, failures(report))
    assert report["npu"]["sha256"] == npu["sha256"] and report["npu"]["tree_sha256"] == npu["tree_sha256"]
    assert report["npu"]["version"] == "rknn 2.5.0 python 3.10" and report["npu"]["files"] == 8
    assert report["npu"]["metadata"] == {"compiler/rknn-toolkit2": "2.5.0", "compiler/setuptools": "75.8.0",
                                         "runtime/rknn-toolkit-lite2": "2.5.0"}
    assert state["ort.patched"] == "skip" and "decided only for a format-1" in detail(report, "ort.patched")
    # The board's installer reads the same digests from what it unpacked.
    unpacked = tmp_path / "unpacked"
    unpacked.mkdir()
    with tarfile.open(bundle.folder / board.NPU_ARCHIVE, "r:gz") as tools:
        tools.extractall(unpacked)
    assert board_services.tree_sha256(unpacked) == report["npu"]["tree_sha256"] == npu["tree_sha256"]


@pytest.mark.parametrize("tools, message", [
    ({"lib": b"replaced"}, "lib/librknnrt.so digests to"),
    ({"rknn": "2.4.0"}, "carries rknn-toolkit2 2.4.0"),
    ({"setuptools": "80.0.0"}, "setuptools 80.0.0"),
])
def test_npu_tools_must_be_the_verified_ones(tmp_path, tools, message):
    bundle, folder = npu_bundle(tmp_path, **tools)
    npu = board.pack_npu(folder, bundle.folder / board.NPU_ARCHIVE, "rknn 2.5.0 python 3.10")
    report = check(bundle.write(npu=npu))
    assert statuses(report)["npu.rknn"] == "fail" and message in " ".join(failures(report))


def test_npu_tools_must_match_their_manifest(tmp_path):
    bundle, folder = npu_bundle(tmp_path)
    npu = board.pack_npu(folder, bundle.folder / board.NPU_ARCHIVE, "rknn 2.4.0 python 3.10")
    out = bundle.write(npu=npu)
    report = check(out)
    assert statuses(report)["npu.version"] == "fail"
    assert "manifest 'rknn 2.4.0 python 3.10', version file 'rknn 2.5.0 python 3.10', install_board.py packs " \
        "'rknn 2.5.0 python 3.10'" in " ".join(failures(report))
    npu = board.pack_npu(folder, bundle.folder / board.NPU_ARCHIVE, "rknn 2.5.0 python 3.10")
    out = bundle.write(npu=npu)
    assert check(out)["result"] == "pass"
    good = members(out)[board.NPU_ARCHIVE]
    # A complete tar payload with a missing gzip trailer must still be rejected.
    for damaged in (good[:-8], good[:20] + bytes([good[20] ^ 0xFF]) + good[21:]):
        rewrite(out, {board.NPU_ARCHIVE: damaged})
        report = check(out)
        assert statuses(report)["npu.archive"] == "fail"
        assert "unreadable NPU archive" in " ".join(failures(report))
    # Entries the board refuses: a link among the tools, a way out of the folder.
    buffer = io.BytesIO()
    with gzip.GzipFile(fileobj=buffer, mode="wb", mtime=0) as packed, tarfile.open(fileobj=packed, mode="w|") as tar:
        data = b"rknn 2.5.0 python 3.10"
        info = tarfile.TarInfo("version")
        info.size = len(data)
        tar.addfile(info, io.BytesIO(data))
        link = tarfile.TarInfo("lib/link")
        link.type, link.linkname = tarfile.SYMTYPE, "librknnrt.so"
        tar.addfile(link)
        outside = tarfile.TarInfo("../outside")
        outside.size = 1
        tar.addfile(outside, io.BytesIO(b"x"))
    rewrite(out, {board.NPU_ARCHIVE: buffer.getvalue()})
    report = check(out)
    assert statuses(report)["npu.archive"] == "fail"
    assert "unexpected entry: 'lib/link'" in " ".join(failures(report))
    assert "unexpected entry: '../outside'" in " ".join(failures(report))
    rewrite(out, {board.NPU_ARCHIVE: good})
    assert check(out)["result"] == "pass"


def test_npu_package_the_installer_would_not_make(tmp_path):
    # The package's own board_services.py must be able to install the tools (install_board.installs_npu).
    bundle, folder = npu_bundle(tmp_path)
    bundle.helpers(services=b"import sys\n")
    npu = board.pack_npu(folder, bundle.folder / board.NPU_ARCHIVE, "rknn 2.5.0 python 3.10")
    report = check(bundle.write(npu=npu))
    assert statuses(report)["npu.installer"] == "fail" and "cannot install the NPU tools" in " ".join(
        failures(report))
    # The Rockchip tools are built for Python 3.8 to 3.12.
    bundle, folder = npu_bundle(tmp_path / "py313", python="3.13")
    npu = board.pack_npu(folder, bundle.folder / board.NPU_ARCHIVE, "rknn 2.5.0 python 3.13")
    report = check(bundle.write(npu=npu), platform=bundle.platform)
    assert statuses(report)["npu.rknn"] == "fail" and "Python 3.8 to 3.12, not aarch64 with Python 3.13" in " ".join(
        failures(report))


def test_accelerator_plugins_in_a_format_2_package(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    tools = tmp_path / "npu"
    (tools / "wheels").mkdir(parents=True)
    name = "onnxruntime_gpu-1.19.2-cp310-cp310-manylinux_2_17_aarch64.whl"
    wheel(tools / "wheels" / name, name, name="onnxruntime-gpu")
    (tools / "version").write_text("tensorrt aarch64 python 3.10", encoding="ascii")
    npu = board.pack_npu(tools, bundle.folder / board.NPU_ARCHIVE, "tensorrt aarch64 python 3.10",
                         accelerator="tensorrt")
    report = check(bundle.write(npu=npu))
    assert report["result"] == "pass", failures(report)
    assert "npu.rknn" not in statuses(report)
    assert "tensorrt: onnxruntime_gpu" in detail(report, "npu.plugin")
    assert report["npu"]["accelerator"] == "tensorrt"
    # A package whose manifest names one accelerator and whose plugins.json names another.
    (tools / "plugins.json").write_text(json.dumps({"accelerator": "qnn", "wheels": []}), encoding="utf-8")
    npu = board.pack_npu(tools, bundle.folder / board.NPU_ARCHIVE, "tensorrt aarch64 python 3.10",
                         accelerator="tensorrt")
    report = check(bundle.write(npu=npu))
    assert statuses(report)["npu.plugin"] == "fail" and "plugins.json names 'qnn'" in " ".join(failures(report))


# -- the Huixi R1 plugin -----------------------------------------------------------------


R1_PLUGIN = "omo_huixi_r1-0.1.0-py3-none-linux_aarch64.whl"


def test_huixi_plugin_rides_in_the_release_wheelhouse(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    bundle.add(R1_PLUGIN, requires=["numpy"])
    report = check(bundle.write())
    assert report["result"] == "pass", failures(report)
    assert statuses(report)["huixi.installer"] == "pass" and statuses(report)["huixi.platform"] == "pass"
    plugin = next(w for w in report["wheels"] if w["distribution"] == "omo-huixi-r1")
    assert plugin["tag"] == "py3-none-linux_aarch64" and plugin["notes"] == ["linux_aarch64 declares no glibc"]
    # An installer from a revision that would leave the plugin unused.
    bundle.helpers(installer=b"import sys\n")
    report = check(bundle.write())
    assert statuses(report)["huixi.installer"] == "fail" and "cannot install the Huixi R1 plugin" in " ".join(
        failures(report))
    # install_release installs the plugin beside OMO, so its own requirement must resolve too.
    bundle.helpers()
    bundle.remove("numpy-1.26.4-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl")
    report = check(bundle.write())
    assert "requires numpy; no wheel in the wheelhouse provides numpy" in " ".join(failures(report))


def test_huixi_plugin_is_for_aarch64_only(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    (bundle.folder / "wheels" / R1_PLUGIN.replace("aarch64", "x86_64")).write_bytes(b"local plugin")
    report = check(bundle.write())
    assert statuses(report)["wheel.tags"] == "fail"
    assert statuses(report)["huixi.platform"] == "fail" and "Huixi R1 takes one py3-none-linux_aarch64 wheel" in " ".join(
        failures(report))


# -- the check itself keeps to the package -----------------------------------------------


def test_the_check_fetches_nothing_and_runs_nothing(tmp_path, monkeypatch):
    def refuse(*args, **kwargs):
        pytest.fail(f"the check reached outside the package: {args}")
    monkeypatch.setattr(board, "urlopen", refuse)
    monkeypatch.setattr(board, "prepare", refuse)
    for name in ("run", "Popen", "check_output", "check_call", "call"):
        monkeypatch.setattr(subprocess, name, refuse)
    bundle = Bundle(tmp_path)
    bundle.standard()
    out = bundle.write()
    before = {path: path.stat().st_mtime_ns for path in tmp_path.rglob("*") if path.is_file()}
    assert check(out)["result"] == "pass"
    assert {path: path.stat().st_mtime_ns for path in tmp_path.rglob("*") if path.is_file()} == before


def test_run_as_a_script_from_scripts(tmp_path):
    bundle = Bundle(tmp_path)
    bundle.standard()
    out = bundle.write()
    script = Path(checker.__file__).resolve()
    result = subprocess.run([sys.executable, str(script), str(out), "--platform", AARCH64, "--json"],
                            capture_output=True, text=True, cwd=tmp_path)
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout)["result"] == "pass"


@pytest.mark.parametrize("constraint, expected", [("cffi>=1", "pass"), ("cffi>=2", "fail")])
def test_dependency_cycle_checks_each_constraint_once(tmp_path, constraint, expected):
    bundle = Bundle(tmp_path)
    bundle.standard()
    bundle.add("pycparser-2.22-py3-none-any.whl", requires=[constraint])
    assert statuses(check(bundle.write()))["deps.closure"] == expected
