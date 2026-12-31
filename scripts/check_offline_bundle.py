"""Check an offline upgrade package made by ``install_board.py --pack`` before it goes to a board.

This is the local, static half of the ARM64 offline acceptance. It reads the
package the way the board's service does (``omo.manage._read_archive``,
``omo.upgrade.Upgrade._unpack`` and ``board_services.NpuTools``), recomputes every
digest the manifest claims, and checks that each wheel fits the board named by
``--platform``: machine, CPython ABI, glibc, ``Requires-Python`` and environment
markers evaluated for the board rather than for this computer, and the dependency
closure the board's offline installer resolves. Nothing is installed, uploaded,
executed from the package or fetched; the only inputs are the package and, for
the installer's constants, ``install_board.py`` beside this file.

A package that passes is ready for the board, not accepted by it: the upload,
the install, the service start and a web HIL run are done on the real board. See
``docs/offline-verification.md``.
"""
from __future__ import annotations

import argparse
import ast
import base64
import csv
import gzip
import hashlib
import io
import json
import re
import tarfile
import zipfile
from email.parser import Parser
from pathlib import Path

from packaging.markers import InvalidMarker
from packaging.requirements import InvalidRequirement
from packaging.requirements import Requirement as ParsedRequirement
from packaging.specifiers import InvalidSpecifier, SpecifierSet
from packaging.utils import canonicalize_name as canonical
from packaging.version import InvalidVersion, Version

try:
    from scripts import install_board
except ImportError:  # run as ``python scripts/check_offline_bundle.py``: scripts/ is on sys.path
    import install_board  # type: ignore

#: What the board's service (omo.upgrade) and its installer (board_services.upgrade) read.
MANIFEST = "omo-upgrade.json"
HELPERS = ("install_release.py", "board_services.py")
NPU_ARCHIVE = install_board.NPU_ARCHIVE
#: omo.manage.MAX_FILES, the file limit of every archive the service accepts. The tests keep it in step.
MAX_FILES = 4096
MAX_PATH = 255
OMO_WHEEL = re.compile(r"onboard_magic_os-[\w.+!-]+\.whl")
#: What install_release.CHECK imports after the install. OMO's ``runtime`` extra adds the
#: last three, each only when the OMO wheel's metadata names it.
RUNTIME_IMPORTS = {
    "botlab-python": "botlab", "mujoco": "mujoco", "numpy": "numpy", "onnxruntime": "onnxruntime",
    "rfc8785": "rfc8785", "websockets": "websockets", "pyyaml": "yaml",
}
RUNTIME_EXTRA = {"cryptography": "cryptography.hazmat", "pillow": "PIL", "numba": "numba"}
PIN_KEYS = ("BOTLAB_URL", "BOTLAB_TAG", "BOTLAB_COMMIT", "BOTLAB_VERSION", "BOTLAB_SOURCE_SHA256")
MANYLINUX_ALIASES = {"manylinux2014": 17, "manylinux2010": 12, "manylinux1": 5}
SHA256 = re.compile(r"[0-9a-f]{64}")
BLOCK = 256 * 1024


class Requirement(ParsedRequirement):
    """Keep the original metadata line for diagnostics and the installer pin check."""

    def __init__(self, text):
        super().__init__(text)
        self.text = text.strip()
        self.name = canonical(self.name)
        self.unknown = sorted(set(re.findall(r"\bplatform_(?:release|version)\b", str(self.marker))))


def environment(target: dict, extra: str = "") -> dict:
    """The PEP 508 environment of the board, as far as ``--platform`` describes it."""
    major, minor = target["python"]
    full = target.get("python_full_version") or f"{major}.{minor}.0"
    return {
        "python_version": f"{major}.{minor}", "python_full_version": full,
        "implementation_name": "cpython", "implementation_version": full,
        "platform_python_implementation": "CPython", "os_name": "posix", "sys_platform": "linux",
        "platform_machine": target["machine"], "platform_system": "Linux",
        "platform_release": "", "platform_version": "", "extra": extra,
    }


# -- wheels -----------------------------------------------------------------------


def parse_wheel_name(name: str) -> dict:
    """``{distribution}-{version}(-{build})?-{python}-{abi}-{platform}.whl``, read from the right."""
    if not name.endswith(".whl"):
        raise ValueError(f"{name!r} is not a wheel")
    parts = name[:-4].split("-")
    if len(parts) < 5:
        raise ValueError(f"{name!r} is not a wheel name")
    python, abi, platform = parts[-3:]
    head, version = parts[:-4], parts[-4]
    if len(head) == 1:
        distribution, build = head[0], ""
    elif len(head) == 2 and head[1][:1].isdigit():
        distribution, build = head
    else:
        raise ValueError(f"{name!r} is not a wheel name")
    return {"distribution": canonical(distribution), "version": version, "build": build,
            "python": python.split("."), "abi": abi.split("."), "platform": platform.split(".")}


def tag_fits(python: str, abi: str, platform: str, target: dict) -> tuple[bool, str]:
    """Whether one (python, abi, platform) tag loads on the target: the tags pip accepts there.

    Standard CPython 3.N on glibc Linux accepts cp3N-cp3N, cp3n-abi3 (n <= N), and py3, py3n
    (n <= N) or cp3N with the none ABI; manylinux_2_n for n <= the glibc minor, its aliases,
    linux_<machine> and any. The note says what a fit leaves unverified."""
    minor = target["python"][1]
    if abi == "none":
        if python not in ("py3", f"py3{minor}", f"cp3{minor}") and not (
                re.fullmatch(r"py3\d+", python) and int(python[3:]) < minor):
            return False, f"{python}-{abi} is not a pure wheel for CPython 3.{minor}"
    elif abi == f"cp3{minor}":
        if python != f"cp3{minor}":
            return False, f"{python}-{abi} is not the board's CPython 3.{minor} ABI"
    elif abi == "abi3":
        match = re.fullmatch(r"cp3(\d+)", python)
        if not match or int(match[1]) > minor:
            return False, f"{python}-{abi} is not a stable-ABI tag CPython 3.{minor} loads"
    else:
        return False, f"{python}-{abi} is not an ABI the board's CPython 3.{minor} loads"
    if platform == "any":
        return True, ""
    if platform.startswith("musllinux"):
        return False, f"{platform} is built for musl libc, the board has glibc"
    match = re.fullmatch(r"(manylinux_2_(\d+)|manylinux\d+|linux)_([a-z0-9_]+)", platform)
    if not match or match[3] != target["machine"]:
        return False, f"{platform} is not built for {target['machine']}"
    if match[1] == "linux":
        return True, f"{platform} declares no glibc"
    needed = int(match[2]) if match[2] else MANYLINUX_ALIASES.get(match[1])
    if needed is None:
        return False, f"{platform} is not a manylinux platform"
    if target.get("glibc_minor") is None:
        return True, f"{platform} needs glibc >= 2.{needed}; the board's glibc was not given"
    if needed > target["glibc_minor"]:
        return False, f"{platform} needs glibc 2.{needed}, the board has 2.{target['glibc_minor']}"
    return True, ""


def fits_target(wheel: dict, target: dict) -> tuple[str, list[str]]:
    """The first of a wheel's compressed tag combinations that fits, and what is left unverified."""
    reasons = []
    for python in wheel["python"]:
        for abi in wheel["abi"]:
            for platform in wheel["platform"]:
                fits, note = tag_fits(python, abi, platform, target)
                if fits:
                    return f"{python}-{abi}-{platform}", [note] if note else []
                if note not in reasons:
                    reasons.append(note)
    wheel["problems"].append("; ".join(reasons) + f" ({wheel['name']})")
    return "", []


def pin_constants(source: bytes) -> dict:
    """The string constants omo/_pin.py assigns at its top level, read without running it."""
    found = {}
    for node in ast.parse(source.decode("utf-8")).body:
        if (isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name)
                and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str)):
            found[node.targets[0].id] = node.value.value
    return found


def source_digest(files: dict) -> str:
    """omo._pin.source_sha256 over ``{relative path: bytes}`` of a botlab package: every .py
    and py.typed outside __pycache__, in path order, as the board's Python 3.8-3.11 orders paths."""
    digest = hashlib.sha256()
    for name in sorted(files):
        digest.update(f"{name}\0{hashlib.sha256(files[name]).hexdigest()}\n".encode())
    return digest.hexdigest()


def _pure(wheel: dict) -> bool:
    return wheel["python"] == ["py3"] and wheel["abi"] == ["none"] and wheel["platform"] == ["any"]


def read_wheel(name: str, data: bytes) -> dict:
    """One wheel of the package: its name, metadata, requirements and RECORD, verified."""
    wheel = parse_wheel_name(name)
    wheel.update(name=name, size=len(data), sha256=hashlib.sha256(data).hexdigest(), problems=[],
                 requires=[], requires_python=None, declared=[], package_files={}, pins={},
                 metadata_version=None, tag="", notes=[])
    wheel["pure"] = _pure(wheel)
    try:
        archive = zipfile.ZipFile(io.BytesIO(data))
        infos = {info.filename for info in archive.infolist() if not info.is_dir()}
    except (zipfile.BadZipFile, NotImplementedError, RuntimeError, OSError, EOFError) as error:
        wheel["problems"].append(f"unreadable wheel: {type(error).__name__}: {error}")
        return wheel
    with archive:
        try:
            _read_wheel(wheel, name, archive, infos)
        except (zipfile.BadZipFile, NotImplementedError, RuntimeError, OSError, EOFError) as error:
            wheel["problems"].append(f"unreadable wheel: {type(error).__name__}: {error}")
    return wheel


def _read_wheel(wheel: dict, name: str, archive: zipfile.ZipFile, infos: set) -> None:
    """Fill a parsed wheel from its zip: METADATA, WHEEL, RECORD and, for OMO, the pin."""
    dist_info = f"{name.split('-')[0]}-{wheel['version']}.dist-info"
    metadata_name = f"{dist_info}/METADATA"
    if metadata_name not in infos:
        matching = [item for item in infos if re.fullmatch(r"[^/]+\.dist-info/METADATA", item)
                    and canonical(item.split("/")[0][:-len(".dist-info")].rsplit("-", 1)[0])
                    == wheel["distribution"]]
        if len(matching) != 1:
            wheel["problems"].append("no single .dist-info/METADATA names its distribution")
            return
        dist_info, metadata_name = matching[0].rsplit("/", 1)[0], matching[0]
    try:
        metadata = Parser().parsestr(archive.read(metadata_name).decode("utf-8"))
        wheel["requires"] = [Requirement(text) for text in metadata.get_all("Requires-Dist") or []]
        wheel["requires_python"] = metadata.get("Requires-Python")
        wheel["metadata_version"] = metadata.get("Metadata-Version")
        declared = Version(metadata.get("Version") or "")
    except (UnicodeDecodeError, InvalidRequirement, InvalidMarker, InvalidSpecifier, InvalidVersion) as error:
        wheel["problems"].append(f"unreadable METADATA: {error}")
        return
    if canonical(metadata.get("Name") or "") != wheel["distribution"]:
        wheel["problems"].append(f"METADATA names {metadata.get('Name')!r}, the file name "
                                 f"{wheel['distribution']}")
    if declared != Version(wheel["version"]):
        wheel["problems"].append(f"METADATA version {metadata.get('Version')} differs from the file name")
    if f"{dist_info}/WHEEL" in infos:
        declared_tags = [line.split(":", 1)[1].strip() for line in
                         archive.read(f"{dist_info}/WHEEL").decode("utf-8").splitlines()
                         if line.startswith("Tag:")]
        wheel["declared"] = declared_tags
        named = sorted(f"{py}-{abi}-{plat}" for py in wheel["python"] for abi in wheel["abi"]
                       for plat in wheel["platform"])
        if declared_tags and sorted(declared_tags) != named:
            wheel["problems"].append(f"WHEEL declares {declared_tags}, the file name says {named}")
    record_name = f"{dist_info}/RECORD"
    if record_name not in infos:
        wheel["problems"].append("no RECORD")
    else:
        try:
            _check_record(wheel, archive, infos, record_name)
        except (UnicodeDecodeError, csv.Error, ValueError, KeyError) as error:
            wheel["problems"].append(f"unreadable RECORD: {error}")
    if "omo/_pin.py" in infos:
        try:
            wheel["pins"] = pin_constants(archive.read("omo/_pin.py"))
        except (SyntaxError, ValueError) as error:
            wheel["problems"].append(f"unreadable omo/_pin.py: {error}")
    if wheel["distribution"] == "botlab-python":
        wheel["package_files"] = {
            item[len("botlab/"):]: archive.read(item) for item in infos if item.startswith("botlab/")
            and "__pycache__" not in item.split("/") and item.rsplit(".", 1)[-1] in ("py", "typed")}


def _check_record(wheel: dict, archive: zipfile.ZipFile, infos: set, record_name: str) -> None:
    """Every file listed in RECORD with its hash, and every file listed."""
    listed = set()
    for row in csv.reader(io.StringIO(archive.read(record_name).decode("utf-8"))):
        if not row:
            continue
        path, digest, size = (row + ["", "", ""])[:3]
        if path == record_name:
            continue
        if path in listed:
            wheel["problems"].append(f"RECORD lists {path} twice")
        listed.add(path)
        if path not in infos:
            wheel["problems"].append(f"RECORD lists a missing file: {path}")
            continue
        content = archive.read(path)
        if digest:
            mode, _, value = digest.partition("=")
            if mode not in ("sha256", "sha384", "sha512"):
                wheel["problems"].append(f"RECORD hashes {path} with {mode!r}")
            elif base64.urlsafe_b64encode(hashlib.new(mode, content).digest()).rstrip(b"=").decode() != value:
                wheel["problems"].append(f"{path} differs from RECORD")
        if size and int(size) != len(content):
            wheel["problems"].append(f"{path} is {len(content)} bytes, RECORD says {size}")
    unlisted = sorted(infos - listed - {record_name})
    if unlisted:
        wheel["problems"].append(f"files not in RECORD: {', '.join(unlisted[:5])}"
                                 + (" …" if len(unlisted) > 5 else ""))


class Hashed:
    """A member's bytes, bounded by its size and digested as they are read."""

    def __init__(self, raw, size: int) -> None:
        self.raw, self.left, self.digest = raw, size, hashlib.sha256()

    def read(self, count: int = -1) -> bytes:
        if count is None or count < 0:
            count = self.left
        data = self.raw.read(min(count, self.left))
        self.left -= len(data)
        self.digest.update(data)
        return data

    def seekable(self) -> bool:
        return False


def within(name: str) -> bool:
    """board_services._within: a member that can only land inside the folder it is unpacked to."""
    return (bool(name) and "\\" not in name and "\x00" not in name and not name.startswith("/")
            and all(part not in ("", ".", "..") for part in name.split("/")))


def read_npu(stream, size: int) -> dict:
    """npu.tar.gz as board_services.NpuTools.stage reads it: streamed, regular files only,
    each digested, with the tree digest the board compares."""
    result = {"problems": [], "files": {}, "metadata": {}, "plugins": None, "version": None}
    hashed = Hashed(stream, size)
    try:
        with gzip.GzipFile(fileobj=hashed, mode="rb") as packed, tarfile.open(fileobj=packed, mode="r|") as tools:
            for member in tools:
                if not member.isfile() or not within(member.name) or member.name in result["files"]:
                    result["problems"].append(f"unexpected entry: {member.name!r}")
                    continue
                digest, keep = hashlib.sha256(), bytearray() if member.size <= 1 << 20 else None
                source = tools.extractfile(member)
                while True:
                    block = source.read(BLOCK)
                    if not block:
                        break
                    digest.update(block)
                    if keep is not None:
                        keep += block
                result["files"][member.name] = digest.hexdigest()
                if keep is None:
                    continue
                if member.name == "version":
                    result["version"] = bytes(keep).decode("ascii", "replace")
                elif member.name == "plugins.json":
                    result["plugins"] = json.loads(bytes(keep).decode("utf-8"))
                elif (member.name.count("/") == 2 and member.name.endswith(".dist-info/METADATA")
                        and member.name.split("/")[0] in ("compiler", "runtime")):
                    metadata = Parser().parsestr(bytes(keep).decode("utf-8", "replace"))
                    key = f"{member.name.split('/')[0]}/{canonical(metadata.get('Name') or '')}"
                    result["metadata"][key] = metadata.get("Version")
            # Tar EOF can precede the gzip trailer. Verify the CRC and length too.
            while packed.read(BLOCK):
                pass
        while hashed.read(BLOCK):
            pass
    except (OSError, EOFError, tarfile.TarError, ValueError) as error:
        result["problems"].append(f"unreadable NPU archive: {type(error).__name__}: {error}")
    result["sha256"] = hashed.digest.hexdigest()
    result["tree_sha256"] = hashlib.sha256("".join(
        f"{digest}  {name}\n" for name, digest in sorted(result["files"].items())).encode()).hexdigest()
    return result


# -- the package ------------------------------------------------------------------


def _relative(name: str) -> str:
    """omo.manage._relative: no root, no way up, no empty step, the same bytes on every device."""
    if not name or len(name) > MAX_PATH or "\\" in name or "\x00" in name or name.startswith("/"):
        raise ValueError(f"{name!r} is not a project-relative path")
    try:
        name.encode("utf-8")
    except UnicodeEncodeError as error:
        raise ValueError(f"{name!r} is not UTF-8 text") from error
    if any(part in ("", ".", "..") for part in name.split("/")):
        raise ValueError(f"{name!r} is not a project-relative path")
    return name


def read_package(path: Path):
    """The members as omo.manage._read_archive admits them, with every refusal it would give.

    Returns the members by name, the open archive to read them from, and the refusals."""
    files, directories, problems = {}, set(), []
    try:
        archive = tarfile.open(path, mode="r:")
    except (tarfile.TarError, OSError) as error:
        return {}, None, [f"not an archive: {error}"]
    try:
        for member in archive:
            try:
                if not member.isfile():
                    raise ValueError(f"{member.name!r} is not a regular file")
                name = _relative(member.name)
                parents = [name[:i] for i, char in enumerate(name) if char == "/"]
                if name in files:
                    raise ValueError(f"two files at {name}")
                if name in directories or any(parent in files for parent in parents):
                    raise ValueError(f"file and directory conflict at {name}")
                directories.update(parents)
                files[name] = member
                if len(files) > MAX_FILES:
                    raise ValueError(f"more than {MAX_FILES} files")
                if member.size < 0 or member.issparse():
                    raise ValueError("invalid archive entry")
            except ValueError as error:
                problems.append(str(error))
    except tarfile.TarError as error:
        problems.append(f"not an archive: {error}")
    except OSError as error:
        problems.append(f"cannot read the package: {error}")
    if problems:
        archive.close()
        return {}, None, problems
    return files, archive, []  # the caller reads the members from the open archive and closes it


def digest_file(path: Path) -> tuple[int, str]:
    digest, size = hashlib.sha256(), 0
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1 << 20), b""):
            digest.update(block)
            size += len(block)
    return size, digest.hexdigest()


def check_package(path: Path, *, platform: str | None = None, expect_sha256: str | None = None) -> dict:
    """The report on one package. ``platform`` is the ``--platform`` it was packed for."""
    report = {"schema": 1, "mode": "local-static", "checker": Path(__file__).name,
              "installer": {"MAX_ARCHIVE": install_board.MAX_ARCHIVE, "MAX_FILES": MAX_FILES,
                            "ORT_WHEEL": install_board.ORT_WHEEL, "ORT_SHA256": install_board.ORT_SHA256,
                            "RKNN": install_board.RKNN, "RKNN_RUNTIME_SHA256": install_board.RKNN_RUNTIME_SHA256},
              "checks": [], "wheels": [], "npu": None, "not_checked": [
                  "the upload and the board's own checks (omo.upgrade)",
                  "the offline install on the board (install_release.py, board_services.py upgrade)",
                  "service start, control loop compilation and the ONNX Runtime CPU check",
                  "a web HIL deploy, start, synchronized stepping and stop",
              ]}
    checks = report["checks"]

    def record(identifier: str, status: str, detail: str = "") -> None:
        checks.append({"id": identifier, "status": status, "detail": detail})

    size, digest = digest_file(path)
    report["package"] = {"file": path.name, "size": size, "sha256": digest}
    if expect_sha256 is not None and expect_sha256 != digest:
        record("package.sha256", "fail", f"sha256 {digest} is not the expected {expect_sha256}")
    else:
        record("package.sha256", "pass", f"{size} bytes, sha256 {digest}")
    files, archive, problems = read_package(path)
    if problems or archive is None:
        for problem in problems or ["cannot read the package"]:
            record("archive.structure", "fail", problem)
        return _finish(report)
    with archive:
        report["files"] = {name: member.size for name, member in files.items()}
        limit = install_board.MAX_ARCHIVE
        record("archive.max_size", "pass" if size <= limit else "fail",
               f"{size / 1e6:.1f} MB of the {limit / 2**20:.0f} MiB the board accepts")
        record("archive.max_files", "pass", f"{len(files)} regular files of {MAX_FILES}, every path relative")
        missing = [name for name in (MANIFEST, *HELPERS) if name not in files]
        if missing:
            record("package.helpers", "fail", f"missing {', '.join(missing)}")
            return _finish(report)
        record("package.helpers", "pass", "omo-upgrade.json, install_release.py and board_services.py present")
        try:
            manifest = json.loads(archive.extractfile(files[MANIFEST]).read().decode("utf-8"))
        except (UnicodeDecodeError, ValueError) as error:
            record("package.manifest", "fail", f"omo-upgrade.json is not JSON: {error}")
            return _finish(report)
        report["manifest"] = manifest
        if not _manifest(manifest, files, record):
            return _finish(report)
        record("package.manifest", "pass", f"format {manifest['format']}, revision {manifest['revision']}, for "
               f"{manifest['machine']} with Python {manifest['python']}")
        target = _target(platform, manifest, record)
        report["target"] = {key: target[key] for key in ("machine", "python", "python_full_version", "abi",
                                                         "glibc_minor", "tags") if key in target}
        helpers = {name: archive.extractfile(files[name]).read() for name in HELPERS}
        wheels = _wheels(archive, files, manifest, target, record)
        _digests(wheels, manifest, record)
        omo = wheels.get(manifest["wheel"])
        if omo is not None and omo["distribution"] == "onboard-magic-os":
            _pin(omo, wheels, record)
            _dependencies(wheels, omo, target, record)
        _accelerator(archive, files, manifest, helpers, target, wheels, record, report)
        report["wheels"] = [{key: wheel[key] for key in ("name", "size", "sha256", "distribution", "version",
                                                         "tag", "notes", "problems", "requires_python")}
                            for _, wheel in sorted(wheels.items())]
    return _finish(report)


def _manifest(manifest, files: dict, record) -> bool:
    """What omo.upgrade.Upgrade._unpack refuses, before anything is read from the wheels."""
    if not isinstance(manifest, dict):
        record("package.manifest", "fail", "omo-upgrade.json is not an object")
        return False
    try:
        fields = {key: manifest[key] for key in ("format", "revision", "machine", "python", "wheel")}
        digests = manifest["sha256"], manifest["wheelhouse_sha256"]
    except KeyError as error:
        record("package.manifest", "fail", f"omo-upgrade.json lacks {error}")
        return False
    ok = True
    formats = (install_board.FORMAT, install_board.NPU_FORMAT)
    if type(fields["format"]) is not int or fields["format"] not in formats:
        record("package.manifest", "fail", f"unsupported upgrade package format {fields['format']!r}")
        ok = False
    if not isinstance(fields["revision"], str) or not re.fullmatch(install_board.GIT_REF, fields["revision"]):
        record("package.manifest", "fail", f"revision {fields['revision']!r} is not a tag name or a commit SHA")
        ok = False
    if fields["machine"] not in ("x86_64", "aarch64"):
        record("package.manifest", "fail", f"machine {fields['machine']!r} is not x86_64 or aarch64")
        ok = False
    python = fields["python"]
    if (not isinstance(python, list) or len(python) != 2 or any(type(item) is not int for item in python)
            or python[0] != 3 or not 8 <= python[1] <= 99):
        record("package.manifest", "fail", f"python {python!r} is not [3, minor]")
        ok = False
    if not isinstance(fields["wheel"], str) or fields["wheel"] not in files:
        record("package.manifest", "fail", f"wheel {fields['wheel']!r} is not in the package")
        ok = False
    if not all(isinstance(item, str) and SHA256.fullmatch(item) for item in digests):
        record("package.manifest", "fail", "sha256 and wheelhouse_sha256 must be lower-case SHA-256 digests")
        ok = False
    npu = manifest.get("npu")
    if fields["format"] == install_board.NPU_FORMAT:
        accelerator = npu.get("accelerator", "rknn") if isinstance(npu, dict) else None
        if (not isinstance(npu, dict) or not isinstance(npu.get("version"), str) or not npu["version"]
                or not all(isinstance(npu.get(key), str) and SHA256.fullmatch(npu.get(key, ""))
                           for key in ("sha256", "tree_sha256")) or NPU_ARCHIVE not in files):
            record("package.manifest", "fail", "format 2 must describe its NPU tools and carry " + NPU_ARCHIVE)
            ok = False
        elif not isinstance(accelerator, str) or not install_board.ACCELERATOR_ID.fullmatch(accelerator):
            record("package.manifest", "fail", f"accelerator id {accelerator!r} is invalid")
            ok = False
    elif npu is not None or NPU_ARCHIVE in files:
        record("package.manifest", "fail", "a format 1 package carries NPU tools it does not describe")
        ok = False
    return ok


def _target(platform: str | None, manifest: dict, record) -> dict:
    """The board the package is checked against: ``--platform`` when given, else the manifest."""
    here = (manifest["machine"], manifest["python"])
    if platform is None:
        record("platform.manifest", "skip", "no --platform: checked against the manifest's own board; its glibc "
               "and Python patch level are unstated")
        return {"os": "linux", "machine": manifest["machine"], "implementation": "cpython",
                "python": list(manifest["python"]), "free_threaded": False, "libc": None, "glibc_minor": None,
                "python_full_version": None, "abi": f"cp3{manifest['python'][1]}", "tags": None}
    try:
        board = install_board.platform_spec(platform)
    except argparse.ArgumentTypeError as error:
        raise ValueError(str(error)) from None
    major, minor = board["python"]
    board.update(python_full_version=f"{major}.{minor}.{board['patch']}",
                 glibc_minor=int(board["libc"].split(".")[1]), abi=f"cp3{minor}",
                 tags=install_board.wheel_tags(board))
    if here != (board["machine"], board["python"]):
        record("platform.manifest", "fail", f"this package is for {here[0]} with Python {here[1]}, --platform "
               f"names {board['machine']} with Python {board['python']}")
    else:
        record("platform.manifest", "pass", f"the manifest matches --platform {platform}")
    return board


def _wheels(archive, files: dict, manifest: dict, target: dict, record) -> dict:
    """Every wheel of the package, read and checked on its own, against the target."""
    wheels = {}
    omo_name = manifest["wheel"]
    found = sorted(name for name in files if OMO_WHEEL.fullmatch(name.rsplit("/", 1)[-1]))
    if found != [omo_name]:
        record("package.wheel", "fail", f"expected exactly {omo_name!r} in the package, found {found}")
    else:
        record("package.wheel", "pass", omo_name)
    house = sorted(name for name in files if name.startswith("wheels/") and name.endswith(".whl"))
    stray = [name for name in house if name.count("/") != 1]
    house = [name for name in house if name.count("/") == 1]
    others = sorted(name for name in files if name.startswith("wheels/") and name not in house and name not in stray)
    if stray:
        record("wheelhouse.contents", "fail", f"wheels must lie directly under wheels/: {', '.join(stray)}")
    elif others:
        record("wheelhouse.contents", "warn", f"not wheels under wheels/: {', '.join(others)}")
    else:
        record("wheelhouse.contents", "pass", f"{len(house)} wheels")
    for name in house:
        short = name.rsplit("/", 1)[-1]
        if OMO_WHEEL.fullmatch(short):
            record("wheelhouse.no_omo", "fail", f"{name} must not be in the wheelhouse")
            continue
        wheels[name] = read_wheel(short, archive.extractfile(files[name]).read())
    if not any(OMO_WHEEL.fullmatch(name.rsplit("/", 1)[-1]) for name in house):
        record("wheelhouse.no_omo", "pass", "no OMO wheel under wheels/")
    if omo_name in files and OMO_WHEEL.fullmatch(omo_name.rsplit("/", 1)[-1]):
        wheels[omo_name] = read_wheel(omo_name.rsplit("/", 1)[-1], archive.extractfile(files[omo_name]).read())
    by_name = {}
    for wheel in wheels.values():
        by_name.setdefault(wheel["distribution"], []).append(wheel["name"])
    for name, names in sorted(by_name.items()):
        if len(names) > 1:
            record("wheelhouse.single_version", "fail", f"two wheels provide {name}: {', '.join(sorted(names))}")
    if all(len(names) == 1 for names in by_name.values()):
        record("wheelhouse.single_version", "pass", f"one wheel per distribution, {len(by_name)} of them")
    for wheel in wheels.values():
        wheel["tag"], wheel["notes"] = fits_target(wheel, target)
        record(f"wheel.{wheel['name']}", "fail" if wheel["problems"] else "pass",
               "; ".join(wheel["problems"]) or f"{wheel['distribution']} {wheel['version']} as {wheel['tag']}")
    members = [wheel for wheel in wheels.values() if wheel["name"] != omo_name]
    if any(wheel["problems"] for wheel in members):
        record("wheel.tags", "fail", "see the wheels above")
    else:
        undeclared = [wheel["name"] for wheel in members if wheel["notes"]]
        record("wheel.tags", "warn" if undeclared else "pass", f"every wheel fits {target['machine']} "
               f"{target['abi']} on " + (f"glibc 2.{target['glibc_minor']}" if target.get("glibc_minor")
                                          else "an unstated glibc")
               + (f"; undeclared glibc: {', '.join(undeclared)}" if undeclared else ""))
    for what, name in (("pip", "pip"), ("botlab", "botlab-python")):
        count = sum(1 for wheel in members if wheel["distribution"] == name)
        record(f"wheelhouse.{what}", "pass" if count == 1 else "fail",
               f"{count} {name} wheel{'s' if count != 1 else ''}")
    return wheels


def _digests(wheels: dict, manifest: dict, record) -> None:
    omo = wheels.get(manifest["wheel"])
    if omo is None:
        record("digest.wheel", "fail", f"{manifest['wheel']} is not in the package")
    elif omo["sha256"] != manifest["sha256"]:
        record("digest.wheel", "fail", f"{omo['name']} is {omo['sha256']}, the manifest says {manifest['sha256']}")
    else:
        record("digest.wheel", "pass", f"{omo['name']} {omo['sha256']}")
    house = sorted((name.rsplit("/", 1)[-1], wheel["sha256"]) for name, wheel in wheels.items()
                   if name.startswith("wheels/"))
    actual = hashlib.sha256("".join(f"{digest}  {name}\n" for name, digest in house).encode()).hexdigest()
    if actual != manifest["wheelhouse_sha256"]:
        record("digest.wheelhouse", "fail", f"the wheelhouse digests to {actual}, the manifest says "
               f"{manifest['wheelhouse_sha256']}")
    else:
        record("digest.wheelhouse", "pass", f"{len(house)} wheels, {actual}")


def _pin(omo: dict, wheels: dict, record) -> None:
    """The pinned botlab-python build: as the OMO wheel requires it, as omo/_pin.py names it and
    as the botlab wheel's sources digest."""
    botlab = [wheel for wheel in wheels.values() if wheel["distribution"] == "botlab-python"]
    for wheel, what in [(omo, "OMO ships no compiled kernel")] + [
            (item, "one botlab-python wheel serves every board platform") for item in botlab]:
        record("wheel.portable", "pass" if wheel["pure"] else "fail",
               f"{wheel['name']} is {'py3-none-any' if wheel['pure'] else 'not py3-none-any: ' + what}")
    requirements = [req.text for req in omo["requires"] if req.name == "botlab-python"]
    found = install_board.BOTLAB_REQUIREMENT.findall("\n".join(requirements))
    if len(found) != 1:
        record("pin.requirement", "fail", "the OMO metadata must pin exactly one botlab-python tag or commit: "
               f"{requirements}")
        return
    url, ref = found[0]
    pins = omo["pins"]
    missing = [key for key in PIN_KEYS if key not in pins]
    if missing:
        record("pin.constants", "fail", "omo/_pin.py lacks " + ", ".join(missing))
        return
    record("pin.constants", "pass", f"omo/_pin.py names botlab-python {pins['BOTLAB_VERSION']} @ "
           f"{pins['BOTLAB_TAG']}, sources {pins['BOTLAB_SOURCE_SHA256'][:12]}…")
    url = url[:-4] if url.endswith(".git") else url
    if url.rstrip("/") != pins["BOTLAB_URL"].rstrip("/") or ref not in (pins["BOTLAB_TAG"], pins["BOTLAB_COMMIT"]):
        record("pin.requirement", "fail", f"the OMO metadata requires botlab-python from {url} @ {ref}, omo/_pin.py "
               f"names {pins['BOTLAB_URL']} @ {pins['BOTLAB_TAG']}")
    else:
        record("pin.requirement", "pass", f"git+{url}@{ref}")
    if not botlab:
        return  # said by wheelhouse.botlab
    botlab = botlab[0]
    if botlab["version"] != pins["BOTLAB_VERSION"]:
        record("pin.version", "fail", f"{botlab['name']} is version {botlab['version']}, the pin says "
               f"{pins['BOTLAB_VERSION']}")
    else:
        record("pin.version", "pass", f"botlab-python {botlab['version']}")
    actual = source_digest(botlab["package_files"])
    if actual != pins["BOTLAB_SOURCE_SHA256"]:
        record("pin.source", "fail", f"the botlab wheel's sources digest to {actual}, the pin says "
               f"{pins['BOTLAB_SOURCE_SHA256']}")
    else:
        record("pin.source", "pass", f"{len(botlab['package_files'])} files, {actual}")


def _requirements(wheel: dict, extras: list, env: dict) -> tuple[list, list]:
    """What pip installs for a wheel, and what it might install on the board.

    The first list holds the requirements whose marker holds for the board (the unconditional
    ones and those of the requested extras). The second holds those whose marker depends on a
    value only the board knows (platform_release, platform_version) and came out false with the
    placeholder: the board may still need them."""
    active, uncertain = [], []
    contexts = ["", *extras]
    for req in wheel["requires"]:
        if req.marker is None:
            active.append(req)
            continue
        outcomes = {req.marker.evaluate(dict(env, extra=extra)) for extra in contexts}
        if True in outcomes:
            active.append(req)
        elif req.unknown:
            uncertain.append(req)
    return list({req.text: req for req in active}.values()), uncertain


def _dependencies(wheels: dict, omo: dict, target: dict, record) -> None:
    """The closure install_release.populate resolves offline, in the board's environment."""
    env = environment(target)
    house = {name: wheel for name, wheel in wheels.items() if name.startswith("wheels/")}
    by_name = {}
    for wheel in house.values():
        by_name.setdefault(wheel["distribution"], []).append(wheel)
    board_python = env["python_full_version"]
    for wheel in house.values():
        if wheel["requires_python"] is None:
            continue
        try:
            allowed = SpecifierSet(wheel["requires_python"]).contains(Version(board_python), prereleases=True)
        except (InvalidSpecifier, InvalidVersion, TypeError) as error:
            allowed = False
            wheel["requires_python"] = f"{wheel['requires_python']} ({error})"
        if not allowed:
            record(f"wheel.{wheel['name']}.requires_python", "fail", f"Requires-Python {wheel['requires_python']}, "
                   f"the board has {board_python}")
    # install_release.populate: OMO's own runtime extra and botlab-python[runtime], then OMO with --no-deps.
    # OMO's base requirements are not installed through OMO either, yet the board imports them: roots too.
    runtime = [req for req in omo["requires"] if req.marker is not None
               and req.marker.evaluate(dict(env, extra="runtime")) and req.name != "botlab-python"]
    base = [req for req in omo["requires"] if req.marker is None and req.name != "botlab-python"]
    pending = [(req, "onboard-magic-os") for req in _unique(base + runtime)]
    pending.append((Requirement("botlab-python[runtime]"), "install_release.py"))
    used = {"onboard-magic-os", "pip"}
    for wheel in house.values():
        if wheel["distribution"] == "omo-huixi-r1":
            used.add(wheel["distribution"])
            pending += [(req, wheel["name"]) for req in _requirements(wheel, [], env)[0]]
    problems, warnings, maybe = [], [], set()

    def expand(wheel: dict, extras: list) -> None:
        active, uncertain = _requirements(wheel, extras, env)
        for req in uncertain:
            # pip on the board evaluates the real value: it may install what is missing here.
            maybe.add(req.name)
            state = "is in the wheelhouse" if req.name in by_name else "is NOT in the wheelhouse"
            warnings.append(f"{wheel['name']}: {req.text} depends on the board's "
                            f"{' or '.join(req.unknown)} and {state}")
        for req in active:
            pending.append((req, wheel["name"]))

    expanded = set()
    while pending:
        req, source = pending.pop()
        if req.url is not None:
            problems.append(f"{source} requires {req.text}; an offline install cannot fetch {req.url}")
            continue
        found = by_name.get(req.name, [])
        if not found:
            problems.append(f"{source} requires {req.text}; no wheel in the wheelhouse provides {req.name}")
            continue
        wheel = found[0]
        used.add(req.name)
        try:
            version = Version(wheel["version"])
            if not req.specifier.contains(version, prereleases=True):
                problems.append(f"{source} requires {req.text}; the wheelhouse has {wheel['name']}")
                continue
            if version.is_prerelease and not req.specifier.prereleases:
                warnings.append(f"{wheel['name']} is a prerelease that {source}'s requirement does not name")
        except InvalidVersion as error:
            problems.append(f"{wheel['name']}: {error}")
            continue
        # Check every incoming constraint, but traverse each dependency set once.
        key = (req.name, frozenset(req.extras))
        if key not in expanded:
            expanded.add(key)
            expand(wheel, sorted(req.extras))
    for problem in problems:
        record("deps.closure", "fail", problem)
    if not problems:
        record("deps.closure", "pass", f"{len(used)} distributions reachable from OMO's requirements")
    needed = dict(RUNTIME_IMPORTS)
    for name in RUNTIME_EXTRA:
        if any(req.name == name for req in runtime):
            needed[name] = RUNTIME_EXTRA[name]
    present = {wheel["distribution"] for wheel in house.values()}
    missing = [f"{name} (imported as {module})" for name, module in sorted(needed.items()) if name not in present]
    if missing:
        record("deps.runtime_imports", "fail", "no wheel provides " + ", ".join(missing))
    else:
        record("deps.runtime_imports", "pass", f"{len(needed)} runtime distributions present")
    unused = sorted(wheel["name"] for wheel in house.values()
                    if wheel["distribution"] not in used and wheel["distribution"] not in maybe)
    if unused:
        record("deps.unused", "warn", f"no installed requirement names: {', '.join(unused)}")
    for warning in warnings:
        record("deps.notes", "warn", warning)
    if not warnings:
        record("deps.notes", "pass", "no prerelease or board-only marker among the installed requirements")


def _unique(requirements: list) -> list:
    return list({req.text: req for req in requirements}.values())


def _accelerator(archive, files: dict, manifest: dict, helpers: dict, target: dict, wheels: dict, record,
                 report: dict) -> None:
    """The ONNX Runtime fix, the NPU tools of a format-2 package and the Huixi R1 plugin."""
    ort = sorted((wheel for wheel in wheels.values() if wheel["distribution"] == "onnxruntime"),
                 key=lambda wheel: wheel["name"])
    for wheel in ort:
        if "+omo" in wheel["version"] and wheel["sha256"] != install_board.ORT_SHA256:
            record("ort.patched", "fail", f"{wheel['name']} digests to {wheel['sha256']}, the installer's verified "
                   f"build is {install_board.ORT_SHA256}")
    if manifest["format"] != install_board.FORMAT or target.get("glibc_minor") is None:
        record("ort.patched", "skip", "decided only for a format-1 package checked against a --platform")
    else:
        fix = target["machine"] == "aarch64" and target["python"] == [3, 8] and target["glibc_minor"] >= 27
        official = [wheel for wheel in ort if wheel["version"] == "1.19.2" and wheel["python"] == ["cp38"]
                    and wheel["abi"] == ["cp38"]]
        patched = [wheel for wheel in ort if wheel["name"] == install_board.ORT_WHEEL]
        if not fix:
            record("ort.patched", "pass", "the installer keeps the resolved onnxruntime for this target")
        elif official:
            record("ort.patched", "fail", f"{official[0]['name']} is the official wheel; for CPython 3.8 on aarch64 "
                   f"with glibc >= 2.27 the installer replaces it with {install_board.ORT_WHEEL}")
        elif patched and patched[0]["sha256"] == install_board.ORT_SHA256:
            record("ort.patched", "pass", f"{install_board.ORT_WHEEL}, sha256 {install_board.ORT_SHA256}")
        elif patched:
            record("ort.patched", "fail", f"{install_board.ORT_WHEEL} is in the wheelhouse but damaged")
        elif ort:
            record("ort.patched", "pass", f"onnxruntime resolved to {ort[0]['name']}, not 1.19.2; nothing to replace")
        else:
            record("ort.patched", "fail", "no onnxruntime wheel in the wheelhouse")
    plugins = [wheel for wheel in wheels.values() if wheel["distribution"] == "omo-huixi-r1"]
    if plugins:
        plugin = plugins[0]
        if b"omo_huixi_r1-*.whl" in helpers["install_release.py"]:
            record("huixi.installer", "pass", "the package's install_release.py installs omo_huixi_r1-*.whl")
        else:
            record("huixi.installer", "fail", "the package's install_release.py cannot install the Huixi R1 plugin")
        if (target["machine"] == "aarch64" and len(plugins) == 1 and plugin["python"] == ["py3"]
                and plugin["abi"] == ["none"] and plugin["platform"] == ["linux_aarch64"]):
            record("huixi.platform", "pass", f"{plugin['name']} for aarch64")
        else:
            record("huixi.platform", "fail", f"{plugin['name']} on {target['machine']}: Huixi R1 takes one "
                   "py3-none-linux_aarch64 wheel on an aarch64 board")
    if "npu" not in manifest:
        return
    declared = manifest["npu"]
    accelerator = declared.get("accelerator", "rknn")
    npu = read_npu(archive.extractfile(files[NPU_ARCHIVE]), files[NPU_ARCHIVE].size)
    report["npu"] = {key: npu[key] for key in ("sha256", "tree_sha256", "version", "metadata", "problems")}
    report["npu"].update(accelerator=accelerator, files=len(npu["files"]))
    if npu["problems"]:
        record("npu.archive", "fail", "; ".join(npu["problems"]))
        return
    record("npu.archive", "pass", f"{len(npu['files'])} files in {NPU_ARCHIVE}, "
           f"{files[NPU_ARCHIVE].size / 1e6:.1f} MB")
    for identifier, key in (("npu.sha256", "sha256"), ("npu.tree", "tree_sha256")):
        record(identifier, "pass" if npu[key] == declared[key] else "fail",
               f"{npu[key]}" + (" as declared" if npu[key] == declared[key] else
                                f", the manifest says {declared[key]}"))
    expected = (install_board.npu_version({**target, "rknpu": True}) if accelerator == "rknn" else
                f"{accelerator} {target['machine']} python {target['python'][0]}.{target['python'][1]}")
    record("npu.version", "pass" if declared["version"] == expected == npu["version"] else "fail",
           f"manifest {declared['version']!r}, version file {npu['version']!r}, install_board.py packs "
           f"{expected!r}")
    if f'NPU_ARCHIVE = "{NPU_ARCHIVE}"'.encode() not in helpers["board_services.py"]:
        record("npu.installer", "fail", "the package's board_services.py cannot install the NPU tools it carries")
    else:
        record("npu.installer", "pass", "board_services.py installs " + NPU_ARCHIVE)
    if accelerator != "rknn":
        packed = sorted(name.rsplit("/", 1)[-1] for name in npu["files"] if name.startswith("wheels/")
                        and name.endswith(".whl"))
        if not packed:
            record("npu.plugin", "fail", f"the {accelerator} tools carry no wheels")
        elif npu["plugins"] is not None and npu["plugins"].get("accelerator") != accelerator:
            record("npu.plugin", "fail", f"plugins.json names {npu['plugins'].get('accelerator')!r}, the manifest "
                   f"{accelerator!r}")
        else:
            record("npu.plugin", "pass", f"{accelerator}: {', '.join(packed)}")
        return
    problems = []
    runtime = npu["files"].get("lib/librknnrt.so")
    if runtime != install_board.RKNN_RUNTIME_SHA256:
        problems.append(f"lib/librknnrt.so digests to {runtime}, the installer's verified copy is "
                        f"{install_board.RKNN_RUNTIME_SHA256}")
    for where, name in (("compiler", "rknn-toolkit2"), ("runtime", "rknn-toolkit-lite2")):
        found = npu["metadata"].get(f"{where}/{name}")
        if found != install_board.RKNN:
            problems.append(f"{where}/ carries {name} {found}, the installer packs {install_board.RKNN}")
    setuptools = npu["metadata"].get("compiler/setuptools")
    if setuptools is None or Version(setuptools) >= Version("80"):
        problems.append(f"compiler/ carries setuptools {setuptools}, the installer packs setuptools<80")
    if target["machine"] != "aarch64" or target["python"][1] > 12:
        problems.append(f"the Rockchip NPU tools are built for aarch64 with Python 3.8 to 3.12, not "
                        f"{target['machine']} with Python {'.'.join(map(str, target['python']))}")
    record("npu.rknn", "fail" if problems else "pass", "; ".join(problems) or
           f"rknn-toolkit2 and rknn-toolkit-lite2 {install_board.RKNN}, librknnrt.so, setuptools<80")


def _finish(report: dict) -> dict:
    counts = {status: 0 for status in ("pass", "fail", "warn", "skip")}
    for check in report["checks"]:
        counts[check["status"]] += 1
    report["summary"] = counts
    report["result"] = "fail" if counts["fail"] else "pass"
    return report


def main(argv: list | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__.split("\n")[0],
        epilog="A pass means the package is built right for the named board. The board acceptance itself "
               "is separate; see docs/offline-verification.md.")
    parser.add_argument("package", type=Path, help="the file install_board.py --pack wrote")
    parser.add_argument("--platform", metavar="MACHINE-PYTHON-GLIBC",
                        help="the board the package is for, as --pack was given, e.g. aarch64-3.10.12-2.35")
    parser.add_argument("--expect-sha256", help="the package digest recorded when it was checked before")
    parser.add_argument("--report", type=Path, metavar="FILE", help="also write the JSON report here")
    parser.add_argument("--json", action="store_true", help="print the JSON report instead of the summary")
    args = parser.parse_args(argv)
    if not args.package.is_file():
        parser.error(f"{args.package} is not a file")
    if args.expect_sha256 is not None and not SHA256.fullmatch(args.expect_sha256):
        parser.error("--expect-sha256 must be a lower-case SHA-256 digest")
    try:
        report = check_package(args.package, platform=args.platform, expect_sha256=args.expect_sha256)
    except (ValueError, OSError) as error:
        parser.exit(2, f"{parser.prog}: {error}\n")
    text = json.dumps(report, indent=2, ensure_ascii=False) + "\n"
    if args.report is not None:
        args.report.write_text(text, encoding="utf-8")
    if args.json:
        print(text, end="")
    else:
        _summary(report)
    return 0 if report["result"] == "pass" else 1


def _summary(report: dict) -> None:
    package = report.get("package", {})
    print(f"omo offline package: {package.get('file')} ({package.get('size', 0) / 1e6:.1f} MB, sha256 "
          f"{package.get('sha256', '')[:16]}…)")
    target = report.get("target")
    if target:
        glibc = f"glibc 2.{target['glibc_minor']}" if target.get("glibc_minor") is not None else "glibc not given"
        print(f"target: {target['machine']}, CPython {target.get('python_full_version') or '.'.join(map(str, target['python']))} "
              f"({target['abi']}), {glibc}")
    for check in report["checks"]:
        print(f"[{check['status']}] {check['id']}: {check['detail']}")
    counts = report["summary"]
    print(f"RESULT: {report['result'].upper()} ({counts['pass']} passed, {counts['fail']} failed, "
          f"{counts['warn']} warnings, {counts['skip']} skipped). Local static check only: the board acceptance "
          "is separate, see docs/offline-verification.md.")


if __name__ == "__main__":
    raise SystemExit(main())
