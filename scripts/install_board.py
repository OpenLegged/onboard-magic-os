"""Install OMO on a Linux board from the user's computer. No board internet needed.

The first installation goes over SSH, because no OMO service is listening yet.
Afterwards make a package with --pack and upload it in BotLab over the existing
WebSocket connection.
"""
from __future__ import annotations

import argparse
import gzip
import hashlib
import json
import os
import re
import secrets
import shlex
import shutil
import subprocess
import sys
import tarfile
import tempfile
import zipfile
from pathlib import Path
from urllib.parse import quote
from urllib.request import urlopen

ARCHIVE = "https://github.com/OpenLegged/onboard-magic-os/archive/refs/heads/main.zip"
ORT_WHEEL = ("onnxruntime-1.19.2+omo.1-cp38-cp38-"
             "manylinux_2_27_aarch64.manylinux_2_28_aarch64.whl")
ORT_URL = ("https://github.com/OpenLegged/onboard-magic-os/releases/download/"
           f"ort-1.19.2-omo.1/{quote(ORT_WHEEL)}")
ORT_SHA256 = "71d411b4146b06f3a25e546ac734b41c7040d51dd83c523f23ca3569e6328f87"
# A pinned revision is a tag name or a complete commit SHA.
GIT_REF = r"(?:[0-9a-f]{40}|[0-9A-Za-z][0-9A-Za-z._-]*)"
BOTLAB_REQUIREMENT = re.compile(rf"botlab-python\s*@\s*git\+(https?://[^\s@]+)@({GIT_REF})")
# Rockchip NPU tools. Models are converted on the board, see omo/acceleration/auto.py.
RKNN = "2.5.0"
RKNN_RUNTIME = (f"https://raw.githubusercontent.com/airockchip/rknn-toolkit2/v{RKNN}/rknpu2/runtime/Linux/"
                "librknn_api/aarch64/librknnrt.so")
RKNN_RUNTIME_SHA256 = "4b6cc575bedf8952b13db4b1190fa3b3d2ac213f00be774ff6ccd19d651970c0"
# The package manifest's format. 2 is 1 plus the NPU tools in one compressed file, which
# an OMO that knows only format 1 refuses by name instead of installing without them.
FORMAT = 1
NPU_FORMAT = 2
NPU_ARCHIVE = "npu.tar.gz"
# What the board's service accepts in one upload (omo.manage.MAX_ARCHIVE). Keep in step with it.
MAX_ARCHIVE = 512 * 1024 * 1024
ACCELERATOR_ID = re.compile(r"^[a-z][a-z0-9_-]{0,31}$")
ACCELERATORS = {
    "rknn": "the Rockchip NPU tools (rknn-toolkit2, rknn-toolkit-lite2 and librknnrt.so)",
    "tensorrt": "NVIDIA TensorRT / ONNX Runtime GPU execution provider",
    "openvino": "Intel OpenVINO ONNX Runtime execution provider",
    "qnn": "Qualcomm QNN ONNX Runtime execution provider",
    "cann": "Huawei Ascend CANN plugin wheel (--plugin-wheel required)",
    "bpu": "D-Robotics RDK BPU plugin wheel (--plugin-wheel required)",
    "huixi": "Huixi R1 RPU plugin (supply the local omo_huixi_r1 wheel with --plugin-wheel)",
}
_ORT_ACCELERATOR_PACKAGES = {
    "openvino": "onnxruntime-openvino",
    "qnn": "onnxruntime-qnn",
    "tensorrt": "onnxruntime-gpu",
}
_WHEEL_ONLY_ACCELERATORS = frozenset({"cann", "bpu", "huixi"})
UNPACK_NPU = """
import os, pathlib, shutil, sys, tarfile
home = pathlib.Path.home() / ".omo"
new, npu = home / "npu.new", home / "npu"
shutil.rmtree(new, ignore_errors=True)
new.mkdir(parents=True)
with tarfile.open(fileobj=sys.stdin.buffer, mode="r|gz") as archive:
    archive.extractall(new)
if not (new / "version").is_file():
    raise SystemExit("Incomplete NPU tools")
shutil.rmtree(npu, ignore_errors=True)
os.replace(new, npu)
for old in home.glob("accelerators/*/*.failed"):
    old.unlink()
"""
PROBE = """
import json, os, pathlib, platform, re, sys, sysconfig, venv
def read(path):
    try:
        return pathlib.Path(path).expanduser().read_bytes().decode("ascii", "replace")
    except OSError:
        return ""
print(json.dumps(dict(os=sys.platform, machine=platform.machine(),
    python=list(sys.version_info[:2]), patch=sys.version_info.micro, implementation=sys.implementation.name,
    free_threaded=bool(sysconfig.get_config_var('Py_GIL_DISABLED')),
    libc=os.confstr('CS_GNU_LIBC_VERSION'),
    rknpu=bool(re.search("rockchip,(rk3588|rk3576|rk3568|rk3566|rk3562)", read("/proc/device-tree/compatible"))),
    npu_tools=read("~/.omo/npu/version"))))
"""


def destination(value: str) -> str:
    # Also used as the host of a scp remote path. Accept no options or shell syntax.
    login, _, host = value.partition("@")
    if (not re.fullmatch(r"[A-Za-z_][a-zA-Z0-9_-]{0,63}", login) or len(host) > 253
            or not all(re.fullmatch(r"[a-zA-Z0-9](?:[a-zA-Z0-9-]{0,61}[a-zA-Z0-9])?", label)
                       for label in host.split("."))):
        raise argparse.ArgumentTypeError("Use user@hostname or user@IPv4 without a port or password.")
    return value


def wheel_tags(board: dict) -> list[str]:
    major, minor = board["python"]
    arch = board["machine"]
    libc = re.fullmatch(r"glibc 2\.(\d{1,2})", board.get("libc") or "")
    if (board["os"] != "linux" or arch not in ("x86_64", "aarch64")
            or board["implementation"] != "cpython" or major != 3 or not 8 <= minor <= 99
            or board["free_threaded"] or not libc or int(libc[1]) < 17):
        raise ValueError("Expected Linux aarch64 or x86_64, glibc >= 2.17 and standard CPython 3.8+.")
    # Some distributions exclude specific patch releases (e.g. CPython 3.9.0).
    # Resolving for just 3.9 treats every such board as 3.9.0.
    version = f"3.{minor}" + (f".{board['patch']}" if "patch" in board else "")
    tags = ["--implementation", "cp", "--abi", f"cp3{minor}", "--python-version", version]
    for glibc_minor in range(int(libc[1]), 16, -1):
        tags.extend(["--platform", f"manylinux_2_{glibc_minor}_{arch}"])
    return [*tags, "--platform", f"manylinux2014_{arch}"]


def sha256(file: Path) -> str:
    digest = hashlib.sha256()
    with file.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def single(folder: Path, pattern: str) -> Path:
    files = list(folder.glob(pattern))
    if len(files) != 1:
        raise ValueError(f"Expected exactly one {pattern} in {folder}")
    return files[0]


def botlab_source(wheel: Path) -> str:
    """Archive URL of the botlab-python tag or commit pinned in the OMO wheel metadata."""
    with zipfile.ZipFile(wheel) as archive:
        metadata = [
            name for name in archive.namelist()
            if name.startswith("onboard_magic_os-") and name.endswith(".dist-info/METADATA")
        ]
        if len(metadata) != 1:
            raise ValueError(f"Expected one OMO METADATA in {wheel}")
        text = archive.read(metadata[0]).decode("utf-8")
    matches = BOTLAB_REQUIREMENT.findall(text)
    if len(matches) != 1:
        raise ValueError(f"OMO wheel must pin exactly one botlab-python tag or commit: {matches}")
    url, commit = matches[0]
    if url.endswith(".git"):
        url = url[:-4]
    return f"{url.rstrip('/')}/archive/{commit}.zip"


def prepare(folder: Path, tags: list[str], revision: str | None = None) -> None:
    """Build the application and take both remote helpers from the same snapshot."""
    ref = revision or "main"
    url = ARCHIVE if revision is None else f"https://github.com/OpenLegged/onboard-magic-os/archive/{ref}.zip"
    archive = folder.parent / f"omo-{ref}.zip"
    with urlopen(url, timeout=90) as response, archive.open("wb") as output:
        shutil.copyfileobj(response, output)
    with zipfile.ZipFile(archive) as source:
        # GitHub may omit the leading v from a release tag in the ZIP directory.
        # Keep the original ref for the download and the upgrade manifest.
        expected = {f"onboard-magic-os-{ref}"}
        if re.match(r"v[0-9]", ref):
            expected.add(f"onboard-magic-os-{ref[1:]}")
        roots = {path.partition("/")[0] for path in source.namelist()}
        if len(roots) != 1 or not roots <= expected:
            raise ValueError(f"Unexpected archive root for OMO {ref}")
        root, = roots
        for name in ("install_release.py", "board_services.py"):
            (folder / name).write_bytes(source.read(f"{root}/scripts/{name}"))
    pip = [sys.executable, "-m", "pip", "--disable-pip-version-check", "--no-input"]
    # The wheel is pure Python. install_release.py builds the optional ROS
    # extensions on the board after transferring the portable sources.
    subprocess.run([*pip, "wheel", "--no-deps", "--wheel-dir", folder, archive], check=True)
    wheel = single(folder, "onboard_magic_os-*.whl")
    wheels = folder / "wheels"
    wheels.mkdir()
    botlab_archive = folder.parent / "botlab-python.zip"
    with urlopen(botlab_source(wheel), timeout=90) as response, botlab_archive.open("wb") as output:
        shutil.copyfileobj(response, output)
    # botlab-python is pure Python: one wheel serves every board platform.
    subprocess.run([*pip, "wheel", "--no-deps", "--wheel-dir", wheels, botlab_archive], check=True)
    botlab_wheel = single(wheels, "botlab_python-*.whl")
    # The board installs OMO without resolving its Git dependency, so include
    # OMO's own runtime extra explicitly. pip download evaluates environment
    # markers against the host and can skip a dependency needed by the target
    # (notably typing-extensions on 3.8-3.10 when preparing on newer Python).
    # Pillow decodes the JPEG the BotLab page sends a camera's RGB as. Numba compiles
    # the control plan loop when the service first starts.
    subprocess.run([*pip, "download", "--dest", wheels, "--only-binary=:all:", *tags,
                    "cryptography>=42", "cffi", "typing-extensions>=4.13.2", "Pillow>=10", "numba>=0.58",
                    f"botlab-python[runtime] @ {botlab_wheel.resolve().as_uri()}", "pip"], check=True)
    # pip download can copy its local input alongside the dependencies.
    (wheels / wheel.name).unlink(missing_ok=True)
    single(wheels, "pip-*.whl")
    single(wheels, "botlab_python-*.whl")


def stage_cpu_runtime(folder: Path, tags: list[str]) -> None:
    """Replace only the resolved CPU wheel, before hashing the offline bundle."""
    if "cp38" not in tags or "manylinux_2_27_aarch64" not in tags:
        return
    wheels = folder / "wheels"
    resolved = list(wheels.glob("onnxruntime-*.whl"))
    if len(resolved) != 1 or not resolved[0].match("onnxruntime-1.19.2-cp38-cp38-*_aarch64.whl"):
        return
    # Keep the digest independent of the download location, including mirrors.
    source = os.environ.get("OMO_ORT_WHEEL") or ORT_URL
    target = wheels / ORT_WHEEL
    if source.startswith("https://"):
        print(f"Downloading {ORT_WHEEL}…", flush=True)
        try:
            with urlopen(source, timeout=90) as response, target.open("wb") as output:
                shutil.copyfileobj(response, output)
        except OSError as exc:
            raise ValueError(f"Cannot download {ORT_WHEEL}. Set OMO_ORT_WHEEL to a local copy. {exc}") from exc
    else:
        local = Path(source).expanduser()
        if not local.is_file():
            raise ValueError(f"Missing {ORT_WHEEL}. Set OMO_ORT_WHEEL to the verified wheel path.")
        shutil.copyfile(local, target)
    if sha256(target) != ORT_SHA256:
        target.unlink()
        raise ValueError(f"SHA-256 mismatch for {ORT_WHEEL}")
    resolved[0].unlink()
    print(f"Selected {ORT_WHEEL}", flush=True)


def npu_version(board: dict) -> str:
    """The NPU tools this board should have. Empty for boards without a Rockchip NPU."""
    major, minor = board["python"]
    if not board.get("rknpu") or board["machine"] != "aarch64" or minor > 12:
        return ""
    return f"rknn {RKNN} python {major}.{minor}"


def download_npu(folder: Path, tags: list[str], version: str) -> None:
    """Fetch the converter and runtime into ``folder``, laid out as the board keeps ~/.omo/npu."""
    folder.mkdir()
    pip = [sys.executable, "-m", "pip", "--disable-pip-version-check", "--no-input", "install",
           "--quiet", "--no-compile", "--only-binary=:all:", *tags]
    subprocess.run([*pip, "--target", folder / "compiler", f"rknn-toolkit2=={RKNN}", "setuptools<80"], check=True)
    subprocess.run([*pip, "--target", folder / "runtime", f"rknn-toolkit-lite2=={RKNN}"], check=True)
    library = folder / "lib" / "librknnrt.so"
    library.parent.mkdir()
    with urlopen(RKNN_RUNTIME, timeout=90) as response, library.open("wb") as output:
        shutil.copyfileobj(response, output)
    if sha256(library) != RKNN_RUNTIME_SHA256:
        raise ValueError("Unexpected librknnrt.so contents")
    (folder / "version").write_text(version, encoding="ascii")


def install_npu(ssh: list[str], folder: Path, tags: list[str], version: str) -> None:
    """Download the converter and runtime here, then unpack them under ~/.omo/npu on the board."""
    download_npu(folder, tags, version)
    unpack = subprocess.Popen([*ssh, shlex.join(["python3", "-I", "-c", UNPACK_NPU])], stdin=subprocess.PIPE)
    try:
        with unpack.stdin, gzip.GzipFile(fileobj=unpack.stdin, mode="wb", compresslevel=1) as packed, \
                tarfile.open(fileobj=packed, mode="w|") as archive:
            archive.add(folder, arcname=".")
    finally:
        code = unpack.wait()
    if code:
        raise subprocess.CalledProcessError(code, ["ssh"])


def tree_sha256(folder: Path) -> str:
    """One digest for a tree of regular files: each file's digest and path, in path order.

    board_services.py computes the same from what it unpacked."""
    files = sorted((path.relative_to(folder).as_posix(), path)
                   for path in folder.rglob("*") if path.is_file())
    manifest = "".join(f"{sha256(path)}  {name}\n" for name, path in files)
    return hashlib.sha256(manifest.encode()).hexdigest()


def installs_npu(helper: Path) -> bool:
    """Whether a revision's board_services.py puts a package's NPU tools in place: it names
    their archive. One from before the tools rode along would install OMO and drop them."""
    return f'NPU_ARCHIVE = "{NPU_ARCHIVE}"'.encode() in helper.read_bytes()


def download_accelerator(
    accelerator: str,
    folder: Path,
    tags: list[str],
    version: str,
    *,
    plugin_wheels: tuple[Path, ...] | list[Path] = (),
) -> None:
    """Package accelerator runtime tools or plugin wheels into ``folder``."""
    if not ACCELERATOR_ID.fullmatch(accelerator):
        raise ValueError(f"Invalid accelerator id: {accelerator!r}")
    wheels_in = [Path(p) for p in plugin_wheels]
    if accelerator == "rknn" and not wheels_in:
        download_npu(folder, tags, version)
        return
    if wheels_in:
        for wheel in wheels_in:
            if not wheel.is_file() or wheel.suffix != ".whl":
                raise ValueError(f"Expected an existing .whl file for --plugin-wheel: {wheel}")
        folder.mkdir()
        dest = folder / "wheels"
        dest.mkdir()
        copied = []
        for wheel in wheels_in:
            target = dest / wheel.name
            shutil.copy2(wheel, target)
            copied.append({"name": wheel.name, "sha256": sha256(target)})
        (folder / "plugins.json").write_text(
            json.dumps({"accelerator": accelerator, "wheels": copied}),
            encoding="utf-8",
        )
        (folder / "version").write_text(version, encoding="ascii")
        return
    package = _ORT_ACCELERATOR_PACKAGES.get(accelerator)
    if package is not None:
        folder.mkdir()
        dest = folder / "wheels"
        dest.mkdir()
        pip = [sys.executable, "-m", "pip", "--disable-pip-version-check", "--no-input",
               "download", "--dest", str(dest), "--only-binary=:all:", *tags, package]
        subprocess.run(pip, check=True)
        (folder / "version").write_text(version, encoding="ascii")
        return
    if accelerator in _WHEEL_ONLY_ACCELERATORS:
        raise ValueError(
            f"Accelerator {accelerator!r} requires a vendor or plugin wheel; pass --plugin-wheel <path.whl>"
        )
    raise ValueError(
        f"Unknown accelerator {accelerator!r}; pass --plugin-wheel <path.whl> to package a custom plugin"
    )


def pack_npu(folder: Path, archive: Path, version: str, *, accelerator: str = "rknn") -> dict:
    """The accelerator tools as one compressed file of regular files, and what the board checks them against."""
    if not ACCELERATOR_ID.fullmatch(accelerator):
        raise ValueError(f"Invalid accelerator id: {accelerator!r}")
    files = sorted((path.relative_to(folder).as_posix(), path) for path in folder.rglob("*"))
    if any(path.is_symlink() or not (path.is_dir() or path.is_file()) for _, path in files):
        raise ValueError(f"Expected only regular files and folders in {folder}")
    with archive.open("wb") as raw, \
            gzip.GzipFile(fileobj=raw, mode="wb", compresslevel=6, mtime=0) as packed, \
            tarfile.open(fileobj=packed, mode="w|", format=tarfile.PAX_FORMAT) as tar:
        for name, path in files:
            if path.is_file():
                # Nothing of this computer's account or clock, only the permissions the board needs.
                entry = tarfile.TarInfo(name)
                entry.size = path.stat().st_size
                entry.mode = 0o755 if path.stat().st_mode & 0o111 else 0o644
                with path.open("rb") as source:
                    tar.addfile(entry, source)
    return {
        "accelerator": accelerator,
        "version": version,
        "sha256": sha256(archive),
        "tree_sha256": tree_sha256(folder),
    }


def wheelhouse_sha256(wheels: Path) -> str:
    manifest = "".join(f"{sha256(p)}  {p.name}\n" for p in sorted(wheels.glob("*.whl")))
    return hashlib.sha256(manifest.encode()).hexdigest()


def apply_command(folder: Path, device: str | None = None, ros_setup: str | None = None,
                  token: str | None = None) -> str:
    """The target only sees local wheels. Supply digests independently over SSH."""
    wheel = single(folder, "onboard_magic_os-*.whl")
    wheels = folder / "wheels"
    pip = single(wheels, "pip-*.whl")
    checks = ["--sha256", sha256(wheel), "--wheelhouse-sha256", wheelhouse_sha256(wheels)]
    services = ["python3", "-I", "board_services.py"]
    options = ["--device", device] if device is not None else []
    if ros_setup is not None:
        options += ["--ros-setup", ros_setup]
    if token is not None:
        options += ["--token", token]
    # The upload directory is a random, one-use name under the SSH user's home.
    commands = [
        ["cd", folder.name],
        [*services, "preflight", *options, *checks],
        ["python3", "-I", "install_release.py", "install", wheel.name, "--wheelhouse", "wheels",
         "--pip", f"wheels/{pip.name}", *checks],
        [*services, "install", *options],
    ]
    cleanup = f"import shutil; shutil.rmtree({folder.name!r}, ignore_errors=True)"
    return ("( " + " && ".join(map(shlex.join, commands)) + " ); status=$?; "
            + shlex.join(["python3", "-I", "-c", cleanup]) + '; exit "$status"')


def platform_spec(value: str) -> dict:
    """The board BotLab shows, as machine-python-glibc, e.g. aarch64-3.10.12-2.35."""
    match = re.fullmatch(r"(x86_64|aarch64)-3\.(\d{1,2})\.(\d{1,3})-(2\.\d{1,2})", value)
    if not match:
        raise argparse.ArgumentTypeError("Use machine-python-glibc, e.g. aarch64-3.10.12-2.35.")
    return dict(os="linux", machine=match[1], implementation="cpython", python=[3, int(match[2])],
                patch=int(match[3]), free_threaded=False, libc="glibc " + match[4])


def _accelerator_version(accelerator: str, board: dict, plugin_wheels: tuple[Path, ...] | list[Path]) -> str:
    major, minor = board["python"]
    if accelerator == "rknn" and not plugin_wheels:
        return npu_version({**board, "rknpu": True})
    return f"{accelerator} {board['machine']} python {major}.{minor}"


def pack(output: Path, board: dict, revision: str | None = None,
         accelerator: str | None = None, *, plugin_wheels: tuple[Path, ...] | list[Path] = ()) -> None:
    """Write the package that BotLab uploads to a board already running OMO.

    ``accelerator`` names the board's inference tools or plugin the package carries besides OMO."""
    if revision is not None and not re.fullmatch(GIT_REF, revision):
        raise ValueError("OMO revision must be a complete commit SHA or a tag name")
    tags = wheel_tags(board)
    version = ""
    if accelerator is not None:
        if not ACCELERATOR_ID.fullmatch(accelerator):
            raise ValueError(f"Invalid accelerator id: {accelerator!r}")
        if accelerator not in ACCELERATORS and not plugin_wheels:
            raise ValueError(
                f"Unknown accelerator {accelerator!r}; pass --plugin-wheel <path.whl> to package a custom plugin"
            )
        if accelerator in _WHEEL_ONLY_ACCELERATORS and not plugin_wheels:
            raise ValueError(
                f"Accelerator {accelerator!r} requires a vendor or plugin wheel; pass --plugin-wheel <path.whl>"
            )
        if accelerator == "huixi":
            if (board["machine"] != "aarch64" or len(plugin_wheels) != 1
                    or not re.fullmatch(r"omo_huixi_r1-[\w.+!]+-py3-none-linux_aarch64\.whl", plugin_wheels[0].name)
                    or not plugin_wheels[0].is_file() or plugin_wheels[0].is_symlink()):
                raise ValueError("Huixi R1 requires one local omo_huixi_r1 wheel for Linux aarch64")
        version = _accelerator_version(accelerator, board, plugin_wheels)
        if not version:
            raise ValueError(f"The Rockchip NPU tools are built for aarch64 with Python 3.8 to 3.12, "
                             f"not for {board['machine']} with Python {'.'.join(map(str, board['python']))}")
    print(f"Preparing OMO {revision or 'main'} for {board['machine']} {board['python']}…", flush=True)
    with tempfile.TemporaryDirectory(prefix="omo-board-") as tmp:
        folder = Path(tmp) / "package"
        folder.mkdir()
        prepare(folder, tags, revision)
        if accelerator is None:
            stage_cpu_runtime(folder, tags)
        npu = None
        if accelerator == "huixi":
            # The plugin belongs to the release venv, not the independently switched NPU tools.
            # Older installers would leave this wheel unused and still report success.
            if b'omo_huixi_r1-*.whl' not in (folder / "install_release.py").read_bytes():
                raise ValueError(f"OMO {revision or 'main'} cannot install the Huixi R1 plugin")
            shutil.copyfile(plugin_wheels[0], folder / "wheels" / plugin_wheels[0].name)
        elif accelerator is not None:
            # The package's own board_services.py installs the tools, from the same revision as OMO.
            if not installs_npu(folder / "board_services.py"):
                raise ValueError(f"OMO {revision or 'main'} cannot install NPU tools from an upgrade "
                                 "package. Name a revision that carries them, or pack without --accelerator.")
            print(f"Preparing {accelerator} accelerator tools for the package…", flush=True)
            tools = Path(tmp) / "npu"
            if accelerator == "rknn" and not plugin_wheels:
                download_npu(tools, tags, version)
            else:
                download_accelerator(accelerator, tools, tags, version, plugin_wheels=plugin_wheels)
            npu = pack_npu(tools, folder / NPU_ARCHIVE, version, accelerator=accelerator)
        write_package(folder, output, board, revision or "main", npu)
    print(f"Saved {output} ({output.stat().st_size / 1e6:.0f} MB). Open the device details in BotLab and choose this file.")


def write_package(folder: Path, output: Path, board: dict, revision: str, npu: dict | None = None) -> None:
    """The manifest and the package: every regular file, with nothing of this computer."""
    wheel = single(folder, "onboard_magic_os-*.whl")
    (folder / "omo-upgrade.json").write_text(json.dumps({
        "format": NPU_FORMAT if npu is not None else FORMAT, "revision": revision,
        "machine": board["machine"], "python": board["python"],
        "wheel": wheel.name, "sha256": sha256(wheel), "wheelhouse_sha256": wheelhouse_sha256(folder / "wheels"),
        **({"npu": npu} if npu is not None else {}),
    }), encoding="utf-8")
    staged = output.with_name(output.name + ".part")
    try:
        # pax adds a header only for a name past ustar's 100 bytes, which wheels with several
        # platform tags reach. Every other entry is the same ustar record; the board reads both.
        with tarfile.open(staged, "w", format=tarfile.PAX_FORMAT) as archive:
            for path in sorted(folder.rglob("*")):
                if path.is_file():
                    # Regular files only, with nothing of this computer's account or clock.
                    entry = tarfile.TarInfo(path.relative_to(folder).as_posix())
                    entry.size = path.stat().st_size
                    with path.open("rb") as source:
                        archive.addfile(entry, source)
        if staged.stat().st_size > MAX_ARCHIVE:
            # Said here, with the file left unmade, rather than by the board after the upload.
            raise ValueError(f"The package takes {staged.stat().st_size / 1e6:.0f} MB, more than the "
                             f"{MAX_ARCHIVE / 2**20:.0f} MiB the board accepts. Pack without "
                             "--accelerator to upgrade OMO alone.")
        os.replace(staged, output)
    finally:
        staged.unlink(missing_ok=True)


def install(host: str, device: str | None = None, revision: str | None = None,
            ros_setup: str | None = None, token: str | None = None) -> None:
    if revision is not None and not re.fullmatch(GIT_REF, revision):
        raise ValueError("OMO revision must be a complete commit SHA or a tag name")
    host = destination(host)
    if device is not None and not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,63}", device):
        raise ValueError("Use 1-64 ASCII letters, digits, underscores or hyphens, with no leading hyphen")
    # A shell would expand ~ to a directory on this computer, not on the board.
    if ros_setup is not None and not (ros_setup.startswith("/") and ros_setup.isprintable()):
        raise ValueError("Use an absolute setup.bash path on the board for --ros-setup")
    if token is not None and not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._+-]{0,127}", token):
        raise ValueError("Use 1-128 ASCII letters, digits or . _ + - as the direct token, "
                         "starting with a letter or digit")
    ssh = ["ssh", "-T", host]
    print(f"Checking {host} over SSH…", flush=True)
    info = subprocess.check_output([*ssh, shlex.join(["python3", "-I", "-c", PROBE])], text=True)
    board = json.loads(info)
    tags = wheel_tags(board)
    print(f"Preparing OMO {revision or 'main'} on this computer for {board['machine']} {board['python']}…", flush=True)
    with tempfile.TemporaryDirectory(prefix="omo-board-") as tmp:
        folder = Path(tmp) / (".omo-upload-" + secrets.token_hex(12))
        folder.mkdir(mode=0o700)
        prepare(folder, tags, revision)
        if not npu_version(board):
            stage_cpu_runtime(folder, tags)
        command = apply_command(folder, device, ros_setup, token)
        print("Transferring the offline installation bundle…", flush=True)
        subprocess.run(["scp", "-r", folder.name, f"{host}:."], cwd=tmp, check=True)
        subprocess.run([*ssh, command], check=True)
        version = npu_version(board)
        if version and board["npu_tools"] != version:
            print("Installing the NPU tools (about 1 GB on the board)…", flush=True)
            try:
                install_npu(ssh, Path(tmp) / "npu", tags, version)
            except (ValueError, OSError, subprocess.CalledProcessError) as exc:
                print(f"NPU tools were not installed: {exc}. OMO works, but models run on the CPU. "
                      "Run this installer again to retry.", file=sys.stderr)
    print("OMO installed. For direct access after logout and reboot, run:")
    print(f"  ssh {host} '~/.local/bin/omo start --autostart'")
    print("This enables lingering for the board account and starts OMO at boot. "
          "Plain 'omo start' leaves those settings unchanged.")
    print("SSH tunnel: run step 2 of the BotLab guide on this computer. Use 'omo status' to check the service.")
    print("The default token 'botworld' is public. Use --token on shared networks. "
          "'omo token' on the board shows the installed token.")
    print('If omo is not on PATH on the board, run this there first: export PATH="$HOME/.local/bin:$PATH"')


def accelerator_spec(value: str) -> str:
    """Validate an accelerator plugin id matching BotLab's ``^[a-z][a-z0-9_-]{0,31}$``."""
    if not ACCELERATOR_ID.fullmatch(value):
        raise argparse.ArgumentTypeError("Use a lowercase id matching ^[a-z][a-z0-9_-]{0,31}$.")
    return value


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host", nargs="?", type=destination,
                        help="SSH destination of a first installation, e.g. user@board.local")
    parser.add_argument("--pack", type=Path, metavar="FILE",
                        help="write an upgrade package for BotLab to upload, without connecting to the board")
    parser.add_argument("--platform", type=platform_spec, metavar="MACHINE-PYTHON-GLIBC",
                        help="the board --pack is for, as BotLab shows it")
    parser.add_argument("--device", help="Device ID. Keep the stored ID or generate one if omitted; "
                                         "a different ID replaces the stored one")
    parser.add_argument("--revision", help="install the OMO tag or commit tested with the browser")
    parser.add_argument("--accelerator", type=accelerator_spec, metavar="NAME",
                        help="with --pack: also put the board's inference tools or plugin in the package ("
                             + "; ".join(f"{name}: {tools}" for name, tools in ACCELERATORS.items())
                             + "; or any custom id with --plugin-wheel)")
    parser.add_argument("--plugin-wheel", action="append", default=[], type=Path, metavar="WHEEL",
                        help="with --pack --accelerator: bundle a local vendor or third-party plugin .whl file "
                             "(repeatable, required for cann/bpu/huixi and custom plugin ids)")
    parser.add_argument("--ros-setup", help="ROS environment for the board's OMO service: the absolute "
                                            "path of the setup.bash the robot's software loads. Pass it "
                                            "whenever the board has ROS; web HIL works without it. Omit to "
                                            "keep the one an earlier installation recorded")
    parser.add_argument("--token", help="direct token for LAN and USB connections from BotLab: botworld "
                                        "on a first installation unless given here. 1-128 ASCII letters, "
                                        "digits or . _ + -, starting with a letter or digit. Omit to keep an "
                                        "installed token; a different value replaces it")
    args = parser.parse_args()
    if sys.version_info < (3, 8):  # noqa: UP036 - bootstrap before the package is installed
        for name in ("python3.12", "python3.13", "python3.11", "python3.10", "python3.14", "python3.9", "python3.8"):
            executable = shutil.which(name)
            if executable:
                os.execv(executable, [executable, *sys.argv])
        parser.error("Install Python 3.8+ with pip on this computer.")
    if args.pack is None and (args.host is None or args.platform is not None):
        parser.error("name the board to install on, or use --pack FILE with --platform")
    if args.pack is not None and (args.host is not None or args.device is not None or args.platform is None):
        parser.error("--pack needs --platform and takes no board or --device")
    if args.accelerator is not None and args.pack is None:
        parser.error("--accelerator is an option of --pack; a first installation fetches the tools itself")
    if args.plugin_wheel and args.accelerator is None:
        parser.error("--plugin-wheel requires --pack and --accelerator")
    try:
        if args.pack is not None:
            pack(args.pack, args.platform, args.revision, args.accelerator,
                 plugin_wheels=tuple(args.plugin_wheel))
        else:
            install(args.host, args.device, args.revision, args.ros_setup, args.token)
    except (ValueError, OSError, KeyError, zipfile.BadZipFile, subprocess.CalledProcessError) as exc:
        if isinstance(exc, subprocess.CalledProcessError):
            parser.exit(1, f"Installation stopped: {exc.cmd[0]} exited with code {exc.returncode}.\n")
        parser.exit(1, f"Installation stopped: {exc}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
