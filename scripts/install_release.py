"""Install one verified OMO wheel offline, or switch back to the previous environment.

Run with the target Python on Linux or macOS. This tool manages only its own
runtime directories and symlinks. It never starts services or opens ROS nodes.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import venv
import zipfile
from email.parser import Parser
from pathlib import Path

# A two-element float32 Add(x, x), IR 7 / opset 13. No onnx package,
# project files, accelerator or network needed. Keep native aborts isolated.
ORT_CHECK = """
import base64, resource
resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
import numpy as np
import onnxruntime as ort
model = base64.b64decode("CAc6NwoOCgF4CgF4EgF5IgNBZGQSA29tb1oPCgF4EgoKCAgBEgQKAggCYg8KAXkSCgoICAESBAoCCAJCBAoAEA0=")
options = ort.SessionOptions()
options.intra_op_num_threads = options.inter_op_num_threads = 1
session = ort.InferenceSession(model, options, providers=["CPUExecutionProvider"])
x = np.array([1.5, -2.0], dtype=np.float32)
y, = session.run(None, {"x": x})
if not np.array_equal(y, x + x):
    raise RuntimeError("Incorrect ONNX Runtime CPU result")
"""

BUILD = """
from importlib import util

if util.find_spec("omo._build_ros") is not None:
    from omo import _build_ros
    output = _build_ros.build(optional=True)
    if output:
        print(f"Built {output}")
if util.find_spec("omo._build_ros1") is not None:
    from omo import _build_ros1
    output = _build_ros1.build(optional=True)
    if output:
        print(f"Built {output}")
"""

CHECK = """
from importlib import machinery, metadata, util
import base64, hashlib, json, os, pathlib, sys
d = metadata.distribution("onboard-magic-os")
distributions = [d]
try:
    r1 = metadata.distribution("omo-huixi-r1")
except metadata.PackageNotFoundError:
    pass
else:
    # Validate the release's plugin on activation and rollback without claiming the RPU.
    engine = pathlib.Path(r1.locate_file("omo_huixi_r1/omo-r1-engine"))
    if not engine.is_file() or engine.is_symlink() or not os.access(engine, os.X_OK):
        raise RuntimeError("Missing executable Huixi R1 engine")
    entries = [e.value for e in r1.entry_points if e.group == "botlab.inference.backends" and e.name == "huixi"]
    if entries != ["omo_huixi_r1:create_backend"]:
        raise RuntimeError("Invalid Huixi R1 entry point")
    distributions.append(r1)
for dist in distributions:
    for file in dist.files or ():
        if file.hash and file.hash.mode == "sha256":
            digest = hashlib.sha256(file.locate().read_bytes()).digest()
            if base64.urlsafe_b64encode(digest).rstrip(b"=").decode() != file.hash.value:
                raise RuntimeError(f"Installed file differs from RECORD: {file}")
# The target-specific extensions are built after pip, outside the wheel's RECORD.
# Check all of them without loading any: ROS is loaded only in its own environment.
extra = {}
files = {str(file) for file in d.files or ()}
record = pathlib.Path(sys.prefix) / "release.json"
previous = json.loads(record.read_text())["runtime"] if record.exists() else None
# A release that still ships omo._native (its builder is in the wheel) keeps its kernel checks, so a
# rollback to it is verified as before. Wheels made after the kernel was dropped have neither the
# builder nor the extension and record no native digest.
# Only an explicit rollback may return to a recorded Python-only release.
legacy = "--rollback" in sys.argv[1:] and previous is not None and previous.get("native_sha256") is None
for builder, module in (("_build_native", "_native"), ("_build_ros", "_ros_native"), ("_build_ros1", "_ros1_native")):
    if f"omo/{builder}.py" not in files:
        continue  # Keep the original manifest shape for older releases; new wheels ship no kernel.
    spec = util.find_spec(f"omo.{module}")
    digest = None
    if spec is not None:
        if not isinstance(spec.loader, machinery.ExtensionFileLoader):
            raise RuntimeError(f"Expected a compiled OMO extension: {module}")
        path = pathlib.Path(spec.origin)
        if path.is_symlink() or path.parent != d.locate_file("omo"):
            raise RuntimeError(f"Unexpected OMO extension location: {module}")
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
    elif module == "_native" and not legacy:
        raise RuntimeError("Missing required OMO C++ kernel (omo._native)")
    key = module[1:] + "_sha256"
    extra[key] = digest
    if previous is not None and previous[key] != digest:
        raise RuntimeError(f"Installed OMO extension changed: {module}")
if extra.get("native_sha256"):
    from omo._kernel import native
    # Rollback checks the ABI of the selected release, not the newest wheel.
    methods = ("run_graph", "affine", "vector_math", "clamp", "finite_column", "float_column",
               "valid_indices", "encode_json", "decode_json", "decode_envelope", "pd_columns")
    if "omo/native/observations.cpp" in files:
        methods += ("mux", "position_pd", "fill_observations", "observation_unchanged", "finite_coordinates")
    if "botlab/_runtime/_static_plan.py" in files or "omo/_plan_kernel.py" in files:
        methods += ("Plan",)
    if "omo/native/joints.cpp" in files:
        methods += ("joint_command",)
    if "omo/native/joint_state.cpp" in files:
        methods += ("joint_state",)
    if not all(callable(getattr(native, name, None)) for name in methods):
        raise RuntimeError("Missing OMO kernel methods")
import botlab, omo, mujoco, numpy, onnxruntime, rfc8785, websockets, yaml
if d.version != omo.__version__:
    raise RuntimeError("OMO version mismatch")
# Old releases shipped the standalone Agent. Preserve their recorded metadata
# for rollback, and verify the built-in controller endpoint on newer releases.
if "omo/_pin.py" in files or "omo/gateway.py" in files or "botlab/hil/agent.py" not in files:
    from botlab.hil import gateway, protocol
    from omo.gateway import serve_controller
    if protocol.VERSION != 2 or not callable(serve_controller) or not callable(gateway.make_server):
        raise RuntimeError("Expected an OMO controller gateway with HIL v2")
    # The pinned dependency supplies its own generic Agent. Only older
    # self-contained controller wheels must omit that module entirely.
    if "omo/_pin.py" not in files and util.find_spec("botlab.hil.agent") is not None:
        raise RuntimeError("Unexpected standalone HIL Agent")
    extra["controller_gateway"] = protocol.VERSION
prefix = pathlib.Path(sys.prefix).resolve()
omo_init = pathlib.Path(d.locate_file("omo/__init__.py")).resolve()
actual_omo = pathlib.Path(omo.__file__).resolve()
if actual_omo != omo_init or prefix not in actual_omo.parents:
    raise RuntimeError(f"Unexpected package path {actual_omo}")
if "omo/_pin.py" in files:
    # Pinned schema: botlab comes from its own distribution at the pinned commit
    # or the wheelhouse wheel whose sources match the pin.
    from omo._pin import BOTLAB_VERSION, REQUIREMENT, verify
    requirements = list(d.requires or ())
    if any(item.startswith("cryptography>=") for item in requirements):
        # Verify that the target can load the native crypto dependency before
        # switching releases. Older wheels predate encrypted direct sessions.
        from cryptography.hazmat.primitives.ciphers.aead import AESGCM
        from cryptography.hazmat.primitives.kdf.hkdf import HKDF
    if REQUIREMENT not in requirements:
        raise RuntimeError(f"OMO metadata does not require {REQUIREMENT}")
    if any(file == "botlab" or file.startswith("botlab/") for file in files):
        raise RuntimeError("OMO wheel must not bundle botlab/")
    pinned = verify()
    try:
        botlab_dist = metadata.distribution("botlab-python")
    except metadata.PackageNotFoundError as error:
        raise RuntimeError("Missing botlab-python distribution") from error
    if botlab_dist.version != BOTLAB_VERSION or pinned["version"] != botlab.__version__:
        raise RuntimeError("botlab-python version mismatch")
    botlab_root = pathlib.Path(botlab.__file__).resolve().parent
    botlab_init = pathlib.Path(botlab_dist.locate_file("botlab/__init__.py")).resolve()
    if botlab_root != botlab_init.parent or prefix not in botlab_root.parents:
        raise RuntimeError(f"Unexpected botlab package path {botlab_root}")
    if botlab_root == omo_init.parent:
        raise RuntimeError("botlab must not come from the OMO distribution")
    scripts = {item.name: item.value for item in d.entry_points if item.group == "console_scripts"}
    if scripts != {"omo": "omo._cli:main"}:
        raise RuntimeError(f"Unexpected OMO console scripts: {scripts}")
    botlab_scripts = {item.name: item.value for item in botlab_dist.entry_points
                      if item.group == "console_scripts"}
    expected = {"botlab": "botlab._cli:main", "botlab-agent": "botlab.hil.agent:main",
                "botlab-hil-gateway": "botlab.hil.gateway:main"}
    if botlab_scripts != expected:
        raise RuntimeError(f"Unexpected botlab-python console scripts: {botlab_scripts}")
else:
    # Unmigrated release: botlab was bundled in the OMO wheel. Kept strictly so
    # rollback can verify a release installed before the botlab-python dependency.
    for module in (botlab, omo):
        actual = pathlib.Path(module.__file__).resolve()
        expected = pathlib.Path(d.locate_file(module.__name__ + "/__init__.py")).resolve()
        if actual != expected or prefix not in actual.parents:
            raise RuntimeError(f"Unexpected package path {actual}")
    try:
        metadata.distribution("botlab-python")
    except metadata.PackageNotFoundError:
        pass
    else:
        raise RuntimeError("Conflicting botlab-python distribution")
print(json.dumps({"version": d.version, "botlab": botlab.__version__, **extra,
                  "packages": {p.metadata["Name"]: p.version for p in metadata.distributions()}}))
"""


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def dependencies(folder: Path) -> list[Path]:
    """Dependency wheels of one release: OMO is passed separately, old OMO
    releases stay out, and botlab-python is a dependency like any other."""
    wheels = []
    for path in sorted(folder.glob("*.whl")):
        if path.name.partition("-")[0].lower() == "onboard_magic_os":
            continue
        if path.is_symlink() or not path.is_file():
            raise ValueError(f"Expected a regular wheel: {path}")
        wheels.append(path)
    if not wheels:
        raise ValueError(f"No dependency wheels found under {folder}")
    return wheels


def botlab_wheel(links: Path) -> Path:
    """The one botlab-python wheel the offline install uses."""
    matches = sorted(links.glob("botlab_python-*.whl"))
    if len(matches) != 1:
        raise ValueError(
            f"Expected exactly one botlab_python wheel in {links}, found {len(matches)}"
        )
    return matches[0]


def wheel_requirements(wheel: Path) -> list[str]:
    """Read OMO dependencies without asking pip to resolve a Git URL offline."""
    with zipfile.ZipFile(wheel) as archive:
        names = [
            name for name in archive.namelist()
            if name.count("/") == 1 and name.startswith("onboard_magic_os-")
            and name.endswith(".dist-info/METADATA")
        ]
        if len(names) != 1:
            raise ValueError(f"Expected one OMO METADATA in {wheel}")
        metadata = Parser().parsestr(archive.read(names[0]).decode("utf-8"))
    return metadata.get_all("Requires-Dist", [])


def manifest(wheels: list[Path]) -> str:
    return "".join(f"{sha256(path)}  {path.name}\n" for path in wheels)


def check_digest(actual: str, expected: str) -> None:
    if not re.fullmatch("[0-9a-fA-F]{64}", expected) or actual != expected.lower():
        raise ValueError(f"SHA-256 mismatch, got {actual}")


def clean_env() -> dict[str, str]:
    env = {
        k: v for k, v in os.environ.items()
        if not k.startswith(("PIP_", "UV_", "PYTHON", "BOTLAB_", "OMO_"))
        and k not in {"VIRTUAL_ENV", "CONDA_PREFIX"}
    }
    env.update(PIP_CONFIG_FILE=os.devnull, PYTHONNOUSERSITE="1")
    return env


def check_ort(release: Path) -> None:
    try:
        subprocess.run([release / "bin/python", "-I", "-c", ORT_CHECK], check=True,
                       cwd=release, env=clean_env(), timeout=30, stdout=sys.stderr)
    except subprocess.TimeoutExpired as exc:
        raise ValueError("ONNX Runtime CPU inference timed out after 30 seconds") from exc
    except subprocess.CalledProcessError as exc:
        raise ValueError(f"ONNX Runtime CPU inference failed (exit {exc.returncode}). "
                         "Check CPU topology and the offline wheel versions.") from exc


def verify(release: Path, *, rollback: bool = False) -> dict:
    def output(command):
        return subprocess.check_output(command, env=clean_env(), cwd=release, text=True)

    binaries = release / "bin"
    check_ort(release)
    options = ["--rollback"] if rollback else []
    result = json.loads(output([binaries / "python", "-I", "-c", CHECK, *options]))
    if output([binaries / "omo", "--version"]).strip() != "omo " + result["version"]:
        raise ValueError("OMO CLI version mismatch")
    if "controller_gateway" in result:
        help_text = output([binaries / "omo", "serve", "--help"])
        if not all(flag in help_text for flag in ("--device", "--direct-token-file")):
            raise ValueError("The installed OMO service lacks controller gateway options")
    output([binaries / "botlab", "--help"])
    return result


def populate(release: Path, wheel: Path, links: Path, args: argparse.Namespace) -> None:
    python = release / "bin" / "python"
    env = clean_env()
    if args.uv:
        uv = [str(args.uv.resolve()), "--offline", "--no-config", "--no-cache"]
        subprocess.run([*uv, "venv", "--python", sys.executable, release], env=env, check=True)
        install = [*uv, "pip", "install", "--python", python]
    else:
        # macOS standalone builds find libpython relative to the interpreter.
        # Preserve that location, as python -m venv does on POSIX.
        venv.EnvBuilder(symlinks=True, with_pip=not args.pip).create(release)
        if args.pip:
            # A trusted local pip wheel also works on minimal Linux without ensurepip.
            boot = "import runpy,sys;sys.path.insert(0,sys.argv.pop(1));runpy.run_module('pip',run_name='__main__')"
            install = [python, "-I", "-c", boot, str(args.pip.resolve(strict=True))]
        else:
            install = [python, "-I", "-m", "pip"]
        install += ["--disable-pip-version-check", "--no-cache-dir", "install"]
    requirements = wheel_requirements(wheel)
    if any(item.startswith("botlab-python @ ") for item in requirements):
        botlab = botlab_wheel(links).resolve()
        offline = [*install, "--no-index", "--find-links", links]
        # OMO's metadata pins botlab-python to a git commit, which neither pip
        # nor an offline wheelhouse can resolve from a wheel. Install the
        # wheelhouse's botlab-python (with the runtime extras OMO's runtime
        # extra names) first, then OMO without resolving that requirement;
        # verify() checks the pinned sources after installation.
        # What OMO's runtime extra names besides botlab-python is OMO's own
        # dependency: the direct channel, and the JPEG decoder the BotLab page's
        # camera frames need. Derive them from the candidate so older releases
        # remain installable.
        own = sorted({item.partition(";")[0].strip() for item in requirements
                      if "extra == 'runtime'" in item and not item.startswith("botlab-python")})
        subprocess.run(
            [*offline, "--only-binary=:all:", *own, f"botlab-python[runtime] @ {botlab.as_uri()}"],
            env=env, cwd=release, check=True, stdout=sys.stderr,
        )
        # Only this named, optional wheel is installed alongside OMO. Its NumPy
        # dependency is already in the runtime. The board supplies its system libraries.
        plugins = sorted(links.glob("omo_huixi_r1-*.whl"))
        if len(plugins) > 1:
            raise ValueError("Expected at most one omo_huixi_r1 wheel")
        subprocess.run(
            [*offline, "--no-deps", f"onboard-magic-os @ {wheel.resolve().as_uri()}",
             *(f"omo-huixi-r1 @ {p.resolve().as_uri()}" for p in plugins)],
            env=env, cwd=release, check=True, stdout=sys.stderr,
        )
    else:
        # Unmigrated wheel: botlab was bundled; resolve its dependencies directly.
        subprocess.run(
            [*install, "--no-index", "--only-binary=:all:", "--find-links", links,
             f"{wheel}[runtime]"],
            env=env, cwd=release, check=True, stdout=sys.stderr,
        )
    subprocess.run([python, "-I", "-c", BUILD], env=env, cwd=release,
                   check=True, stdout=sys.stderr)


def target(root: Path, name: str) -> Path | None:
    link = root / name
    if not link.is_symlink():
        if link.exists():
            raise ValueError(f"Refusing to replace {link} (not a managed symlink)")
        return None
    path = link.resolve(strict=True)
    if path.parent != root / "releases" or not (path / "release.json").is_file():
        raise ValueError(f"Invalid release symlink {link}")
    return path


def activate(root: Path, release: Path, *, verified: dict | None = None) -> dict:
    record = json.loads((release / "release.json").read_text(encoding="utf-8"))
    if record["id"] != release.name or record["runtime"] != (verified if verified is not None else verify(release)):
        raise ValueError("Installed environment differs from its recorded release")
    current = target(root, "current")
    if current != release:
        previous = target(root, "previous")
        with tempfile.TemporaryDirectory(dir=root) as scratch:
            staging = Path(scratch)
            (staging / "current").symlink_to(release.relative_to(root))
            if current is not None:
                # Prepare every link before touching the live pair, even on a full disk.
                if previous is not None:
                    (staging / "restore").symlink_to(previous.relative_to(root))
                (staging / "previous").symlink_to(current.relative_to(root))
                os.replace(staging / "previous", root / "previous")
            try:
                os.replace(staging / "current", root / "current")
            except OSError:
                if current is not None:
                    if previous is not None:
                        os.replace(staging / "restore", root / "previous")
                    else:
                        (root / "previous").unlink()
                raise
    return {"current": str(release), "sha256": record["sha256"],
            "version": record["runtime"]["version"], "changed": current != release}


def install(root: Path, args: argparse.Namespace) -> dict:
    wheel = args.wheel.resolve(strict=True)
    if not re.fullmatch(r"onboard_magic_os-[\w.+!-]+\.whl", wheel.name):
        raise ValueError("Expected an onboard_magic_os wheel")
    digest = sha256(wheel)
    check_digest(digest, args.sha256)
    wheels = dependencies(args.wheelhouse.resolve(strict=True))
    checks = manifest(wheels)
    bundle = hashlib.sha256(checks.encode()).hexdigest()
    if args.wheelhouse_sha256:
        check_digest(bundle, args.wheelhouse_sha256)
    abi = sys.implementation.cache_tag
    name = hashlib.sha256(f"{abi}/{digest}/{bundle}".encode()).hexdigest()
    release = root / "releases" / name
    if release.is_symlink():
        raise ValueError("Refusing a symlink in place of a release directory")
    if release.exists():
        record = json.loads((release / "release.json").read_text(encoding="utf-8"))
        if record["sha256"] != digest or record["wheelhouse_sha256"] != bundle:
            raise ValueError("Conflicting release metadata")
        return activate(root, release)
    # Venv scripts contain absolute paths, so build in the final directory.
    # Only a complete and tested directory will become current.
    release.mkdir(mode=0o700)
    try:
        with tempfile.TemporaryDirectory(dir=root) as scratch:
            links = Path(scratch)
            for path in wheels:
                (links / path.name).symlink_to(path)
            copy = links / wheel.name
            shutil.copyfile(wheel, copy)
            check_digest(sha256(copy), digest)
            populate(release, copy, links, args)
            if manifest(wheels) != checks:
                raise ValueError("The wheelhouse changed during installation")
        record = {"id": name, "sha256": digest, "wheelhouse_sha256": bundle,
                  "python": sys.version, "runtime": verify(release)}
        (release / "dependencies.sha256").write_text(checks, encoding="utf-8")
        (release / "release.json").write_text(json.dumps(record, indent=2), encoding="utf-8")
    except BaseException:
        shutil.rmtree(release)
        raise
    return activate(root, release, verified=record["runtime"])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("~/.omo/runtime"))
    commands = parser.add_subparsers(dest="op", required=True)
    add = commands.add_parser("install")
    add.add_argument("wheel", type=Path)
    add.add_argument("--sha256", required=True)
    add.add_argument("--wheelhouse", required=True, type=Path)
    add.add_argument("--wheelhouse-sha256")
    installer = add.add_mutually_exclusive_group()
    installer.add_argument("--pip", type=Path, help="trusted local pip wheel, for Python without ensurepip")
    installer.add_argument("--uv", type=Path, help="path to a local uv binary")
    commands.add_parser("rollback")
    commands.add_parser("digest").add_argument("wheelhouse", type=Path)
    args = parser.parse_args()
    try:
        if args.op == "digest":
            print(hashlib.sha256(manifest(dependencies(args.wheelhouse)).encode()).hexdigest())
            return 0
        if os.name != "posix":
            parser.error("the symlink-based installer requires Linux or macOS")
        import fcntl

        root = args.root.expanduser().resolve()
        root.mkdir(mode=0o700, parents=True, exist_ok=True)
        with (root / ".install.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            if (root / "releases").is_symlink():
                raise ValueError("Unexpected symlink at releases")
            (root / "releases").mkdir(exist_ok=True)
            if args.op == "rollback":
                previous = target(root, "previous")
                if previous is None:
                    raise ValueError("No previous release to restore")
                result = activate(root, previous, verified=verify(previous, rollback=True))
            else:
                result = install(root, args)
            print(json.dumps(result))
        return 0
    except (ValueError, OSError, KeyError, subprocess.CalledProcessError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
