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

CHECK = """
from importlib import metadata, util
import base64, hashlib, json, pathlib, sys
d = metadata.distribution("onboard-magic-os")
for file in d.files or ():
    if file.hash and file.hash.mode == "sha256":
        digest = hashlib.sha256(file.locate().read_bytes()).digest()
        if base64.urlsafe_b64encode(digest).rstrip(b"=").decode() != file.hash.value:
            raise RuntimeError(f"Installed file differs from RECORD: {file}")
# The target-specific extensions are built after pip, outside the wheel's RECORD.
# Check both before importing the kernel. ROS is loaded only in its own environment.
extra = {}
files = {str(file) for file in d.files or ()}
record = pathlib.Path(sys.prefix) / "release.json"
previous = json.loads(record.read_text())["runtime"] if record.exists() else None
for builder, module in (("_build_native", "_native"), ("_build_ros", "_ros_native")):
    if f"omo/{builder}.py" not in files:
        continue  # Keep the original manifest shape for older releases.
    spec = util.find_spec(f"omo.{module}")
    digest = None
    if spec is not None:
        path = pathlib.Path(spec.origin)
        if path.is_symlink() or path.parent != d.locate_file("omo"):
            raise RuntimeError(f"Unexpected OMO extension location: {module}")
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
    key = module[1:] + "_sha256"
    extra[key] = digest
    if previous is not None and previous[key] != digest:
        raise RuntimeError(f"Installed OMO extension changed: {module}")
if "native_sha256" in extra:
    from omo._kernel import native
    # Rollback checks the ABI of the selected release, not the newest wheel.
    methods = ("run_graph", "affine", "vector_math", "clamp", "finite_column", "float_column",
               "valid_indices", "encode_json", "decode_json")
    if "omo/native/observations.cpp" in files:
        methods += ("mux", "position_pd", "observation_unchanged", "finite_coordinates")
    if "botlab/_runtime/_static_plan.py" in files or "omo/_plan_kernel.py" in files:
        methods += ("Plan",)
    if "omo/native/joints.cpp" in files:
        methods += ("joint_command",)
    if "omo/native/joint_state.cpp" in files:
        methods += ("joint_state",)
    if native is not None and not all(callable(getattr(native, name, None)) for name in methods):
        raise RuntimeError("Missing OMO kernel methods")
import botlab, omo, mujoco, numpy, onnxruntime, rfc8785, websockets, yaml
if d.version != omo.__version__:
    raise RuntimeError("OMO version mismatch")
prefix = pathlib.Path(sys.prefix).resolve()
omo_init = pathlib.Path(d.locate_file("omo/__init__.py")).resolve()
actual_omo = pathlib.Path(omo.__file__).resolve()
if actual_omo != omo_init or not actual_omo.is_relative_to(prefix):
    raise RuntimeError(f"Unexpected package path {actual_omo}")
if "omo/_pin.py" in files:
    # Pinned schema: botlab comes from its own distribution at the pinned commit
    # or the wheelhouse wheel whose sources match the pin.
    from omo._pin import BOTLAB_VERSION, REQUIREMENT, verify
    requirements = list(d.requires or ())
    if REQUIREMENT not in requirements:
        raise RuntimeError(f"OMO metadata does not require {REQUIREMENT}")
    if any(str(file) == "botlab" or str(file).startswith("botlab/") for file in files):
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
    if botlab_root != botlab_init.parent or not botlab_root.is_relative_to(prefix):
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
        if actual != expected or not actual.is_relative_to(prefix):
            raise RuntimeError(f"Unexpected package path {actual}")
    try:
        metadata.distribution("botlab-python")
    except metadata.PackageNotFoundError:
        pass
    else:
        raise RuntimeError("Conflicting botlab-python distribution")
print(json.dumps({"version": d.version, "botlab": botlab.__version__, **extra,
                  "packages": {p.name: p.version for p in metadata.distributions()}}))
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


def pinned_botlab_wheel(wheel: Path) -> bool:
    """Whether this OMO wheel declares the pinned botlab-python dependency."""
    with zipfile.ZipFile(wheel) as archive:
        names = [
            name for name in archive.namelist()
            if name.count("/") == 1 and name.startswith("onboard_magic_os-")
            and name.endswith(".dist-info/METADATA")
        ]
        if len(names) != 1:
            raise ValueError(f"Expected one OMO METADATA in {wheel}")
        metadata = Parser().parsestr(archive.read(names[0]).decode("utf-8"))
    return any(
        requirement.startswith("botlab-python @ ")
        for requirement in metadata.get_all("Requires-Dist") or ()
    )


def manifest(wheels: list[Path]) -> str:
    return "".join(f"{sha256(path)}  {path.name}\n" for path in wheels)


def check_digest(actual: str, expected: str) -> None:
    if not re.fullmatch("[0-9a-fA-F]{64}", expected) or actual != expected.lower():
        raise ValueError(f"SHA-256 mismatch, got {actual}")


def clean_env() -> dict[str, str]:
    return {
        k: v for k, v in os.environ.items()
        if not k.startswith(("PIP_", "UV_", "PYTHON", "BOTLAB_", "OMO_"))
        and k not in {"VIRTUAL_ENV", "CONDA_PREFIX"}
    } | {"PIP_CONFIG_FILE": os.devnull, "PYTHONNOUSERSITE": "1"}


def verify(release: Path) -> dict:
    def output(command):
        return subprocess.check_output(command, env=clean_env(), cwd=release, text=True)

    binaries = release / "bin"
    result = json.loads(output([binaries / "python", "-I", "-c", CHECK]))
    if output([binaries / "omo", "--version"]).strip() != "omo " + result["version"]:
        raise ValueError("OMO CLI version mismatch")
    pinned = output([
        binaries / "python", "-I", "-c",
        "from importlib import metadata; "
        "print('omo/_pin.py' in {str(f) for f in (metadata.distribution('onboard-magic-os').files or ())})",
    ]).strip()
    if pinned == "True":
        # OMO's board agent carries the byte pipes; botlab-agent is botlab-python's.
        if "--pipe" not in output(
            [binaries / "python", "-I", "-m", "omo.hil.agent", "connect", "--help"]
        ):
            raise ValueError("The installed OMO Agent lacks pipe support")
        output([binaries / "python", "-I", "-m", "omo.hil.gateway", "--help"])
        for name in ("botlab", "botlab-agent", "botlab-hil-gateway"):
            output([binaries / name, "--help"])
    else:
        # Release installed before botlab-python became a dependency.
        if "--pipe" not in output([binaries / "botlab-agent", "--help"]):
            raise ValueError("The installed Agent lacks OMO pipe support")
        for name in ("botlab", "botlab-hil-gateway"):
            output([binaries / name, "--help"])
    return result


def populate(release: Path, wheel: Path, links: Path, args: argparse.Namespace) -> None:
    python = release / "bin" / "python"
    env = clean_env()
    if args.uv:
        uv = [str(args.uv.resolve()), "--offline", "--no-config", "--no-cache"]
        subprocess.run([*uv, "venv", "--python", sys.executable, release], env=env, check=True)
        install = [*uv, "pip", "install", "--python", python]
    else:
        venv.EnvBuilder(with_pip=not args.pip).create(release)
        if args.pip:
            # A trusted local pip wheel also works on minimal Linux without ensurepip.
            boot = "import runpy,sys;sys.path.insert(0,sys.argv.pop(1));runpy.run_module('pip',run_name='__main__')"
            install = [python, "-I", "-c", boot, str(args.pip.resolve(strict=True))]
        else:
            install = [python, "-I", "-m", "pip"]
        install += ["--disable-pip-version-check", "--no-cache-dir", "install"]
    if pinned_botlab_wheel(wheel):
        botlab = botlab_wheel(links).resolve()
        offline = [*install, "--no-index", "--find-links", links]
        # OMO's metadata pins botlab-python to a git commit, which neither pip
        # nor an offline wheelhouse can resolve from a wheel. Install the
        # wheelhouse's botlab-python (with the runtime extras OMO's runtime
        # extra names) first, then OMO without resolving that requirement;
        # verify() checks the pinned sources after installation.
        subprocess.run(
            [*offline, "--only-binary=:all:", f"botlab-python[runtime] @ {botlab.as_uri()}"],
            env=env, cwd=release, check=True, stdout=sys.stderr,
        )
        subprocess.run(
            [*offline, "--no-deps", f"onboard-magic-os @ {wheel.resolve().as_uri()}"],
            env=env, cwd=release, check=True, stdout=sys.stderr,
        )
    else:
        # Unmigrated wheel: botlab was bundled; resolve its dependencies directly.
        subprocess.run(
            [*install, "--no-index", "--only-binary=:all:", "--find-links", links,
             f"{wheel}[runtime]"],
            env=env, cwd=release, check=True, stdout=sys.stderr,
        )
    # Old wheels also remain installable for migration and rollback tests.
    build = """
from importlib import import_module, util
for name in ("omo._build_native", "omo._build_ros"):
    if util.find_spec(name) is not None:
        output = import_module(name).build(optional=True)
        if output:
            print(f"Built {output}")
"""
    subprocess.run([python, "-I", "-c", build], env=env, cwd=release,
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
                result = activate(root, previous)
            else:
                result = install(root, args)
            print(json.dumps(result))
        return 0
    except (ValueError, OSError, KeyError, subprocess.CalledProcessError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
