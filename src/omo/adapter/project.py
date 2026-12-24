"""Resolve project resources without importing or executing the controller."""
from __future__ import annotations

import ast
import hashlib
import json
import math
import warnings
from importlib.util import find_spec
from pathlib import Path

from botlab.compat import is_relative_to

from .._errors import ManifestError

ROBOT_METADATA = ".omo/robot.json"


def _file(root, name):
    try:
        path = (root / name).resolve(strict=True)
    except (ValueError, RuntimeError, OSError) as exc:
        raise ManifestError(f"{name}: cannot resolve project file: {exc}") from exc
    if not is_relative_to(path, root) or not path.is_file():
        raise ManifestError(f"{name}: expected a file within the project")
    return path


def _static_robot(root):
    """Local, unbuilt projects may declare their robot with literal paths."""
    path = _file(root, "controller.py")
    try:
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    except (SyntaxError, ValueError, OSError) as exc:
        raise ManifestError(f"controller.py: {exc}") from exc
    constructors = {"Robot"}
    constants = {}
    calls = []
    for stmt in tree.body:
        if isinstance(stmt, ast.ImportFrom) and stmt.module == "botlab":
            constructors.update(a.asname or a.name for a in stmt.names if a.name == "Robot")
        if isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 and isinstance(stmt.targets[0], ast.Name):
            key = stmt.targets[0].id
            constants[key] = stmt.value.value if isinstance(stmt.value, ast.Constant) else None
        value = getattr(stmt, "value", None)
        if isinstance(value, ast.Call):
            fn = value.func
            if ((isinstance(fn, ast.Name) and fn.id in constructors)
                    or (isinstance(fn, ast.Attribute) and fn.attr == "Robot")):
                def literal(item):
                    if isinstance(item, ast.Constant):
                        return item.value
                    return constants.get(item.id) if isinstance(item, ast.Name) else None

                args = {kw.arg: literal(kw.value) for kw in value.keywords}
                calls.append((literal(value.args[0]) if value.args else args.get("source"), args.get("preset")))
    if len(calls) != 1 or not all(isinstance(x, str) for x in calls[0]):
        raise ManifestError("controller.py: expected one Robot(model, preset=...) with static paths. "
                            "For dynamic declarations deploy a compiled project with .omo/robot.json")
    return (*calls[0], None)


def robot_metadata(root):
    """JSON numbers such as 1e-7 must survive a browser round trip."""
    root = root.resolve()

    def unique(pairs):
        result = dict(pairs)
        if len(result) != len(pairs):
            raise ValueError("duplicate key")
        return result

    try:
        return json.loads(_file(root, ROBOT_METADATA).read_text(encoding="utf-8"), object_pairs_hook=unique)
    except (OSError, ValueError, RecursionError) as exc:
        raise ManifestError(f"{ROBOT_METADATA}: invalid JSON: {exc}") from exc


def robot_paths(root: Path):
    root = root.resolve()
    if (root / ROBOT_METADATA).exists():
        data = robot_metadata(root)
        if not isinstance(data, dict) or data.keys() - {"resolutions"} != {"model", "preset", "control_hz"}:
            raise ManifestError(f"{ROBOT_METADATA}: expected model, preset and control_hz")
        model, preset, hz = data["model"], data["preset"], data["control_hz"]
        if type(hz) is not int or hz <= 0:
            raise ManifestError(f"{ROBOT_METADATA}: invalid control_hz")
    else:
        model, preset, hz = _static_robot(root)
    for key, name in (("model", model), ("preset", preset)):
        if (not isinstance(name, str) or not name.strip() or any(c in name for c in ("\\", ":", "\x00"))
                or any(p in ("", ".", "..") for p in name.split("/"))):
            raise ManifestError(f"robot.{key}: expected a project-relative path")
    if not preset.endswith(".preset.yaml"):
        raise ManifestError("robot.preset: expected a project-relative *.preset.yaml path")
    return model, preset, hz


def _sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _same(left, right):
    """Allow the last-bit differences of native and WASM MuJoCo."""
    if isinstance(left, dict):
        return isinstance(right, dict) and left.keys() == right.keys() and all(
            _same(value, right[key]) for key, value in left.items())
    if isinstance(left, list):
        return isinstance(right, list) and len(left) == len(right) and all(
            _same(item, right[i]) for i, item in enumerate(left))
    if type(left) in (float, int):
        return type(right) in (float, int) and math.isclose(left, right, abs_tol=1e-12)
    return type(left) is type(right) and left == right


def _snapshots(root):
    if not (root / ROBOT_METADATA).exists():
        return None
    data = robot_metadata(root)
    if not isinstance(data, dict) or "resolutions" not in data:
        return None  # Legacy deployments only carry paths and frequency.
    rows = data["resolutions"]
    if (not isinstance(rows, list) or not rows or any(
            not isinstance(row, dict) or not isinstance(row.get("id"), str) or not row["id"]
            or not isinstance(row.get("sources"), dict) or not isinstance(row.get("effective"), dict)
            for row in rows) or len({row["id"] for row in rows}) != len(rows)):
        raise ManifestError(f"{ROBOT_METADATA}: invalid robot resolutions")
    return {row["id"]: row for row in rows}


def _verify_snapshot(row, model, ref, model_digest, preset_digest, result, *, compiled=False):
    for key, value in (("model", model), ("preset", ref), ("model_sha256", model_digest),
                       ("preset_sha256", preset_digest)):
        if key not in row or row[key] != value:
            raise ManifestError(f"{ROBOT_METADATA}: {key} differs for {row['id']}")
    if result is None:
        raise ManifestError(f"{ROBOT_METADATA}: no active resolution for {row['id']}")
    sources = dict(result.sources)
    if compiled:
        # Plans materialize these fields before serialization. The compiled
        # model has independently verified their values at declaration time.
        for name in ("actionDimension", "jointNames", "jointQposOffset", "jointQvelOffset"):
            if row["sources"].get(name) == "mjcf" and sources.get(name) == "preset":
                sources[name] = "mjcf"
    for key, expected in (("effective", result.effective), ("sources", sources)):
        if not _same(row[key], expected):
            raise ManifestError(f"{ROBOT_METADATA}: {key} differs from resolved preset for {row['id']}")


def verify_deployment(root, robots, session):
    """Validate every scope, including HIL-only projects with no device profile."""
    from botlab.control_plan import PLAN_FILE

    root = Path(root).resolve()
    rows = _snapshots(root)
    if rows is None:
        return
    if rows.keys() != {robot["id"] for robot in robots}:
        raise ManifestError(f"{ROBOT_METADATA}: deployed robots differ from controller")
    for robot in robots:
        rid, model, ref = robot["id"], robot["source"], robot.get("preset")
        _verify_snapshot(rows[rid], model, ref, _sha256(_file(root, model)),
                         _sha256(_file(root, ref)) if ref else None, session.preset_resolution(rid),
                         compiled=(root / PLAN_FILE).is_file())


def needs_model(preset):
    """Verify declared layouts too, but keep complete profiles readable without MuJoCo."""
    limits = preset.get("limits") or {}
    if not isinstance(limits, dict):
        return False  # the SDK reports the malformed mapping
    return (find_spec("mujoco") is not None
            or any(key not in preset for key in ("actionDimension", "jointNames", "jointQposOffset", "jointQvelOffset"))
            or ("position" not in limits and "jointPositionLimits" not in preset)
            or ("effort" not in limits and "effortLimit" not in preset))


def _device_preset(root, model, ref, preset, digest, runtime):
    from botlab._errors import BotLabError
    from botlab._preset_resolution import resolve_preset, resolve_preset_path

    snapshots = _snapshots(root)
    config = {key: value for key, value in preset.items() if key != "kind"}
    try:
        if snapshots or needs_model(config):
            # Read-only monitoring may inspect incomplete bounds. Missing effort
            # stays pending and blocks output. The SDK still checks the layout.
            result = resolve_preset_path(
                config, _file(root, model), root=root, strict=False, runtime=runtime,
            )
        else:
            result = resolve_preset(config, strict=False, runtime=runtime)
    except (BotLabError, OSError, ImportError, TypeError, ValueError) as exc:
        raise ManifestError(f"{ref}: {exc}") from exc
    if snapshots:
        if len(snapshots) != 1:
            raise ManifestError(f"{ROBOT_METADATA}: device I/O requires one resolved robot")
        _verify_snapshot(next(iter(snapshots.values())), model, ref, digest, _sha256(_file(root, ref)), result)
    for message in result.warnings:
        warnings.warn(f"{ref}: {message}", stacklevel=3)
    # Keep the identity of unchanged recordings. Only promote missing bounds
    # for the real output gate. Working parameters and damping stay separate.
    merged = dict(preset)
    for key in ("actionDimension", "jointNames", "jointQposOffset", "jointQvelOffset", "actuatorJointOrder"):
        if key in result.effective:
            merged[key] = result.effective[key]
    limits = dict(merged.get("limits", {}))
    for key, old in (("position", "jointPositionLimits"), ("effort", "effortLimit")):
        merged.pop(old, None)
        values = result.effective.get("limits", {}).get(key)
        if key in limits or values is None:
            continue
        if key == "position":
            if result.sources["limits.position"] == "mjcf" and None in values.values():
                # A simulation joint with no stop is not evidence of hardware clearance.
                warnings.warn(f"{ref}: confirm unbounded device joints explicitly with limits.position null entries",
                              stacklevel=3)
                continue
            merged["limitPdTargetToJointRange"] = result.effective["limitPdTargetToJointRange"]
        limits[key] = values
    if "torqueSpeed" in limits:
        merged.pop("torqueSpeed", None)
    if limits:
        merged["limits"] = limits
    return merged


def resources(path):
    from .manifest import read_yaml

    if path is None:
        raise ManifestError("io: provide the project's config/sim2real.yaml path to resolve the robot preset")
    root = Path(path).parent.parent.resolve()
    model, ref, hz = robot_paths(root)
    preset = read_yaml(_file(root, ref))
    if not isinstance(preset, dict) or preset.get("kind") != "robot":
        raise ManifestError(f"robot.preset: {ref} must be a robot preset")
    runtime = "config/runtime.yaml"
    data = {}
    if hz is None or (root / runtime).exists():
        data = read_yaml(_file(root, runtime))
        value = data.get("control_hz") if isinstance(data, dict) else None
        if value is not None or hz is None:
            if type(value) is not int or value <= 0 or (hz is not None and value != hz):
                raise ManifestError(f"{runtime} control_hz: expected a positive integer matching the project")
            hz = value
    digest = _sha256(_file(root, model))
    preset = _device_preset(root, model, ref, preset, digest, data)
    names = preset.get("jointNames")
    if (not isinstance(names, list) or not names or not all(isinstance(n, str) and n.strip() for n in names)
            or len(set(names)) != len(names) or type(preset.get("actionDimension")) is not int
            or preset["actionDimension"] != len(names)):
        raise ManifestError(f"{ref}: expected actionDimension distinct jointNames in native order")
    return {"path": model, "sha256": digest}, ref, preset, hz
