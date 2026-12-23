"""Resolve project resources without importing or executing the controller."""
from __future__ import annotations

import ast
import hashlib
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


def robot_paths(root: Path):
    from .manifest import read_yaml

    root = root.resolve()
    if (root / ROBOT_METADATA).exists():
        data = read_yaml(_file(root, ROBOT_METADATA))
        if not isinstance(data, dict) or data.keys() != {"model", "preset", "control_hz"}:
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


def resources(path):
    from .manifest import read_yaml

    if path is None:
        raise ManifestError("io: provide the project's config/sim2real.yaml path to resolve the robot preset")
    root = Path(path).parent.parent.resolve()
    model, ref, hz = robot_paths(root)
    preset = read_yaml(_file(root, ref))
    if not isinstance(preset, dict) or preset.get("kind") != "robot":
        raise ManifestError(f"robot.preset: {ref} must be a robot preset")
    names = preset.get("jointNames")
    if (not isinstance(names, list) or not names or not all(isinstance(n, str) and n.strip() for n in names)
            or len(set(names)) != len(names) or type(preset.get("actionDimension")) is not int
            or preset["actionDimension"] != len(names)):
        raise ManifestError(f"{ref}: expected actionDimension distinct jointNames in native order")
    runtime = "config/runtime.yaml"
    if hz is None or (root / runtime).exists():
        data = read_yaml(_file(root, runtime))
        value = data.get("control_hz") if isinstance(data, dict) else None
        if value is not None or hz is None:
            if type(value) is not int or value <= 0 or (hz is not None and value != hz):
                raise ManifestError(f"{runtime} control_hz: expected a positive integer matching the project")
            hz = value
    digest = hashlib.sha256()
    with _file(root, model).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return {"path": model, "sha256": digest.hexdigest()}, ref, preset, hz
