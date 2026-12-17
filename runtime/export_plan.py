"""Offline exporter for trusted BotLab projects. Run on the development machine.

Compilation imports the project's Python code. Only transfer the output directory
to the target. Run `omo-runtime check <output>/control-plan.json` to check native
operator and tensor support. Examples and user projects must use the same standard
SDK entry point. The exporter never rewrites their source files.
"""

import argparse
import shutil
import sys
from pathlib import Path

from botlab.control_plan import BotLabError, export_control_plan, load_project
from botlab.hil.onnx import require_embedded_tensors


def model_paths(project, plan):
    models = {r["id"]: r["source"] for r in project.manifest["resources"] if r["kind"] == "model"}
    paths = set()
    for node in plan["nodes"]:
        if node["type"] != "model-onnx":
            continue
        data = node["data"]
        resource = data.get("resourceId")
        if "policies" in data or resource not in models:
            raise BotLabError("Native model nodes require one declared model resource")
        source = models[resource]
        if (not source.startswith("assets/") or ":" in source or "\\" in source
                or any(part in ("", ".", "..") for part in source.split("/"))):
            raise BotLabError(f"Invalid model path: {source}")
        paths.add(source)
    return sorted(paths)


def export(root: Path, destination: Path):
    if destination.exists() or destination.is_symlink():
        raise FileExistsError(f"Output already exists: {destination}")
    source = root.resolve(strict=True)
    project = load_project(source)
    plan = project.compiled_plan
    if not plan or any(r["kind"] == "scene" and r["config"].get("effects")
                       for r in project.manifest["resources"]):
        raise BotLabError("A static plan cannot execute Python controllers, modifiers or scene callbacks")
    if "controllers" in plan:
        raise BotLabError("The native runtime requires a single controller")
    if any(node["type"] == "proc-python" for node in plan["nodes"]):
        raise BotLabError("A static plan cannot execute Python compute() callbacks")
    payload = export_control_plan(project)
    models = model_paths(project, plan)
    destination.mkdir(parents=True, exist_ok=False)
    try:
        for relative in models:
            model = (source / relative).resolve(strict=True)
            if source not in model.parents or not model.is_file():
                raise BotLabError(f"ONNX model must be a project file: {relative}")
            data = model.read_bytes()
            require_embedded_tensors(data)
            target = destination / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            with target.open("xb") as out:
                out.write(data)
        with (destination / "control-plan.json").open("xb") as out:
            out.write(payload)
    except BaseException:
        shutil.rmtree(destination)
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("project", type=Path, help="trusted project source directory")
    parser.add_argument("output", type=Path, help="new standalone runtime directory")
    args = parser.parse_args()
    try:
        export(args.project, args.output.absolute())
    except (BotLabError, OSError, ValueError) as error:
        parser.error(str(error))
    print(args.output / "control-plan.json")


if __name__ == "__main__":
    sys.dont_write_bytecode = True
    main()
