"""Offline exporter for trusted BotLab projects. Run on the development machine.

Compilation imports the project's Python code. Only transfer the output directory
to the target. Run `omo-runtime check <output>/control-plan.json` to check native
operator and tensor support. The source digest of the two bundled examples covers
a temporary copy with the standard SDK entry point, as reported during export.
"""

import argparse
import shutil
import sys
from contextlib import contextmanager
from pathlib import Path
from tempfile import TemporaryDirectory

from botlab._errors import BotLabError
from botlab._project import STANDARD_PYTHON_MAIN, load_project
from botlab._release import _compiled_plan, _read_project_file, _require_asset_path
from botlab.hil._onnx import require_embedded_tensors

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
EXAMPLE_MAIN = (
    "from controller import create_controller\n\n"
    "from botlab import Simulation\n\n"
    "sim = Simulation.from_project()\n"
    "sim.run(create_controller(sim))\n"
)


@contextmanager
def compilation_source(root: Path):
    # Never rewrite a user's nonstandard entry point, even in an identically named project.
    main = root / "main.py"
    if (root in (EXAMPLES / "arm", EXAMPLES / "floating-arm") and not main.is_symlink()
            and main.read_text(encoding="utf-8") == EXAMPLE_MAIN):
        with TemporaryDirectory() as tmp:
            copy = shutil.copytree(root, Path(tmp) / root.name, symlinks=True,
                                   ignore=shutil.ignore_patterns("__pycache__"))
            (copy / "main.py").write_text(STANDARD_PYTHON_MAIN, encoding="utf-8")
            print("Example projectDigest covers a temporary copy with standardized main.py imports.",
                  file=sys.stderr)
            yield copy
    else:
        yield root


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
        _require_asset_path(source, "ONNX model")
        if ":" in source:
            raise BotLabError(f"Invalid model path: {source}")
        paths.add(source)
    return sorted(paths)


def export(root: Path, destination: Path):
    if destination.exists() or destination.is_symlink():
        raise FileExistsError(f"Output already exists: {destination}")
    with compilation_source(root.resolve(strict=True)) as source:
        project = load_project(source)
        plan = project.compiled_plan
        if not plan or any(r["kind"] == "scene" and r["config"].get("effects")
                           for r in project.manifest["resources"]):
            raise BotLabError("A static plan cannot execute Python controllers, modifiers or scene callbacks")
        if "controllers" in plan:
            raise BotLabError("The native runtime requires a single controller")
        if any(node["type"] == "proc-python" for node in plan["nodes"]):
            raise BotLabError("A static plan cannot execute Python compute() callbacks")
        _, payload = _compiled_plan(project)
        models = model_paths(project, plan)
        destination.mkdir(parents=True, exist_ok=False)
        try:
            for relative in models:
                data = _read_project_file(source, relative, "ONNX model")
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
