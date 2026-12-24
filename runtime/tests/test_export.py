"""Exercise the development-machine exporter without needing a native build."""

import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
from botlab.control_plan import ignored_project_path, is_runtime_result_file, validate_control_plan

ROOT = Path(__file__).resolve().parents[2]
EXAMPLES = ROOT / "examples"


def run_export(project, target):
    # Use the same SDK checkout as validate_control_plan in this process.
    return subprocess.run(
        [sys.executable, "runtime/export_plan.py", project, target], cwd=ROOT,
        timeout=20, text=True, capture_output=True, check=False,
    )


def copy_project(tmp_path, name="floating-arm"):
    return shutil.copytree(EXAMPLES / name, tmp_path / name, ignore=shutil.ignore_patterns("__pycache__"))


@pytest.mark.parametrize("name", ["arm", "floating-arm"])
def test_example_export_only_carries_plan_and_referenced_models(tmp_path, name):
    source = EXAMPLES / name
    output = tmp_path / "build" / name
    files_before = {p: p.read_bytes() for p in source.rglob("*") if p.is_file()}
    result = run_export(source, output)
    assert result.returncode == 0, result.stderr
    assert {p: p.read_bytes() for p in source.rglob("*") if p.is_file()} == files_before

    files = {"control-plan.json"}
    if name == "floating-arm":
        model = "assets/negate.onnx"
        files.add(model)
        assert (output / model).read_bytes() == (source / model).read_bytes()
    assert {f.relative_to(output).as_posix() for f in output.rglob("*") if f.is_file()} == files

    # Validate the exported digest against the actual, unmodified project text.
    sources = {}
    for path, data in files_before.items():
        relative = path.relative_to(source)
        if relative.parts[0] == "assets" or ignored_project_path(relative):
            continue
        text = data.decode("utf-8")
        if not is_runtime_result_file(relative.as_posix(), text):
            sources[relative.as_posix()] = text
    document = validate_control_plan((output / "control-plan.json").read_bytes(), sources)
    if name == "arm":
        assert document == json.loads(Path(__file__).with_name("arm.json").read_text())


def test_standard_project_skips_unused_assets_and_preserves_nested_model_path(tmp_path):
    source = copy_project(tmp_path)
    assets = source / "assets"
    (assets / "models").mkdir()
    (assets / "negate.onnx").rename(assets / "models" / "negate.onnx")
    shutil.copyfile(ROOT / "tests/assets/identity.onnx", assets / "unused.onnx")
    controller = source / "controller.py"
    controller.write_text(controller.read_text().replace(
        'negate = Model("assets/negate.onnx")',
        'unused = Model("assets/unused.onnx")\nnegate = Model("assets/models/negate.onnx")',
    ))
    output = tmp_path / "export"
    result = run_export(source, output)
    assert result.returncode == 0, result.stderr
    assert (output / "assets/models/negate.onnx").is_file()
    assert not (output / "assets/unused.onnx").exists()
    assert not (output / "controller.py").exists()


def test_existing_destination_is_never_reused(tmp_path):
    destination = tmp_path / "previous"
    destination.mkdir()
    marker = destination / "control-plan.json"
    marker.write_text("previous")
    result = run_export(EXAMPLES / "arm", destination)
    assert result.returncode != 0 and "already exists" in result.stderr
    assert marker.read_text() == "previous"


def test_same_directory_name_does_not_authorize_rewriting_the_entrypoint(tmp_path):
    source = copy_project(tmp_path, "arm")
    # The former example entry point has nonstandard import order. Even an
    # identically named directory must go through the SDK's normal validation.
    entry = source / "main.py"
    entry.write_text(
        "from controller import create_controller\n\n"
        "from botlab import Simulation\n\n"
        "sim = Simulation.from_project()\n"
        "sim.run(create_controller(sim))\n"
    )
    before = entry.read_bytes()
    output = tmp_path / "out"
    result = run_export(source, output)
    assert result.returncode != 0 and "standard" in result.stderr
    assert entry.read_bytes() == before
    assert not output.exists()


@pytest.mark.parametrize("case", ["escape", "symlink", "external", "url"])
def test_rejects_nonlocal_and_external_model_data(tmp_path, case):
    source = copy_project(tmp_path)
    output = tmp_path / "out"
    model = source / "assets/negate.onnx"
    if case == "symlink":
        model.unlink()
        model.symlink_to(ROOT / "tests/assets/identity.onnx")
    elif case == "external":
        shutil.copyfile(ROOT / "tests/assets/external_weights.onnx", model)
    else:
        controller = source / "controller.py"
        path = "assets/../../outside.onnx" if case == "escape" else "https://example.invalid/model"
        controller.write_text(controller.read_text().replace("assets/negate.onnx", path))
    result = run_export(source, output)
    assert result.returncode != 0, result
    assert not output.exists()
    assert not (tmp_path / "outside.onnx").exists()


@pytest.mark.parametrize("hook", ["modifier", "compute", "scene"])
def test_never_discards_python_callbacks(tmp_path, hook):
    source = copy_project(tmp_path, "arm")
    controller = source / "controller.py"
    text = controller.read_text()
    if hook == "modifier":
        text = text.replace(".action()", ".action(modify=lambda action, frame: action)")
    elif hook == "compute":
        text = "from botlab import compute\n" + text.replace(
            "constant([0.9, -1.4])",
            'compute("copy", inputs={"x": constant([0.9, -1.4])}, outputs={"x": 2}, '
            'run=lambda inputs, frame: inputs)["x"]',
        )
    else:
        (source / "scene.py").write_text("def step(*args): pass\n")
        text += '\nfrom botlab import Scene\nscene = Scene("procedural://plane", config={"effects": "scene.py"})\n'
    controller.write_text(text)
    output = tmp_path / "out"
    result = run_export(source, output)
    assert result.returncode != 0 and "static plan" in result.stderr, result.stderr
    assert not output.exists()
