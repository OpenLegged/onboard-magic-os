"""R1 selection uses the project's REF and the board's current runtime identity."""

import json
from itertools import cycle
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from omo import standby
from omo._cli import main
from omo.acceleration import auto, bundled, cli, huixi_ref, prepare, runtime
from tests.controller_sample import IDENTITY_ONNX

pytest.importorskip("onnxruntime")

KEY = runtime.digest(IDENTITY_ONNX)
ROOT = Path("assets/models/accelerators/huixi-r1")


class RefDriver:
    """Single-port RPU test double. Output scaling exercises the real ORT comparison."""

    def __init__(self):
        self.opened = []

    def describe(self):
        return {"backend": "huixi", "formats": [".ref"], "provider": "TestRPU"}

    def load(self, path):
        payload = path.read_bytes()
        self.opened.append(payload)
        port = {"dtype": "float32", "shape": [1, 1]}
        return payload, [dict(port, name="obs")], [dict(port, name="action")]

    def bind(self, payload):
        obs = np.empty((1, 1), dtype=np.float32)
        action = np.empty_like(obs)

        def run():
            # A bad REF only diverges on the second sample, and keeps cosine similarity 1.
            action[:] = obs * (2 if payload == b"bad" and obs.item() < 0 else 1)

        return SimpleNamespace(inputs={"obs": obs}, outputs={"action": action}, run=run)

    def close(self, handle):
        pass


@pytest.fixture
def r1(tmp_path, monkeypatch):
    for name in ("OMO_ACCELERATORS", "OMO_ORT_PROVIDER", "OMO_ORT_THREADS"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setattr(auto, "cache_home", lambda: tmp_path / "cache")
    monkeypatch.setattr(auto, "DEVICE_TREE", tmp_path / "compatible")
    auto.DEVICE_TREE.write_bytes(b"hx,r1\0")
    driver = RefDriver()

    def create(name, options):
        assert name == "huixi" and not options
        return driver

    def verify(model, staged, samples, deadline):
        prepare.verify(model, staged, samples=samples)

    # Keep validation in process so the test does not require a vendor plugin or hardware.
    monkeypatch.setattr(bundled, "_verify", verify)
    monkeypatch.setattr(runtime, "create_backend", create)
    monkeypatch.setattr(huixi_ref, "cache_identity", lambda: "runtime-a")
    times = cycle((1., .5))
    monkeypatch.setattr(prepare, "_benchmark_ms", lambda fn: (next(times), 2.))
    return driver


def pack(project, payload=b"identity"):
    project.mkdir()
    model = project / "policy.onnx"
    model.write_bytes(IDENTITY_ONNX)
    ref = project.parent / "policy.ref"
    ref.write_bytes(payload)
    samples = project.parent / "validation.npz"
    np.savez(samples, obs=np.array([[[.5]], [[-1.]]], dtype=np.float32))
    out = project / ROOT
    assert main(["accelerate", "bundle", str(model), "--artifact", str(ref),
                 "--samples", str(samples), "--out", str(out)]) == 0
    return out


def select(project, **kwargs):
    choices = {}
    lines = auto.prepare_project(project, bindings=choices, **kwargs)
    return lines, choices


def test_r1_verifies_once_and_scopes_the_ref_to_its_controller(r1, tmp_path):
    project = tmp_path / "duck"
    folder = pack(project)
    # Both targets may appear in one BotLab archive and reference the same ONNX.
    bin_file = tmp_path / "policy.bin"
    bin_file.write_bytes(b"for-rdk")
    prepare.bundle(project / "policy.onnx", folder.parent / "rdk-x5",
                   artifact=bin_file, samples=folder / "validation.npz")
    assert auto.target() == ("huixi", "huixi-r1") and auto.converts()
    with auto._busy:
        assert not select(project, wait=False)[1]
    assert not r1.opened and not auto.cache_home().exists()

    with cli.selection(None, sim_project=project):
        choice = runtime.selected()[KEY]
        assert choice.spec["backend"] == "huixi" and auto.cache_home() in choice.folder.parents
        assert (choice.folder / "model.ref").read_bytes() == b"identity"
        record = json.loads((choice.folder / "verified.json").read_bytes())
        assert record["passed"] and record["samples"] == 2 and record["worst_relative_error"] == 0
    assert not runtime.selected()
    assert select(project, wait=False)[1] == select(project)[1] == {KEY: choice}
    other = tmp_path / "other"
    other.mkdir()
    (other / "policy.onnx").write_bytes(IDENTITY_ONNX)
    assert not select(other)[1]
    assert r1.opened == [b"identity"]


def test_runtime_update_and_missing_plugin_cannot_reuse_a_verified_ref(r1, tmp_path, monkeypatch):
    project = tmp_path / "duck"
    folder = pack(project)
    # A project cannot choose its driver module or override the board's cache identity.
    path = folder / "manifest.json"
    spec = json.loads(path.read_bytes())
    spec.update(options={"runtime_module": "project.py"}, runtime_identity="pinned")
    path.write_text(json.dumps(spec))
    original = select(project)[1][KEY]
    assert not original.options and "options" not in original.spec
    assert original.spec["runtime_identity"] == "runtime-a"
    monkeypatch.setattr(huixi_ref, "cache_identity", lambda: "runtime-b")
    assert not select(project, wait=False)[1] and len(r1.opened) == 1
    updated = select(project)[1][KEY]
    assert updated.folder != original.folder and updated.spec["runtime_identity"] == "runtime-b"
    assert select(project, wait=False)[1][KEY] == updated

    def unavailable():
        raise ValueError("missing R1 plugin")

    monkeypatch.setattr(huixi_ref, "cache_identity", unavailable)
    lines, choices = select(project)
    assert not choices and "missing R1 plugin" in lines[0] and len(r1.opened) == 2


def test_runtime_change_rejects_preloaded_and_already_selected_ref(r1, tmp_path, monkeypatch):
    project = tmp_path / "duck"
    pack(project)
    _, bindings = select(project)
    assert KEY in bindings
    standby._identity(project, bindings)
    monkeypatch.setattr(huixi_ref, "cache_identity", lambda: "runtime-b")
    with pytest.raises(ValueError, match="runtime changed"):
        standby._identity(project, bindings)
    with pytest.raises(ValueError, match="runtime changed"):
        runtime.open_selected(IDENTITY_ONNX, bindings)
    assert r1.opened == [b"identity"]


@pytest.mark.parametrize("missing", ["target", "validation_sha256"])
def test_ref_does_not_allow_legacy_rdk_manifest_omissions(r1, tmp_path, missing):
    project = tmp_path / "duck"
    folder = pack(project)
    cached = select(project)[1][KEY]
    path = folder / "manifest.json"
    spec = json.loads(path.read_bytes())
    del spec[missing]
    path.write_text(json.dumps(spec))
    assert not select(project)[1] and runtime.verified(cached.folder)
    assert r1.opened == [b"identity"]


@pytest.mark.parametrize("rpu_ms", [1., 1.5])
def test_cpu_recommendation_is_cached_for_a_slower_or_tied_rpu(r1, tmp_path, monkeypatch, rpu_ms):
    project = tmp_path / "duck"
    pack(project)
    times = iter([1., rpu_ms])
    monkeypatch.setattr(prepare, "_benchmark_ms", lambda fn: (next(times), 2.))
    lines, choices = select(project)
    assert not choices and "CPU" in lines[0] and "RPU" in lines[0]
    assert select(project, wait=False) == select(project) == (lines, {})
    assert r1.opened == [b"identity"]


def test_failed_ref_does_not_publish_even_with_a_packaged_success_record(r1, tmp_path):
    project = tmp_path / "duck"
    folder = pack(project, b"bad")
    (folder / "verified.json").write_text(json.dumps({
        "passed": True, "manifest_sha256": runtime.file_digest(folder / "manifest.json"), "options": {},
    }))
    lines, choices = select(project)
    assert not choices and "verification failed" in lines[0] and r1.opened == [b"bad"]
    assert not list(auto.cache_home().rglob("verified.json"))


@pytest.mark.parametrize("tags,expected", [
    (b"vendor,board\0hx,r1\0", ("huixi", "huixi-r1")),
    (b"huixi,r1\0", ("huixi", "huixi-r1")),
    (b"hx,r10\0huixi,r1-pro\0vendor-hx,r1\0", None),
])
def test_board_requires_a_complete_device_tree_tag(r1, tags, expected, monkeypatch):
    # Isolate the device-tree fixture from a discrete GPU on the test machine.
    monkeypatch.setattr(auto.hardware, "has_nvidia", lambda names: False)
    monkeypatch.setattr(auto.hardware, "rdk_target", lambda names: None)
    auto.DEVICE_TREE.write_bytes(tags)
    assert auto.target() == expected


def test_runtime_fingerprint_covers_library_plugin_and_executable(tmp_path, monkeypatch):
    ep = SimpleNamespace(group=runtime.BACKEND_ENTRY_POINT_GROUP, name="huixi", value="omo_huixi_r1:create_backend")
    plugin = SimpleNamespace(version="0.1.0", locate_file=lambda name: tmp_path, entry_points=[ep])
    module = SimpleNamespace(origin=str(tmp_path / "__init__.py"))
    monkeypatch.setattr(huixi_ref.util, "find_spec", lambda name: module)
    monkeypatch.setattr(huixi_ref.metadata, "distribution", lambda name: plugin)
    monkeypatch.setattr(huixi_ref, "_DEVICE", tmp_path)
    monkeypatch.setattr(huixi_ref, "_DRIVER", tmp_path / "version")
    monkeypatch.setattr(huixi_ref, "_SYSTEM_LIBS", (tmp_path / "system.so",))
    executable = tmp_path / "omo-r1-engine"
    files = [huixi_ref._DRIVER, *huixi_ref._SYSTEM_LIBS, tmp_path / "__init__.py", executable]
    for path in files:
        path.write_bytes(b"v1")
    executable.chmod(0o700)
    key = huixi_ref.cache_identity()
    assert key == huixi_ref.cache_identity()
    for path in files:
        path.write_bytes(b"new revision")
        changed = huixi_ref.cache_identity()
        assert changed != key
        key = changed
    executable.chmod(0o600)
    with pytest.raises(ValueError, match="executable"):
        huixi_ref.cache_identity()
    executable.chmod(0o700)
    module.origin = str(tmp_path / "project" / "omo_huixi_r1.py")
    with pytest.raises(ValueError, match="shadowed"):
        huixi_ref.cache_identity()
