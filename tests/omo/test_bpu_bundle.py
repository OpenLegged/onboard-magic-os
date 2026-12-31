"""Packaged RDK accelerators through deployment, out-of-process verification and controller startup."""

import json
import os
import shutil
import subprocess
import zipfile
from contextlib import closing
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from omo import control_loop, manage, standby
from omo._cli import main
from omo.acceleration import auto, bundled, cli, hardware, runtime
from omo.acceleration.prepare import bundle
from tests.controller_sample import IDENTITY_ONNX, NEGATE_ONNX
from tests.omo.deployment_fixture import controller_pythonpath
from tests.omo.test_accelerator_drivers import hbm as hbm
from tests.omo.test_live import local as local
from tests.omo.test_manage import ARM, PROJECT, Managed, a_host, soon
from tests.test_static_control_plan import deployed as deployed

pytest.importorskip("onnxruntime")

KEY = runtime.digest(IDENTITY_ONNX)
ROOT = Path("assets/models/accelerators")


@pytest.fixture
def board(tmp_path, monkeypatch):
    for name in ("OMO_ACCELERATORS", "OMO_ORT_PROVIDER", "OMO_ORT_THREADS"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setattr(auto, "cache_home", lambda: tmp_path / "cache")
    monkeypatch.setattr(auto, "DEVICE_TREE", tmp_path / "compatible")
    monkeypatch.setattr(hardware, "DEVICE_TREE_MODEL", tmp_path / "model")
    monkeypatch.setattr(hardware, "BOARD_INFO", tmp_path / "boardinfo")
    monkeypatch.setattr(hardware, "SOC_INFO_NAME", tmp_path / "soc_name")
    auto.DEVICE_TREE.write_bytes(b"d-robotics,x5\0")
    # Run real verification against ORT. Make the fake driver's timing deterministic.
    (tmp_path / "hbm_runtime.py").write_text("""
from pathlib import Path
from omo.acceleration import prepare

times = iter([1., .5])
prepare._benchmark_ms = lambda fn: (next(times), 2.)

class HB_HBMRuntime:
    model_names = ["policy"]
    input_names = {"policy": ["obs"]}
    input_shapes = {"policy": {"obs": [1, 1]}}
    output_names = {"policy": ["action"]}
    output_shapes = {"policy": {"action": [1, 1]}}

    def __init__(self, path):
        self.model = Path(path).read_bytes()
        with Path(__file__).with_name("opened").open("ab") as f:
            f.write(self.model + b"\\n")

    def run(self, feeds):
        value = feeds["policy"]["obs"]
        return {"action": -value if self.model == b"negate" else value}
""")
    monkeypatch.setenv("PYTHONPATH", os.pathsep.join([str(tmp_path), controller_pythonpath()]))
    project = tmp_path / "project"
    project.mkdir()
    (project / "renamed.onnx").write_bytes(IDENTITY_ONNX)
    return project


def pack(project, target="rdk-x5", name="", data=b"identity", onnx="renamed.onnx"):
    vendor = project.parent / ("vendor" + bundled.TARGETS[target].format)
    vendor.write_bytes(data)
    samples = project.parent / "samples.npz"
    np.savez_compressed(samples, obs=np.array([[[0.5]], [[-1.0]]], dtype=np.float32))
    folder = project / ROOT / target / name
    bundle(project / onnx, folder, artifact=vendor, samples=samples)
    return folder


def prepare(project, **kwargs):
    choices = {}
    lines = auto.prepare_project(project, bindings=choices, **kwargs)
    return lines, choices


def test_dual_target_uses_only_local_chip_and_ignores_packaged_verification(board, tmp_path):
    x5 = pack(board)
    s100 = pack(board, "rdk-s100", "actor", data=b"second")
    (x5 / "verified.json").write_text('{"passed":true,"options":{"priority":99}}')
    (board / "copy.onnx").write_bytes(IDENTITY_ONNX)
    assert auto.converts()
    with auto._busy:
        lines, choices = prepare(board, wait=False)
        assert "BPU not verified" in lines[0] and not choices
    assert not auto.cache_home().exists()
    lines, choices = prepare(board)
    assert lines == ["omo: copy.onnx: BPU"]
    choice = choices[KEY]
    assert choice.options == {} and choice.spec["target"] == "rdk-x5"
    assert choice.folder != x5 and auto.cache_home() in choice.folder.parents
    assert {p.name for p in choice.folder.iterdir()} == {"manifest.json", "model.bin", "verified.json"}
    report = json.loads((choice.folder / "verified.json").read_text())
    assert report["passed"] and report["samples"] == 2 and report["worst_relative_error"] == 0
    assert not runtime.selected()
    with auto._busy:
        assert prepare(board, wait=False) == prepare(board, timeout=0) == (lines, choices)
    auto.DEVICE_TREE.write_bytes(b"hobot,rdk-s100\0")
    assert not prepare(board, wait=False)[1]
    assert prepare(board)[1][KEY].spec["format"] == ".hbm"
    assert not (s100 / "verified.json").exists()
    assert (tmp_path / "opened").read_bytes() == b"identity\nsecond\n"


def test_slower_bpu_keeps_verified_record_but_runs_on_cpu(board, tmp_path):
    pack(board)
    driver = tmp_path / "hbm_runtime.py"
    driver.write_text(driver.read_text().replace("1., .5", ".5, 1."))
    expected = (["omo: renamed.onnx: CPU (faster than BPU: 0.500 ms vs 1.000 ms)"], {})
    assert prepare(board) == expected
    assert prepare(board, wait=False) == expected
    assert prepare(board) == expected
    assert (tmp_path / "opened").read_bytes() == b"identity\n"


def test_different_bundles_same_onnx_never_leak_into_other_projects(board, tmp_path):
    first = pack(board)
    other = tmp_path / "other"
    other.mkdir()
    (other / "renamed.onnx").write_bytes(IDENTITY_ONNX)
    a = prepare(board)[1][KEY]
    assert not prepare(other)[1]
    pack(other, data=b"alternate")
    assert not prepare(other, wait=False)[1]
    b = prepare(other)[1][KEY]
    assert a.folder != b.folder
    assert prepare(board, wait=False)[1][KEY] == a
    (first / "model.bin").write_bytes(b"tampered")
    assert not prepare(board)[1]
    assert prepare(other)[1][KEY] == b
    assert not runtime.selected()
    (other / "renamed.onnx").write_bytes(NEGATE_ONNX)
    assert not prepare(other)[1]


def test_legacy_prepare_manifest_and_cache_invalidation(board, tmp_path):
    folder = pack(board)
    path = folder / "manifest.json"
    spec = json.loads(path.read_bytes())
    del spec["validation_sha256"], spec["target"]
    spec.update(options={"bad": True}, provider="untrusted")
    path.write_text(json.dumps(spec))
    original = prepare(board)[1][KEY]
    assert "provider" not in original.spec and "options" not in original.spec
    np.savez(folder / "validation.npz", obs=np.ones((1, 1, 1), dtype=np.float32))
    assert not prepare(board, wait=False)[1]
    changed = prepare(board)[1][KEY]
    assert changed.folder != original.folder
    (changed.folder / "model.bin").write_bytes(b"corrupt")
    assert not prepare(board, wait=False)[1]
    assert prepare(board)[1][KEY] == changed
    assert (tmp_path / "opened").read_bytes().splitlines() == [b"identity"] * 3


def test_mixed_models_verify_independently_and_ambiguous_matches_are_rejected(board):
    (board / "encoder.onnx").write_bytes(NEGATE_ONNX)
    actor = pack(board, name="actor")
    pack(board, name="encoder", data=b"negate", onnx="encoder.onnx")
    lines, choices = prepare(board)
    assert len(choices) == 2 and all(line.endswith("BPU") for line in lines)
    shutil.copytree(actor, actor.parent / "other_actor")
    lines, choices = prepare(board)
    assert list(choices) == [runtime.digest(NEGATE_ONNX)]
    assert "multiple rdk-x5 bundles" in lines[-1]


def test_fake_pass_cannot_bypass_board_verification(board):
    folder = pack(board, data=b"negate")
    raw = (folder / "manifest.json").read_bytes()
    (folder / "verified.json").write_text(json.dumps({
        "passed": True, "manifest_sha256": runtime.digest(raw), "options": {},
    }))
    lines, choices = prepare(board)
    assert not choices and "verification failed" in lines[0]
    assert not list(auto.cache_home().rglob("verified.json"))


def test_existing_board_artifact_has_priority_over_project(board, monkeypatch):
    pack(board)
    choice = prepare(board)[1][KEY]
    manual = auto.cache_home() / "bpu" / KEY
    shutil.copytree(choice.folder, manual)
    shutil.rmtree(choice.folder)
    monkeypatch.setattr(bundled, "_verify", lambda *a: pytest.fail("unnecessary verification"))
    assert prepare(board)[1][KEY].folder == manual
    assert runtime.selected()[KEY].folder == manual


def test_board_without_matching_target_never_attempts_to_load_bundle(board, monkeypatch):
    pack(board, "rdk-s100")
    monkeypatch.setattr(bundled, "_verify", lambda *a: pytest.fail("wrong chip"))
    assert "no matching BPU bundle" in prepare(board)[0][0]
    auto.DEVICE_TREE.write_bytes(b"hobot,s100p\0")
    assert "unrecognized RDK" in prepare(board)[0][0]
    assert not auto.cache_home().exists()


@pytest.mark.parametrize("damage", ["backend", "format", "target", "quant", "sha", "missing", "link", "sample", "bad"])
def test_wrong_artifacts_never_reach_vendor_worker(board, monkeypatch, damage):
    folder = pack(board)
    file = folder / "manifest.json"
    spec = json.loads(file.read_bytes())
    if damage in ("backend", "target", "format", "quant"):
        spec[damage] = {"backend": "custom", "target": "rdk-s100", "format": ".hbm", "quant": "fp16"}[damage]
        file.write_text(json.dumps(spec))
    elif damage == "sha":
        (folder / "model.bin").write_bytes(b"corrupt")
    elif damage == "missing":
        (folder / "validation.npz").unlink()
    elif damage == "link":
        (folder / "model.bin").unlink()
        (folder / "model.bin").symlink_to(board.parent / "vendor.bin")
    elif damage == "sample":
        (folder / "validation.npz").write_bytes(b"bad")
    else:
        file.write_bytes(b"not JSON")
    monkeypatch.setattr(bundled, "_verify", lambda *a: pytest.fail("unexpected worker"))
    lines, choices = prepare(board)
    assert not choices and "CPU (" in lines[0] and not auto.cache_home().exists()


def test_sample_archive_limits_and_forged_array_size(tmp_path, monkeypatch):
    samples = tmp_path / "validation.npz"
    np.savez_compressed(samples, obs=np.zeros((1000, 1, 1), dtype=np.float32))
    with monkeypatch.context() as context:
        context.setattr(bundled, "_MAX_SAMPLES_BYTES", 500)
        with pytest.raises(ValueError, match="expands"):
            bundled.check_sample_size(samples)
    with zipfile.ZipFile(samples) as z:
        truncated = z.read("obs.npy")[:-4]
    with zipfile.ZipFile(samples, "w") as z:
        z.writestr("obs.npy", truncated)
    with pytest.raises(ValueError, match="complete float32"):
        bundled.check_sample_size(samples)


def test_timeout_does_not_publish_and_can_retry(board, monkeypatch):
    pack(board)
    assert "timed out" in prepare(board, timeout=0)[0][0]

    def timeout(timeout=None):
        if timeout is not None:
            raise subprocess.TimeoutExpired("verify", timeout)
        return "", None

    killed = []
    with monkeypatch.context() as context:
        context.setattr(bundled.subprocess, "Popen", lambda *a, **kw: SimpleNamespace(pid=456, communicate=timeout))
        context.setattr(bundled.os, "killpg", lambda pid, sig: killed.append(pid))
        lines, choices = prepare(board)
        assert not choices and "timed out" in lines[0] and killed == [456]
    assert not list(auto.cache_home().rglob("verified.json"))
    assert prepare(board)[1][KEY]


def test_board_override_skips_bundled_models(board, monkeypatch):
    pack(board)
    monkeypatch.setenv("OMO_ACCELERATORS", "")
    assert not auto.converts() and prepare(board) == ([], {})
    assert not auto.cache_home().exists()


def test_pinned_ort_provider_still_prepares_bundled_models(board, monkeypatch):
    pack(board)
    monkeypatch.setenv("OMO_ORT_PROVIDER", "CPUExecutionProvider")
    assert auto.converts() and auto.project_backend() == "bpu"
    lines, choices = prepare(board)
    assert lines == ["omo: renamed.onnx: BPU"] and choices[KEY].spec["backend"] == "bpu"


def test_omo_sim_loads_the_verified_bpu_and_restores_environment(board, hbm, deployed, capsys):
    hbm.input_shapes = {"policy": {"obs": [1, 1]}}
    hbm.output_names = {"policy": ["action"]}
    hbm.output_shapes = {"policy": {"action": [1, 1]}}
    hbm.run.side_effect = lambda feeds: {"action": feeds["policy"]["obs"]}
    project = deployed.project_dir
    pack(project, onnx="assets/policy.onnx")
    args = ["sim", str(project), "--seconds", "0.02"]
    assert main(args) == 0
    err = capsys.readouterr().err
    assert "HB_HBMRuntime" in err and "omo-inference:" in err
    assert main([*args, "--no-accelerators"]) == 0
    assert "CPUExecutionProvider" in capsys.readouterr().err
    with cli.selection(None, host_project=project):
        assert runtime.selected()[KEY].spec["backend"] == "bpu"
    assert "OMO_ACCELERATORS" not in os.environ


@pytest.mark.skipif(not standby.SUPPORTED, reason="needs local descriptor passing")
def test_preload_uses_split_bundle_and_discards_replaced_artifact(board, deployed, tmp_path, monkeypatch):
    from tests.omo.test_archive_index import deploy

    monkeypatch.setattr(control_loop, "ready", lambda: True)
    project = deployed.project_dir
    folder = pack(project, onnx="assets/policy.onnx")
    files, assets = [], []
    for path in project.rglob("*"):
        if path.is_file():
            split = path in (folder / "model.bin", folder / "validation.npz", project / "assets/policy.onnx")
            (assets if split else files).append((path.relative_to(project).as_posix(), path.read_bytes()))
    with closing(manage.Keeper(None, tmp_path / "store", channel=object(), preload=True)) as keeper:
        keeper._runs.mkdir(parents=True, exist_ok=True)
        key = deploy(keeper, files, assets=assets, project_digest=deployed.project_digest,
                     project={"id": "sample", "name": deployed.manifest["project"]["name"]})
        keeper._load(dict(project_id=key[0], build_id=key[1]))
        worker = keeper._warm.worker
        soon(lambda: worker.ready.is_set() or worker.stopped.is_set())
        assert keeper._warm.take(key, manage._host_environment) is worker
        assert worker.prepared.bindings[KEY].spec["target"] == "rdk-x5"
        # The verifier and the controller each opened the BPU driver.
        assert (tmp_path / "opened").read_bytes().splitlines() == [b"identity"] * 2
        (worker.prepared.bindings[KEY].folder / "model.bin").write_bytes(b"replaced")
        assert keeper._warm.take(key, manage._host_environment) is None


def test_deploy_prepares_bundle_and_only_this_controller_gets_its_binding(board, tmp_path):
    pack(board)
    script = """
from omo.acceleration import runtime
print('child', [s.spec['backend'] for s in runtime.selected().values()])
"""
    with closing(Managed(tmp_path / "gateway", command=a_host(script))) as page:
        page.connect()
        files = [(p.relative_to(board).as_posix(), p.read_bytes()) for p in board.rglob("*") if p.is_file()]
        ref = page.deploy([*ARM, *files])
        soon(lambda: KEY in page.ask("status")["runtime"].get("model_backends", {}))
        reply = page.ask("start", project_id=PROJECT["id"], build_id=ref["current_build_id"], seconds=0.1)
        assert reply["ok"], reply
        assert reply["run"]["runtime"]["model_backends"][KEY]["backend"] == "bpu"
        end = page.hear("run.ended")["run"]
        assert "child ['bpu']" in [line for _, line in end["lines"]]
        assert (tmp_path / "opened").read_bytes() == b"identity\n"
        ref = page.deploy([*ARM, ("renamed.onnx", IDENTITY_ONNX)])
        reply = page.ask("start", project_id=PROJECT["id"], build_id=ref["current_build_id"], seconds=0.1)
        assert reply["ok"] and "model_backends" not in reply["run"]["runtime"]
        end = page.hear("run.ended")["run"]
        assert "child []" in [line for _, line in end["lines"]]
        assert "OMO_ACCELERATORS" not in os.environ


@pytest.mark.parametrize("warm", [False, True])
def test_physical_start_only_reads_previously_verified_results(local, board, monkeypatch, warm):
    from tests.omo import test_authority_lifecycle
    from tests.omo.test_live import STREAM, _profile

    pack(board)
    if warm:
        assert prepare(board)[1][KEY]
    page, _ = local
    monkeypatch.setattr(manage, "converts", lambda: False)
    monkeypatch.setattr(bundled, "_verify", lambda *a: pytest.fail("verification during real start"))
    files = [(p.relative_to(board).as_posix(), p.read_bytes()) for p in board.rglob("*") if p.is_file()]
    monkeypatch.setattr(test_authority_lifecycle, "ARM", [*ARM, *files])
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    args = test_authority_lifecycle.deploy(page, _profile().document, True)
    args.pop("seconds")
    args["stream"] = STREAM
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")
    with auto._busy:
        reply = page.ask("start", mode="real", device="demo", confirm_motion=True, **args)
        assert reply["ok"], reply
    run = page.ask("stop")["run"]
    assert (KEY in run["runtime"].get("model_backends", {})) is warm
    expected = "renamed.onnx: BPU" if warm else "BPU not verified"
    assert any(expected in line for _, line in run["lines"])
