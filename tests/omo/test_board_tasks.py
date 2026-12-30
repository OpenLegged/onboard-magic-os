"""Supervise real subprocesses on loopback pipes without importing ROS or opening devices."""
import json
import sys
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from omo import _clock as time
from omo import tasks
from omo._cli import build_parser
from omo._errors import OmoError
from omo.adapter.manifest import ProjectSettings
from tests.omo.deployment_fixture import deployment_files

# Read the same timestamped parent pipe as a physical sender. No browser is paired.
SENDER = """
import json, sys
while sys.stdin.buffer.read(8):
    pass
print('omo-result: ' + sys.argv[1], flush=True)
"""


def args(root, **changes):
    return SimpleNamespace(**{
        "action": "run", "root": root, "project_id": "duck",
        "build_id": "a" * 64, "device": "test", "seconds": None,
        "confirm_motion": True, **changes,
    })


@pytest.fixture
def task(tmp_path, monkeypatch):
    local = tasks.BoardTask(tasks._directory(tmp_path), args(tmp_path))
    monkeypatch.setattr(local.store, "current", lambda project: local.build)
    monkeypatch.setattr(local, "unpack", lambda folder: ProjectSettings())
    monkeypatch.setattr(local, "prepare", lambda: ("driver_stop", time.monotonic()))
    monkeypatch.setattr(tasks, "command", lambda *a: [
        sys.executable, "-I", "-c", SENDER, json.dumps({"released": True, "stop_confirmed": True}),
    ])
    return local


def wait_phase(task, expected):
    until = time.monotonic() + 5
    record = task.directory / "current.json"
    while time.monotonic() < until:
        if record.exists():
            state = json.loads(record.read_text())
            if state["phase"] == expected:
                return state
            assert state["phase"] != "failed", state
        time.sleep(.02)
    pytest.fail(f"did not reach {expected}, observed {task.state}")


def test_separate_operator_pauses_and_reconfirms_the_pinned_build(task, tmp_path):
    def request(action, **fields):
        options = args(tmp_path, action=action, task_id=task.state["id"], **fields)
        return tasks.control(task.directory, options)

    with tasks._exclusive(task.directory):
        worker = threading.Thread(target=task.run)
        worker.start()
        try:
            assert wait_phase(task, "running")["generation"] == 1
            with pytest.raises(OmoError, match="already"):
                with tasks._exclusive(task.directory):
                    pytest.fail("a second supervisor acquired ownership")
            other = args(tmp_path, action="stop", task_id="previous")
            with pytest.raises(OmoError, match="identity"):
                tasks.control(task.directory, other)
            request("pause")
            assert wait_phase(task, "paused")["result"]["stop_confirmed"]
            with pytest.raises(OmoError, match="confirmation"):
                request("resume", confirm_motion=False)
            with pytest.raises(OmoError, match="original build"):
                request("resume", build_id="b" * 64)
            request("resume")
            assert wait_phase(task, "running")["generation"] == 2
            request("stop")
            assert wait_phase(task, "ended")["result"]["released"]
        finally:
            task.cancelled.set()
            worker.join(5)
        assert not worker.is_alive()


def test_start_requires_local_motion_confirmation(tmp_path):
    parser = build_parser()
    with pytest.raises(SystemExit):
        parser.parse_args(["task", "run", "--project-id", "duck", "--device", "test",
                           "--root", str(tmp_path), "--seconds", "10", "--build-id", "a" * 64])
    with pytest.raises(OmoError, match="confirmation"):
        tasks.BoardTask(tmp_path, args(tmp_path, confirm_motion=False))


@pytest.mark.parametrize("seconds", [None, 72 * 3600])
def test_local_task_has_no_implicit_deadline_or_duration_cap(tmp_path, monkeypatch, seconds):
    argv = ["task", "run", "--project-id", "duck", "--device", "test", "--root", str(tmp_path),
            "--build-id", "a" * 64, "--confirm-motion"]
    if seconds is not None:
        argv.extend(["--seconds", str(seconds)])
    options = build_parser().parse_args(argv)
    now = 100
    monkeypatch.setattr(tasks, "time", SimpleNamespace(monotonic=lambda: now, time=time.time))
    task = tasks.BoardTask(tasks._directory(tmp_path), options)
    task.phase("running")
    assert json.loads((task.directory / "current.json").read_text())["seconds"] == seconds
    now += 48 * 3600
    assert not task.stopping()
    now += 24 * 3600
    if seconds is None:
        assert not task.stopping()
        task.cancelled.set()
    assert task.stopping()


@pytest.mark.parametrize("bad", [-1, 0, float("nan"), float("inf")])
def test_explicit_duration_must_be_positive_and_finite(tmp_path, bad):
    with pytest.raises(OmoError, match="--seconds"):
        tasks.BoardTask(tmp_path, args(tmp_path, seconds=bad))


def test_refuses_changed_build_before_sender_launch(task, monkeypatch):
    monkeypatch.setattr(task.store, "current", lambda project: "b" * 64)
    monkeypatch.setattr(tasks, "command", lambda *args: pytest.fail("unexpected launch"))
    with pytest.raises(OmoError, match="Build changed"):
        task.run()
    assert task.state["phase"] == "failed"


@pytest.mark.parametrize("observed", [False, True])
def test_task_preparation_requires_a_calibrated_sample_without_an_age_cutoff(tmp_path, monkeypatch, observed):
    task = tasks.BoardTask(tasks._directory(tmp_path), args(tmp_path))
    monkeypatch.setattr(task, "unpack", lambda folder: ProjectSettings())
    stamp = time.monotonic() - 2 if observed else None
    observer = Mock(blocked=None, stop_mode="driver_stop", last=stamp)
    observer.process.poll.side_effect = [None, 1]
    monkeypatch.setattr(tasks, "Monitor", Mock(return_value=observer))
    pulse = Mock()
    monkeypatch.setattr(tasks, "heartbeat", pulse)
    if observed:
        assert task.prepare() == ("driver_stop", stamp)
    else:
        with pytest.raises(OmoError, match="Calibrated measurements required"):
            task.prepare()
    pulse.assert_called_once_with(observer.process)
    observer.close.assert_called_once_with()


def test_deadline_is_enforced_by_the_local_owner(task):
    task.deadline = time.monotonic() + .35
    result = task.run()
    assert result["phase"] == "ended"
    assert result["result"]["stop_confirmed"]


@pytest.mark.parametrize("outcome", [
    {}, {"released": True, "stop_confirmed": False},
    {"released": False, "stop_confirmed": True},
    {"released": True, "stop_confirmed": True, "lifecycle": {"failed": "restore"}},
])
def test_unconfirmed_shutdown_cannot_transition_to_paused(task, monkeypatch, outcome):
    monkeypatch.setattr(tasks, "command", lambda *args: [
        sys.executable, "-I", "-c", 'print("omo-result: " + __import__("sys").argv[1])', json.dumps(outcome),
    ])
    with pytest.raises(OmoError):
        task.run()
    assert task.state["phase"] == "failed"
    assert task.state["generation"] == 1


def test_damping_reports_release_without_claiming_standstill(task, monkeypatch):
    monkeypatch.setattr(task, "prepare", lambda: ("damping", time.monotonic()))
    outcome = {"released": True, "stop_confirmed": False, "damping_sent": True}
    monkeypatch.setattr(tasks, "command", lambda *args: [
        sys.executable, "-I", "-c", 'print("omo-result: " + __import__("sys").argv[1])', json.dumps(outcome),
    ])
    result = task.run()
    assert result["phase"] == "ended"
    assert "unconfirmed" in result["warning"]
    assert not result["result"]["stop_confirmed"]


def test_supervisor_loss_is_never_treated_as_running(task, tmp_path):
    task.phase("running")
    state = tasks.control(task.directory, args(tmp_path, action="status"))
    assert state["phase"] == "interrupted"


def test_task_opens_and_checks_the_selected_controller_archive(tmp_path):
    from tests.omo.test_hil_store import publish
    from tests.omo.test_manage import ARM, MANIFEST, pack_archive

    options = args(tmp_path, project_id=MANIFEST["project"]["id"], build_id=MANIFEST["build_id"])
    task = tasks.BoardTask(tasks._directory(tmp_path), options)
    publish(task.store, "owner", MANIFEST, pack_archive(ARM))
    folder = tmp_path / "workspace"
    folder.mkdir()
    assert task.unpack(folder) == ProjectSettings()
    for name, data in ARM:
        assert (folder / name).read_bytes() == data


@pytest.mark.parametrize("affinity", ["auto", "little", "big"])
def test_local_task_passes_project_settings_to_sender(tmp_path, monkeypatch, affinity):
    from omo import affinity as placement
    from tests.omo.test_hil_store import publish
    from tests.omo.test_manage import ARM, controller_manifest, pack_archive

    monkeypatch.setattr(placement, "cpu_clusters", lambda: {"little": {2, 3}, "big": {4}})
    files = deployment_files({"inference": {"ort_threads": 2, "cpu_affinity": affinity}}, ARM)
    manifest = controller_manifest(files)
    options = args(tmp_path, project_id=manifest["project"]["id"], build_id=manifest["build_id"])
    task = tasks.BoardTask(tasks._directory(tmp_path), options)
    publish(task.store, "owner", manifest, pack_archive(files))
    monkeypatch.delenv("OMO_ORT_THREADS", raising=False)
    monkeypatch.setattr(task, "prepare", lambda: ("driver_stop", time.monotonic()))
    expected = {"auto": [4], "little": [2, 3], "big": [4]}[affinity]

    def launch(folder, device, options):
        assert options.get("policy_cpus") == expected
        # The default's CPUs are a preference; a project's own choice stays a requirement.
        assert options.get("policy_prefer") is (True if affinity == "auto" else None)
        return [
            sys.executable, "-I", "-c", "import os; print(os.environ['OMO_ORT_THREADS']); "
            "print('omo-result: ' + __import__('sys').argv[1])",
            json.dumps({"released": True, "stop_confirmed": True}),
        ]

    monkeypatch.setattr(tasks, "command", launch)
    assert task.run()["phase"] == "ended"
    lines = (task.directory / (task.state["id"] + ".log")).read_text().splitlines()
    assert lines[-1] == "2"
    assert lines[0] == (f"omo-affinity: {affinity} requested, "
                        f"{'big ' if affinity == 'auto' else ''}CPUs {expected}")


@pytest.mark.parametrize("tree, expected", [
    (b"nvidia,tegra234\0", "unset"), (b"hobot,rdk-x5\0", ""), (b"hx,r1\0", ""),
])
def test_local_task_only_reads_prepared_models_and_scopes_artifacts_to_the_child(
        task, tmp_path, monkeypatch, tree, expected):
    from omo.acceleration import auto

    for name in ("OMO_ORT_THREADS", "OMO_ACCELERATORS", "OMO_ORT_PROVIDER"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setattr(auto, "DEVICE_TREE", tmp_path / "compatible")
    auto.DEVICE_TREE.write_bytes(tree)
    monkeypatch.setattr(auto, "cache_home", lambda: tmp_path / "cache")

    def unpack(folder):
        (folder / "policy.onnx").write_bytes(b"cold")
        return ProjectSettings(ort_threads=2)

    monkeypatch.setattr(task, "unpack", unpack)
    monkeypatch.setattr(tasks, "command", lambda *args: [
        sys.executable, "-I", "-c",
        "import os; print('binding=' + os.getenv('OMO_ACCELERATORS', 'unset')); "
        "print('threads=' + os.environ['OMO_ORT_THREADS']); print('omo-result: ' + __import__('sys').argv[1])",
        json.dumps({"released": True, "stop_confirmed": True}),
    ])
    prepare = Mock(wraps=auto.prepare_project)
    monkeypatch.setattr(tasks, "prepare_project", prepare)
    assert task.run()["phase"] == "ended"
    assert prepare.call_args.kwargs["wait"] is False
    assert prepare.call_args.kwargs["ort_threads"] == 2
    log = (task.directory / (task.state["id"] + ".log")).read_text()
    assert "policy.onnx: CPU (" in log
    assert log.splitlines()[-2:] == ["binding=" + expected, "threads=2"]


def completed_handoff(**changes):
    return {"released": True, "stop_confirmed": False, "on_stop_completed": True,
            "lifecycle": {"on_stop": 1, "failed": None}, **changes}


@pytest.mark.parametrize("pause", [False, True])
@pytest.mark.parametrize("steps", [0, 1])
def test_withdrawal_ends_task_with_warning_and_never_allows_resume(task, monkeypatch, tmp_path, pause, steps):
    result = completed_handoff(lifecycle={"on_stop": steps, "failed": None})
    monkeypatch.setattr(tasks, "command", lambda *args: [
        sys.executable, "-I", "-c", SENDER, json.dumps(result),
    ])
    request = "pause" if pause else "stop"
    monkeypatch.setattr(task, "requested", lambda action: action == request and task.state.get("phase") == "running")
    task.deadline = time.monotonic() + 5
    state = task.run()
    assert state["phase"] == "ended" and state["generation"] == 1
    assert state["result"] == result and "unconfirmed" in state["warning"]
    with pytest.raises(OmoError, match="Cannot resume"):
        tasks.control(task.directory, args(tmp_path, action="resume", task_id=state["id"]))
    assert tasks.dispatch(args(tmp_path, action="status")) == 2


@pytest.mark.parametrize("changes", [
    {"released": False}, {"stop_confirmed": True}, {"stop_confirmed": None},
    {"damping_sent": True}, {"cancelled_before_control": True}, {"on_stop_completed": False},
    {"lifecycle": {}}, {"lifecycle": None}, {"lifecycle": {"on_stop": 1}},
    {"lifecycle": {"on_stop": False, "failed": None}}, {"lifecycle": {"on_stop": -1, "failed": None}},
    {"lifecycle": {"on_stop": 1, "failed": "restore"}},
])
def test_partial_or_contradictory_handoff_fails(task, monkeypatch, changes):
    monkeypatch.setattr(tasks, "command", lambda *args: [
        sys.executable, "-I", "-c", 'import sys; print("omo-result: " + sys.argv[1])',
        json.dumps(completed_handoff(**changes)),
    ])
    with pytest.raises(OmoError):
        task.run()
    assert task.state["phase"] == "failed"


def test_separate_summary_lines_cannot_combine_into_success(task, monkeypatch):
    handoff = completed_handoff()
    withdrawal = {"released": handoff.pop("released")}
    monkeypatch.setattr(tasks, "command", lambda *args: [
        sys.executable, "-I", "-c", 'import sys; [print("omo-result: " + arg) for arg in sys.argv[1:]]',
        json.dumps(withdrawal), json.dumps(handoff),
    ])
    with pytest.raises(OmoError, match="release"):
        task.run()
    assert task.state["phase"] == "failed"
