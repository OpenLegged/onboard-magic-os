"""Exercise ownership from deployment to host exit over the management stream."""
import json
import threading
from time import monotonic, sleep

import pytest

from omo import authority, manage
from omo.ownership_approval import _selected, fingerprint, review
from tests.omo.conftest import complete_document
from tests.omo.deployment_fixture import deployment_files, ownership_document
from tests.omo.test_authority import BOTH, Board
from tests.omo.test_manage import ARM, CRASHES, PROJECT, SAYS_IT_ALL, Managed, a_host


@pytest.fixture
def device(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    board = Board(running=[BOTH[1]])
    monkeypatch.setattr(authority, "run_command", board.runner)
    held = Managed(tmp_path, command=a_host(SAYS_IT_ALL))
    held.connect()
    try:
        yield held, board
    finally:
        held.close()


def deploy(held, doc, approve=False):
    ref = held.deploy(deployment_files(doc, ARM))
    if approve:
        with held.keeper._store.transaction():
            _, plan = _selected(held.keeper._store, PROJECT["id"])
        sha = fingerprint(PROJECT["id"], plan)
        review(held.keeper._store.root, PROJECT["id"], approve=sha, revoke=False)
    return dict(project_id=PROJECT["id"], build_id=ref["current_build_id"], seconds=0.1)


def configured(held):
    return deploy(held, {"lifecycle": complete_document()["lifecycle"]}, True)


def test_invalid_threads_refused_before_any_handoff(device):
    held, board = device
    doc = {**ownership_document(), "inference": {"ort_threads": False}}
    reply = held.ask("start", **deploy(held, doc))
    assert not reply["ok"] and "inference.ort_threads" in reply["error"]
    assert not board.calls and not held.keeper.running


@pytest.mark.parametrize(("missing", "detail"), [
    (".omo/robot.json", "controller.py"), ("arm.preset.yaml", "arm.preset.yaml"),
    ("assets/robot.xml", "assets/robot.xml"),
])
def test_incomplete_robot_cannot_use_an_existing_handoff_approval(device, missing, detail):
    held, board = device
    doc = ownership_document()
    deploy(held, doc, approve=True)
    files = dict(deployment_files(doc, ARM))
    del files[missing]
    ref = held.deploy(list(files.items()))
    reply = held.ask("start", project_id=PROJECT["id"], build_id=ref["current_build_id"])
    assert not reply["ok"] and detail in reply["error"], reply
    assert not board.calls and not held.keeper.running


def test_deploy_review_and_unapproved_start_never_run_commands(device):
    held, board = device
    args = deploy(held, ownership_document())
    response = held.ask("start", **args, approve=True)
    assert not response["ok"] and "omo adapter ownership" in response["error"]
    assert not board.calls and not held.keeper.running
    configured(held)
    assert not board.calls
    changed = ownership_document()
    changed["lifecycle"]["on_start"][0]["command"].append("extra")
    assert "BotLab" in held.ask("start", **deploy(held, changed))["error"]
    assert not board.calls


@pytest.mark.parametrize("value", [None, [], "start", ["bad\0command"]])
def test_partial_command_configuration_is_refused_before_takeover(device, value):
    held, board = device
    doc = ownership_document()
    doc["lifecycle"]["on_start"][0]["command"] = value
    reply = held.ask("start", **deploy(held, doc))
    assert not reply["ok"] and "on_start[0]" in reply["error"]
    assert not board.calls


@pytest.mark.parametrize("doc", [{}, {"lifecycle": {"on_start": [], "on_stop": []}}, {"inference": {"ort_threads": 2}}])
def test_hil_without_writers_needs_no_board_approval_or_probes(device, doc):
    held, board = device
    assert held.ask("start", **deploy(held, doc))["ok"]
    run = held.hear("run.ended")["run"]
    assert run["ended"] == "finished" and "lifecycle" not in run and not board.calls


def test_null_lifecycle_is_refused_before_takeover(device):
    held, board = device
    reply = held.ask("start", **deploy(held, {"lifecycle": None}))
    assert not reply["ok"] and "lifecycle" in reply["error"]
    assert not board.calls and not held.keeper.running


@pytest.mark.parametrize("end", ["finished", "crashed", "stop", "close"])
def test_lifecycle_runs_even_for_inactive_controllers_on_each_exit(device, end):
    held, board = device
    args = configured(held)
    if end == "crashed":
        held.keeper._command = a_host(CRASHES)
    if end in ("stop", "close"):
        args["seconds"] = 30
    reply = held.ask("start", **args)
    assert reply["run"]["lifecycle"] == {"on_start": 2}
    assert board.calls[:2] == [("down", name) for name in BOTH]
    if end == "stop":
        assert not board.running
        run = held.ask("stop")["run"]
    elif end == "close":
        held.keeper.close()
        run = held.keeper._last
    else:
        run = held.hear("run.ended")["run"]
        assert run["ended"] == end
    assert run["released"] is None
    assert run["lifecycle"] == dict(on_start=2, on_stop=2, failed=None)
    assert board.running == set(BOTH) and board.calls.count(("up", BOTH[1])) == 1
    authority.device_lock().close()


def test_no_real_or_hil_takeover_can_overlap(device):
    held, board = device
    args = configured(held)
    with authority.device_lock():
        refused = held.ask("start", **args)
    assert "another OMO session" in refused["error"] and not board.calls


def test_failed_host_launch_rolls_back_before_reply(device):
    held, board = device
    held.keeper._command = lambda *args: ["/no/such/controller"]
    reply = held.ask("start", **configured(held))
    assert not reply["ok"] and "cannot start" in reply["error"]
    assert board.running == set(BOTH) and board.calls.count(("up", BOTH[1])) == 1
    assert not held.keeper.running
    authority.device_lock().close()


def test_cancel_between_steps_never_launches_or_restarts(device, monkeypatch):
    held, board = device
    ready = threading.Event()
    args = configured(held)

    def runner(argv, timeout):
        if argv[0] == "down":
            held.disconnect()
            ready.set()
            assert lost.wait(3)
        return board.runner(argv, timeout)

    lost = threading.Event()
    monkeypatch.setattr(authority, "run_command", runner)
    held.page.publish(manage.REQUEST, json.dumps({"op": "start", "id": 500, **args}))
    try:
        assert ready.wait(3)
        until = monotonic() + 3
        while held.bus.is_current(held.keeper._connection) and monotonic() < until:
            sleep(0.01)
    finally:
        lost.set()
    held.connect()
    assert held.ask("status")["run"] is None
    assert board.calls == [("down", BOTH[0])]


def test_restoration_failure_overrides_untrusted_stdout(device):
    held, board = device
    board.fail[("up", BOTH[1])] = 1
    held.keeper._command = a_host("""print('omo-result: {"released":true,"stop_confirmed":true}')""")
    assert held.ask("start", **configured(held))["ok"]
    run = held.hear("run.ended")["run"]
    assert run["ended"] == "failed" and run["released"] is True and run["stop_confirmed"] is True
    assert "on_stop[0]" in run["lifecycle"]["failed"] and "on_stop[0]" in run["reason"]
    authority.device_lock().close()


def test_natural_completion_reports_restoration_before_ending(device, monkeypatch):
    held, board = device
    finish = threading.Event()

    def runner(argv, timeout):
        if argv[0] == "up":
            assert finish.wait(5)
        return board.runner(argv, timeout)

    monkeypatch.setattr(authority, "run_command", runner)
    args = configured(held)
    try:
        run = held.ask("start", **args)["run"]
        restoring = held.hear("run.restoring")["run"]
        assert restoring == {**run, "restoring": True}
        assert held.ask("status")["run"] == restoring
        assert not held.ask("reset", run_id=run["id"], **args)["ok"]
        assert not held.ask("start", **args)["ok"]
        assert not board.running
    finally:
        finish.set()
    ended = held.hear("run.ended")["run"]
    assert ended["ended"] == "finished" and not ended.get("restoring")
    assert ended["lifecycle"]["on_stop"] == 2


def test_stop_waits_for_actual_restoration_after_host_exit(device, monkeypatch):
    held, board = device
    args = configured(held)
    monkeypatch.setattr(manage, "INTERRUPT_S", 0.1)
    monkeypatch.setattr(manage, "KILL_S", 0.01)

    def runner(argv, timeout):
        if argv[0] == "up":
            # Use a deliberately slower restore than the process kill timeout.
            assert held.keeper._run.exited.is_set() and held.keeper._run.process.poll() is not None
            sleep(1.2)
        return board.runner(argv, timeout)

    monkeypatch.setattr(authority, "run_command", runner)
    assert held.ask("start", **dict(args, seconds=30))["ok"]
    run = held.ask("stop")["run"]
    assert run["state"] == "ended" and run["lifecycle"]["on_stop"] == 2


def test_start_is_refused_if_a_step_fails(device, monkeypatch):
    held, board = device
    board.fail[("down", BOTH[0])] = 2
    reply = held.ask("start", **configured(held))
    assert not reply["ok"] and "on_start[0]" in reply["error"]
    assert board.running == {BOTH[1]} and not held.keeper.running
    assert not list((held.keeper._store.root / "runs").glob("controller-*"))


def test_host_can_fail_after_controller_activation_and_remain_bound(device):
    held, board = device
    held.keeper._command = a_host("""print('omo-result: {"released":false,"stop_confirmed":false}')""")
    assert held.ask("start", **configured(held))["ok"]
    run = held.hear("run.ended")["run"]
    assert run["ended"] == "failed" and run["released"] is False
    assert run["lifecycle"]["on_stop"] == 2 and board.running == set(BOTH)
