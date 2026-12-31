"""End-to-end management, real policy isolation and sender tests on a fictional bench."""

import csv
import json
import sys
import threading
from pathlib import Path
from unittest.mock import Mock

import pytest
import yaml

from omo import _clock as time
from omo import authority, manage
from omo._errors import AuthorityError
from omo.adapter.manifest import _validate_profile
from omo.contract import CONTROL
from omo.real import live, monitor
from tests.omo.deployment_fixture import (
    controller_pythonpath,
    deployment_files,
    ownership_document,
    sim2real_document,
    write_deployment,
)
from tests.omo.robot_samples import printed
from tests.omo.support import BOTH, Board, _profile
from tests.omo.test_authority_lifecycle import deploy
from tests.omo.test_manage import ARM, PROJECT, Managed
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_sender import stamp
from tests.omo.test_real_supervisor import rig as rig
from tests.omo.test_ros_port import ros as ros

STREAM = "read-test-123456789"
OBSERVER = """
from omo import _clock as time
from omo.wire import robot_sample
positions = dict(joint0=0.1, joint1=0.3)
joints = {name: dict(position=value, velocity=0.0, effort=0.0) for name, value in positions.items()}
while True:
    sample = dict(calibrated=True, joints=joints, imu={}, warnings=[], _observed=time.monotonic())
    print(robot_sample.line(sample), flush=True)
    time.sleep(.025)
"""
DRIVE = """
import sys
from omo.wire import robot_sample
print(robot_sample.line(dict(joints={}, command={"targets": {}})), flush=True)
sys.stdin.buffer.read()
print('omo-restoring')
print('omo-result: {"stop_confirmed":true,"released":true}')
"""


@pytest.fixture
def local(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("PYTHONPATH", controller_pythonpath())
    monkeypatch.setattr(authority, "run_command", lambda *args: pytest.fail("no controller handoff in keeper"))
    held = Managed(tmp_path, channel=Mock(), device="demo")
    held.connect()
    commands = []
    def host(folder, device, options=None):
        commands.append(options)
        return [sys.executable, "-u", "-c", OBSERVER if options is None else DRIVE]

    monkeypatch.setattr(monitor, "command", host)
    try:
        yield held, commands
    finally:
        held.close()


def test_paired_monitor_needs_explicit_start_and_never_takes_ownership(local, monkeypatch):
    page, launched = local
    args = deploy(page, _profile().document)
    args.pop("seconds")
    args.update(stream=STREAM)
    assert not launched
    assert not page.ask("robot.observe", **args)["ok"]
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    assert page.ask("status")["capabilities"]["robot_debug"] == 1
    assert page.ask("robot.observe", **args)["ok"]
    assert page.hear("robot.sample")["stream"] == STREAM
    assert page.ask("start", mode="real", device="demo", confirm_motion=True, **args)["code"] == "ownership_required"
    assert page.ask("robot.close", stream=STREAM)["ok"]
    assert page.keeper._monitor is None and not page.keeper.running and launched == [None]


def test_unsupported_motion_keeps_capture_open_and_never_takes_ownership(local, monkeypatch):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    profile = _profile().document
    profile["limits"]["effort"] = None
    args = deploy(page, profile)
    args.pop("seconds")
    args.update(stream=STREAM)
    reply = page.ask("robot.observe", **args)
    assert reply["motion"] == "unsupported" and "limits.effort" in reply["blocked"]
    page.hear("robot.sample")
    for _ in range(2):
        rejected = page.ask("start", mode="real", confirm_motion=True, device="demo", **args)
        assert not rejected["ok"] and rejected.get("code") != "ownership_required"
        assert page.ask("robot.alive", stream=STREAM)["ok"]
    assert launched == [None]


@pytest.mark.parametrize(("threads", "board", "expected"), [(None, None, 1), (3, None, 3), (3, 2, 2)])
def test_real_controller_inherits_resolved_thread_count(local, monkeypatch, threads, board, expected):
    page, _ = local
    monkeypatch.delenv("OMO_ORT_THREADS", raising=False)
    if board is not None:
        monkeypatch.setenv("OMO_ORT_THREADS", str(board))
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    monkeypatch.setattr(sys.modules[__name__], "DRIVE",
                        "import os\nprint('threads', os.environ['OMO_ORT_THREADS'])\n" + DRIVE)
    doc = _profile().document
    if threads is not None:
        doc["inference"] = {"ort_threads": threads}
    args = deploy(page, doc, True)
    args.pop("seconds")
    args["stream"] = STREAM
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")
    reply = page.ask("start", mode="real", device="demo", confirm_motion=True, **args)
    assert reply["ok"], reply
    assert reply["run"]["runtime"]["inference"]["intra_op_threads"] == expected
    ended = page.ask("stop")["run"]
    assert ended["released"]
    assert f"threads {expected}" in [line for _, line in ended["lines"]]


@pytest.mark.parametrize(("affinity", "calibrating"),
                         [("big", False), ("little", False), ("big", True), ("auto", False), ("auto", True)])
def test_cpu_affinity_only_reaches_the_real_policy(local, monkeypatch, affinity, calibrating):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
    page.keeper._cpu_clusters = {"big": {4, 5}, "little": {0, 1}}
    doc = _profile().document
    doc["behaviors"]["hold"] = _first_calibration()["behaviors"]["hold"]
    doc["inference"] = {"cpu_affinity": affinity}
    args = deploy(page, doc, True)
    args.pop("seconds")
    args["stream"] = STREAM
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")
    assert launched == [None]
    if calibrating:
        args["calibration"] = dict(joint="joint1", amplitude=.01, frequency=1, duration=.25)
    result = page.ask("start", mode="real", device="demo", confirm_motion=True, **args)
    assert result["ok"], result
    options = launched[1]
    if calibrating:
        assert options["calibration"] == args["calibration"]
        assert "policy_cpus" not in options and "policy_prefer" not in options
    else:
        assert options["policy_cpus"] == ([0, 1] if affinity == "little" else [4, 5])
        # The default's CPUs are a preference; a project's own choice stays a requirement.
        assert options.get("policy_prefer") is (True if affinity == "auto" else None)
    ended = page.ask("stop")["run"]
    assert ended["released"]
    notes = [line for _, line in ended["lines"] if line.startswith("omo-affinity:")]
    if calibrating:  # the sender's own sine: no policy process was placed, and nothing claims one
        assert not notes
    else:
        assert notes == [f"omo-affinity: {affinity} requested, "
                         f"{'big ' if affinity == 'auto' else ''}CPUs {options['policy_cpus']}"]


def test_live_request_bound_to_stream_device_build_and_motion_confirmation(local, monkeypatch):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    args = deploy(page, _profile().document, True)
    args.pop("seconds")
    args.update(stream=STREAM)
    observed = page.ask("robot.observe", **args)
    assert observed["blocked"] is None and observed["motion"] == "ready"
    page.hear("robot.sample")
    assert not page.ask("start", mode="real", device="demo", **args)["ok"]
    args.update(mode="real", device="demo", confirm_motion=True)
    for bad in (dict(stream="changed"), dict(device="other"), dict(build_id="a" * 64),
                dict(confirm_motion=False), dict(confirm_motion=1), dict(confirm_motion="true"),
                dict(checks=["authorized"]), dict(seconds=1), dict(calibration={})):
        assert not page.ask("start", **{**args, **bad})["ok"]
        assert launched == [None]
    assert page.ask("robot.alive", stream=STREAM)["ok"]
    before = time.monotonic()
    response = page.ask("start", **args)
    assert response["ok"], response
    run = response["run"]
    assert before <= launched[-1]["start_at"] <= time.monotonic()
    assert "start_at" not in run and "launch_at" not in run
    assert run["mode"] == "real" and run["stream"] == STREAM and page.keeper._monitor is None
    assert not page.ask("reset", **args, run_id=run["id"])["ok"]
    assert not page.ask("robot.observe", **args)["ok"]
    assert page.ask("robot.alive", stream=STREAM)["ok"]
    ended = page.ask("stop")["run"]
    assert ended["stop_confirmed"] and ended["released"] and ended["ended"] == "stopped"
    assert page.hear("run.restoring")["run"]["id"] == run["id"]
    assert page.hear("run.ended")["run"]["id"] == run["id"]
    assert not page.ask("start", **args)["ok"]
    assert len(launched) == 2


@pytest.mark.parametrize("calibrating", [False, True])
def test_start_requires_one_observation_without_a_one_second_deadline(local, monkeypatch, calibrating):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
    # Wait for the initial heartbeat and one explicit robot.alive. Then send
    # a single valid observation and keep the observer connected but silent.
    monkeypatch.setattr(sys.modules[__name__], "OBSERVER", """
import sys
from omo import _clock as time
from omo.wire import robot_sample
sys.stdin.buffer.read(16)
joints = {name: dict(position=value, velocity=0., effort=0.) for name, value in (("joint0", .1), ("joint1", .3))}
sample = dict(calibrated=True, joints=joints, imu={}, warnings=[], _observed=time.monotonic() - 2)
print(robot_sample.line(sample), flush=True)
sys.stdin.buffer.read()
""")
    args = deploy(page, ownership_document(), True)
    args.pop("seconds")
    args.update(stream=STREAM)
    observed = page.ask("robot.observe", **args)
    assert observed["ok"] and observed["sender_watchdog"] == {}
    args.update(mode="real", device="demo", confirm_motion=True)
    if calibrating:
        args["calibration"] = dict(joint="joint1", amplitude=.01, frequency=1, duration=.25)
    refused = page.ask("start", **args)
    expected = "Joint measurements required" if calibrating else "Calibrated measurements required"
    assert not refused["ok"] and expected in refused["error"]
    assert launched == [None] and not page.keeper.running
    assert page.ask("robot.alive", stream=STREAM)["ok"]
    page.hear("robot.sample")
    observer = page.keeper._monitor
    stamp = observer.last_joint[0] if calibrating else observer.last
    assert time.monotonic() - stamp > 1
    result = page.ask("start", **args)
    assert result["ok"], result
    assert len(launched) == 2 and launched[1].get("calibration") == args.get("calibration")
    assert page.ask("stop")["run"]["released"]


@pytest.mark.parametrize("step", ["archive", "models", "approval"])
def test_heartbeat_during_project_preparation(local, monkeypatch, step):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
    args = deploy(page, _calibration_and_policy(), step != "approval")
    args.pop("seconds")
    args.update(stream=STREAM)
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")
    args.update(mode="real", device="demo", confirm_motion=True)
    if step != "models":
        args["calibration"] = dict(joint="joint1", amplitude=.01, frequency=1, duration=.25)
    op = "start"
    if step == "approval":
        args = page.ask("start", **args)["review"]
        args.pop("lifecycle")
        op = "ownership.approve"

    entered, release = threading.Event(), threading.Event()
    name = "prepare_project" if step == "models" else "_check_archive"
    original = getattr(manage, name)

    def blocked(*a, **kw):
        assert threading.current_thread() is not page.keeper._thread
        entered.set()
        assert release.wait(8)
        return original(*a, **kw)

    monkeypatch.setattr(manage, name, blocked)
    pulse = Mock(wraps=monitor.heartbeat)
    monkeypatch.setattr(monitor, "heartbeat", pulse)
    page.page.publish(manage.REQUEST, json.dumps(dict(op=op, id=500, **args)))
    try:
        assert entered.wait(3)
        # Status takes the store lock, already held inside _check_archive.
        page.page.publish(manage.REQUEST, json.dumps(dict(op="status", id=501)))
        page.keeper._queue.put((page.bus.connection, dict(op="robot.alive", id=502, stream=STREAM),
                                time.monotonic() - 2))
        assert page.ask("robot.alive", stream="wrong", wait=2)["ok"]
        assert page.ask("robot.alive", stream=STREAM, wait=2)["ok"]
        pulse.assert_called_once_with(page.keeper._monitor.process)
        assert [r["id"] for r in page.replies] == [502] and not page.replies[0]["ok"]
        assert launched == [None]
    finally:
        release.set()
    assert page.ask("status")["ok"]
    assert [r["id"] for r in page.replies] == [502, 500, 501]
    assert page.replies[1]["ok"], page.replies
    if step == "approval":
        assert page.replies[1]["approved"] and launched == [None]
    else:
        assert launched[1].get("calibration") == args.get("calibration")
        page.ask("stop")


@pytest.mark.parametrize("calibrating", [False, True])
@pytest.mark.parametrize("cancel", ["stop", "robot.close", "disconnect", "stale", "failure"])
def test_no_delayed_handoff_after_interrupted_preparation(local, monkeypatch, cancel, calibrating):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
    args = deploy(page, _calibration_and_policy(), True)
    args.pop("seconds")
    args.update(stream=STREAM)
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")
    args.update(mode="real", device="demo", confirm_motion=True)
    entered, release = threading.Event(), threading.Event()
    folders = []

    def block(folder):
        folders.append(folder)
        entered.set()
        assert release.wait(8)
        if cancel == "failure":
            raise manage.Refused("project unavailable")

    if calibrating:
        args["calibration"] = dict(joint="joint1", amplitude=.01, frequency=1, duration=.25)
        original = manage._check_archive

        def check(store, deployment, folder, **kw):
            assert kw["profile_only"]
            block(folder)
            return original(store, deployment, folder, **kw)

        monkeypatch.setattr(manage, "_check_archive", check)
    else:
        def prepare(folder, **kw):
            block(folder)
            return []

        monkeypatch.setattr(manage, "prepare_project", prepare)
    page.page.publish(manage.REQUEST, json.dumps(dict(op="start", id=500, **args)))
    try:
        assert entered.wait(3)
        assert not page.ask("start", wait=2, **args)["ok"]
        if cancel == "disconnect":
            old = page.bus.connection
            page.disconnect()
            page.connect()
            deadline = time.monotonic() + 2
            while page.bus.is_current(old):
                assert time.monotonic() < deadline
                time.sleep(.01)
            # Reject even a fresh connection's start. It must not run later
            # ahead of a stop that arrived during the original preparation.
            reply = page.ask("start", project_id=args["project_id"], build_id=args["build_id"], wait=2)
            assert not reply["ok"] and "in progress" in reply["error"]
            page.page.publish(manage.REQUEST, json.dumps(dict(op="stop", id=501)))
        elif cancel == "stale":
            page.keeper._monitor.process.kill()
            page.hear("robot.error")
        elif cancel != "failure":
            assert page.ask(cancel, stream=STREAM, wait=2)["ok"]
    finally:
        release.set()
    assert page.ask("status")["ok"]
    assert launched == [None] and not page.keeper.running
    assert not folders[0].exists()
    if cancel == "disconnect":
        assert [r["id"] for r in page.replies] == [501]
    else:
        reply, = page.replies
        stale = "Joint measurements required" if calibrating else "Calibrated measurements required"
        expected = {"stale": stale, "failure": "project unavailable"}.get(cancel, "cancelled")
        assert reply["id"] == 500 and not reply["ok"] and expected in reply["error"]


def test_launch_stamp_only_for_drive(monkeypatch):
    monkeypatch.setattr(monitor, "ros_command", lambda args: args)
    assert monitor.command("dir", "demo")[-3:] == ["observe", "dir", "demo"]
    start = time.monotonic()
    args = monitor.command("dir", "demo", {"start_at": start})
    assert args[-4:-1] == ["drive", "dir", "demo"]
    options = json.loads(args[-1])
    assert options["start_at"] == start <= options["launch_at"] <= time.monotonic()


def test_launch_command_skips_the_shell_only_when_the_service_loads_ros(tmp_path, monkeypatch):
    from tests.omo.conftest import hide_ros

    hide_ros(monkeypatch)
    setup = tmp_path / "setup.bash"
    setup.touch()
    monkeypatch.setenv("OMO_ROS_SETUP", str(setup))
    monkeypatch.setitem(sys.modules, "rclpy", object())
    calibration = dict(confirm_motion=True, calibration=dict(joint="joint1", amplitude=.01, frequency=1, duration=.09))
    for options in (None, {"confirm_motion": True}, calibration):  # observation, run and calibration
        command = monitor.command("dir", "demo", options)
        assert "/bin/bash" not in command and command[:4] == [sys.executable, "-u", "-m", "omo.real.live"]
    monkeypatch.setitem(sys.modules, "rclpy", None)
    assert monitor.command("dir", "demo")[0] == "/bin/bash"


def _startup(lines):
    raw, = [line.split(": ", 1)[1] for line in lines if line.startswith("omo-startup: ")]
    return json.loads(raw)


def test_manifest_load_failure_keeps_partial_startup_timing(tmp_path, monkeypatch, capsys):
    def fail(_folder):
        raise ValueError("private project detail")

    monkeypatch.setattr(live, "load_manifest", fail)
    with pytest.raises(ValueError, match="private project detail"):
        live._drive(tmp_path, None, "demo", {}, None, log=live.ControlLog())
    out = capsys.readouterr().out
    startup = _startup(out.splitlines())
    assert startup["failed_phase"] == "manifest"
    assert "private" not in out and "to_first_request_ms" not in startup
    assert "to_first_publish_ms" not in startup and "omo-result:" not in out


def test_startup_stops_at_failed_command_without_recording_arguments(ros, tmp_path, monkeypatch, capsys):
    doc = _profile().document
    doc["behaviors"]["hold"] = _first_calibration()["behaviors"]["hold"]
    monkeypatch.setenv("HOME", str(tmp_path))
    board = Board(running=BOTH)
    board.fail[("down", BOTH[0])] = 1
    monkeypatch.setattr(authority, "run_command", board.runner)
    options = dict(confirm_motion=True, generation=5,
                   calibration=dict(joint="joint1", amplitude=.01, frequency=1, duration=.09))
    with pytest.raises(AuthorityError, match=r"on_start\[0\]"):
        live._drive(tmp_path, _validate_profile(doc), "demo", options, Mock(return_value=True),
                    log=live.ControlLog())
    lines = capsys.readouterr().out.splitlines()
    startup = _startup(lines)
    assert startup["failed_phase"] == "handoff" and "inspect" not in startup["phases_ms"]
    assert len(startup["on_start_ms"]) == 1
    assert "to_first_request_ms" not in startup and "to_first_publish_ms" not in startup
    assert "down" not in json.dumps(startup) and lines[-1].startswith("omo-result: ")
    assert board.calls == [("down", BOTH[0])]


@pytest.mark.parametrize("limit", ["none", "model", "preset"])
def test_policy_process_reuses_real_controller_and_no_actuator_port(project, rig, limit, tmp_path, monkeypatch):
    from omo.real.sender import latest_sample
    from tests.omo.test_real_policy import _project_profile

    clip = limit == "model"
    if clip:
        # The controller clips against the MuJoCo range. A tighter preset
        # limit rejects an out-of-range target at the output gate.
        model = project / "robot.xml"
        xml = model.read_text().replace("<mujoco>", '<mujoco><compiler angle="radian"/>')
        model.write_text(xml.replace('<joint name="joint1"', '<joint name="joint1" limited="true" range="-0.97 2"'))
    elif limit == "preset":
        preset = project / "arm.preset.yaml"
        doc = yaml.safe_load(preset.read_text())
        doc["limits"]["position"] = {"joint0": [-2, 2], "joint1": [-0.97, 2]}
        preset.write_text(yaml.safe_dump(doc))
    if limit != "none":
        _project_profile(project, rig)
    rig.guard.clock = time.monotonic
    monkeypatch.setenv("PYTHONPATH", controller_pythonpath())
    monkeypatch.chdir(tmp_path)
    with live.open_policy(project, lambda: True, rig.guard) as policy:
        policy.log = live.ControlLog()
        first = {**rig.report, "samples": rig.report["samples"][:1]}
        until = time.monotonic() + 2
        measured = latest_sample(rig.guard.manifest, "demo", first, stamp(4))
        policy.request(rig.guard, measured, rig.guard.clock())
        while time.monotonic() < until:
            frame = policy.poll(rig.guard)
            if frame or policy.end:
                break
            time.sleep(.001)
        if limit == "preset":
            assert frame is None and "joint 'joint1': q_des -1.4 is outside [-0.97, 2]" in policy.end
            return
        assert frame and frame.kind == CONTROL, policy.end
        assert frame.session == rig.guard.session
        assert dict(frame.targets)["joint1"].q_des == pytest.approx(-0.97 if clip else -1.4)
        assert policy.log.current.q_des_clips == int(clip)
        assert "clipped_joints" not in policy.telemetry
        assert "metrics" not in policy.telemetry and policy.telemetry["compute_ms"] >= 0
        assert "metrics" in policy.report(frame.sequence)
    assert policy.log.save(1).get("q_des_clips") == ({"joint1": 1} if clip else None)


@pytest.mark.parametrize("stop_ok", [False, True])
def test_calibration_through_mock_ros_and_project_commands(ros, tmp_path, monkeypatch, capsys, stop_ok):
    monkeypatch.setenv("HOME", str(tmp_path))
    board = Board(running=[BOTH[1]])
    monkeypatch.setattr(authority, "run_command", board.runner)
    manifest = _profile()
    manifest.document["behaviors"]["hold"] = {
        "mode": "position_pd", "kp": {"joint0": 10, "joint1": 20}, "kd": {"joint0": .5, "joint1": .8},
    }
    manifest.document["behaviors"].update(standby=None, stop=None, stand=None)
    manifest.document["selfcheck"] = None
    manifest = _validate_profile(manifest.document)
    assert not manifest.ready and not manifest.output_pending
    options = dict(confirm_motion=True, generation=5,
                   calibration=dict(joint="joint1", amplitude=.01, frequency=1, duration=.09))
    ros.accept = False
    if not stop_ok:
        board.fail[("up", BOTH[1])] = 1
    lease = Mock(return_value=True)
    if stop_ok:
        live._drive(tmp_path, manifest, "demo", options, lease)
    else:
        with pytest.raises(AuthorityError, match=r"on_stop\[0\]"):
            live._drive(tmp_path, manifest, "demo", options, lease)
    assert "client" not in ros.calls and "stop" not in ros.calls
    lines = capsys.readouterr().out.splitlines()
    packets = printed(lines)
    assert packets and packets[0]["command"]["targets"]["joint1"]["position"] == pytest.approx(.3)
    assert packets[0]["command"]["time"] == 0
    assert packets[-1]["command"]["time"] > 0
    assert packets[-1]["command"]["targets"]["joint1"]["position"] > .3
    assert packets[-1]["command"]["targets"]["joint1"]["reference"] > .3
    assert packets[-1]["joints"]["joint1"]["position"] == pytest.approx(.3)
    outcome = json.loads(lines[-1].split(": ", 1)[1])
    lifecycle = outcome.pop("lifecycle")
    assert lifecycle["on_start"] == 2
    assert lifecycle["on_stop"] == (2 if stop_ok else 0)
    assert bool(lifecycle["failed"]) != stop_ok
    assert not outcome["stop_confirmed"] and outcome["released"] == stop_ok
    assert outcome.get("on_stop_completed", False) == stop_ok
    assert board.running == (set(BOTH) if stop_ok else set())


@pytest.mark.parametrize("damp", [True, False])
def test_project_runs_against_live_mock_ros_until_stop(project, rig, ros, monkeypatch, capsys, tmp_path, damp):
    """A separate real project worker feeds a fictional ROS driver and returns via the same guard."""
    from omo.adapter import load_manifest
    from tests.omo.conftest import profile_path
    board = Board(running=[BOTH[1]])
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("PYTHONPATH", controller_pythonpath())
    monkeypatch.setattr(authority, "run_command", board.runner)
    path = profile_path(project)
    doc = _profile().document
    if damp:
        _damping(doc)
    path.write_text(yaml.safe_dump(sim2real_document(doc)))
    manifest = load_manifest(project)
    lease = Mock(side_effect=lambda: sum(isinstance(item, dict) for item in ros.calls) < 10)
    lease.user_stop = True
    monkeypatch.chdir(tmp_path)
    live._drive(project, manifest, "demo", {"confirm_motion": True, "generation": 5}, lease, log=live.ControlLog())
    lines = capsys.readouterr().out.splitlines()
    packets = printed(lines)
    assert 2 <= len(packets) < 10 and all("command" in item and "telemetry" in item for item in packets)
    assert not any("_worker_start" in item["telemetry"] for item in packets)
    summary = json.loads(next(s for s in lines if s.startswith("omo-timing: ")).split(": ", 1)[1])
    assert summary["file"] == "5.timing.csv" and summary["last_write"] == 10
    with (tmp_path / summary["file"]).open() as file:
        rows = list(csv.DictReader(file))
    startup = _startup(lines)
    phases = startup["phases_ms"]
    assert set(phases) == {"prepare", "host", "manifest", "policy", "ros", "gc", "handoff", "inspect"}
    assert phases["policy"] > 0 and phases["ros"] > 0
    assert len(startup["on_start_ms"]) == 2  # exclude two restore commands
    assert phases["handoff"] >= sum(startup["on_start_ms"]) + phases["inspect"]
    # The worker and ROS start together: the longer one, then the handoff.
    assert startup["to_first_request_ms"] >= max(phases["policy"], phases["ros"]) + phases["handoff"]
    assert 0 <= startup["armed_to_first_request_ms"] < startup["to_first_request_ms"]
    assert "failed_phase" not in startup
    assert startup["to_first_publish_ms"] - startup["to_first_request_ms"] == pytest.approx(
        float(rows[0]["first_output_ms"]), abs=.0002)
    assert sum(int(r["writes"]) for r in rows) == 10
    assert len(rows) == summary["steps"]
    assert 0 <= float(rows[0]["measurement_setup_ms"]) <= float(rows[0]["compute_ms"])
    assert all(float(row["measurement_setup_ms"]) == 0 for row in rows[1:] if row["compute_ms"])
    assert all(float(rows[0][k]) >= 0 for k in (
        "compute_ms", "cpu_ms", "to_worker_ms", "from_worker_ms", "reply_ms", "first_output_ms", "send_ms",
        "max_sample_ms", "max_map_ms", "max_prepare_ms", "max_pack_ms", "max_json_ms", "max_pipe_ms"))
    assert ros.calls[-1] == "destroy" and board.running == set(BOTH)
    assert "stop" not in ros.calls and "client" not in ros.calls
    outcome = json.loads(lines[-1].split(": ", 1)[1])
    assert outcome["lifecycle"] == dict(on_start=2, on_stop=2 + int(damp), failed=None)
    assert not outcome["stop_confirmed"] and outcome["released"]
    assert outcome.get("on_stop_completed", False) is not damp
    assert outcome.get("damping_sent", False) is damp


def _parallel_start(project, tmp_path, monkeypatch):
    """The project against the fictional driver, with every worker process it spawns."""
    import subprocess
    from types import SimpleNamespace

    from omo.adapter import load_manifest
    from omo.real import worker
    from tests.omo.conftest import profile_path

    board = Board(running=[BOTH[1]])
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("PYTHONPATH", controller_pythonpath())
    monkeypatch.setattr(authority, "run_command", board.runner)
    profile_path(project).write_text(yaml.safe_dump(sim2real_document(_profile().document)))
    spawned, processes = threading.Event(), []
    popen = subprocess.Popen

    def record(*args, **kwargs):
        process = popen(*args, **kwargs)
        processes.append(process)
        spawned.set()
        return process

    monkeypatch.setattr(worker, "subprocess", SimpleNamespace(Popen=record, DEVNULL=subprocess.DEVNULL))
    monkeypatch.chdir(tmp_path)
    return load_manifest(project), board, spawned, processes


def test_policy_worker_and_ros_port_start_together_and_takeover_waits_for_both(
        project, rig, ros, tmp_path, monkeypatch, capsys):
    """The worker handshake runs beside ROS startup. Nothing is taken over before both are ready."""
    from contextlib import contextmanager

    from omo.real.worker import open_policy

    manifest, board, spawned, processes = _parallel_start(project, tmp_path, monkeypatch)
    marks, handshake, port_ready = {}, threading.Event(), threading.Event()
    first_command = []
    run, enter = board.runner, live.RosPort.__enter__

    def command(argv, timeout):
        first_command.append(time.monotonic())
        return run(argv, timeout)

    def ros_enter(self):
        assert handshake.wait(5), "ROS started before the worker"
        marks["ros"] = time.monotonic()
        try:
            return enter(self)
        finally:
            marks["ros"] = (marks["ros"], time.monotonic())
            port_ready.set()

    @contextmanager
    def policy(*args, **kwargs):
        marks["policy"] = time.monotonic()
        handshake.set()
        # ROS keeps loading while the worker loads: neither step waits for the other.
        assert port_ready.wait(5), "ROS startup waited for the policy handshake"
        with open_policy(*args, **kwargs) as link:
            marks["policy"] = (marks["policy"], time.monotonic())
            yield link

    monkeypatch.setattr(authority, "run_command", command)
    monkeypatch.setattr(live.RosPort, "__enter__", ros_enter)
    monkeypatch.setattr(live, "open_policy", policy)
    lease = Mock(side_effect=lambda: sum(isinstance(item, dict) for item in ros.calls) < 10)
    lease.user_stop = True
    live._drive(project, manifest, "demo", {"confirm_motion": True, "generation": 5}, lease, log=live.ControlLog())
    assert spawned.is_set() and processes
    lines = capsys.readouterr().out.splitlines()
    startup = _startup(lines)
    assert set(startup["phases_ms"]) == {"prepare", "host", "manifest", "policy", "ros", "gc", "handoff", "inspect"}
    assert marks["policy"][0] < marks["ros"][1] and marks["ros"][0] < marks["policy"][1]  # the two overlap
    assert 0 < startup["policy_ros_overlap_ms"] <= min(startup["phases_ms"][k] for k in ("ros", "policy"))
    assert min(first_command) >= max(marks["policy"][1], marks["ros"][1])  # takeover after both
    assert startup["to_first_request_ms"] >= max(startup["phases_ms"]["policy"], startup["phases_ms"]["ros"])
    assert "failed_phase" not in startup and 2 <= len(printed(lines)) < 10
    assert ros.calls[0] == "publisher" and ros.calls[-1] == "destroy"
    outcome = json.loads(lines[-1].split(": ", 1)[1])
    assert not outcome["stop_confirmed"] and outcome["released"] and board.running == set(BOTH)
    assert all(process.poll() is not None for process in processes)
    assert not [t for t in threading.enumerate() if t.name == "omo-policy-start"]


def test_policy_startup_failure_closes_ros_without_a_publisher(ros, tmp_path, monkeypatch, capsys):
    from contextlib import contextmanager

    monkeypatch.setenv("HOME", str(tmp_path))
    board = Board(running=BOTH)
    monkeypatch.setattr(authority, "run_command", board.runner)
    doc = _profile().document
    doc["behaviors"]["hold"] = _first_calibration()["behaviors"]["hold"]
    failed = threading.Event()
    enter = live.RosPort.__enter__

    def ros_enter(self):
        # ROS is still starting when the worker fails, and finishes starting afterwards.
        assert failed.wait(5)
        return enter(self)

    @contextmanager
    def policy(*_, **__):
        failed.set()
        raise AuthorityError("policy unavailable")
        yield  # pragma: no cover

    monkeypatch.setattr(live.RosPort, "__enter__", ros_enter)
    monkeypatch.setattr(live, "open_policy", policy)
    with pytest.raises(AuthorityError, match="policy unavailable"):
        live._drive(tmp_path, _validate_profile(doc), "demo", dict(confirm_motion=True, generation=4),
                    Mock(return_value=True), log=live.ControlLog())
    assert ros.destroyed and not ros.ros  # the port was closed
    assert "publisher" not in ros.calls and board.calls == []  # no publisher, no takeover
    lines = capsys.readouterr().out.splitlines()
    startup = _startup(lines)
    assert startup["failed_phase"] == "policy" and "policy" in startup["phases_ms"]
    assert "gc" not in startup["phases_ms"] and "handoff" not in startup["phases_ms"]
    assert "to_first_request_ms" not in startup and not printed(lines)
    result = json.loads(lines[-1].partition("omo-result: ")[2])
    assert result["control_output"] == "not_attempted"
    assert not result["stop_confirmed"] and not result["released"]
    assert not result.get("damping_sent") and not result.get("cancelled_before_control")
    assert board.running == set(BOTH)  # untouched: no takeover, no restore


@pytest.mark.parametrize("ready", [False, True])
def test_ros_startup_failure_stops_the_worker_without_a_publisher(
        project, rig, ros, tmp_path, monkeypatch, capsys, ready):
    """ROS fails while the worker is still loading, or after it is ready: no process is left behind."""
    from contextlib import contextmanager

    from omo._errors import AdapterError
    from omo.real.worker import open_policy

    manifest, board, spawned, processes = _parallel_start(project, tmp_path, monkeypatch)
    handshake = threading.Event()

    def ros_enter(self):
        assert spawned.wait(5)
        if ready:
            assert handshake.wait(5)
        raise AdapterError("ros unavailable")

    @contextmanager
    def policy(*args, **kwargs):
        with open_policy(*args, **kwargs) as link:
            handshake.set()
            yield link

    monkeypatch.setattr(live.RosPort, "__enter__", ros_enter)
    monkeypatch.setattr(live, "open_policy", policy)
    with pytest.raises(AdapterError, match="ros unavailable"):
        live._drive(project, manifest, "demo", {"confirm_motion": True, "generation": 5},
                    Mock(return_value=True), log=live.ControlLog())
    assert handshake.is_set() is ready
    assert processes and all(process.poll() is not None for process in processes)  # killed and reaped
    assert not [t for t in threading.enumerate() if t.name == "omo-policy-start"]
    assert "publisher" not in ros.calls and board.calls == []
    lines = capsys.readouterr().out.splitlines()
    startup = _startup(lines)
    assert startup["failed_phase"] == "ros" and "gc" not in startup["phases_ms"]
    assert "to_first_request_ms" not in startup and not printed(lines)
    result = json.loads(lines[-1].partition("omo-result: ")[2])
    assert "control_output" not in result  # as before: there was never a port to speak of
    assert not result["stop_confirmed"] and not result["released"]
    assert board.calls == [] and board.running == {BOTH[1]}


def test_cancelled_lease_during_startup_reports_as_before(project, rig, ros, tmp_path, monkeypatch, capsys):
    manifest, board, spawned, processes = _parallel_start(project, tmp_path, monkeypatch)
    with pytest.raises(AuthorityError, match="policy startup failed or cancelled"):
        live._drive(project, manifest, "demo", {"confirm_motion": True, "generation": 5}, Mock(return_value=False))
    assert all(process.poll() is not None for process in processes)
    assert "publisher" not in ros.calls and board.calls == [] and ros.destroyed
    result = json.loads(capsys.readouterr().out.splitlines()[-1].partition("omo-result: ")[2])
    assert result["control_output"] == "not_attempted" and not result["released"]


def test_disconnect_cancels_sender_before_a_new_browser_can_take_over(local, monkeypatch):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    args = deploy(page, _profile().document, True)
    args.pop("seconds")
    args.update(stream=STREAM)
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")
    assert page.ask("start", **args, mode="real", device="demo", confirm_motion=True)["ok"]
    run = page.keeper._run
    page.disconnect()
    assert run.done.wait(3)
    assert run.record["stop_confirmed"] and run.record["released"]
    page.connect()
    assert not page.ask("start", **args, mode="real", device="demo", confirm_motion=True)["ok"]
    assert len(launched) == 2


def _damping(doc, *, backup=False):
    doc["lifecycle"]["on_stop"].insert(0, dict(action="damping", kd=.5, duration_s=.035))
    if not backup:
        del doc["io"]["services"]["stop"]
        del doc["io"]["joint_state"]["fields"]["stopped"]
        doc["protection"]["stop_receipt"] = None
    return doc


@pytest.mark.parametrize("end", ["completed", "user", "early", "disconnect", "initially_off", "restore_failed"])
def test_sine_position_handoff_without_stop_rpc(ros, tmp_path, monkeypatch, capsys, end):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.chdir(tmp_path)
    board = Board(running=[] if end == "initially_off" else [BOTH[1]])
    if end == "restore_failed":
        board.fail[("up", BOTH[1])] = 1

    def run(argv, timeout):
        if board.calls and "destroy" not in ros.calls and argv[0] == "up":
            pytest.fail("restore attempted before writer removal")
        return board.runner(argv, timeout)

    monkeypatch.setattr(authority, "run_command", run)
    doc = _damping(_profile().document)
    if end in ("completed", "user"):
        fields = doc["io"]["joint_state"]["fields"]
        del fields["manual_takeover"], fields["device_ok"]
    doc["behaviors"]["hold"] = {
        "mode": "position_pd", "kp": {"joint0": 10, "joint1": 20}, "kd": {"joint0": .5, "joint1": .8},
    }
    profile = _validate_profile(doc)
    options = dict(confirm_motion=True, generation=9,
                   calibration=dict(joint="joint1", amplitude=.01, frequency=1, duration=.05))
    def running():
        if end == "early":
            return False
        if end in ("user", "disconnect"):
            return sum(isinstance(item, dict) for item in ros.calls) < 3
        return True
    lease = Mock(side_effect=running, user_stop=end in ("user", "early"))
    log = live.ControlLog()
    if end == "restore_failed":
        log.save = Mock(side_effect=OSError("disk full"))
    if end in ("disconnect", "restore_failed"):
        with pytest.raises(AuthorityError):
            live._drive(tmp_path, profile, "demo", options, lease, log=log)
    else:
        live._drive(tmp_path, profile, "demo", options, lease, log=log)
    lines = capsys.readouterr().out.splitlines()
    startup = _startup(lines)
    assert "policy" not in startup["phases_ms"]
    assert ("to_first_publish_ms" in startup) == (end != "early")
    assert "failed_phase" not in startup
    assert len(startup["on_start_ms"]) == 2
    if end == "restore_failed":
        assert 'omo-timing: {"save_error":"OSError"}' in lines
    else:
        assert (tmp_path / "9.timing.csv").exists() == (end != "early")
    outcome = json.loads(lines[-1].split(": ", 1)[1])
    assert not outcome["stop_confirmed"] and "client" not in ros.calls and "stop" not in ros.calls
    if end == "disconnect":
        assert not outcome["released"] and outcome["damping_sent"] and not board.running
        assert outcome["lifecycle"]["on_stop"] == 1 and outcome["lifecycle"]["failed"]
        assert ros.calls[-1] == "destroy"
        assert ros.calls[-2]["stiffness"] == [0., 0.] and ros.calls[-2]["damping"] == [.5, .5]
        return
    assert ros.calls[-1] == "destroy"
    assert outcome.get("damping_sent", False) == (end != "early")
    assert outcome.get("cancelled_before_control", False) == (end == "early")
    assert outcome["released"] == (end != "restore_failed")
    if end != "early":
        frames = [item for item in ros.calls if isinstance(item, dict)]
        damping = [frame for frame in frames if frame["stiffness"] == [0., 0.]]
        assert len(damping) >= 2 and frames[-len(damping):] == damping
        assert all(frame["damping"] == [.5, .5] and frame["velocity"] == frame["effort"] == [0., 0.]
                   for frame in damping)
        if end == "user":
            assert len(frames) - len(damping) == 3
    if end == "early":
        assert not any(isinstance(item, dict) for item in ros.calls)
    assert board.running == (set() if end == "restore_failed" else set(BOTH))


def test_stop_button_binds_to_the_run_and_records_the_handoff(local, monkeypatch):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    monkeypatch.setattr(sys.modules[__name__], "DRIVE", """
import sys,json,struct
pulses = list(struct.iter_unpack('!d', sys.stdin.buffer.read()))
assert pulses[-1][0] == -1
print('omo-result: '+json.dumps(dict(damping_sent=True,stop_confirmed=False,released=True)))
""")
    args = deploy(page, _damping(_profile().document), True)
    args.pop("seconds")
    args.update(stream=STREAM)
    reply = page.ask("robot.observe", **args)
    assert reply["stop_mode"] == "damping" and reply["motion"] == "ready"
    page.hear("robot.sample")
    run = page.ask("start", mode="real", device="demo", confirm_motion=True, **args)["run"]
    assert not page.ask("stop", stream="other", run_id=run["id"], user_stop=True)["ok"]
    assert not page.ask("stop", stream=STREAM, run_id=run["id"] + 1, user_stop=True)["ok"]
    done = page.ask("stop", stream=STREAM, run_id=run["id"], user_stop=True)["run"]
    assert done["damping_sent"] and done["ended"] == "stopped"
    assert not done["stop_confirmed"] and done["released"] and len(launched) == 2


@pytest.mark.parametrize("absent", [("device_ok",), ("manual_takeover",), ("device_ok", "manual_takeover")])
def test_feedback_is_optional_for_damping_and_live_motion(absent, ros):
    from omo.real.ros_port import RosPort
    doc = _damping(_profile().document)
    for key in absent:
        del doc["io"]["joint_state"]["fields"][key]
    with RosPort(_validate_profile(doc), "demo", output=True) as port:
        _, health = port.inspect_health()
        assert health.device_ok is (None if "device_ok" in absent else True)
        assert health.takeover is (None if "manual_takeover" in absent else False)
        assert not port.read().warnings


@pytest.mark.parametrize("invalid", ["effort", "sender_watchdog", "hal_or_hardware_watchdog"])
def test_damping_requires_full_output_fields_and_verified_protection(invalid):
    from omo._errors import AdapterError, ManifestError
    from omo.real.ros_port import require_output
    doc = _damping(_profile().document)
    if invalid == "effort":
        doc["io"]["joint_command"].update(fields={"effort": "effort"}, units={"effort": "Nm"})
    else:
        doc["protection"][invalid]["verified"] = False
    with pytest.raises(ManifestError if invalid == "effort" else AdapterError,
                       match="damping requires" if invalid == "effort" else invalid):
        require_output(_validate_profile(doc), "demo")


def _first_calibration():
    doc = _damping(_profile().document)
    doc["behaviors"]["hold"] = {
        "mode": "position_pd", "kp": {"joint0": 10, "joint1": 20}, "kd": {"joint0": .5, "joint1": .8},
    }
    doc.pop("calibration")
    doc.pop("protection")
    doc["capabilities"]["sensors"] = ["joint_state"]
    doc["limits"].pop("slew")
    for key in ("imu", "clocks", "freshness"):
        doc["io"].pop(key)
    doc["io"]["qos"]["joint_state"] = None
    for key in ("manual_takeover", "device_ok"):
        doc["io"]["joint_state"]["fields"].pop(key)
    return doc


@pytest.mark.parametrize("calibrated", [False, True])
def test_calibration_outside_preset_preserves_sensor_targets(ros, tmp_path, monkeypatch, capsys, calibrated):
    from omo.adapter import validate_manifest
    from omo.adapter.manifest import read_yaml
    from omo.real.ros_port import require_output
    from omo.real.sine import Sine
    from tests.omo.conftest import EXAMPLE, profile_path

    monkeypatch.setenv("HOME", str(tmp_path))
    board = Board(running=BOTH)
    monkeypatch.setattr(authority, "run_command", board.runner)
    path = profile_path(EXAMPLE)
    doc = read_yaml(path)
    doc["lifecycle"] = _first_calibration()["lifecycle"]
    if not calibrated:
        doc.pop("calibration")
    profile = validate_manifest(doc, path=path)
    assert profile.control.limit_pd_target_to_joint_range and not profile.control.explicit_position_limits
    settings = dict(joint="joint1", amplitude=.05, frequency=.5, duration=.075)
    sine = Sine(require_output(profile, "demo", calibration=True), settings)
    # Both the held joint and the moving joint are outside the preset's [-2, 2].
    sine.check_origin({"joint0": 2.3, "joint1": 2.3 if calibrated else -2.3})
    ros.pair["joint_state"]["position"] = [-2.3, 2.4]  # vendor order B, A
    live._drive(tmp_path, profile, "demo", dict(confirm_motion=True, generation=4, calibration=settings),
                Mock(return_value=True))
    packets = printed(capsys.readouterr().out.splitlines())
    assert len(packets) > 1 and packets[0]["calibrated"] is calibrated
    frames = [item for item in ros.calls if isinstance(item, dict) and any(item["stiffness"])]
    assert all(frame["name"] == ["A", "B"] for frame in frames)
    assert frames[0]["position"] == pytest.approx([2.4, -2.3])
    assert all(frame["position"][0] == pytest.approx(2.4) for frame in frames)
    direction = -1 if calibrated else 1
    assert 0 < direction * (frames[-1]["position"][1] + 2.3) <= .05
    assert board.running == set(BOTH)


def test_inline_joint_poll_uses_ready_sample_after_an_empty_spin_and_never_waits(ros):
    from omo.real.ros_port import RosPort, require_output

    profile = require_output(_validate_profile(_first_calibration()), "demo", calibration=True)
    with RosPort(profile, "demo", output=True) as port:
        assert port._thread is None
        ros.emit()
        initial = port._latest["joint_state"]
        calls = []

        def poll(timeout_sec):
            calls.append(timeout_sec)
            # End of a previous spin, then a ready message. The next tick
            # gets data right away. The last tick has no new message.
            if len(calls) in (2, 3):
                ros.emit()

        port._executor.spin_once = poll
        first = port._snapshot()[0]["joint_state"]
        assert len(calls) == 2 and first[3] == initial[3] + 1
        second = port._snapshot()[0]["joint_state"]
        assert len(calls) == 3 and second[3] == first[3] + 1
        assert port._snapshot()[0]["joint_state"] is second
        assert calls == [0.] * 5
        assert not ros.calls


@pytest.mark.parametrize("timers", [
    {}, {"ttl_s": .08}, {"health_s": .2}, {"target_timeout_s": .1},
    {"ttl_s": .08, "health_s": .2, "target_timeout_s": .1},
])
def test_deployed_sender_enables_only_declared_timeouts(tmp_path, timers):
    doc = ownership_document()
    doc["protection"]["sender_watchdog"] = timers
    profile = write_deployment(tmp_path, doc)
    options = dict(confirm_motion=True, generation=1)
    effective, guard, consent, _ = live._prepare(tmp_path, profile, "demo", options)
    assert effective.document["io"]["freshness"] is None
    assert effective.document["protection"]["sender_watchdog"] == timers
    guard._preflight(consent)
    assert guard.ttl == timers.get("ttl_s")
    assert guard.health_s == timers.get("health_s")
    assert guard.target_timeout == timers.get("target_timeout_s", 0)


@pytest.mark.parametrize("deployed", [False, True])
def test_first_calibration_uses_only_measured_joints_and_no_fake_calibration(
    ros, tmp_path, monkeypatch, capsys, deployed,
):
    from omo._errors import AdapterError
    from omo.real.ros_port import require_output

    monkeypatch.setenv("HOME", str(tmp_path))
    board = Board(running=BOTH)
    monkeypatch.setattr(authority, "run_command", board.runner)
    doc = _first_calibration()
    # Some sensors publish new messages but leave the measurement stamp unset.
    fields = doc["io"]["joint_state"]["fields"]
    fields.update(stamp="measured", meas_stamp="measured", publish_stamp="header.stamp")
    doc["io"]["joint_command"]["fields"]["meas_stamp"] = "header.meas_stamp"
    ros.pair["joint_state"]["measured"] = {"sec": 0, "nanosec": 0}
    profile = write_deployment(tmp_path, doc) if deployed else _validate_profile(doc)
    assert "calibration" not in doc
    with pytest.raises(AdapterError, match="calibration"):
        require_output(profile, "demo")
    effective = require_output(profile, "demo", calibration=True)
    assert effective.live_mode == "calibration" and effective.sensor_coordinates
    assert effective.calibration is None and effective.live_device == "demo"
    assert effective.input_roles == ("joint_state",) and effective.receipt_clock
    assert effective.document["protection"]["hal_or_hardware_watchdog"] is None
    assert effective.document["io"]["freshness"] is None
    assert effective.document["protection"]["sender_watchdog"] == {}
    assert profile.document["io"]["freshness"] is None
    with pytest.raises(AdapterError, match="operation"):
        require_output(effective, "demo")
    with pytest.raises(AdapterError, match="device"):
        require_output(effective, "other", calibration=True)
    live._drive(tmp_path, profile, "demo", dict(confirm_motion=True, generation=4,
                calibration=dict(joint="joint1", amplitude=.01, frequency=1, duration=.055)), Mock(return_value=True))
    lines = capsys.readouterr().out.splitlines()
    packets = printed(lines)
    assert packets and all(s["imu"] is None and s["calibrated"] is False for s in packets)
    assert set(ros.callbacks) == {"/bench/joints"}
    frames = [x for x in ros.calls if isinstance(x, dict) and any(x["stiffness"])]
    order = ["A", "B"] if deployed else ["B", "A"]
    assert all(frame["name"] == order for frame in frames)
    assert all(frame["header"]["meas_stamp"] == {"sec": 0, "nanosec": 0} for frame in frames)
    held, moving = order.index("A"), order.index("B")
    assert frames[0]["position"][moving] == pytest.approx(-.3)
    assert all(x["position"][held] == pytest.approx(.2) for x in frames)
    assert frames[-1]["position"][moving] > -.3
    assert board.running == set(BOTH)


@pytest.mark.parametrize("coordinates", ["calibrated", "partial"])
def test_monitor_keeps_joint_origin_without_imu_calibration(local, monkeypatch, coordinates):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    doc = _profile().document
    doc["behaviors"]["hold"] = _first_calibration()["behaviors"]["hold"]
    doc["calibration"]["imu"] = None
    if coordinates == "partial":
        del doc["calibration"]["joints"]["joint0"]["zero_rad"]
    fake = OBSERVER.replace("calibrated=True", f"calibrated=False, joint_coordinates={coordinates!r}")
    monkeypatch.setattr(sys.modules[__name__], "OBSERVER", fake)
    args = deploy(page, doc, True)
    args.pop("seconds")
    response = page.ask("robot.observe", stream=STREAM, **args)
    assert response["calibration_coordinates"] == coordinates
    version = page.keeper._monitor.manifest.document["calibration"]["version"]
    assert response["calibration_version"] == version and version != doc["calibration"]["version"]
    assert response["calibration_motion"] == "ready", response["calibration_blocked"]
    assert response["motion"] == "unsupported"
    sample = page.hear("robot.sample")["sample"]
    assert sample["joint_coordinates"] == coordinates and not sample["calibrated"]
    observer = page.keeper._monitor
    assert observer.last_joint[1] == {"joint0": .1, "joint1": .3}
    assert observer.last is None and launched == [None]


def _calibration_and_policy():
    doc = _profile().document
    doc["behaviors"]["hold"] = _first_calibration()["behaviors"]["hold"]
    return doc


@pytest.mark.parametrize("has_cap", [False, True])
def test_missing_velocity_limits_only_affect_calibration_readiness(local, monkeypatch, has_cap):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", page.bus.is_current)
    doc = _calibration_and_policy()
    del doc["limits"]["velocity"], doc["limits"]["gains"]
    if has_cap:
        doc["calibration"]["sine_max_velocity"] = 1.
    args = deploy(page, doc, True)
    args.pop("seconds")
    reply = page.ask("robot.observe", stream=STREAM, **args)
    assert reply["motion"] == "ready", reply["blocked"]
    assert reply["calibration_motion"] == ("ready" if has_cap else "unsupported")
    if not has_cap:
        assert "sine_max_velocity" in reply["calibration_blocked"]
    page.hear("robot.sample")
    assert launched == [None]


@pytest.mark.parametrize("calibrating", [True, False])
def test_only_policy_start_needs_the_plan_and_onnx_model(local, monkeypatch, calibrating):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    monkeypatch.setattr(manage, "converts", lambda: False)  # isolate deployment-time prewarming
    check, prepare = Mock(), Mock(return_value=[])
    monkeypatch.setattr(manage, "_check_plan", check)
    monkeypatch.setattr(manage, "prepare_project", prepare)
    doc = _calibration_and_policy()
    files = [*deployment_files(doc, ARM), ("control-plan.json", b"{}"), ("assets/policy.onnx", b"model")]
    ref = page.deploy(files)
    check.assert_called_once()  # Admission still checks the complete controller.
    check.reset_mock()
    args = dict(project_id=PROJECT["id"], build_id=ref["current_build_id"], stream=STREAM)
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")

    def contents(workspace):
        folder = Path(workspace.name)
        return {p.relative_to(folder).as_posix() for p in folder.rglob("*") if p.is_file()}

    profile_files = {"config/sim2real.yaml", ".omo/robot.json", "assets/robot.xml", "arm.preset.yaml"}
    assert contents(page.keeper._monitor.workspace) == profile_files
    check.assert_not_called()
    args.update(mode="real", device="demo", confirm_motion=True)
    if calibrating:
        args["calibration"] = dict(joint="joint1", amplitude=.01, frequency=1, duration=.25)
    pending = page.ask("start", **args)
    assert pending.get("code") == "ownership_required", pending
    review = pending["review"]
    review.pop("lifecycle")
    if calibrating:
        check.assert_not_called()
    else:
        check.assert_called_once()
        assert check.call_args.args[-1] == "real"
    check.reset_mock()
    assert page.ask("ownership.approve", **review)["ok"]
    check.assert_not_called()
    assert launched == [None]
    if calibrating:
        from omo import adapter
        # A second parse during each feedback check can starve the heartbeat
        # even when the device profile is only a few kilobytes.
        observer = page.keeper._monitor
        assert observer.manifest.settings == manage.project_settings(Path(observer.workspace.name) / manage.MANIFEST_PATH)
        monkeypatch.setattr(adapter, "load_manifest", Mock(side_effect=AssertionError("reloading profile")))
        monkeypatch.setattr(manage, "project_settings", Mock(side_effect=AssertionError("reloading settings")))
    result = page.ask("start", **args)
    assert result["ok"], result
    actual = contents(page.keeper._run.workspace)
    if calibrating:
        assert actual == profile_files
        check.assert_not_called()
        prepare.assert_not_called()
    else:
        assert actual == {name for name, _ in files}
        # The first start checked this exact build for real hardware before
        # requesting approval. A fresh workspace need not repeat the plan check.
        check.assert_not_called()
        prepare.assert_called_once()
    page.ask("stop")


def test_calibration_rechecks_the_archive_after_observation(local, monkeypatch):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    args = deploy(page, _calibration_and_policy(), True)
    args.pop("seconds")
    args["stream"] = STREAM
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")
    store = page.keeper._store
    with store.transaction():
        entry, = store.manifest(args["project_id"], args["build_id"])["resources"]
        archive = store.object_path(entry["sha256"])
        data = archive.read_bytes()
        assert b"<mujoco>" in data
        archive.write_bytes(data.replace(b"<mujoco>", b"<edited>"))
    reply = page.ask("start", mode="real", device="demo", confirm_motion=True, **args,
                     calibration=dict(joint="joint1", amplitude=.01, frequency=1, duration=.25))
    assert not reply["ok"] and "SHA-256" in reply["error"], reply
    assert page.keeper._monitor and launched == [None]


def test_calibration_confirmation_independent_of_policy_readiness(local, monkeypatch):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    monkeypatch.setattr(sys.modules[__name__], "OBSERVER",
                        OBSERVER.replace("calibrated=True", "calibrated=False").replace("imu={}", "imu=None"))
    args = deploy(page, _first_calibration(), True)
    args.pop("seconds")
    args.update(stream=STREAM)
    response = page.ask("robot.observe", **args)
    assert response["calibration_motion"] == "ready" and not response["calibration_blocked"]
    assert response["calibration_coordinates"] == "sensor" and response["calibration_version"] is None
    assert response["motion"] == "unsupported" and "calibration" in response["blocked"]
    page.hear("robot.sample")
    args.update(mode="real", device="demo", confirm_motion=True)
    assert not page.ask("start", **args)["ok"]
    args.update(calibration=dict(joint="joint1", amplitude=.01, frequency=1, duration=.25))
    assert not page.ask("start", **{**args, "confirm_motion": False})["ok"]
    assert launched == [None]
    assert page.ask("start", **args)["ok"]
    assert launched[1]["calibration"] == args["calibration"]
    page.ask("stop")


@pytest.mark.parametrize(("problem", "detail"), [
    ("joint0", "expected all measured joint positions"),
    ("joint1", "expected all measured joint positions"),
    ("velocity", "joint1: peak velocity outside [-0.1, 0.1]"),
    ("slew", "limits.slew.joint1: peak velocity too high"),
])
def test_calibration_range_failure_keeps_observer_before_handoff(local, monkeypatch, problem, detail):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    doc = _damping(_profile().document)
    doc["behaviors"]["hold"] = _first_calibration()["behaviors"]["hold"]
    # A preset's position range assumes a known zero. During calibration
    # every origin must be measured and velocity and slew still apply.
    if problem in ("joint0", "joint1"):
        # Binary samples carry finite triples. Omit the unmeasured joint entirely.
        fake = OBSERVER.replace("joints = ", f"del positions[{problem!r}]\njoints = ")
        monkeypatch.setattr(sys.modules[__name__], "OBSERVER", fake)
    else:
        doc["limits"][problem]["joint1"] = [-.1, .1] if problem == "velocity" else .1
    args = deploy(page, doc, True)
    args.pop("seconds")
    args.update(stream=STREAM)
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")
    response = page.ask("start", **args, mode="real", device="demo", confirm_motion=True,
                        calibration=dict(joint="joint1", amplitude=.05, frequency=.5, duration=4))
    assert not response["ok"] and detail in response["error"]
    assert launched == [None] and not page.keeper.running
    assert page.hear("robot.sample")["stream"] == STREAM
    assert page.ask("robot.close", stream=STREAM)["ok"]


@pytest.mark.parametrize("problem", ["inspection", "pose", "sine_range", "expired", "publish", "command_failure"])
def test_first_control_failure_preserves_cause_without_fault_damping(ros, tmp_path, monkeypatch, capsys, problem):
    from contextlib import nullcontext

    from omo._errors import AdapterError
    from tests.omo.conftest import control

    monkeypatch.setenv("HOME", str(tmp_path))
    board = Board(running=BOTH)
    monkeypatch.setattr(authority, "run_command", board.runner)
    doc = _profile().document
    if problem != "command_failure":
        doc = _damping(doc)
    doc["behaviors"]["hold"] = _first_calibration()["behaviors"]["hold"]
    attempts = Mock(side_effect=OSError("publish unavailable"))
    if problem == "inspection":
        reason = "inspection unavailable"
        monkeypatch.setattr(live.RosPort, "inspect_health", Mock(side_effect=AdapterError(reason)))
    elif problem == "expired":
        policy = Mock(end=None)

        def late_frame(guard):
            policy.requested_at = guard.clock() - .041
            return control(target_id=guard.target, session=guard.session, generation=guard.generation,
                           expires_at=policy.requested_at + .040)

        policy.poll.side_effect = late_frame
        monkeypatch.setattr(live, "open_policy", lambda *_, **__: nullcontext(policy))
        reason = "policy expired before send"
    elif problem == "publish":
        create = ros.create_publisher

        def fail_first(*args):
            publisher = create(*args)
            publisher.publish = attempts
            return publisher

        monkeypatch.setattr(ros, "create_publisher", fail_first)
        reason = "publish unavailable"
    elif problem == "sine_range":
        ros.pair["joint_state"]["position"][0] = -1.99
        reason = "joint1: sine range [1.94, 2.04] rad outside [-2.0, 2.0] rad"
    else:
        ros.pair["joint_state"]["position"][1] = 2.4
        if problem == "command_failure":
            board.fail[("up", BOTH[1])] = 1
        reason = "joint0: hold position 2.3 rad outside [-2.0, 2.0] rad"
    options = dict(confirm_motion=True, generation=4, calibration=dict(
        joint="joint1", amplitude=.05, frequency=.5, duration=4))
    if problem == "expired":
        options.pop("calibration")
    with pytest.raises((AdapterError, AuthorityError, OSError)) as exc:
        monkeypatch.chdir(tmp_path)
        live._drive(tmp_path, _validate_profile(doc), "demo", options, Mock(return_value=True),
                    log=live.ControlLog())
    text = str(exc.value)
    assert reason in text
    if problem == "expired":
        assert "elapsed" in text and "limit 40.000 ms" in text
    if problem == "command_failure":
        assert "stop" not in ros.calls and "client" not in ros.calls
    else:
        assert "Stop failed" not in text and "damping" not in text
        assert ros.calls == ([] if problem == "inspection" else ["publisher", "destroy"])
    lines = capsys.readouterr().out.splitlines()
    startup = _startup(lines)
    assert "to_first_publish_ms" not in startup
    if problem == "inspection":
        assert startup["failed_phase"] == "inspect"
        assert "to_first_request_ms" not in startup
    elif problem == "publish":
        assert startup["failed_phase"] == "first_publish"
    assert not printed(lines)
    result = json.loads(lines[-1].partition("omo-result: ")[2])
    assert result["control_output"] == ("unconfirmed" if problem == "publish" else "not_attempted")
    assert not result["stop_confirmed"] and not result["released"] and not board.running
    assert not result.get("damping_sent") and not result.get("cancelled_before_control")
    if problem != "command_failure":
        assert result["lifecycle"] == dict(on_start=2, on_stop=0, failed=text)
    else:
        assert result["lifecycle"]["on_stop"] == 0 and "on_stop[0]" in result["lifecycle"]["failed"]
    assert attempts.call_count == int(problem == "publish")
    assert not any(isinstance(item, dict) for item in ros.calls)


@pytest.mark.parametrize("output", ["not_attempted", "unconfirmed", None])
def test_first_control_failure_reaches_page_without_false_stop_ack(local, monkeypatch, output):
    page, _ = local
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    reason = "first frame failed"
    report = json.dumps(dict(control_output=output, stop_confirmed=False, released=False))
    monkeypatch.setattr(sys.modules[__name__], "DRIVE", f"""
print('omo-result: ' + {report!r})
print('host: {reason}')
raise SystemExit(1)
""")
    args = deploy(page, _damping(_profile().document), True)
    args.pop("seconds")
    args.update(stream=STREAM)
    assert page.ask("robot.observe", **args)["ok"]
    page.hear("robot.sample")
    assert page.ask("start", mode="real", device="demo", confirm_motion=True, **args)["ok"]
    run = page.hear("run.ended")["run"]
    assert run["ended"] == "failed" and not run["stop_confirmed"] and not run["released"]
    assert run.get("control_output") == output
    if output == "not_attempted":
        assert run["reason"] == reason
    elif output == "unconfirmed":
        assert "First control publication and device stop unconfirmed" in run["reason"]
    else:
        assert "Device stop or on_stop not confirmed" in run["reason"]


def test_existing_device_binding_is_not_bypassed_by_first_calibration():
    from omo._errors import AdapterError
    from omo.real.ros_port import require_output
    doc = _first_calibration()
    doc["calibration"] = _profile().document["calibration"]
    doc["calibration"]["version"] = None
    with pytest.raises(AdapterError, match="device_id"):
        require_output(_validate_profile(doc), "other", calibration=True)


@pytest.mark.parametrize("problem", ["exception", "manual", "writer", "frozen"])
def test_fault_damping_requires_fresh_owned_joint_feedback(ros, tmp_path, monkeypatch, capsys, problem):
    from omo._errors import AdapterError
    from omo.real.sine import Sine
    monkeypatch.setenv("HOME", str(tmp_path))
    board = Board(running=BOTH)
    monkeypatch.setattr(authority, "run_command", board.runner)
    doc = _damping(_profile().document)
    doc["behaviors"]["hold"] = _first_calibration()["behaviors"]["hold"]
    doc["io"]["clocks"] = None
    doc["protection"]["sender_watchdog"]["health_s"] = .05
    tick = Sine.tick

    def broken(self, guard, state):
        if guard.sent_sequence:
            if problem == "manual":
                ros.manual = True
                ros.emit()
            if problem == "writer":
                ros.publishers["/bench/targets"].append(ros.publishers["/bench/targets"][0])
            if problem == "frozen":
                ros.pause = True
                time.sleep(.12)
            raise AdapterError("controller failed")
        return tick(self, guard, state)

    monkeypatch.setattr(Sine, "tick", broken)
    with pytest.raises((AdapterError, AuthorityError)):
        live._drive(tmp_path, _validate_profile(doc), "demo", dict(confirm_motion=True, generation=4,
                    calibration=dict(joint="joint1", amplitude=.01, frequency=1, duration=1)), Mock(return_value=True))
    result = json.loads(capsys.readouterr().out.splitlines()[-1].split(": ", 1)[1])
    assert not result["stop_confirmed"] and not result["released"] and not board.running
    frames = [x for x in ros.calls if isinstance(x, dict)]
    assert len([x for x in frames if any(x["stiffness"])]) == 1
    assert bool(result.get("damping_sent")) is (problem == "exception")
    assert (len(frames) > 1) is (problem == "exception")

@pytest.mark.parametrize("result", ["completed", "empty", "missing", "failed", "not_released"])
def test_management_reports_command_handoff_separately_from_physical_stop(local, monkeypatch, result):
    page, launched = local
    monkeypatch.setattr(page.bus, "paired_browser", lambda conn: page.bus.is_current(conn))
    profile = _profile().document
    del profile["io"]["services"]["stop"], profile["io"]["joint_state"]["fields"]["stopped"]
    del profile["protection"]["stop_receipt"]
    profile["behaviors"]["hold"] = _first_calibration()["behaviors"]["hold"]
    if result == "empty":
        profile["lifecycle"]["on_stop"] = []
    report = dict(stop_confirmed=False, released=result != "not_released",
                  lifecycle=dict(on_start=2, on_stop=len(profile["lifecycle"]["on_stop"]),
                                 failed="step failed" if result == "failed" else None))
    if result != "missing":
        report["on_stop_completed"] = True
    monkeypatch.setattr(sys.modules[__name__], "DRIVE", f"""
import sys,struct
assert list(struct.iter_unpack('!d', sys.stdin.buffer.read()))[-1][0] == -1
print('omo-result: ' + {json.dumps(report)!r})
""")
    args = deploy(page, profile, True)
    args.pop("seconds")
    args.update(stream=STREAM)
    reply = page.ask("robot.observe", **args)
    assert reply["motion"] == reply["calibration_motion"] == "ready"
    page.hear("robot.sample")
    run = page.ask("start", mode="real", device="demo", confirm_motion=True, **args)["run"]
    done = page.ask("stop", stream=STREAM, run_id=run["id"], user_stop=True)["run"]
    success = result in ("completed", "empty")
    assert not done["stop_confirmed"] and len(launched) == 2
    assert done["ended"] == ("stopped" if success else "failed")
    assert done.get("on_stop_completed", False) == success


@pytest.mark.parametrize("case", ["user", "timeout", "setup", "detach", "empty", "disconnected"])
def test_only_project_commands_run_after_writer_removal(ros, tmp_path, monkeypatch, capsys, case):
    from tests.omo.support import START, STOP

    monkeypatch.setenv("HOME", str(tmp_path))
    board = Board(running=BOTH)
    doc = _profile().document
    doc["protection"]["stop_receipt"] = dict(verified=False, accepted="success", timeout_s=None)
    del doc["io"]["joint_state"]["fields"]["stopped"]
    doc["behaviors"]["hold"] = _first_calibration()["behaviors"]["hold"]
    if case == "empty":
        doc["lifecycle"]["on_stop"] = []
    if case == "timeout":
        board.fail[STOP[0]] = 124
    if case == "setup":
        monkeypatch.setattr(live.RosPort, "enable", Mock(side_effect=AuthorityError("setup failure")))
    if case == "detach":
        monkeypatch.setattr(ros, "destroy_publisher", Mock(return_value=False))

    def command(argv, timeout):
        if argv[0] == "up":
            assert ros.calls[-1] == "destroy"
        return board.runner(argv, timeout)

    monkeypatch.setattr(authority, "run_command", command)
    lease = Mock(side_effect=lambda: not any(isinstance(c, dict) for c in ros.calls),
                 user_stop=case != "disconnected")
    settings = dict(joint="joint1", amplitude=.01, frequency=1, duration=.1)
    options = dict(confirm_motion=True, generation=2, calibration=settings)

    def run():
        live._drive(tmp_path, _validate_profile(doc), "demo", options, lease)

    if case in ("timeout", "detach", "setup"):
        with pytest.raises(AuthorityError, match={"timeout": "timed out", "detach": "remove OMO writer",
                                                 "setup": "setup failure"}[case]):
            run()
    else:
        run()
    result = json.loads(capsys.readouterr().out.splitlines()[-1].partition("omo-result: ")[2])
    count = {"empty": 0, "detach": 0, "timeout": 1}.get(case, 2)
    assert board.calls == START + STOP[:count]
    assert "client" not in ros.calls and "stop" not in ros.calls
    assert result["released"] is (case not in ("timeout", "detach"))
    assert not result["stop_confirmed"] and not result.get("damping_sent")
    assert result.get("on_stop_completed", False) == result["released"]
