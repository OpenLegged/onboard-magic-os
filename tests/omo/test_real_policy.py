"""The same configured project through native, OMO, replay and a fictional port."""

import hashlib
from dataclasses import replace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from omo._errors import AdapterError, AuthorityError, ManifestError
from omo.adapter import load_manifest, validate_manifest
from omo.contract import CONTROL, EFFORT, STOP
from omo.real import describe, inspect_graph
from omo.real.conditioning import limit_drive_effort
from omo.real.policy import DevicePolicy
from omo.real.proposals import compute_proposals
from omo.real.samples import map_recording
from omo.real.sender import Sender
from omo.replay import ReplayController
from omo.torque_speed import TorqueSpeed
from tests.omo.conftest import (
    ARM_CONTROLLER,
    EXAMPLE,
    FAR,
    control,
    native,
    profile_path,
    write_arm_project,
)
from tests.omo.test_authority import give_back
from tests.omo.test_host import through_omo
from tests.omo.test_real_graph import Graph
from tests.omo.test_real_sender import stamp
from tests.omo.test_real_supervisor import arm
from tests.omo.test_real_supervisor import rig as rig
from tests.omo.test_sim_adapter import build

pytest.importorskip("mujoco")
pytest.importorskip("onnxruntime")


@pytest.fixture
def project(tmp_path, rig):
    source = ARM_CONTROLLER.replace("config={config!r}", 'preset="arm.preset.yaml"')
    directory = write_arm_project(tmp_path / "model", target=FAR, controller=source)
    doc = rig.guard.manifest.document
    doc["robot"]["preset"] = "arm.preset.yaml"
    doc["robot"]["model_asset"] = {
        "path": "robot.xml", "sha256": hashlib.sha256((directory / "robot.xml").read_bytes()).hexdigest(),
    }
    doc["limits"]["slew"] = {"joint0": 10, "joint1": 10}
    del doc["io"]["rates"]["control_hz"], doc["joints"]["canonical_order"], doc["limits"]["position"]
    preset = yaml.safe_load((EXAMPLE / "arm.preset.yaml").read_text())
    preset["torqueSpeed"] = {
        "joint0": {"max_effort": 2, "rated_speed": 0.05, "no_load_speed": 0.15},
        "joint1": {"max_effort": 3, "rated_speed": 0.2, "no_load_speed": 1.0},
    }
    (directory / "arm.preset.yaml").write_text(yaml.safe_dump(preset))
    profile_path(directory).write_text(yaml.safe_dump(doc))
    (directory / "config/runtime.yaml").write_bytes((EXAMPLE / "config/runtime.yaml").read_bytes())
    rig.guard.manifest = load_manifest(directory)
    return directory


def test_project_torque_speed_curves_apply_in_omo_physics(project):
    bp = native(project)
    omo = through_omo(project)
    # botlab-python's own headless runner leaves torqueSpeed to OMO's limiter
    # (Q2), so the same project differs where the curves clip a request.
    assert not np.array_equal(bp, omo)
    # Each row is the last substep, by which time velocity has already risen.
    assert np.all(np.max(np.abs(omo[:, -2:]), axis=0) < [2, 3])
    assert np.all(np.max(np.abs(omo[:, -2:]), axis=0) > 0)
    assert np.any(np.abs(bp[:, -2:]) > [2, 3])


def test_velocity_derating_and_full_braking_for_direct_effort():
    curve = TorqueSpeed(0.5, 1, 3)
    sim = build(torque_speed=dict.fromkeys(("joint0", "joint1"), curve))
    sim.data.qvel[:2] = [2.0, 3.0]
    assert sim.command(control(mode=EFFORT)).accepted
    sim.advance()
    assert list(sim.data.ctrl) == pytest.approx([0.25, -0.5])
    with pytest.raises(AdapterError, match="one curve"):
        build(torque_speed={"joint0": curve})


def test_project_direct_torque_port_uses_current_speed_without_changing_held_target(project, rig):
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    doc["io"]["joint_command"].update(fields={"effort": "effort"}, units={"effort": "Nm"})
    del doc["limits"]["gains"]
    path.write_text(yaml.safe_dump(doc))
    profile = load_manifest(project)
    assert profile.controller_modes == (EFFORT,)
    state = map_recording(profile, "demo", rig.report)[0]
    command = control(mode=EFFORT)
    limit = limit_drive_effort(profile, command, state)
    assert limit.targets == command.targets
    fast = replace(state, joints=(replace(state.joints[0], velocity=1), state.joints[1]))
    limit = limit_drive_effort(profile, command, fast)
    assert [t.tau for _, t in limit.targets] == [0, -1.2]
    assert command.targets[0][1].tau == 0.7


def test_replay_preview_matches_command_port_and_requires_confirmed_release(project, rig):
    profile = rig.guard.manifest
    states = map_recording(profile, "demo", rig.report)
    replay = compute_proposals(profile, states, project, recording=rig.report)
    # The reference is produced by the same graph, then only mapped to B, A.
    assert replay[0]["targets"]["joint0"]["q_des"] == pytest.approx(FAR[0])
    assert replay[0]["command_preview"]["name"] == ["B", "A"]
    assert replay[0]["command_preview"]["position"] == pytest.approx([-FAR[1], FAR[0] + 0.1])
    first = {**rig.report, "samples": rig.report["samples"][:1]}
    send, halt = Mock(return_value=True), Mock(return_value=True)
    with DevicePolicy(project) as policy:
        with pytest.raises(AuthorityError, match="inactive"):
            policy.tick(first, stamp=stamp(4))
        guard = arm(rig)
        policy.bind(guard)
        sender = Sender(guard, send=send, stop=halt)
        proposal = policy.tick(first, stamp=stamp(4))
        assert proposal.kind == CONTROL and proposal.expires_at == pytest.approx(0.04)
        sent = sender.tick(rig.health, recording=first, stamp=stamp(4), frame=proposal)
        send.assert_called_once_with(sent, replay[0]["command_preview"])
        rig.clock.sleep(sender.period_s)
        assert policy.tick(first, stamp=stamp(9)) is None
        held = sender.tick(recording=first, stamp=stamp(9))
        assert held.expires_at == sent.expires_at and held.sequence == 2
        rig.clock.sleep(policy.period_s - sender.period_s)
        second = policy.tick(rig.report, stamp=stamp(24))
        assert second.sequence == 2
        assert sender.tick(recording=rig.report, stamp=stamp(24), frame=second).sequence == 3
        rig.clock.sleep(policy.period_s)
        stop = policy.tick(rig.report, stamp=stamp(44))
        assert stop.kind == STOP and "new joint" in policy.reason
        sender.tick(frame=stop)
        halt.assert_called_once_with(stop)
        assert guard.stop_sent and not guard.stop_confirmed
        guard.confirm_stop(replace(rig.receipt, stamp=rig.clock(), sequence=stop.sequence), device_stopped=True)
        give_back(rig.board, profile.lifecycle, rig.seat, rig.clock)
        guard.confirm_release(ownership_returned=True)
        assert guard.released


@pytest.mark.parametrize("position_only", [False, True])
def test_position_driver_preserves_policy_and_only_changes_ros_packet(project, rig, position_only):
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    del doc["limits"]["gains"]
    spec = doc["io"]["joint_command"]
    spec["type"] = "sensor_msgs/msg/JointState"
    for key in ("kp", "kd"):
        del spec["fields"][key], spec["units"][key]
    del spec["fields"]["sequence"]
    if position_only:
        del spec["units"]
        spec["fields"] = {"position": "position"}
    path.write_text(yaml.safe_dump(doc))
    profile = rig.guard.manifest = load_manifest(project)
    graph = Graph()
    graph.subscribers[0].topic_type = spec["type"]
    rig.report.update(describe(profile))
    inspect_graph(graph, rig.report)
    states = map_recording(profile, "demo", rig.report)
    replay = compute_proposals(profile, states, project, recording=rig.report)[0]
    assert replay["mode"] == "position_pd"
    assert replay["targets"]["joint0"]["kp"] > 0
    packet = replay["command_preview"]
    if position_only:
        assert set(packet) == {"position"}
    else:
        assert set(packet) == {"header", "name", "position", "velocity", "effort"}
        assert packet["name"] == ["B", "A"]
    assert packet["position"] == pytest.approx([-FAR[1], FAR[0] + .1])
    first = {**rig.report, "samples": rig.report["samples"][:1]}
    with DevicePolicy(project) as policy:
        guard = arm(rig)
        policy.bind(guard)
        send = Mock(return_value=True)
        sender = Sender(guard, send=send, stop=Mock(return_value=True))
        proposal = policy.tick(first, stamp=stamp(4))
        sent = sender.tick(rig.health, recording=first, stamp=stamp(4), frame=proposal)
        send.assert_called_once_with(sent, packet)


def test_inference_cannot_extend_the_lifetime_of_a_measurement(project, rig):
    with DevicePolicy(project) as policy:
        policy.bind(arm(rig))
        compute = policy.controller.compute

        def slow(state):
            rig.clock.sleep(0.015)
            return compute(state)

        policy.controller.compute = slow
        # Oldest sample is at 100.020. At 100.110 only 10 ms of lifetime remain.
        assert policy.tick(rig.report, stamp=stamp(110)).kind == STOP
        assert "measurement lifetime (elapsed 15.000 ms, limit 10.000 ms, overdue 5.000 ms)" in policy.reason


@pytest.mark.parametrize("receipt_clock", [True, False])
@pytest.mark.parametrize("delivery_ms", [6, 10])
def test_first_policy_preserves_absolute_sensor_deadline_through_mapping_and_delivery(
    project, rig, monkeypatch, receipt_clock, delivery_ms,
):
    from omo.real import sender

    guard = arm(rig)
    send, halt = Mock(return_value=True), Mock(return_value=True)
    with DevicePolicy(project, live=True) as policy:
        guard.manifest = policy.controller.manifest
        io = guard.manifest.document["io"]
        io["freshness"]["max_age_s"] = .04
        recording = {**rig.report, "samples": rig.report["samples"][:1]}
        if receipt_clock:
            io["clocks"] = None
            recording["samples"][0].update(received_s=.010, received_by_role_s={"joint_state": .010, "imu": .009})
            monkeypatch.setattr(sender, "time", Mock(monotonic=rig.clock))
        port = Sender(guard, send=send, stop=halt)
        compute = policy.controller.compute

        def map_inputs(*args):
            rig.clock.sleep(.004)
            return map_recording(*args)

        def infer(state):
            rig.clock.sleep(.016)
            return compute(state)

        # At 20 ms on the sender clock, the older measurement is already 11 ms old.
        rig.clock.now = requested = .020
        with monkeypatch.context() as patch:
            patch.setattr(sender, "map_recording", map_inputs)
            patch.setattr(policy.controller, "compute", infer)
            frame = policy._propose(guard, recording, stamp(11), requested_at=requested)
        assert frame.kind == CONTROL
        assert frame.expires_at == pytest.approx(.049)
        rig.clock.sleep(delivery_ms / 1000)
        if delivery_ms == 10:
            # At 41 ms even a new sender sample cannot refresh the policy's input.
            with pytest.raises(AuthorityError, match="elapsed 30.000 ms, limit 29.000 ms, overdue 1.000 ms"):
                port.tick(frame=frame, requested_at=requested)
            send.assert_not_called()
            halt.assert_called_once()
            return
        # Age = 11 + 4 + 16 + 6 = 37 ms. There are still 3 ms to send.
        assert frame.expires_at - rig.clock() == pytest.approx(.003)
        sent = port.tick(recording=recording, stamp=stamp(37), frame=frame, requested_at=requested)
        assert sent.expires_at == frame.expires_at
        send.assert_called_once()
        halt.assert_not_called()


def test_live_delivery_ttl_starts_after_slow_compute_and_next_request_can_skip_slots(project, rig):
    with DevicePolicy(project, live=True) as policy:
        guard = rig.guard
        guard.manifest = policy.controller.manifest
        guard.ttl = .04
        guard.manifest.document["io"]["freshness"]["max_age_s"] = 0
        guard.manifest.document["protection"]["sender_watchdog"]["target_timeout_s"] = 0
        sender = Sender(arm(rig), send_checked=lambda _: True, stop=lambda _: True)
        first = {**rig.report, "samples": rig.report["samples"][:1]}
        compute = policy.controller.compute

        def delayed(state):
            rig.clock.sleep(.068)
            return compute(state)

        policy.controller.compute = delayed
        frame = policy._propose(guard, first, stamp(210), requested_at=0.)
        assert frame.kind == CONTROL and frame.expires_at == pytest.approx(.108)
        rig.clock.sleep(.003)
        sent = sender.tick(recording=first, stamp=stamp(281), frame=frame, requested_at=0.)
        assert sent.sequence == 1 and guard.output_deadline is None
        next_frame = policy._propose(guard, rig.report, stamp(281), requested_at=rig.clock())
        assert next_frame.kind == CONTROL and next_frame.sequence == 2


def test_offline_policy_cadence_and_lifetime_start_at_request_not_worker_arrival(project, rig):
    guard = arm(rig)
    with DevicePolicy(project) as policy:
        first = {**rig.report, "samples": rig.report["samples"][:1]}
        rig.clock.now = .013
        initial = policy._propose(guard, first, stamp(4), requested_at=.005)
        assert initial.expires_at == pytest.approx(.045)
        rig.clock.now = .026
        second = policy._propose(guard, rig.report, stamp(24), requested_at=.025)
        assert second.sequence == 2 and second.expires_at == pytest.approx(.065)


def test_policy_guard_has_its_own_clock_and_requires_a_matching_profile(project, rig):
    with DevicePolicy(project) as policy:
        rig.guard.manifest.document["io"]["rates"]["command_hz"] *= 2
        with pytest.raises(AuthorityError, match="matching"):
            policy.bind(arm(rig))
    with pytest.raises(AdapterError, match="pending"):
        DevicePolicy(EXAMPLE)


def test_replay_checks_asset_identity_and_declared_source(project, rig):
    doc = rig.guard.manifest.document
    doc["robot"]["model_asset"]["sha256"] = "0" * 64
    with pytest.raises(AdapterError, match="sha256"):
        ReplayController(project, manifest=validate_manifest(doc))
    (project / "other.xml").write_bytes((project / "robot.xml").read_bytes())
    doc["robot"]["model_asset"] = {
        "path": "other.xml", "sha256": hashlib.sha256((project / "other.xml").read_bytes()).hexdigest(),
    }
    with pytest.raises(AdapterError, match="project's robot"):
        ReplayController(project, manifest=validate_manifest(doc))


@pytest.mark.parametrize("conditioning", [
    {"position_policy": "reject"},
    {"transition": {"duration_s": 0.4, "from": "measured", "nominal_positions": {"joint0": 0, "joint1": 0}}},
])
def test_legacy_conditioning_preserves_position_rejection(project, rig, conditioning):
    doc = rig.guard.manifest.document
    doc["limits"]["position"]["joint0"] = [-1, 0.15]
    doc["conditioning"] = conditioning
    state = map_recording(rig.guard.manifest, "demo", rig.report)[0]
    with ReplayController(project, manifest=validate_manifest(doc)) as controller:
        with pytest.raises(AdapterError, match="q_des"):
            controller.compute(state)
        with pytest.raises(AdapterError, match="reset required"):
            controller.compute(state)


def test_legacy_reject_still_accepts_outward_float32_rounding(project, rig):
    source = project / "controller.py"
    source.write_text(source.read_text().replace("[0.9, -1.4]", "[-0.97, -1.4]"))
    doc = rig.guard.manifest.document
    doc["limits"]["position"]["joint0"] = [-0.97, 1]
    doc["conditioning"] = {"position_policy": "reject"}
    state = map_recording(rig.guard.manifest, "demo", rig.report)[0]
    with ReplayController(project, manifest=validate_manifest(doc)) as controller:
        frame = controller.compute(state)
        assert float(controller.project.last_result.substep_pd["target"][0]) < -0.97
        assert dict(frame.targets)["joint0"].q_des == -0.97


@pytest.mark.parametrize("legacy_clamp", [False, True])
def test_position_clipping_cannot_hide_gain_violations(project, rig, legacy_clamp):
    doc = rig.guard.manifest.document
    doc["limits"]["position"]["joint0"] = [-1, 0.15]
    if legacy_clamp:
        doc["conditioning"] = {"position_policy": "clamp"}
    state = map_recording(rig.guard.manifest, "demo", rig.report)[0]
    with ReplayController(project, manifest=validate_manifest(doc)) as controller:
        targets = dict(controller.compute(state).targets)
        assert targets["joint0"].q_des == 0.15
        assert targets["joint1"].q_des == pytest.approx(FAR[1])
        assert controller.project.last_result.substep_pd["target"] == pytest.approx(FAR)
    doc["limits"]["gains"]["kp"]["joint0"] = [0, 1]
    with ReplayController(project, manifest=validate_manifest(doc)) as controller:
        with pytest.raises(AdapterError, match="kp"):
            controller.compute(state)
        with pytest.raises(AdapterError, match="reset required"):
            controller.compute(state)


@pytest.mark.parametrize("rate", [0, -1, 1, float("nan"), True])
def test_command_clock_cannot_be_slower_than_the_policy(rate):
    doc = load_manifest(EXAMPLE).document
    doc["io"]["rates"]["command_hz"] = rate
    with pytest.raises(ManifestError, match="command_hz"):
        validate_manifest(doc)


@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
def test_nonfinite_graph_position_still_stops_live_policy(project, rig, monkeypatch, value):
    guard = arm(rig)
    with DevicePolicy(project, live=True) as policy:
        guard.manifest = policy.controller.manifest
        sample = map_recording(guard.manifest, "demo", rig.report)[0]
        graph = policy.controller.project
        compute = graph.compute

        def nonfinite_target(*args, **kwargs):
            result = compute(*args, **kwargs)
            result.substep_pd["target"][0] = value
            return result

        monkeypatch.setattr(graph, "compute", nonfinite_target)
        measured = (sample, (sample.stamp, sample.stamp), 0.0)
        assert policy._propose(guard, None, None, measured=measured).kind == STOP
        assert "q_des must be a finite number" in policy.reason
        assert graph.output.clipped_joints == []


@pytest.mark.parametrize("mode", ["zero", "feedforward"])
def test_command_preview_matches_sender_without_rewriting_the_graphs_pd_targets(project, rig, mode):
    doc = yaml.safe_load(profile_path(project).read_text())
    doc["io"]["joint_command"]["effort_mode"] = mode
    profile_path(project).write_text(yaml.safe_dump(doc))
    profile = rig.guard.manifest = load_manifest(project)
    # Variable feedback must not change a constant controller reference.
    # B is reversed and at its 3 Nm limit. Vendor order changes between samples.
    rig.report["samples"][-1]["joint_state"]["velocity"][0] = 0
    states = map_recording(profile, "demo", rig.report)
    replay = compute_proposals(profile, states, project, recording=rig.report)
    expected_positions = [[-FAR[1], FAR[0] + 0.1], [FAR[0] + 0.1, -FAR[1]]]
    send, halt = Mock(return_value=True), Mock(return_value=True)
    with DevicePolicy(project) as policy:
        guard = arm(rig)
        policy.bind(guard)
        sender = Sender(guard, send=send, stop=halt)
        for i, ms in enumerate((4, 24)):
            recording = {**rig.report, "samples": rig.report["samples"][:i + 1]}
            proposal = policy.tick(recording, stamp=stamp(ms))
            sent = sender.tick(recording=recording, stamp=stamp(ms), frame=proposal)
            assert proposal.targets == sent.targets
            preview = replay[i]["command_preview"]
            assert preview["position"] == pytest.approx(expected_positions[i])
            # The project supplies no feedforward, even when the PD error is nonzero.
            assert preview["effort"] == [0, 0]
            assert send.call_args.args == (sent, preview)
            rig.clock.sleep(policy.period_s)
        assert send.call_count == 2
        halt.assert_not_called()


@pytest.mark.parametrize("override", [None, True, False])
def test_project_reference_gate_and_held_commands_follow_same_controller(project, rig, override):
    preset_file = project / "arm.preset.yaml"
    preset = yaml.safe_load(preset_file.read_text())
    preset["limitPdTargetToJointRange"] = False
    preset["jointPositionLimits"]["joint0"] = [-0.3, 0.3]
    preset_file.write_text(yaml.safe_dump(preset))
    if override is not None:
        runtime = project / "config/runtime.yaml"
        runtime.write_text(runtime.read_text() + f"\nlimit_pd_target_to_joint_range: {str(override).lower()}\n")
    # The model's 17 degree stop is slightly tighter than the preset's 0.3 rad.
    expected = np.deg2rad(17) if override else FAR[0]
    xml = project / "robot.xml"
    xml.write_text(xml.read_text().replace(
        '<joint name="joint0"', '<joint name="joint0" limited="true" range="-17 17"',
    ))
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    doc["robot"]["model_asset"]["sha256"] = hashlib.sha256(xml.read_bytes()).hexdigest()
    path.write_text(yaml.safe_dump(doc))
    rig.guard.manifest = load_manifest(project)
    with DevicePolicy(project) as policy:
        guard = arm(rig)
        policy.bind(guard)
        first = {**rig.report, "samples": rig.report["samples"][:1]}
        proposal = policy.tick(first, stamp=stamp(4))
        assert proposal.kind == CONTROL
        assert dict(proposal.targets)["joint0"].q_des == pytest.approx(expected)
        assert policy.controller.project.output.clipped_joints == (["joint0"] if override else [])
        send, halt = Mock(return_value=True), Mock(return_value=True)
        sender = Sender(guard, send=send, stop=halt)
        sent = sender.tick(recording=first, stamp=stamp(4), frame=proposal)
        assert send.call_args.args[1]["position"] == pytest.approx([-FAR[1], expected + 0.1])
        rig.clock.sleep(sender.period_s)
        rig.report["samples"][-1]["joint_state"]["velocity"][0] = 1.5
        held = sender.tick(recording=rig.report, stamp=stamp(24))
        assert held.sequence == sent.sequence + 1
        assert held.targets == sent.targets == proposal.targets
        assert send.call_args.args[1]["position"] == pytest.approx([expected + 0.1, -FAR[1]])
        halt.assert_not_called()


def test_explicit_device_limits_clip_across_ticks_and_reset_with_preset_check_off(project, rig):
    preset_file = project / "arm.preset.yaml"
    preset = yaml.safe_load(preset_file.read_text())
    preset["limitPdTargetToJointRange"] = False
    preset_file.write_text(yaml.safe_dump(preset))
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    doc["limits"]["position"] = {"joint0": [-0.5, 0.5], "joint1": [-1, 2]}
    path.write_text(yaml.safe_dump(doc))
    profile = rig.guard.manifest = load_manifest(project)
    states = map_recording(profile, "demo", rig.report)
    with ReplayController(project, manifest=profile) as controller:
        first, second = (controller.compute(state) for state in states)
        assert (first.sequence, second.sequence) == (1, 2)
        assert set(controller.project.output.clipped_joints) == {"joint0", "joint1"}
        assert dict(first.targets)["joint0"].q_des == 0.5
        assert dict(first.targets)["joint1"].q_des == -1
        controller.reset()
        restarted = controller.compute(states[0])
        assert restarted.sequence == 1
        assert restarted.targets == second.targets == first.targets
    preview = compute_proposals(profile, states, project, recording=rig.report)
    assert preview[0]["command_preview"]["position"] == pytest.approx([1, 0.6])
    assert preview[1]["command_preview"]["position"] == pytest.approx([0.6, 1])


def test_live_can_reuse_a_paired_snapshot_without_renewing_its_age(project, rig):
    guard = arm(rig)
    with DevicePolicy(project, live=True) as policy:
        guard.manifest = policy.controller.manifest
        guard.manifest.document["io"]["freshness"]["max_age_s"] = .04
        sample = map_recording(guard.manifest, "demo", rig.report)[0]
        stamps = (sample.stamp, sample.stamp)
        start = rig.clock()
        for sequence in (1, 2):
            age = rig.clock() - start
            reply = policy._propose(guard, None, None, measured=(sample, stamps, age))
            assert reply.kind == CONTROL, policy.reason
            assert reply.sequence == sequence
            assert reply.expires_at == pytest.approx(start + .04)
            rig.clock.sleep(.021)
        expired = policy._propose(guard, None, None, measured=(sample, stamps, .042))
        assert expired.kind == STOP
        assert "measurement lifetime" in policy.reason
