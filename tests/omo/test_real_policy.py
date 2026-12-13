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


def test_same_joint_curves_apply_in_both_physics_engines(project):
    a = native(project)
    b = through_omo(project)
    assert np.array_equal(a, b)
    # Each row is the last substep, by which time velocity has already risen.
    assert np.all(np.max(np.abs(a[:, -2:]), axis=0) < [2, 3])
    assert np.all(np.max(np.abs(a[:, -2:]), axis=0) > 0)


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
    profile = load_manifest(project)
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
        give_back(rig.board, profile.ownership, rig.seat, rig.clock)
        guard.confirm_release(ownership_returned=True)
        assert guard.released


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
        assert "lifetime" in policy.reason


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


def test_position_projection_is_opt_in_and_cannot_hide_gain_violations(project, rig):
    doc = rig.guard.manifest.document
    doc["limits"]["position"]["joint0"] = [-1, 0.15]
    state = map_recording(rig.guard.manifest, "demo", rig.report)[0]
    with ReplayController(project, manifest=validate_manifest(doc)) as controller:
        with pytest.raises(AdapterError, match="q_des"):
            controller.compute(state)
        with pytest.raises(AdapterError, match="reset required"):
            controller.compute(state)
    doc["conditioning"] = {"position_policy": "clamp"}  # legacy standalone profile
    with ReplayController(project, manifest=validate_manifest(doc)) as controller:
        assert dict(controller.compute(state).targets)["joint0"].q_des == 0.15
    doc["limits"]["gains"]["kp"]["joint0"] = [0, 1]
    with ReplayController(project, manifest=validate_manifest(doc)) as controller:
        with pytest.raises(AdapterError, match="kp"):
            controller.compute(state)


@pytest.mark.parametrize("rate", [0, -1, 1, float("nan"), True])
def test_command_clock_cannot_be_slower_than_the_policy(rate):
    doc = load_manifest(EXAMPLE).document
    doc["io"]["rates"]["command_hz"] = rate
    with pytest.raises(ManifestError, match="command_hz"):
        validate_manifest(doc)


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


@pytest.mark.parametrize(("override", "accept"), [(None, True), (True, False), (False, True)])
def test_project_reference_gate_and_held_commands_follow_same_controller(project, rig, override, accept):
    preset_file = project / "arm.preset.yaml"
    preset = yaml.safe_load(preset_file.read_text())
    preset["limitPdTargetToJointRange"] = False
    preset["jointPositionLimits"]["joint0"] = [-0.3, 0.3]
    preset_file.write_text(yaml.safe_dump(preset))
    if override is not None:
        runtime = project / "config/runtime.yaml"
        runtime.write_text(runtime.read_text() + f"\nlimit_pd_target_to_joint_range: {str(override).lower()}\n")
    # Put the same joint stops in the model. Changing the reference check
    # must never remove the physical stops or change the PD output.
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
        if not accept:
            assert proposal.kind == STOP and "q_des" in policy.reason
            return
        assert proposal.kind == CONTROL
        assert dict(proposal.targets)["joint0"].q_des == pytest.approx(FAR[0])
        send, halt = Mock(return_value=True), Mock(return_value=True)
        sender = Sender(guard, send=send, stop=halt)
        sent = sender.tick(recording=first, stamp=stamp(4), frame=proposal)
        rig.clock.sleep(sender.period_s)
        rig.report["samples"][-1]["joint_state"]["velocity"][0] = 1.5
        held = sender.tick(recording=rig.report, stamp=stamp(24))
        assert held.sequence == sent.sequence + 1
        assert held.targets == sent.targets == proposal.targets
        assert send.call_args.args[1]["position"] == pytest.approx([FAR[0] + 0.1, -FAR[1]])
        halt.assert_not_called()


def test_narrow_device_authorization_rejects_instead_of_rewriting(project, rig):
    preset_file = project / "arm.preset.yaml"
    preset = yaml.safe_load(preset_file.read_text())
    preset["limitPdTargetToJointRange"] = False
    preset_file.write_text(yaml.safe_dump(preset))
    path = profile_path(project)
    doc = yaml.safe_load(path.read_text())
    doc["limits"]["position"] = {"joint0": [-0.5, 0.5], "joint1": [-2, 2]}
    path.write_text(yaml.safe_dump(doc))
    profile = rig.guard.manifest = load_manifest(project)
    state = map_recording(profile, "demo", rig.report)[0]
    with ReplayController(project, manifest=profile) as controller:
        with pytest.raises(AdapterError, match="q_des"):
            controller.compute(state)
