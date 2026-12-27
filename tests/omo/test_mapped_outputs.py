"""Physical command packets from project joints, without a ROS installation."""

import copy
import math
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from omo._errors import AdapterError, AuthorityError, ManifestError
from omo.adapter.manifest import _validate_profile
from omo.contract import EFFORT
from omo.real import damping
from omo.real.commands import CommandEncoder, encode_command
from omo.real.graph import describe
from omo.real.mapped_outputs import output_endpoints
from omo.real.proposals import compute_proposals
from tests.omo.conftest import EXAMPLE, control, direct_document, pd, stop

STAMP = {"sec": 10, "nanosec": 123}
STATE = {"name": ["B", "A"], "position": [.3, .1], "velocity": [.1, .2], "effort": [0., 0.]}
FRAME = control(target_id="demo", sequence=6, targets=(
    ("joint1", pd(.25, kp=20., kd=.8, dq_des=-.5, tau_ff=.2)),
    ("joint0", pd(.1, dq_des=.5, tau_ff=-.2)),
))


@pytest.fixture
def doc():
    profile = direct_document()
    profile["io"]["outputs"] = {"arm": profile["io"].pop("joint_command")}
    return profile


def _split(document, *, shared=False):
    specs = document["io"]["outputs"]
    template = specs.pop("arm")
    for key, joint in (("wrist", "joint1"), ("root", "joint0")):
        spec = specs[key] = copy.deepcopy(template)
        spec["joint"] = joint
        if shared:
            for column, path in list(spec["fields"].items()):
                if column not in ("sequence", "stamp"):
                    spec["fields"][column] = f"{key}.target.{path}"
        else:
            spec["topic"] = f"/bench/{key}"
    return specs


def _encode(profile, frame=FRAME, state=STATE):
    return encode_command(profile, frame, joint_state=state, stamp=STAMP, sequence=frame.sequence)


def test_fixed_order_does_not_follow_state_or_target_order(doc):
    original = copy.deepcopy(doc)
    profile = _validate_profile(doc)
    assert doc == original
    actual = _encode(profile)
    assert actual["outputs.arm"] == {
        "header": {"stamp": STAMP}, "sequence": 6,
        "name": ["A", "B"], "position": [.2, -.25], "velocity": [.5, .5],
        "effort": [-.2, -.2], "stiffness": [10., 20.], "damping": [.5, .8],
    }
    assert _encode(profile, replace(FRAME, targets=FRAME.targets[::-1]), {"name": ["A", "B"]}) == actual
    spec = doc["io"]["outputs"]["arm"]
    spec["joints"] = ["joint1", "joint0"]
    spec["fields"].pop("name")
    spec["fields"].update(items="goals", position="target.angle")
    rows = _encode(_validate_profile(doc))["outputs.arm"]["goals"]
    assert [row["target"]["angle"] for row in rows] == [-.25, .2]
    assert all("name" not in row for row in rows)


def test_one_scalar_and_one_array_with_per_topic_units_and_qos(doc):
    specs = _split(doc)
    specs["wrist"]["fields"].pop("name")
    specs["wrist"]["units"].update(position="deg", velocity="deg/s", kp="Nm/deg", kd="Nm/(deg/s)")
    specs["wrist"]["qos"] = dict(reliability="best_effort", durability="volatile", depth=2)
    specs["root"]["joints"] = [specs["root"].pop("joint")]
    profile = _validate_profile(doc)
    packets = _encode(profile)
    assert list(packets) == ["outputs.wrist", "outputs.root"]
    wrist, root = packets.values()
    assert wrist == {
        "header": {"stamp": STAMP}, "sequence": 6,
        "position": pytest.approx(math.degrees(-.25)), "velocity": pytest.approx(math.degrees(.5)),
        "effort": -.2, "stiffness": pytest.approx(math.radians(20)),
        "damping": pytest.approx(math.radians(.8)),
    }
    assert root["name"] == ["A"] and root["position"] == [.2]
    writes = [ep for ep in describe(profile)["endpoints"] if ep["direction"] == "write"]
    assert [(ep["role"], ep["name"], ep["qos"]["depth"]) for ep in writes] == [
        ("outputs.wrist", "/bench/wrist", 2), ("outputs.root", "/bench/root", 1),
    ]
    prepare = Mock(return_value=123)
    encoder = CommandEncoder(profile)
    assert encoder.prepare_checked(FRAME, joint_state=STATE, stamp=STAMP, prepare=prepare) == 123
    prepare.assert_called_once_with(packets)


def test_missing_metadata_in_second_packet_prevents_staging_entire_command(doc):
    specs = _split(doc)
    specs["root"]["fields"].update(meas_stamp="driver.measured")
    doc["io"]["joint_state"]["fields"].update(meas_stamp="sample.time")
    encoder = CommandEncoder(_validate_profile(doc))
    prepare = Mock()
    with pytest.raises(AdapterError, match="sample.time"):
        encoder.prepare_checked(FRAME, joint_state=STATE, stamp=STAMP, prepare=prepare)
    prepare.assert_not_called()


def test_replay_preview_matches_all_physical_packets(doc):
    _split(doc)
    profile = _validate_profile(doc)
    state = SimpleNamespace(qpos=None, qvel=None, stamp=10., sequence=1)
    recording = {"samples": [{"received_s": 10.000000123, "joint_state": STATE}]}
    with patch("omo.replay.ReplayController") as factory:
        controller = factory.return_value.__enter__.return_value
        controller.compute.return_value = FRAME
        controller.project.action = None
        proposal, = compute_proposals(profile, [state], EXAMPLE, recording=recording)
    assert proposal["command_preview"] == _encode(profile)


def test_shared_topic_packs_one_header_and_disjoint_nested_scalars(doc):
    specs = _split(doc, shared=True)
    for spec in specs.values():
        spec["fields"]["effort"] = {"constant": 0, "field": spec["fields"]["effort"]}
    specs["wrist"]["fields"].pop("sequence")
    specs["root"]["fields"].update(frame_id="header.id", meas_stamp="header.measured")
    doc["io"]["joint_state"]["fields"].update(frame_id="source.id", meas_stamp="source.when")
    state = {**STATE, "source": {"id": "frame", "when": dict(sec=1, nanosec=0)}}
    profile = _validate_profile(doc)
    assert profile.feedforward_joints == set()
    endpoints = output_endpoints(profile.document["io"])
    assert list(endpoints) == ["outputs.wrist"]
    assert endpoints["outputs.wrist"]["fields"]["sequence"] == "sequence"
    result = _encode(profile, state=state)
    assert len(result) == 1
    packet = result["outputs.wrist"]
    assert packet["header"] == {"stamp": STAMP, "id": "frame", "measured": state["source"]["when"]}
    assert packet["sequence"] == FRAME.sequence
    assert packet["wrist"]["target"] == {
        "name": "B", "position": -.25, "velocity": .5, "effort": 0., "stiffness": 20., "damping": .8,
    }
    assert packet["root"]["target"]["position"] == .2
    assert packet["root"]["target"]["effort"] == 0.

    specs["wrist"]["fields"]["effort"] = "wrist.target.effort"
    profile = _validate_profile(doc)
    assert profile.feedforward_joints == {"joint1"}
    packet = _encode(profile, state=state)["outputs.wrist"]
    assert packet["wrist"]["target"]["effort"] == -.2
    assert packet["root"]["target"]["effort"] == 0.


def test_two_scalar_inputs_feed_one_effort_array(doc):
    io = doc["io"]
    del doc["limits"]["gains"]
    io["inputs"] = {}
    source = io.pop("joint_state")
    for joint in ["joint1", "joint0"]:
        io["inputs"][joint] = dict(source, topic=f"/bench/{joint}", joint=joint,
                                   fields=dict(position="q", velocity="dq", effort="tau", stamp="stamp"))
    io["outputs"]["arm"].update(fields={"effort": "goals.tau"}, units={"effort": "Nm"})
    profile = _validate_profile(doc)
    assert profile.controller_modes == (EFFORT,)
    from omo.real.mapped_inputs import InputMap

    inputs = InputMap(describe(profile)["endpoints"], doc["joints"]["vendor_map"])
    values = {f"inputs.{k}": dict(q=.5, dq=1., tau=.1, stamp=1.) for k in io["inputs"]}
    state, _, _ = inputs.assemble(values, dict.fromkeys(values, 1.), receipt=False)
    frame = control(mode=EFFORT, target_id="demo")
    assert _encode(profile, frame, state) == {"outputs.arm": {"goals": {"tau": [.7, 1.2]}}}


@pytest.mark.parametrize("shared", [True, False])
def test_damping_uses_same_packet_layout_and_raw_positions(doc, shared):
    specs = _split(doc, shared=shared)
    specs["wrist"]["units"].update(position="deg", kd="Nm/(deg/s)")
    doc["lifecycle"]["on_stop"] = [dict(action="damping", kd=.5, duration_s=.1)]
    profile = _validate_profile(doc)
    damping.require_damping(profile, "demo")
    packets = damping._values(profile, STATE, STAMP, 8, .5)
    assert list(packets) == list(_encode(profile))
    assert all(p["sequence"] == 8 for p in packets.values())
    wrist = packets["outputs.wrist"]
    root = wrist["root"]["target"] if shared else packets["outputs.root"]
    wrist = wrist["wrist"]["target"] if shared else wrist
    assert wrist["position"] == pytest.approx(math.degrees(.3))
    assert wrist["damping"] == pytest.approx(math.radians(.5))
    assert root["position"] == .1 and root["damping"] == .5
    assert all(row["stiffness"] == row["effort"] == row["velocity"] == 0 for row in (wrist, root))
    with pytest.raises(AuthorityError, match="effort limit"):
        damping._values(profile, {**STATE, "velocity": [0., 100.]}, STAMP, 8, .5)
    specs["root"]["fields"]["position"] = "new.position"
    assert (_validate_profile(doc).lifecycle.damping_profile_sha256
            != profile.lifecycle.damping_profile_sha256)


def test_missing_qos_is_pending_and_not_assumed(doc):
    io = doc["io"]
    qos = io["qos"].pop("joint_command")
    profile = _validate_profile(doc)
    assert "io.qos.joint_command" in profile.output_pending
    assert describe(profile)["differences"]
    io["outputs"]["arm"]["qos"] = qos
    assert not describe(_validate_profile(doc))["differences"]


@pytest.mark.parametrize("change", [
    lambda d, s: d["io"].update(joint_command=s["root"]),
    lambda d, s: d["io"].update(outputs={}),
    lambda d, s: s.pop("root"),
    lambda d, s: s["root"].update(joint="joint1"),
    lambda d, s: s["root"].update(joint="A"),
    lambda d, s: s["root"].update(joints=["joint0"]),
    lambda d, s: s["root"].update(joint=None),
    lambda d, s: s["root"].update(unknown="extra"),
    lambda d, s: s["root"].update(topic="relative"),
    lambda d, s: s["root"].update(node="/other"),
    lambda d, s: s["root"].update(type="bench/srv/Stop"),
    lambda d, s: s["root"].update(effort_mode="pd"),
    lambda d, s: s["root"].update(fields={"name": "label"}, units={}),
    lambda d, s: s["root"]["units"].update(kp="Nm"),
    lambda d, s: s["root"]["fields"].pop("velocity"),
    lambda d, s: s["root"]["fields"].update(items="rows"),
    lambda d, s: s["root"]["fields"].update(position="wrist.target"),
    lambda d, s: s["root"]["fields"].update(position="wrist.target.position"),
    lambda d, s: s["root"]["fields"].update(position="header.stamp"),
    lambda d, s: s["root"]["fields"].update(sequence="stamp2"),
    lambda d, s: s["root"].update(qos=dict(depth=4, reliability="reliable", durability="volatile")),
    lambda d, s: s["root"].update(qos=dict(depth=1, reliability="reliable", durability="transient_local")),
])
def test_invalid_or_ambiguous_bindings_fail_before_registration(doc, change):
    specs = _split(doc, shared=True)
    change(doc, specs)
    with pytest.raises(ManifestError, match="outputs"):
        _validate_profile(doc)


def test_mapped_output_still_rejects_bad_state_targets_and_stop(doc):
    _split(doc)
    profile = _validate_profile(doc)
    with pytest.raises(AdapterError, match="vendor joints"):
        _encode(profile, state={"name": ["A", "A"]})
    with pytest.raises(AdapterError, match="cover each"):
        _encode(profile, replace(FRAME, targets=FRAME.targets[:1]))
    with pytest.raises(AdapterError, match="STOP"):
        _encode(profile, stop())
    with pytest.raises(AdapterError, match="PD gains"):
        _encode(profile, replace(FRAME, targets=(("joint0", pd(kd=-1)), FRAME.targets[0])))
