"""Exercise public vendor_map routes using the arm project and synthetic wire packets."""
from copy import deepcopy
from types import SimpleNamespace

import pytest

from omo._errors import AdapterError, ManifestError
from omo.adapter import MANIFEST_PATH, validate_manifest
from omo.adapter.manifest import read_yaml
from omo.real import damping, describe
from omo.real.commands import CommandEncoder
from omo.real.mapped_inputs import InputMap
from omo.real.mapped_outputs import output_endpoints
from omo.real.samples import map_recording
from omo.real.sine import Sine
from omo.real.stream import _feedback_config
from tests.omo.conftest import EXAMPLE, TEMPLATE, control, pd

ARM = EXAMPLE / MANIFEST_PATH
STAMP = {"sec": 10, "nanosec": 5}
FRAME = control(target_id="demo", targets=(
    ("joint1", pd(.6, kp=20., kd=.8, dq_des=-.5)),
    ("joint0", pd(.3, dq_des=.2)),
))
HIP = dict(q=.35, dq=.1, tau=.3)
KNEE = dict(q=-.2, dq=-.4, tau=-.7)


@pytest.fixture
def arm():
    doc = read_yaml(ARM)
    io = doc["io"]
    io.pop("clocks")
    doc["calibration"].pop("imu")
    io["inputs"] = {"lowstate": dict(
        node="/bench/driver", topic="/state", type="example_msgs/msg/LowState",
        fields=dict(joints=dict(items="motors", position="q", velocity="dq", effort="tau")),
    )}
    io["outputs"] = {"lowcmd": dict(
        node="/bench/driver", topic="/targets", type="example_msgs/msg/LowCmd",
        fields=dict(stamp="header.stamp", sequence="seq", joints=dict(
            items="cmd", position="q", velocity="dq", effort="tau", kp="kp", kd="kd")),
    )}
    # Feedback contains unused slots. Neither wire order equals preset order.
    io["vendor_map"] = {
        "joint0": {"input": "lowstate.joints[3]", "output": "lowcmd.joints[1]"},
        "joint1": {"input": "lowstate.joints[1]", "output": "lowcmd.joints[0]"},
    }
    return doc


def _capture(manifest, *messages):
    report = describe(manifest)
    mapping = InputMap(report["endpoints"], report["vendor_map"])
    samples = []
    for i, packet in enumerate(messages):
        stamp = 10. + i * .01
        raw = {ep["role"]: packet[ep["name"]] for ep in report["endpoints"] if ep["direction"] == "read"}
        sample, _, _ = mapping.snapshot(raw, dict.fromkeys(raw, stamp), receipt=True)
        samples.append(sample)
    states = map_recording(manifest, "demo", dict(
        device_id="demo", model=manifest.document["robot"]["model"],
        adapter=manifest.document["adapter"], samples=samples,
    ))
    for state in states:
        assert [j.name for j in state.joints] == ["joint0", "joint1"]
        assert [j.position for j in state.joints] == pytest.approx([.25, .2])
        assert [j.velocity for j in state.joints] == pytest.approx([.1, .4])
        assert [j.effort for j in state.joints] == pytest.approx([.3, .7])
    return states, [s["joint_state"] for s in samples]


def _command(manifest, sample, frame=FRAME):
    return CommandEncoder(manifest)(frame, joint_state=sample, stamp=STAMP, sequence=6)["outputs.lowcmd"]


@pytest.mark.parametrize(("hip", "knee", "identity"), [
    ("joints[1]", "joints[0]", None),
    ("joints[id=12]", "joints[id=3]", "id"),
    ("joints[name=hip]", "joints[name=knee]", "name"),
])
def test_shared_selectors_match_explicit_input_and_output_routes(arm, hip, knee, identity):
    io = arm["io"]
    short = {"joint0": hip, "joint1": knee}
    io["vendor_map"] = short.copy()
    manifest = validate_manifest(arm, path=ARM)
    assert io["vendor_map"] == short
    io["vendor_map"] = {key: dict(input="lowstate." + route, output="lowcmd." + route)
                        for key, route in short.items()}
    assert manifest.document == validate_manifest(arm, path=ARM).document
    rows = [dict(KNEE, id=3, name="knee"), dict(HIP, id=12, name="hip")]
    _, samples = _capture(manifest, {"/state": {"motors": rows}})
    sent = _command(manifest, samples[0])["cmd"]
    if identity is None:
        assert [row["q"] for row in sent] == pytest.approx([-.6, .4])
    else:
        assert [row["q"] for row in sent] == pytest.approx([.4, -.6])
        assert [row[identity] for row in sent] == [row[identity] for row in reversed(rows)]


def test_read_only_shared_selectors_ignore_non_joint_sources(arm):
    io = arm["io"]
    del io["outputs"], io["command_hz"]
    io["inputs"]["pad"] = dict(node="/bench/driver", topic="/state", type="example_msgs/msg/LowState",
                               sensor="pressure", size=1, field="pressure")
    io["vendor_map"] = {"joint0": "joints[3]", "joint1": "joints[1]", "$unused": ["joints[0]", "joints[2]"]}
    manifest = validate_manifest(arm, path=ARM)
    assert manifest.document["io"]["joint_command"] is None
    assert manifest.document["io"]["inputs"]["lowstate"]["unused"] == [0, 2]
    _capture(manifest, {"/state": {"motors": [{}, KNEE, {}, HIP], "pressure": 1.}})


@pytest.mark.parametrize(("group", "alias"), [("inputs", "lowstate"), ("outputs", "lowcmd")])
def test_shared_selectors_require_unique_joint_array_in_each_direction(arm, group, alias):
    io = arm["io"]
    io[group]["other"] = dict(io[group][alias], topic="/other")
    routes = io["vendor_map"] = {
        "joint0": "joints[id=12]",
        "joint1": {"input": "lowstate.joints[id=3]", "output": "lowcmd.joints[id=3]"},
    }
    routes["joint1"][group[:-1]] = "other.joints[id=3]"
    with pytest.raises(ManifestError, match="ambiguous|alias|multiple"):
        validate_manifest(arm, path=ARM)
    routes["joint0"] = dict(input="lowstate.joints[id=12]", output="lowcmd.joints[id=12]")
    validate_manifest(arm, path=ARM)


@pytest.mark.parametrize("mode", ["zero", "feedforward"])
def test_removed_output_option_points_to_the_field(arm, mode):
    arm["io"]["outputs"]["lowcmd"]["effort_mode"] = mode
    with pytest.raises(ManifestError, match=r"unknown field .*effort_mode.*fields.joints.effort"):
        validate_manifest(arm, path=ARM)


@pytest.mark.parametrize("value", [False, "0", None, 1, -1., float("nan"), [], {}])
def test_constant_effort_requires_numeric_zero(arm, value):
    arm["io"]["outputs"]["lowcmd"]["fields"]["joints"]["effort"] = {"constant": value}
    with pytest.raises(ManifestError, match="fields.effort|Cannot fingerprint device profile"):
        validate_manifest(arm, path=ARM)


def test_direct_effort_cannot_be_replaced_by_a_constant(arm):
    arm["io"]["outputs"]["lowcmd"]["fields"]["joints"] = {"items": "cmd", "effort": {"constant": 0}}
    with pytest.raises(ManifestError, match="direct torque"):
        validate_manifest(arm, path=ARM)


@pytest.mark.parametrize(("field", "path", "expected"), [
    ("tau", "tau", [-.5, .25]),
    ({"constant": 0}, "effort", [0., 0.]),
    ({"field": "tau", "constant": 0.}, "tau", [0., 0.]),
])
def test_effort_field_is_shared_by_policy_and_stop_damping(arm, field, path, expected):
    arm["io"]["outputs"]["lowcmd"]["fields"]["joints"]["effort"] = field
    arm["lifecycle"]["on_stop"] = [dict(action="damping", kd=.7, duration_s=.2)]
    manifest = validate_manifest(arm, path=ARM).for_live("demo", calibration=True)
    damping.validate_damping(manifest)
    _, samples = _capture(manifest, {"/state": {"motors": [{}, KNEE, {}, HIP]}})
    frame = control(target_id="demo", targets=(("joint0", pd(tau_ff=.25)), ("joint1", pd(tau_ff=.5))))
    rows = _command(manifest, samples[0], frame)["cmd"]
    assert [row[path] for row in rows] == expected
    stop = damping._values(manifest, samples[0], STAMP, 7, .7)["outputs.lowcmd"]["cmd"]
    assert all(row[path] == 0 and row["kd"] == .7 and row["kp"] == 0 for row in stop)


def test_sparse_inputs_and_independent_output_slots_preserve_calibration_and_damping(arm):
    arm["lifecycle"]["on_stop"] = [dict(action="damping", kd=.7, duration_s=.2)]
    manifest = validate_manifest(arm, path=ARM).for_live("demo", calibration=True)
    damping.validate_damping(manifest)
    unused = {}  # An unused slot has no measurements.
    packet = {"/state": {"motors": [unused, KNEE, unused, HIP]}}
    states, samples = _capture(manifest, packet)
    command = _command(manifest, samples[0])
    assert command["header"]["stamp"] == STAMP and command["seq"] == 6
    assert [row["q"] for row in command["cmd"]] == pytest.approx([-.6, .4])
    assert [row["dq"] for row in command["cmd"]] == [.5, .2]

    gen = Sine(manifest, dict(joint="joint0", amplitude=.02, frequency=1., duration=1.))
    guard = SimpleNamespace(manifest=manifest, target="demo", phase="armed",
                            generation=1, session="bench", ttl=.1, first_control_at=None)
    for now, expected in [(10., .35), (10.25, .37)]:
        guard.clock = lambda instant=now: instant
        frame = gen.tick(guard, states[0])
        rows = _command(manifest, samples[0], frame)["cmd"]
        assert [row["q"] for row in rows] == pytest.approx([-.2, expected])
        assert [row["kp"] for row in rows] == [20., 10.]
        guard.phase, guard.first_control_at = "active", 10.

    rows = damping._values(manifest, samples[0], STAMP, 7, .7)["outputs.lowcmd"]["cmd"]
    assert [row["q"] for row in rows] == pytest.approx([-.2, .35])
    assert all(row["kp"] == 0. and row["kd"] == .7 for row in rows)


@pytest.mark.parametrize("literal", ["motor_c", "12", "lowstate.joints[1]", "joints[1]", None])
def test_legacy_names_and_omitted_same_name_coexist_with_directional_names(arm, literal):
    io = arm["io"]
    io["inputs"]["lowstate"]["fields"]["joints"]["name"] = "label"
    io["outputs"]["lowcmd"]["fields"]["joints"]["name"] = "recipient"
    io["vendor_map"] = {"joint0": dict(input="lowstate.joints[name=Hip]",
                                      output="lowcmd.joints[name=Servo]")}
    if literal is not None:
        io["vendor_map"]["joint1"] = {"name": literal} if literal == "joints[1]" else literal
    original = deepcopy(arm)
    manifest = validate_manifest(arm, path=ARM)
    assert arm == original
    knee = literal or "joint1"
    rows = [dict(KNEE, label=knee), dict(HIP, label="Hip")]
    _, samples = _capture(manifest, *({"/state": {"motors": packet}} for packet in [rows, rows[::-1]]))
    for sample in samples:
        cmd = _command(manifest, sample)["cmd"]
        assert [r["recipient"] for r in cmd] == ["Servo", knee]
        assert [r["q"] for r in cmd] == pytest.approx([.4, -.6])


def test_integer_ids_on_flat_parallel_arrays_are_not_positions_or_floats(arm):
    io = arm["io"]
    io["inputs"]["lowstate"]["fields"] = dict(id="ids", position="q", velocity="dq", effort="tau")
    io["outputs"]["lowcmd"]["fields"] = dict(id="motor_ids", position="q")
    # Adjacent integers that alias if converted through a double.
    n = 2**53
    io["vendor_map"] = {
        "joint0": dict(input=f"lowstate.joints[id={n}]", output="lowcmd.joints[id=21]"),
        "joint1": dict(input=f"lowstate.joints[id={n + 1}]", output="lowcmd.joints[id=8]"),
    }
    manifest = validate_manifest(arm, path=ARM)
    data = {"ids": [n + 1, n], "q": [-.2, .35], "dq": [-.4, .1], "tau": [-.7, .3]}
    _, samples = _capture(manifest, {"/state": data}, {"/state": {k: v[::-1] for k, v in data.items()}})
    for sample in samples:
        out = _command(manifest, sample)
        assert out["motor_ids"] == [21, 8] and all(type(i) is int for i in out["motor_ids"])
        assert out["q"] == pytest.approx([.4, -.6])


def test_one_way_routes_preserve_jointstate_defaults_and_the_opposite_direction(arm):
    io = arm["io"]
    spec = io["inputs"]["lowstate"]
    spec["type"] = "sensor_msgs/msg/JointState"
    del spec["fields"]
    io["outputs"]["lowcmd"]["fields"] = dict(name="axis", position="q")
    io["vendor_map"] = {
        "joint0": {"input": "lowstate.joints[name=encoder_A]"},
        "joint1": {"output": "lowcmd.joints[name=servo_B]"},
    }
    manifest = validate_manifest(arm, path=ARM)
    raw = dict(header={"stamp": STAMP}, name=["joint1", "encoder_A"],
               position=[-.2, .35], velocity=[-.4, .1], effort=[-.7, .3])
    _, samples = _capture(manifest, {"/state": raw})
    cmd = _command(manifest, samples[0])
    assert cmd["axis"] == ["joint0", "servo_B"]
    assert cmd["q"] == pytest.approx([.4, -.6])


def test_id_and_slot_routes_share_a_packet(arm):
    io = arm["io"]
    io["inputs"]["lowstate"]["fields"]["joints"]["id"] = "motor_id"
    io["outputs"]["lowcmd"]["fields"]["joints"]["id"] = "recipient_id"
    io["vendor_map"]["joint0"] = dict(input="lowstate.joints[id=11]", output="lowcmd.joints[id=27]")
    manifest = validate_manifest(arm, path=ARM)
    rows = [dict(HIP, motor_id=11), dict(KNEE, motor_id=22)]
    _, samples = _capture(manifest, {"/state": {"motors": rows}})
    out = _command(manifest, samples[0])["cmd"]
    assert [row["q"] for row in out] == pytest.approx([-.6, .4])
    assert out[1]["recipient_id"] == 27
    packets, _, _ = CommandEncoder(manifest).native_outputs(
        "demo", "position_pd", samples[0], output_endpoints(manifest.document["io"]),
    )
    part, = packets[0][2]
    assert part[5] == (None, 27)
    assert [row[1] for row in part[1]] == ["joint1", "joint0"]
    damp = damping._values(manifest, samples[0], STAMP, 7, .7)["outputs.lowcmd"]["cmd"]
    assert damp[1]["recipient_id"] == 27 and damp[1]["q"] == HIP["q"]


@pytest.mark.parametrize("selector", ["[1]", "[id=27]"])
def test_name_shorthand_keeps_both_directions_next_to_a_routed_joint(arm, selector):
    io = arm["io"]
    io["vendor_map"] = {
        "joint1": "motor_c",
        "joint0": {"input": "lowstate.joints" + selector, "output": "lowcmd.joints[1]"},
    }
    manifest = validate_manifest(arm, path=ARM)
    rows = [dict(KNEE, id=3, name="motor_c"), dict(HIP, id=27, name="spare")]
    _, samples = _capture(manifest, {"/state": {"motors": rows}})
    cmd = _command(manifest, samples[0])["cmd"]
    assert [row["q"] for row in cmd] == pytest.approx([-.6, .4])
    assert cmd[0]["name"] == "motor_c"


def test_joint_ids_are_local_to_each_physical_array(arm):
    io = arm["io"]
    io["inputs"]["other"] = dict(io["inputs"]["lowstate"], topic="/other/state")
    io["outputs"]["othercmd"] = dict(io["outputs"]["lowcmd"], topic="/other/targets")
    io["vendor_map"] = {
        "joint0": dict(input="lowstate.joints[id=7]", output="othercmd.joints[id=2]"),
        "joint1": dict(input="other.joints[id=7]", output="lowcmd.joints[id=2]"),
    }
    manifest = validate_manifest(arm, path=ARM)
    _, samples = _capture(manifest, {
        "/state": {"motors": [dict(HIP, id=7)]},
        "/other/state": {"motors": [dict(KNEE, id=7)]},
    })
    out = CommandEncoder(manifest)(FRAME, joint_state=samples[0], stamp=STAMP, sequence=1)
    for alias, expected in (("othercmd", .4), ("lowcmd", -.6)):
        row, = out[f"outputs.{alias}"]["cmd"]
        assert row["id"] == 2 and row["q"] == pytest.approx(expected)


@pytest.mark.parametrize("direction", ["input", "output"])
def test_changing_a_route_invalidates_old_recordings_and_damping_approval(arm, direction):
    arm["lifecycle"]["on_stop"] = [dict(action="damping", kd=.7, duration_s=.2)]
    routes = arm["io"]["vendor_map"]
    alias = "lowstate" if direction == "input" else "lowcmd"
    routes["joint0"][direction] = f"{alias}.joints[id=7]"
    old = validate_manifest(arm, path=ARM)
    routes["joint0"][direction] = f"{alias}.joints[id=8]"
    new = validate_manifest(arm, path=ARM)
    assert new.version != old.version
    assert new.lifecycle.damping_profile_sha256 != old.lifecycle.damping_profile_sha256


@pytest.mark.parametrize("route", [
    {"name": 12}, {"name": " "}, {"name": "hip", "output": "lowcmd.joints[1]"},
    "joints[-1]", "joints[id=-1]", "joints[name=]", "joints[1:3]", "joints[1]junk",
    3, {"input": 3}, {"input": "wrong.joints[1]"}, {"input": "lowcmd.joints[0]"},
    {"input": "lowstate.motors[0]"}, {"input": "lowstate.joints[-1]"},
    {"input": "lowstate.joints[id=1.5]"}, {"input": "lowstate.joints[name=]"},
    {"input": "lowstate.joints[1]"}, {"output": "lowcmd.joints[0]"},
    {"output": "lowcmd.joints[2]"}, {"output": "lowcmd.joints[0]junk"},
])
def test_invalid_or_conflicting_routes_are_rejected_at_compile_time(arm, route):
    arm["io"]["vendor_map"]["joint0"] = route
    with pytest.raises(ManifestError):
        validate_manifest(arm, path=ARM)


@pytest.mark.parametrize("direction", ["input", "output"])
def test_explicit_order_cannot_disagree_with_slots(arm, direction):
    io = arm["io"]
    spec = io["inputs"]["lowstate"] if direction == "input" else io["outputs"]["lowcmd"]
    spec["joints"] = ["joint0", "joint1"]
    with pytest.raises(ManifestError):
        validate_manifest(arm, path=ARM)


@pytest.mark.parametrize("direction", ["input", "output"])
@pytest.mark.parametrize("key", ["id=12", "name=Hip"])
def test_duplicate_address_within_a_packet_is_rejected(arm, direction, key):
    source = "lowstate" if direction == "input" else "lowcmd"
    for route in arm["io"]["vendor_map"].values():
        route[direction] = f"{source}.joints[{key}]"
    with pytest.raises(ManifestError):
        validate_manifest(arm, path=ARM)


@pytest.mark.parametrize(("selector", "ids"), [
    ("[4]", [11, 22]),                 # outside the received array
    ("[id=11]", [22, 11]),            # joint1 already owns slot 1
    ("[id=11]", [11, 22, 11]),        # two matching rows
    ("[id=11]", [99, 22]),            # no matching row
    ("[id=11]", ["11", 22]),          # string in an integer column
    ("[id=11]", [11.0, 22]),          # floating point in an integer column
    ("[id=1]", [True, 22]),           # bool compares equal to integer 1
])
def test_missing_or_ambiguous_feedback_never_reaches_the_controller(arm, selector, ids):
    io = arm["io"]
    io["vendor_map"]["joint0"]["input"] = "lowstate.joints" + selector
    manifest = validate_manifest(arm, path=ARM)
    rows = [dict(HIP, id=i) for i in ids]
    with pytest.raises(AdapterError):
        _capture(manifest, {"/state": {"motors": rows}})


def test_documented_routes_select_one_input_and_reverse_outputs():
    manifest = validate_manifest(read_yaml(TEMPLATE.with_name("sim2real-routes.yaml")), path=ARM)
    assert manifest.ready
    reads = [ep for ep in describe(manifest)["endpoints"] if ep["direction"] == "read"]
    assert len(reads) == 1 and "shared_imu" in reads[0]
    assert reads[0]["bindings"]["lowstate"]["selectors"] == [{"index": 3}, {"name": "motor_c"}]
    assert manifest.document["io"]["outputs"]["lowcmd"]["joints"] == ["joint1", "joint0"]


def test_grouped_arrays_with_only_legacy_shorthand_use_names_in_both_directions(arm):
    arm["io"]["vendor_map"] = {"joint1": "motor_c"}
    manifest = validate_manifest(arm, path=ARM)
    rows = [dict(KNEE, name="motor_c"), dict(HIP, name="joint0")]
    _, samples = _capture(manifest, {"/state": {"motors": rows}})
    cmd = _command(manifest, samples[0])["cmd"]
    assert [row["name"] for row in cmd] == ["joint0", "motor_c"]
    assert [row["q"] for row in cmd] == pytest.approx([.4, -.6])


@pytest.mark.parametrize("route", ["name=joint1", "id=0"])
def test_default_output_identity_cannot_collide_with_explicit_identity(arm, route):
    arm["io"]["vendor_map"]["joint0"]["output"] = f"lowcmd.joints[{route}]"
    with pytest.raises(ManifestError, match="duplicate output joint name|ID 0"):
        validate_manifest(arm, path=ARM)


def test_a_physical_array_cannot_evade_conflict_checks_through_multiple_aliases(arm):
    io = arm["io"]
    io["inputs"]["same"] = io["inputs"]["lowstate"]
    io["vendor_map"]["joint1"]["input"] = "same.joints[3]"
    with pytest.raises(ManifestError, match="shared array"):
        validate_manifest(arm, path=ARM)


def test_id_and_measurement_cannot_share_a_field(arm):
    io = arm["io"]
    io["inputs"]["lowstate"]["fields"]["joints"]["id"] = "q"
    io["vendor_map"]["joint1"]["input"] = "lowstate.joints[id=12]"
    with pytest.raises(ManifestError, match="measurement"):
        validate_manifest(arm, path=ARM)


@pytest.mark.parametrize("direction", ["input", "output"])
def test_old_native_module_cannot_silently_revert_to_preset_order(arm, direction):
    for entry in arm["io"]["vendor_map"].values():
        entry.pop(direction)
    io = validate_manifest(arm, path=ARM).document["io"]
    port = SimpleNamespace(io=io, _node=SimpleNamespace(api=SimpleNamespace()))
    with pytest.raises(AdapterError, match="rebuild"):
        _feedback_config(port)
