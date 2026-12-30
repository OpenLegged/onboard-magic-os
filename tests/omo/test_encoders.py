"""Protocol discovery and full Sim2Real output paths, without opening ROS."""
from __future__ import annotations

import shutil
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from omo import encoders
from omo._errors import AdapterError, ManifestError
from omo.adapter import MANIFEST_PATH, load_manifest, validate_manifest
from omo.adapter.manifest import read_yaml
from omo.real import damping, describe
from omo.real.commands import CommandEncoder
from omo.real.mapped_inputs import InputMap
from omo.real.ros_port import _Publishers, require_output
from omo.real.stream import CommandStream
from tests.omo.conftest import EXAMPLE, TEMPLATE, control, pd

GO2 = TEMPLATE.with_name("sim2real-go2.yaml")
ARM = EXAMPLE / MANIFEST_PATH
STAMP = {"sec": 10, "nanosec": 5}


@pytest.fixture
def go2(tmp_path):
    project = tmp_path / "go2.botlab"
    shutil.copytree(EXAMPLE, project)
    doc = read_yaml(GO2)
    # Deliberately make preset order the opposite of the physical motor order.
    names = [name for name in reversed(doc["io"]["vendor_map"]) if name != "$unused"]
    preset_path = project / "arm.preset.yaml"
    preset = read_yaml(preset_path)
    preset.update(actionDimension=12, jointNames=names, policyJointOrder=list(range(12)),
                  motorJointOrder=list(range(12)), defaultJointPositions=[0] * 12, kp=10., kd=.5)
    preset["limits"]["effort"] = [-5, 5]
    preset_path.write_text(yaml.safe_dump(preset))
    bodies = "".join(f'<body><joint name="{key}" range="-2 2" limited="true"/>'
                     '<geom type="sphere" size=".03" mass="1"/></body>' for key in names)
    motors = "".join(f'<motor joint="{key}" ctrllimited="true" ctrlrange="-5 5"/>' for key in names)
    (project / "assets/robot.xml").write_text(
        f'<mujoco><compiler angle="radian"/><worldbody>{bodies}</worldbody>'
        f'<actuator>{motors}</actuator></mujoco>')
    doc["calibration"] = dict(device_id="demo", joints={n: dict(direction=1, zero_rad=0.) for n in names})
    doc["calibration"]["imu"] = read_yaml(ARM)["calibration"]["imu"]
    doc["lifecycle"] = dict(on_start=[], on_stop=[dict(action="damping", kd=.7, duration_s=.2)])
    path = project / MANIFEST_PATH
    path.write_text(yaml.safe_dump(doc))
    return path


def _sample(profile):
    report = describe(profile)
    mapping = InputMap(report["endpoints"], report["vendor_map"])
    packet = dict(motor_state=[dict(q=i / 100, dq=0., tau_est=0.) for i in range(12)] + [{}] * 8,
                  imu_state=dict(quaternion=[1., 0., 0., 0.], gyroscope=[.1, .2, .3],
                                 accelerometer=[0., 0., 9.81]))
    raw, _, _ = mapping.snapshot({"inputs.lowstate": packet}, {"inputs.lowstate": 10.1}, receipt=True)
    return raw["joint_state"]


def test_go2_example_routes_both_directions_and_encodes_damping(go2):
    # The example on its own must load without inventing device calibration.
    assert validate_manifest(read_yaml(GO2), path=go2).lifecycle is None
    profile = load_manifest(go2)
    assert require_output(profile, "demo").live_mode == "policy"
    state = _sample(profile)
    names = [name for name in read_yaml(GO2)["io"]["vendor_map"] if name != "$unused"]
    assert list(profile.document["joints"]["vendor_map"]) == names[::-1]
    assert set(profile.calibration["joints"]) == set(names)
    assert profile.document["io"]["outputs"]["lowcmd"]["unused"] == list(range(12, 20))
    assert state["position"] == pytest.approx([i / 100 for i in reversed(range(12))])
    encoder = CommandEncoder(profile)
    frame = control(target_id="demo", targets=[(key, pd(i / 10)) for i, key in enumerate(names)])
    packet = encoder(frame, joint_state=state, stamp=STAMP, sequence=1)["outputs.lowcmd"]
    assert len(packet["motor_cmd"]) == 20
    assert [row["q"] for row in packet["motor_cmd"][:12]] == [i / 10 for i in range(12)]
    assert all(row["mode"] == 1 for row in packet["motor_cmd"])
    assert all(row["q"] == 2146000000. and row["dq"] == 16000. and row["kp"] == row["kd"] == 0.
               for row in packet["motor_cmd"][12:])
    stop = damping._values(profile, state, STAMP, 2, .7)["outputs.lowcmd"]
    assert [row["q"] for row in stop["motor_cmd"][:12]] == [i / 100 for i in range(12)]
    assert all(row["kd"] == .7 and row["kp"] == 0. for row in stop["motor_cmd"][:12])
    assert stop["motor_cmd"][12:] == packet["motor_cmd"][12:]
    assert stop["crc"] != packet["crc"]


def test_go2_shared_slots_match_explicit_routes_including_encoder_defaults(go2):
    doc = read_yaml(GO2)
    routes = doc["io"]["vendor_map"]
    assert routes["FR_hip"] == "joints[0]" and routes["$unused"] == "joints[12:20]"
    expected = validate_manifest(doc, path=go2).document
    routes["$unused"] = ["joints[12]", "joints[13:20]"]
    assert validate_manifest(doc, path=go2).document == expected
    routes["$unused"] = "joints[12:20]"
    doc["io"]["vendor_map"] = {key: dict(input="lowstate." + v, output="lowcmd." + v)
                               for key, v in routes.items()}
    assert validate_manifest(doc, path=go2).document == expected


def test_stream_stages_complete_native_batch_before_submitting(go2):
    profile = load_manifest(go2)
    state = _sample(profile)
    names = profile.document["joints"]["canonical_order"]
    frame = control(target_id="demo", targets=[(key, pd(kp=0., kd=0.)) for key in names])
    api = Mock(VENDOR_ROUTES=1, UNUSED_INPUTS=1)
    build = Mock(return_value=17)
    writers = _Publishers({"outputs.lowcmd": SimpleNamespace(index=2)}, {"outputs.lowcmd": build})
    report = describe(profile)
    mapped = InputMap(report["endpoints"], report["vendor_map"])
    inputs = {ep["role"]: ep for ep in report["endpoints"] if ep["direction"] == "read"}
    output = next(ep for ep in report["endpoints"] if ep["direction"] == "write")
    assert output["bindings"]["lowcmd"]["encoder"] == "unitree_go.lowcmd.v1"
    assert inputs["inputs.lowstate"]["source"] == output["source"] == "bare_dds"
    peers = {"/lowstate": {"gid": bytes(range(16)).hex()}, "/lowcmd": {"gid": bytes(range(16, 32)).hex()}}
    port = SimpleNamespace(io=profile.document["io"], manifest=profile, device_id="demo", dds_peers=peers,
                           _node=SimpleNamespace(handle="node", api=api), _subscriptions={"inputs.lowstate": 0},
                           _source=state, _stamp=None, _mapped=mapped, _inputs=inputs, _physical=None,
                           _publisher=writers, _encode_command=CommandEncoder(profile))
    guard = SimpleNamespace(health_s=.02, target_timeout=.05, clock=lambda: .1, pending_after=None)
    stream = CommandStream(port, guard, SimpleNamespace(deadline=.8), None, mode=frame.mode)
    assert api.stream_start.call_args.args[2]["dds_peers"] == peers
    token = stream.prepare_outputs(frame)
    assert build.call_args.args[0]["crc"] == 0x90D4C714
    api.bind_outputs.assert_not_called()
    api.prepare_outputs.assert_not_called()
    stream.submit(token, frame)
    api.stream_submit.assert_called_once_with("node", 2, (17,), None, frame.expires_at)
    invalid = control(target_id="demo", targets=[(key, pd(1e40)) for key in names])
    with pytest.raises(AdapterError, match="float32"):
        stream.prepare_outputs(invalid)
    build.assert_called_once()


@pytest.mark.parametrize(("group", "alias", "key"), [
    ("outputs", "motors", "slots"), ("outputs", "motors", "constants"),
    ("outputs", "motors", "unused"), ("outputs", "motors", "padding"), ("inputs", "joints", "encoder"), ("inputs", "joints", "constants"),
])
def test_only_outputs_support_encoding_and_no_second_slot_map(group, alias, key):
    doc = read_yaml(ARM)
    doc["io"][group][alias][key] = {}
    with pytest.raises(ManifestError, match="unknown field"):
        validate_manifest(doc, path=ARM)


@pytest.mark.parametrize(("override", "match"), [
    ({"encoder": "unitree_go.lowcmd.v2"}, "unknown encoder"),
    ({"type": "other/msg/LowCmd"}, "requires type"),
    ({"fields": {"items": "motor_cmd", "position": "q"}}, "requires fields"),
])
def test_go2_invalid_protocol_fails_before_ros(go2, override, match):
    doc = read_yaml(GO2)
    doc["io"]["outputs"]["lowcmd"].update(override)
    with pytest.raises(ManifestError, match=match):
        validate_manifest(doc, path=go2)


def test_encoder_needs_explicit_motor_order(go2):
    doc = read_yaml(GO2)
    routes = doc["io"]["vendor_map"]
    for key in routes:
        if key != "$unused":
            routes[key] = {"input": "lowstate." + routes[key]}
    with pytest.raises(ManifestError, match="explicit joints"):
        validate_manifest(doc, path=go2)
    doc["io"]["outputs"]["lowcmd"]["joints"] = [name for name in routes if name != "$unused"]
    validate_manifest(doc, path=go2)


def test_go2_cannot_redirect_joint_into_reserved_slot(go2):
    doc = read_yaml(GO2)
    doc["io"]["vendor_map"]["FR_hip"] = {"input": "lowstate.joints[0]", "output": "lowcmd.joints[19]"}
    with pytest.raises(ManifestError, match="conflicts with .*unused"):
        validate_manifest(doc, path=go2)


def test_installed_vendor_needs_only_one_file(tmp_path, monkeypatch):
    # Emulate an additional file in the installed package, without editing its registry.
    (tmp_path / "bench_vendor.py").write_text("""
class Packet:
    message_type = "example_msgs/msg/JointCommand"
    fields = {"flags": {"constant": 7}, "joints": {"items": "rows", "position": "q", "mode": {"constant": 3}}}
    unused = {"mode": 0, "q": 9.}

    def validate(self, bindings):
        if len(bindings) != 1:
            raise ValueError("expect one binding")

    def encode(self, packet):
        packet["check"] = packet["flags"] + sum(row["mode"] for row in packet["rows"])

ENCODERS = {"targets.v1": Packet()}
""")
    monkeypatch.setattr(encoders, "__path__", [*encoders.__path__, str(tmp_path)])
    doc = read_yaml(ARM)
    output = doc["io"]["outputs"]["motors"]
    del output["fields"], output["units"]
    output.update(encoder="bench_vendor.targets.v1", joints=["joint1", "joint0"])
    try:
        profile = validate_manifest(doc, path=ARM)
        packet = CommandEncoder(profile)(control(target_id="demo"), joint_state={"name": ["A", "B"]},
                                         stamp=STAMP, sequence=1)["outputs.motors"]
        assert packet == {"flags": 7, "rows": [{"q": 0., "mode": 3}, {"q": .1, "mode": 3}], "check": 13}
        assert "constants" not in output and "fields" not in output
        doc["io"]["vendor_map"] = {
            "joint0": {"output": "motors.joints[3]"}, "joint1": {"output": "motors.joints[1]"},
            "$unused": {"output": ["motors.joints[0]", "motors.joints[2:3]"]},
        }
        padded = validate_manifest(doc, path=ARM)
        packet = CommandEncoder(padded)(control(target_id="demo"), joint_state={"name": ["joint0", "joint1"]},
                                        stamp=STAMP, sequence=1)["outputs.motors"]
        assert packet == {"flags": 7, "rows": [{"q": 9., "mode": 0}, {"q": 0., "mode": 3},
                                               {"q": 9., "mode": 0}, {"q": .1, "mode": 3}], "check": 13}
        assert padded.version != profile.version
        del doc["io"]["vendor_map"]["$unused"]
        with pytest.raises(ManifestError, match="unmapped slot"):
            validate_manifest(doc, path=ARM)
        doc["io"]["vendor_map"] = {}
        output["fields"] = dict(position="q", stamp="header.stamp")
        with pytest.raises(ManifestError, match="refreshed at publish"):
            validate_manifest(doc, path=ARM)
    finally:
        encoders._vendor.cache_clear()
        sys.modules.pop("omo.encoders.bench_vendor", None)
        vars(encoders).pop("bench_vendor", None)


@pytest.mark.parametrize("name", ["os.system.v1", "unitree_go.lowcmd.v0", "unitree_go.lowcmd",
                                  "../custom.lowcmd.v1", "pkg:fn", "project.vendor.cmd.v1", 1, None])
def test_reject_unknown_names_without_importing_from_config(name, monkeypatch):
    load = Mock(side_effect=AssertionError("unexpected module import"))
    monkeypatch.setattr(encoders, "import_module", load)
    with pytest.raises(ValueError, match="encoder"):
        encoders.resolve(name)
    load.assert_not_called()


def test_field_constants_apply_to_packet_and_routed_rows():
    doc = read_yaml(ARM)
    io = doc["io"]
    io["vendor_map"] = {"joint0": {"output": "motors.joints[1]"},
                        "joint1": {"output": "motors.joints[0]"}}
    output = io["outputs"]["motors"]
    del output["units"]
    fields = output["fields"] = {
        "joints": {"items": "rows", "position": "q", "mode": {"constant": 1}},
        "flags": {"constant": [1, 2]}, "sequence": "seq",
    }
    profile = validate_manifest(doc, path=ARM)
    assert "vendor_map" not in describe(profile)  # Packed feedback still uses the direct reader.
    packet = CommandEncoder(profile)(control(target_id="demo"), joint_state={"name": ["joint1", "joint0"]},
                                     stamp=STAMP, sequence=31)["outputs.motors"]
    assert packet == {"flags": [1, 2], "seq": 31, "rows": [dict(q=q, mode=1) for q in (0., .1)]}
    fields["flags"]["constant"] = [1, 3]
    assert validate_manifest(doc, path=ARM).version != profile.version
    fields["joints"]["q"] = {"constant": 5.}
    with pytest.raises(ManifestError, match="conflict"):
        validate_manifest(doc, path=ARM)


def test_go2_explicit_fields_match_protocol_and_cannot_override_it(go2):
    from copy import deepcopy

    doc = read_yaml(GO2)
    expected = validate_manifest(doc, path=go2)
    fields = deepcopy(encoders.resolve("unitree_go.lowcmd.v1").fields)
    doc["io"]["outputs"]["lowcmd"]["fields"] = fields
    assert validate_manifest(doc, path=go2).version == expected.version
    for key, value in (("gpio", 1), ("crc", 0), ("bms_cmd.off", 1)):
        fields[key] = {"constant": value}
        with pytest.raises(ManifestError, match="built-in constants"):
            validate_manifest(doc, path=go2)
        fields["gpio"] = {"constant": 0}
        if key != "gpio":
            del fields[key]
    fields["joints"]["mode"]["constant"] = True
    with pytest.raises(ManifestError, match="built-in constants"):
        validate_manifest(doc, path=go2)


@pytest.mark.parametrize("unused", [
    "joints[0]", "joints[12:21]", "joints[12:12]", "joints[id=12]", ["joints[12]", "joints[12:20]"],
    ["joints[12]", 13], ["lowstate.joints[12:20]"],
    {}, [], {"bogus": "lowcmd.joints[12:20]"}, {"input": "lowcmd.joints[12:20]"},
    {"output": "wrong.joints[12:20]"}, {"input": "lowstate.joints[0]"},
    {"output": "lowcmd.joints[12:12]"}, {"input": "lowstate.joints[20:12]"},
    {"output": "lowcmd.joints[-1]"}, {"input": "lowstate.joints[12:4097]"},
    {"input": "lowstate.joints[id=12]"}, {"input": "lowstate.joints[name=A]"},
    {"output": ["lowcmd.joints[12:20]", "lowcmd.joints[18]"]},
    {"input": []}, {"output": None},
])
def test_invalid_unused_routes_fail_at_load(go2, unused):
    doc = read_yaml(GO2)
    doc["io"]["vendor_map"]["$unused"] = unused
    with pytest.raises(ManifestError, match="unused"):
        validate_manifest(doc, path=go2)


def test_missing_or_short_output_range_cannot_silently_pad(go2):
    doc = read_yaml(GO2)
    unused = doc["io"]["vendor_map"]["$unused"] = {"input": "lowstate.joints[12:20]"}
    with pytest.raises(ManifestError, match="unused"):
        validate_manifest(doc, path=go2)
    unused["output"] = "lowcmd.joints[12:19]"
    with pytest.raises(ManifestError, match="unused"):
        validate_manifest(doc, path=go2)


def test_no_invented_padding_without_protocol():
    doc = read_yaml(ARM)
    io = doc["io"]
    io["vendor_map"]["$unused"] = {"output": "motors.joints[2]"}
    io["outputs"]["motors"].update(fields=dict(items="rows", position="q"), units={"position": "rad"})
    with pytest.raises(ManifestError, match="padding|unused"):
        validate_manifest(doc, path=ARM)


def test_fixed_message_array_preserves_signed_zero_and_length(monkeypatch):
    import math

    from omo.real.ros_port import RosPort

    class Motor:
        def __init__(self, **values):
            self.q = values["q"]

        @classmethod
        def get_fields_and_field_types(cls):
            return {"q": "float"}

    class Packet:
        @classmethod
        def get_fields_and_field_types(cls):
            return {"motor_cmd": "example/MotorCmd[2]"}

    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.utilities", SimpleNamespace(get_message=lambda _: Motor))
    port = SimpleNamespace(_transport=SimpleNamespace(native=False), _ros1=False)
    spec = dict(type="example/msg/Packet", fields=dict(items="motor_cmd", position="q"),
                bindings={"motors": {"encoder": "example.packet.v1"}})
    _, build = RosPort._command_type(port, spec, lambda _: Packet)
    first = build({"motor_cmd": [{"q": 0.}, {"q": 1.}]})
    second = build({"motor_cmd": [{"q": -0.}, {"q": 1.}]})
    assert math.copysign(1, first.motor_cmd[0].q) == 1
    assert math.copysign(1, second.motor_cmd[0].q) == -1
    with pytest.raises(AdapterError, match="expected 2 items"):
        build({"motor_cmd": [{"q": 0.}]})
