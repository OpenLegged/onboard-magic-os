"""ROS 1 wire codec, generated layout and cached command headers without a Master."""

import importlib.util
import shutil
import struct
import subprocess
import sys
import sysconfig
from pathlib import Path
from types import SimpleNamespace

import pytest
from botlab.compat import zip

from omo.contract import Effort
from omo.ros.ros1_fields import message_schema


@pytest.fixture(scope="module")
def probe(tmp_path_factory):
    compiler = shutil.which("c++")
    if not compiler or sys.platform not in ("linux", "darwin"):
        pytest.skip("requires a POSIX C++17 compiler")
    source = Path(__file__).with_name("ros1_wire_fixture.cpp")
    module = tmp_path_factory.mktemp("ros1_wire") / ("_ros1_wire_probe" + sysconfig.get_config_var("EXT_SUFFIX"))
    flags = ["-bundle", "-undefined", "dynamic_lookup"] if sys.platform == "darwin" else ["-shared"]
    subprocess.run([
        compiler, "-std=c++17", "-Wall", "-Wextra", "-fPIC", *flags,
        "-I", sysconfig.get_path("include"), "-I", sysconfig.get_path("platinclude"),
        "-I", str(source.parents[2] / "src/omo/native"), str(source), "-o", str(module),
    ], check=True, timeout=60)
    spec = importlib.util.spec_from_file_location("_ros1_wire_probe", module)
    probe = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(probe)
    return probe


@pytest.fixture(scope="module")
def wire(probe):
    return probe.roundtrip


def _axes(items=True, kind="int64"):
    fields = tuple((n, t, None if items else -1, None) for n, t in
                   (("id", kind), ("label", "string"), ("q", "float64"), ("v", "float64"), ("tau", "float64")))
    return (("axes", "demo/Axis", -1, fields),) if items else fields


def _shared(items=True):
    schema = _axes(items) + tuple((key, "float64", size, None)
                                  for key, size in (("quat", 4), ("gyro", 3), ("acc", 3)))
    fields = dict(name="label", id="id", position="q", velocity="v", effort="tau")
    if items:
        fields["items"] = "axes"
    names = ["hip", "knee", "ankle"]
    joints = dict(joints=names, fields=fields, units=dict(position="rad", velocity="rad/s", effort="Nm"),
                  selectors=[{"index": 3}, {"id": 2**53 + 1}, {"name": "A"}])
    imu = dict(orientation="quat", angular_velocity="gyro", linear_acceleration="acc")
    ep = dict(role="inputs.low", bindings={"low": joints}, shared_imu=dict(fields=imu))
    config = dict(order=names, vendor_map={n: n for n in names}, sources=[(0, ep)],
                  imu_index=None, io=dict(clocks=None, joint_command=dict(fields={})))
    return schema, config


def _frame():
    return dict(axes=[dict(id=2**53, label="unused", q=0.), dict(id=2**53 + 1, label="B", q=2.),
                      dict(id=23, label="A", q=3.), dict(id=32, label="C", q=1.)],
                quat=[1., 0., 0., 0.], gyro=[0., 0., 0.], acc=[0., 0., 9.81])


def test_native_shared_feedback_rejects_unavailable_embedded_imu(probe):
    schema, config = _shared()
    inertial = schema[1:] + (("orientation_covariance", "float64", 9, None),)
    schema = (schema[0], ("base", "demo/Imu", None, inertial))
    imu = config["sources"][0][1]["shared_imu"]
    imu["fields"] = {k: "base." + path for k, path in imu["fields"].items()}
    frame = _frame()
    frame["base"] = {key: frame.pop(key) for key in ("quat", "gyro", "acc")}
    frame["base"]["orientation_covariance"] = [-1.] + [0.] * 8
    with pytest.raises(ValueError, match="unavailable IMU input"):
        probe.feedback(schema, config, [frame])


@pytest.mark.parametrize("monitor", [True, False])
@pytest.mark.parametrize(("joint_stamp", "imu_stamp"), [(8., 7.), (7., 8.)])
def test_native_shared_timestamps_preserve_joint_clock(probe, monitor, joint_stamp, imu_stamp):
    schema, config = _shared()
    schema += (("jtime", "float64", None, None), ("itime", "float64", None, None))
    config["io"]["clocks"] = {"joint_state": "ros", "imu": "ros"}
    ep = config["sources"][0][1]
    ep["bindings"]["low"]["fields"]["stamp"] = "jtime"
    ep["shared_imu"]["fields"]["stamp"] = "itime"
    frame = dict(_frame(), jtime=joint_stamp, itime=imu_stamp)
    first, repeated = probe.feedback(schema, config, [frame, dict(frame, gyro=[3., 0., 0.])], monitor)
    assert first == repeated
    joint, imu = first
    assert joint[2]["stamp"] == joint[2]["latest_stamp"] == joint_stamp
    assert imu[2]["itime"] == imu_stamp
    assert joint[2]["_input_times"] == (("inputs.low", joint[0], min(joint_stamp, imu_stamp), 1),)
    with pytest.raises(ValueError, match="repeated or out-of-order"):
        probe.feedback(schema, config, [frame, dict(frame, jtime=9.)], monitor)
    with pytest.raises(ValueError, match="future ROS feedback"):
        probe.feedback(schema, config, [dict(frame, itime=11.)], monitor)


def test_native_monitor_keeps_joints_when_shared_imu_field_is_missing(probe):
    schema, config = _shared()
    config["sources"][0][1]["shared_imu"]["fields"]["orientation"] = "missing_quat"
    (joint, imu), = probe.feedback(schema, config, [_frame()], True)
    assert joint[2]["position"] == [1., 2., 3.]
    assert "missing_quat" not in imu[2]
    with pytest.raises(ValueError, match="missing_quat"):
        probe.feedback(schema, config, [_frame()])


@pytest.mark.parametrize("items", [True, False])
def test_native_sparse_feedback_and_imu_share_one_generation(probe, items):
    schema, config = _shared(items)
    first, second = _frame(), _frame()
    second["axes"][1], second["axes"][2] = second["axes"][2], second["axes"][1]
    second["axes"][2]["q"] = 4.
    second["gyro"][0] = .5
    if not items:
        for frame in (first, second):
            rows = frame.pop("axes")
            for key in ("label", "id", "q", "v", "tau"):
                frame[key] = [row.get(key, 0.) for row in rows]
    samples = probe.feedback(schema, config, [first, second])
    for seq, (joint, imu) in enumerate(samples, 1):
        assert joint[2]["name"] == ["hip", "knee", "ankle"]
        assert joint[2]["position"] == [1., 2. * seq, 3.]
        assert imu[2]["gyro"][0] == .5 * (seq - 1)
        assert joint[3] == imu[3] == seq
        assert joint[:2] == imu[:2]


@pytest.mark.parametrize(("change", "error"), [
    (lambda f: f["axes"].pop(), "index out of range"),
    (lambda f: f["axes"][0].update(id=2**53 + 1), "duplicate selected"),
    (lambda f: f["axes"][0].update(label="A"), "duplicate selected"),
    (lambda f: f["axes"][1].update(label="A"), "same feedback slot"),
    (lambda f: f["axes"][1].update(id=99), "missing selected"),
    (lambda f: f["axes"][0].update(id=-1), "invalid ROS 1 joint id"),
    (lambda f: f.update(quat=[0.] * 4), "invalid IMU quaternion"),
])
def test_native_feedback_rejects_invalid_joint_or_imu(probe, change, error):
    frame = _frame()
    change(frame)
    with pytest.raises(ValueError, match=error):
        probe.feedback(*_shared(), [_frame(), frame])


@pytest.mark.parametrize("items", [True, False])
def test_native_command_keeps_integer_ids_exact(probe, items):
    fields = dict(id="id", effort="tau")
    if items:
        fields["items"] = "axes"
    mapping = (("B", "knee", 1., 0.), ("A", "hip", -1., 0.))

    def send(ids, kind="int64"):
        part = (False, mapping, fields, {}, True, ids)
        return probe.command(_axes(items, kind), part, Effort, ("tau",), {"hip": Effort(.3), "knee": Effort(.5)})

    packet = send((2**53 + 1, 0))
    if items:
        assert [row["id"] for row in packet["axes"]] == [2**53 + 1, 0]
        assert [row["tau"] for row in packet["axes"]] == [.5, -.3]
        assert [row["id"] for row in send((None, 7))["axes"]] == [0, 7]
    else:
        assert packet["id"] == [2**53 + 1, 0] and packet["tau"] == [.5, -.3]
        with pytest.raises(ValueError, match="joint id"):
            send((None, 7))
    for ids, kind in [((256, 7), "uint8"), ((-1, 7), "int16"), ((1.5, 7), "int16"), ((1, 7), "float32")]:
        with pytest.raises(ValueError, match="joint id"):
            send(ids, kind)


def test_native_command_keeps_legacy_name_only_layout(probe):
    mapping = (("motor_c", "joint_c", 1., 0.),)
    fields = dict(items="axes", name="label", effort="tau")
    part = (False, mapping, fields, {}, True)
    command = probe.command(_axes(), part, Effort, ("tau",), {"joint_c": Effort(.5)})
    assert command["axes"][0]["label"] == "motor_c"
    assert command["axes"][0]["tau"] == .5


@pytest.fixture
def layout(monkeypatch):
    class Header:
        __slots__ = ("seq", "stamp")
        _slot_types = ("uint32", "time")

    class Joint:
        __slots__ = ("name", "q", "tau")
        _slot_types = ("string", "float32", "float64")

    class Frame:
        __slots__ = ("axes", "enabled", "delay", "mask", "header", "seq")
        _slot_types = ("Joint[]", "bool", "duration", "uint8[2]", "Header", "int16")
        _type, _md5sum, _full_text = "demo/Frame", "0" * 32, "generated definition"

    types = {"std_msgs/Header": Header, "demo/Joint": Joint, "demo/Frame": Frame}
    monkeypatch.setitem(sys.modules, "roslib.message", SimpleNamespace(get_message_class=types.get))
    name, md5, text, fields = message_schema("demo/msg/Frame")
    assert (name, md5, text) == (Frame._type, Frame._md5sum, Frame._full_text)
    return fields


def test_native_wire_is_little_endian_and_unpadded(wire, layout):
    fields = {
        "axes": [{"name": "电机", "q": -0.25, "tau": 0.5}], "enabled": True,
        "delay": {"sec": -1, "nanosec": 20}, "mask": [1, 255],
        "header": {"seq": 7, "stamp": {"sec": 2**32 - 1, "nanosec": 42}}, "seq": -32768,
    }
    payload = struct.pack("<II6sfd?iiBBIIIh", 1, 6, "电机".encode(), -.25, .5, True, -1, 20, 1, 255,
                          7, 2**32 - 1, 42, -32768)
    assert wire(layout, fields) == wire(layout, payload) == (fields, payload)
    assert wire((), {}) == ({}, b"")
    for cut in range(len(payload)):
        with pytest.raises(ValueError):
            wire(layout, payload[:cut])
    with pytest.raises(ValueError, match="trailing"):
        wire(layout, payload + b"x")


def test_joint_command_directly_into_native_rows(wire, layout):
    plan = (None, ("names",), ("axes",), (("name",), ("tau",)), (), False, Effort, ("tau",), ("name", "effort"))
    args = (plan,
            {"A": ("A", "a", -1., 0.), "B": ("B", "b", 1., 0.)},
            {"a": Effort(0.5), "b": Effort(1.5)}, {"names": ["B", "A"]})
    fields, payload = wire(layout, {"enabled": True}, args)
    assert fields["axes"] == [{"name": "B", "q": 0, "tau": 1.5}, {"name": "A", "q": 0, "tau": -.5}]
    assert wire(layout, payload, None, "axes", 1, "inspect") == (2, "A", -.5, True)
    assert wire(layout, {}, (*args[:-1], {"names": ["A", "A"]})) is NotImplemented


@pytest.mark.parametrize("op", ["set", "patch"])
def test_command_header_after_variable_data(wire, layout, op):
    data = {"axes": [{"name": "x" * 300, "tau": -1.}], "seq": 1}
    fields, payload = wire(layout, data, None, "header.stamp.nanosec", 999999999, op)
    assert fields["header"]["stamp"] == {"sec": 0, "nanosec": 999999999}
    assert payload == wire(layout, data)[1][:-6] + struct.pack("<Ih", 999999999, 1)
    for path, n in [("seq", 32768), ("header.stamp.nanosec", 10**9),
                    ("header.seq", 2**32), ("enabled", 1), ("axes.name", 1)]:
        with pytest.raises(ValueError):
            wire(layout, data, None, path, n, op)


@pytest.mark.parametrize("op", ["reset", "decode", "truncate"])
def test_cached_header_rejects_invalid_offset(wire, layout, op):
    with pytest.raises(ValueError, match="offset"):
        wire(layout, {}, None, "seq", 1, op)


def test_full_integer_widths_and_arrays(wire):
    types = ("byte", "char", "int8", "uint16", "int32", "int64", "uint64")
    numbers = (-128, 255, 127, 65535, -(2**31), -(2**63), 2**64 - 1)
    layout = tuple((kind, kind, -1, None) for kind in types)
    fields = {kind: [n] for kind, n in zip(types, numbers, strict=True)}
    payload = b"".join(struct.pack("<I" + fmt, 1, n) for fmt, n in zip("bBbHiqQ", numbers, strict=True))
    assert wire(layout, fields) == (fields, payload)


@pytest.mark.parametrize("data", [
    {"xyz": 2}, {"enabled": 1}, {"mask": [0]}, {"mask": [-1, 2]}, {"mask": [0, 256]},
    {"axes": [{"q": 1e40}]}, {"axes": [{"tau": float("nan")}]}, {"seq": -32769},
    {"header": {"stamp": {"sec": 0}}}, {"delay": {"sec": -1, "nanosec": -1}},
])
def test_outgoing_validation(wire, layout, data):
    with pytest.raises((ValueError, OverflowError)):
        wire(layout, data)


@pytest.mark.parametrize(("kind", "length", "nested", "packet"), [
    ("float32", None, None, struct.pack("<f", float("inf"))),
    ("float64", None, None, struct.pack("<d", float("nan"))),
    ("bool", None, None, b"\x02"),
    ("string", None, None, struct.pack("<I", 10)),
    ("uint8", -1, None, b"\xff" * 4),
    ("std_msgs/Empty", -1, (), b"\xff" * 4),
])
def test_malformed_wire_is_rejected(wire, kind, length, nested, packet):
    with pytest.raises(ValueError):
        wire((("value", kind, length, nested),), packet)
