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

from botlab._compat import zip
from omo.contract import Effort
from omo.ros.ros1_fields import message_schema


@pytest.fixture(scope="module")
def wire(tmp_path_factory):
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
    return probe.roundtrip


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
