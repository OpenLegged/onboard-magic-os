"""Generated-style genpy layouts, exercised without ROS or a running Master."""

import sys
from types import SimpleNamespace

import pytest

from omo._errors import AdapterError
from omo.real.samples import _timestamp
from omo.ros.ros1_fields import build_message, get_message, get_service, message_to_dict


class _Time:
    __slots__ = ("secs", "nsecs")
    _slot_types = ("int32", "int32")

    def __init__(self):
        self.secs = self.nsecs = 0


class _Duration(_Time):
    pass


class _Header:
    __slots__ = ("seq", "stamp", "frame_id")
    _slot_types = ("uint32", "time", "string")

    def __init__(self):
        self.seq, self.stamp, self.frame_id = 0, _Time(), ""


class _Joint:
    __slots__ = ("name", "q", "tau")
    _slot_types = ("string", "float32", "float64")

    def __init__(self):
        self.name, self.q, self.tau = "", 0., 0.


class _Group:
    __slots__ = ("header", "axes", "state", "mask")
    _slot_types = ("std_msgs/Header", "demo/Joint[]", "float64[2]", "uint8[]")

    def __init__(self):
        self.header, self.axes, self.state, self.mask = _Header(), [], [0., 0.], b""


class _Request:
    __slots__ = ("halt", "delays")
    _slot_types = ("bool", "duration[]")

    def __init__(self):
        self.halt, self.delays = False, []


class _Stop:
    _request_class = _Request


@pytest.fixture(autouse=True)
def ros1(monkeypatch):
    registry = SimpleNamespace(
        get_message_class={"demo/Group": _Group, "demo/Joint": _Joint}.get,
        get_service_class={"demo/Stop": _Stop}.get,
    )
    monkeypatch.setitem(sys.modules, "roslib.message", registry)
    monkeypatch.setitem(sys.modules, "genpy", SimpleNamespace(Time=_Time, Duration=_Duration))


def test_ros1_generated_type_lookup():
    assert get_message("demo/msg/Group") is get_message("demo/Group") is _Group
    assert get_service("demo/srv/Stop") is get_service("demo/Stop") is _Stop
    for resolve, kind in [(get_message, "demo/msg/Unknown"), (get_service, "demo/msg/Stop"),
                          (get_message, "demo/srv/Group"), (get_service, "demo/Stop/"),
                          (get_message, "Group"), (get_message, "bad.pkg/Group")]:
        with pytest.raises(AdapterError):
            resolve(kind)


def test_ros1_type_missing_from_the_workspace_names_how_to_supply_it():
    # roslib answers None when the package is neither importable nor on ROS_PACKAGE_PATH.
    with pytest.raises(AdapterError, match=r"cannot load ROS 1 msg demo/msg/Absent in this workspace\. "
                                            r"Set OMO_ROS_SETUP to the setup\.bash of a workspace that "
                                            r"defines it, or install again with install_board\.py "
                                            r"--ros-setup <setup\.bash>"):
        get_message("demo/msg/Absent")
    with pytest.raises(AdapterError, match="cannot load ROS 1 srv demo/srv/Absent in this workspace"):
        get_service("demo/srv/Absent")


def test_ros1_preserves_vendor_order_stamps_and_fresh_objects():
    values = {
        "header": {"frame_id": "test", "seq": 8, "stamp": {"sec": 4, "nanosec": 30}},
        "axes": [{"name": "B", "q": 0.1, "tau": .2}, {"name": "A", "q": .5, "tau": -.4}],
        "state": [2., 5.], "mask": [0, 255],
    }
    a, b = build_message(_Group, values), build_message(_Group, values)
    assert [axis.name for axis in a.axes] == ["B", "A"]
    assert a.header.stamp.nsecs == 30 and a.mask == b"\x00\xff"
    a.state = tuple(a.state)  # genpy deserializes numeric arrays as tuples.
    data = message_to_dict(a)
    assert data == values
    assert _timestamp(data, {"stamp": "header.stamp"}) == 4.00000003
    a.axes[0].q = 3.
    a.header.stamp.secs = 2
    assert message_to_dict(b) == data == values


def test_ros1_service_request_and_duration_arrays():
    cls = get_service("demo/Stop")._request_class
    assert message_to_dict(build_message(cls, {})) == {"halt": False, "delays": []}
    values = {"halt": True, "delays": [{"sec": -1, "nanosec": 100}]}
    request = build_message(cls, values)
    assert isinstance(request.delays[0], _Duration)
    assert message_to_dict(request) == values
    with pytest.raises(AdapterError, match="halt"):
        build_message(cls, {"halt": 1})


@pytest.mark.parametrize("values", [
    {"bad": 1}, {"axes": [None]}, {"axes": [{"q": "x"}]}, {"axes": [{"extra": 1}]},
    {"axes": [{"tau": float("nan")}]}, {"axes": [{"q": 1e50}]},
    {"state": [1.]}, {"state": [True, 1.]}, {"mask": [256]},
    {"header": {"seq": -1}}, {"header": {"seq": 2**32}}, {"header": {"frame_id": False}},
    {"header": {"stamp": {"sec": -1, "nanosec": 0}}},
    {"header": {"stamp": {"sec": 1, "nanosec": 10**9}}},
    {"header": {"stamp": {"sec": 1}}}, {"header": {"stamp": "now"}},
])
def test_ros1_rejects_invalid_fields_before_publish(values):
    with pytest.raises(AdapterError, match="cannot populate"):
        build_message(_Group, values)


def test_ros1_malformed_incoming_row_is_not_dropped():
    msg = _Group()
    msg.axes = [None]
    with pytest.raises(AdapterError, match="cannot read"):
        message_to_dict(msg)
