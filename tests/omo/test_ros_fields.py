"""Message conversion with generated-style ROS classes and no ROS transport."""

import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from omo._errors import AdapterError
from omo.real.ros_fields import make_command_builder, make_state_reader


class _Time:
    def __init__(self):
        self.sec = self.nanosec = 0

    @classmethod
    def get_fields_and_field_types(cls):
        return {"sec": "int32", "nanosec": "uint32"}


class _Metadata:
    def __init__(self):
        self.stamp, self.measurement = _Time(), _Time()
        self.frame = ""
        self.sequence = 0

    @classmethod
    def get_fields_and_field_types(cls):
        return {"stamp": "builtin_interfaces/Time", "measurement": "builtin_interfaces/Time",
                "frame": "string", "sequence": "uint32"}


class _Joint:
    def __init__(self, label="", q=0., velocity=0., effort=0., stiffness=0., damping=0.):
        self.label, self.q, self.velocity, self.effort = label, q, velocity, effort
        self.stiffness, self.damping = stiffness, damping
        if not isinstance(q, float):
            raise TypeError("q must be float")

    @classmethod
    def get_fields_and_field_types(cls):
        return {"label": "string", "q": "double", "velocity": "double", "effort": "double",
                "stiffness": "double", "damping": "double"}


class _Array:
    def __init__(self):
        self.meta, self.motors, self.ready = _Metadata(), [], True

    @classmethod
    def get_fields_and_field_types(cls):
        return {"meta": "bench/Metadata", "motors": "sequence<bench/Joint>", "ready": "boolean"}


FIELDS = {"items": "motors", "name": "label", "position": "q", "velocity": "velocity", "effort": "effort",
          "kp": "stiffness", "kd": "damping", "stamp": "meta.stamp", "meas_stamp": "meta.measurement",
          "frame_id": "meta.frame", "sequence": "meta.sequence"}


@pytest.fixture
def ros(monkeypatch):
    resolve = Mock(return_value=_Joint)
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.utilities", SimpleNamespace(get_message=resolve))
    return resolve


def _values():
    return {
        "meta": {"stamp": {"sec": 42, "nanosec": 867}, "measurement": {"sec": 0, "nanosec": 0},
                 "frame": "test", "sequence": 1},
        "motors": [{"label": name, "q": q, "velocity": .1, "effort": .5, "stiffness": 1., "damping": 0.}
                   for name, q in (("B", -.2), ("A", .4))],
        "ready": False,
    }


@pytest.mark.parametrize("declaration", ["sequence<bench/Joint>", "sequence<bench/msg/Joint, 22>"])
def test_item_arrays_preserve_header_order_and_values(ros, declaration):
    class Array(_Array):
        @classmethod
        def get_fields_and_field_types(cls):
            return {**super().get_fields_and_field_types(), "motors": declaration}

    convert = Mock(side_effect=AssertionError("unexpected reflection"))
    build = make_command_builder(Array, FIELDS)
    read = make_state_reader(Array, FIELDS, convert)
    values = _values()
    a, b = build(values), build(values)
    assert a is not b and a.meta is not b.meta and a.motors[0] is not b.motors[0]
    assert a.meta.stamp.sec == 42 and a.meta.measurement.sec == 0
    assert [j.label for j in a.motors] == ["B", "A"]
    assert read(a) == read(b) == values == _values()
    a.meta.measurement.nanosec = 100
    a.motors[0].q = 3.
    assert read(a)["meta"]["measurement"]["nanosec"] == 100
    assert read(b) == _values()
    assert ros.call_count == 2
    assert all(args.args == ("bench/msg/Joint",) for args in ros.call_args_list)
    convert.assert_not_called()


def test_generated_type_failures_do_not_reuse_partial_message(ros):
    build = make_command_builder(_Array, FIELDS)
    read = make_state_reader(_Array, FIELDS, Mock())
    bad = _values()
    bad["motors"][1]["q"] = "invalid"
    with pytest.raises(AdapterError, match="cannot populate ROS joint command: q must be float"):
        build(bad)
    malformed = _Array()
    malformed.motors = [None]
    with pytest.raises(AdapterError, match="cannot read ROS joint state"):
        read(malformed)
    assert read(build(_values())) == _values()


def test_sender_reuses_only_unchanged_rows_with_a_fresh_header(ros):
    build = make_command_builder(_Array, FIELDS, reuse_rows=True)
    values = _values()
    first = build(values)
    values["meta"]["sequence"] += 1
    values["meta"]["stamp"]["nanosec"] += 1
    values["motors"][0]["q"] += .1
    second = build(values)
    assert second.meta.stamp.nanosec == 868 and first.meta.stamp.nanosec == 867
    assert second.meta.sequence == 2 and first.meta.sequence == 1
    assert first.motors[0].q == -.2 and second.motors[0].q == -.1
    assert first.motors[1] is second.motors[1]
    values["motors"].reverse()
    values["motors"][0]["stiffness"] = 0.
    values["motors"][1]["q"] = "invalid"
    with pytest.raises(AdapterError, match="q must be float"):
        build(values)
    values["motors"][1]["q"] = .25
    third = build(values)
    assert [(j.label, j.q, j.stiffness) for j in third.motors] == [("A", .4, 0.), ("B", .25, 1.)]
    assert first.motors[1].stiffness == 1.


@pytest.mark.parametrize(("kind", "fields"), [
    (dict, FIELDS), (_Array, {}), (_Array, None), (_Array, {"items": "inner.rows"}),
])
def test_unhandled_layouts_use_existing_ros_converters(monkeypatch, ros, kind, fields):
    convert, fill = Mock(), Mock()
    monkeypatch.setattr("omo.real.ros_fields.fill_command", fill)
    assert make_state_reader(kind, fields, convert) is convert
    assert make_command_builder(kind, fields)(_values()) is fill.return_value
    assert isinstance(fill.call_args.args[0], kind)
    ros.assert_not_called()


def test_nonflat_commands_keep_existing_setter(monkeypatch, ros):
    fill = Mock()
    monkeypatch.setattr("omo.real.ros_fields.fill_command", fill)
    build = make_command_builder(_Array, {**FIELDS, "position": "nested.q"})
    assert build(_values()) is fill.return_value
    fill.assert_called_once()


def test_unsupported_nested_arrays_are_read_by_ros(ros):
    class WithArray(_Array):
        def __init__(self):
            super().__init__()
            self.readings = []

        @classmethod
        def get_fields_and_field_types(cls):
            return {**super().get_fields_and_field_types(), "readings": "sequence<float>"}

    convert = Mock()
    assert make_state_reader(WithArray, FIELDS, convert) is convert
