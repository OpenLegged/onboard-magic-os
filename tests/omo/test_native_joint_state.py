"""Native and portable ROS state readers share the same YAML mapping contract."""

import math
from collections import OrderedDict

import pytest

from omo._errors import AdapterError
from omo._kernel import native
from omo.contract import JointSample
from omo.real import samples


def snapshot(items=True):
    # Vendor labels, order, nested fields and units differ from the project.
    layout = {"canonical_order": ["a", "b"], "vendor_map": {"a": "关节二", "b": "轴一"}}
    calibration = {
        "a": {"direction": -1, "zero_rad": 0.25},
        "b": {"direction": 1, "zero_rad": -0.125},
    }
    units = {"position": "deg", "velocity": "deg/s", "effort": "Nm"}
    fields = {"name": "id", "position": "enc.angle", "velocity": "rate", "effort": "load"}
    if items:
        fields["items"] = "feedback.motors"
        feedback = {"motors": [
            {"id": "轴一", "enc": {"angle": 90}, "rate": -180, "load": 2},
            {"id": "关节二", "enc": {"angle": -180.0}, "rate": 90.0, "load": -3.0},
        ]}
    else:
        fields = {key: f"feedback.{path}" for key, path in fields.items()}
        feedback = {"id": ["轴一", "关节二"], "enc": {"angle": [90, -180.0]},
                    "rate": [-180, 90.0], "load": [2, -3.0]}
    return (OrderedDict(feedback=OrderedDict(feedback)), {"fields": fields, "units": units},
            layout, calibration)


@pytest.mark.parametrize("raw", [True, False])
@pytest.mark.parametrize("items", [True, False])
def test_maps_both_message_layouts_without_vendor_order_assumptions(monkeypatch, items, raw):
    msg, spec, layout, calibration = snapshot(items)
    args = (msg, spec, layout, None if raw else calibration)
    if raw:
        expected = (JointSample("a", -math.pi, math.pi / 2, -3.0),
                    JointSample("b", math.pi / 2, -math.pi, 2.0))
    else:
        expected = (JointSample("a", math.pi + 0.25, -math.pi / 2, 3.0),
                    JointSample("b", math.pi / 2 + 0.125, -math.pi, 2.0))
    if hasattr(native, "joint_state"):
        assert native.joint_state(*args, raw, JointSample) == expected
        with monkeypatch.context() as patch:
            patch.setattr(samples, "_python_joints", lambda *a, **kw: pytest.fail("unexpected fallback"))
            assert samples._joints(*args, raw=raw) == expected
    monkeypatch.setattr(samples, "native", None)
    assert samples._joints(*args, raw=raw) == expected


@pytest.mark.skipif(not hasattr(native, "joint_state"), reason="optional C++ extension")
def test_snapshot_consumes_current_fields_and_order_before_constructing_samples():
    msg, spec, layout, calibration = snapshot()
    args = (msg, spec, layout, calibration)
    rows = msg["feedback"]["motors"]
    first = native.joint_state(*args, False, JointSample)
    rows.reverse()
    assert native.joint_state(*args, False, JointSample) == first
    spec["units"].update(position="rad", velocity="rad/s")
    rows[0]["rate"] = 2**53 + 1
    calibration["a"]["direction"] = 1
    layout["canonical_order"].reverse()
    expected = samples._python_joints(*args)

    def construct(*values):
        rows.clear()
        layout.clear()
        return JointSample(*values)

    assert native.joint_state(*args, False, construct) == expected


@pytest.mark.parametrize("corrupt", [
    lambda msg, spec, layout, cal: msg["feedback"]["load"].pop(),
    lambda msg, spec, layout, cal: msg["feedback"].update(id=["轴一", "轴一"]),
    lambda msg, spec, layout, cal: msg["feedback"].update(id=["轴一", "unknown"]),
    lambda msg, spec, layout, cal: msg["feedback"].update(rate=[1, math.nan]),
    lambda msg, spec, layout, cal: msg["feedback"].update(load=[math.inf, 1]),
    lambda msg, spec, layout, cal: msg["feedback"].update(rate=[False, 1]),
    lambda msg, spec, layout, cal: msg["feedback"].update(rate=[10**400, 1]),
    lambda msg, spec, layout, cal: msg["feedback"].update(rate=(1, 2)),
    lambda msg, spec, layout, cal: spec["fields"].update(name="feedback.missing"),
    lambda msg, spec, layout, cal: spec["fields"].update(position=""),
    lambda msg, spec, layout, cal: spec["units"].update(position="grad"),
    lambda msg, spec, layout, cal: spec["units"].update(velocity="rpm"),
    lambda msg, spec, layout, cal: spec["units"].update(effort="mNm"),
    lambda msg, spec, layout, cal: layout["vendor_map"].pop("a"),
    lambda msg, spec, layout, cal: cal["b"].update(direction=0),
    lambda msg, spec, layout, cal: cal["a"].update(zero_rad=math.nan),
    lambda msg, spec, layout, cal: cal.pop("b"),
])
def test_bad_readings_have_the_same_failure_and_diagnostic(corrupt):
    args = snapshot(items=False)
    corrupt(*args)
    with pytest.raises((AdapterError, ValueError, KeyError, OverflowError)) as expected:
        samples._python_joints(*args)
    if hasattr(native, "joint_state"):
        assert native.joint_state(*args, False, JointSample) is NotImplemented
    with pytest.raises(type(expected.value)) as actual:
        samples._joints(*args)
    assert str(actual.value) == str(expected.value)


def test_invalid_nested_reading_does_not_return_partial_state():
    args = snapshot()
    args[0]["feedback"]["motors"][-1]["enc"].clear()
    if hasattr(native, "joint_state"):
        assert native.joint_state(*args, True, JointSample) is NotImplemented
    with pytest.raises(AdapterError, match=r"missing field enc\.angle"):
        samples._joints(*args, raw=True)
