"""Compare direct and dictionary conversion in memory. No ROS node or publisher."""

import sys
from types import SimpleNamespace


def _exercise(convert):
    from botlab._compat import zip
    from omo.adapter import CALIBRATION_SCHEMA
    from omo.contract import CONTROL, EFFORT, POSITION_PD, CommandFrame, Effort, PositionPd
    from omo.real.commands import CommandEncoder

    fields = {
        "items": "joints", "name": "name", "effort": "effort", "position": "position",
        "velocity": "velocity", "kp": "stiffness", "kd": "damping", "stamp": "header.stamp",
        "meas_stamp": "header.meas_stamp", "frame_id": "header.frame_id", "sequence": "header.sequence",
    }
    spec = {
        "fields": fields,
        "units": {"position": "deg", "velocity": "rad/s", "kp": "Nm/rad",
                  "kd": "Nm/(deg/s)", "effort": "Nm"},
    }
    manifest = SimpleNamespace(
        document={
            "capabilities": {"command_modes": [POSITION_PD, EFFORT]},
            "io": {"joint_state": {"fields": fields}, "joint_command": spec},
            "joints": {"canonical_order": ["a", "b"], "vendor_map": {"a": "A", "b": "B"},
                       "state_space": "joint", "command_space": "joint", "transmission_plugin": "identity"},
        },
        calibration={"schema": CALIBRATION_SCHEMA, "device_id": "demo", "joints": {
            "a": {"direction": 1, "zero_rad": 0.1}, "b": {"direction": -1, "zero_rad": -0.125},
        }},
        permits_sensor_coordinates=lambda _: False, effort_mode="feedforward",
    )
    state = {"header": {"meas_stamp": {"sec": 9, "nanosec": 500}, "frame_id": "arm"},
             "joints": [{"name": "B"}, {"name": "A"}]}

    def direct(header, joints):
        # Requiring both arguments prevents a silent dictionary fallback.
        assert "joints" not in header
        return convert(header, joints)

    pd = (PositionPd(.1, .5, 10., .5, -.2, -5, 5), PositionPd(.25, -.5, 20., .8, .2, -5, 5))
    for mode, targets, effort_mode in (
        (POSITION_PD, pd, "feedforward"), (POSITION_PD, pd, "zero"),
        (EFFORT, (Effort(.7), Effort(-1.2)), "feedforward"),
    ):
        manifest.effort_mode = effort_mode
        encoder = CommandEncoder(manifest)
        for seq in (1, 2):
            stamp = {"sec": 10, "nanosec": seq}
            frame = CommandFrame("demo", 1, "s", "omo", "test", seq, 1., CONTROL, mode,
                                 tuple(zip(("a", "b"), targets, strict=True)))
            expected = convert(encoder(frame, joint_state=state, stamp=stamp, sequence=seq))
            actual = encoder.prepare_checked(frame, joint_state=state, stamp=stamp, prepare=direct)
            assert actual == expected, (actual, expected)
            state["joints"].reverse()


def test_direct_command_uses_same_mapping_and_updates_header():
    import pytest

    native = pytest.importorskip("omo._native")

    def convert(values, joints=None):
        if joints is None:
            return values
        return {**values, **native.joint_command(*joints)}

    _exercise(convert)


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("conversion tests require Python assertions")
    sys.path.insert(0, sys.argv[1])
    from omo import _ros_native

    def compare(*args):
        result = _ros_native.check_message(sys.argv[2], *args)
        if len(args) == 2:
            header, (plan, mapping, targets, state) = args
            if len(plan[-1]) == 7:
                # The direct ROS encoder must not attempt to read unused fields.
                used = 5 if plan[5] else 4
                attrs = plan[-1][:used] + ("unused",) * (7 - used)
                recipe = ((*plan[:-1], attrs), mapping, targets, state)
                assert _ros_native.check_message(sys.argv[2], header, recipe) == result
        return result

    _exercise(compare)
    print("Flat joint command matches dictionary conversion")
