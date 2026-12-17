"""Compare direct and dictionary conversion in memory. No ROS node or publisher."""

import sys


def _exercise(convert):
    from botlab._compat import zip
    from omo.adapter import CALIBRATION_SCHEMA, Manifest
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
    manifest = Manifest(
        path=None, pending=(),
        document={
            "calibration": {"schema": CALIBRATION_SCHEMA, "device_id": "demo", "joints": {
                "a": {"direction": 1, "zero_rad": 0.1}, "b": {"direction": -1, "zero_rad": -0.125},
            }},
            "io": {"joint_state": {"fields": fields}, "joint_command": spec},
            "joints": {"canonical_order": ["a", "b"], "vendor_map": {"a": "A", "b": "B"},
                       "state_space": "joint", "command_space": "joint", "transmission_plugin": "identity"},
        },
    )
    state = {"header": {"meas_stamp": {"sec": 9, "nanosec": 500}, "frame_id": "arm"},
             "joints": [{"name": "B"}, {"name": "A"}]}

    def direct(header, joints):
        # Requiring both arguments prevents a silent dictionary fallback.
        assert "joints" not in header
        return convert(header, joints)

    pd = (PositionPd(.1, .5, 10., .5, -.2, -5, 5), PositionPd(.25, -.5, 20., .8, .2, -5, 5))
    units = spec["units"]
    full = tuple(units)
    without_gains = ("position", "velocity", "effort")
    for columns, effort_mode in (
        (full, "feedforward"), (full, "zero"), (("effort",), "feedforward"),
        (without_gains, "feedforward"), (without_gains, "zero"),
        (("velocity", "kd"), "feedforward"),
    ):
        mode, targets = (EFFORT, (Effort(.7), Effort(-1.2))) if columns == ("effort",) else (POSITION_PD, pd)
        spec["fields"] = {k: v for k, v in fields.items() if k not in units or k in columns}
        spec["units"] = {k: units[k] for k in columns}
        spec["effort_mode"] = effort_mode
        assert manifest.controller_modes == (mode,)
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
    from botlab._compat import zip
    from omo import _ros_native

    def compare(*args):
        result = _ros_native.check_message(sys.argv[2], *args)
        if len(args) == 2:
            header, (plan, mapping, targets, state) = args
            if len(plan[7]) == 7:
                # The direct ROS encoder must not attempt to read unused fields.
                selected = set(plan[8])
                if not plan[5]:
                    selected.discard("effort")
                keys = ("position", "velocity", "kp", "kd", "effort", None, None)
                attrs = tuple(attr if key in selected else "unused" for key, attr in zip(keys, plan[7], strict=True))
                recipe = ((*plan[:7], attrs, plan[8]), mapping, targets, state)
                assert _ros_native.check_message(sys.argv[2], header, recipe) == result
        return result

    _exercise(compare)
    print("Flat joint command matches dictionary conversion")
