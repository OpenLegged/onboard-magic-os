"""Exercise the native sender against the portable encoder, without ROS or hardware."""

import copy
from collections import OrderedDict
from dataclasses import replace

import pytest

from omo._errors import AdapterError
from omo.adapter import validate_manifest
from omo.contract import EFFORT
from omo.real import commands
from tests.omo.conftest import control, pd
from tests.omo.test_real_commands import arm as arm

pytestmark = pytest.mark.skipif(
    not hasattr(commands.native, "joint_command"), reason="build the OMO native extension",
)


def encoders(manifest, frame, monkeypatch):
    def prepare():
        encoder = commands.CommandEncoder(manifest)
        encoder.prepare(frame.target_id, frame.mode)
        return encoder

    with monkeypatch.context() as portable:
        portable.setattr(commands, "native", None)
        reference = prepare()
    return reference, prepare()


@pytest.mark.parametrize("layout", ["rows", "nested", "arrays"])
@pytest.mark.parametrize("mode", ["feedforward", "zero", "effort", "sensor"])
def test_native_command_matches_fresh_python_frames(arm, monkeypatch, layout, mode):
    frame = arm.frame
    fields = arm.spec["fields"]
    if mode == "effort":
        frame = control(mode=EFFORT, target_id="demo")
    elif mode == "sensor":
        arm.doc["calibration"] = None
        frame = replace(frame, targets=(("joint0", pd(1, tau_ff=1)), ("joint1", pd(-1))))
    else:
        arm.spec["effort_mode"] = mode
    arm.spec["units"].update(position="deg", kd="Nm/(deg/s)")
    order = arm.state["joints"]
    if layout == "nested":
        fields.update(items="command.rows", name="motor.label", effort="motor.tau", kp="pd.kp")
        arm.doc["io"]["joint_state"]["fields"].update(name="details.id")
        order[:] = [OrderedDict(details={"id": row["name"]}) for row in order]
    if layout == "arrays":
        del fields["items"]
        fields.update(name="cmd.labels", effort="cmd.tau", kp="cmd.p", kd="cmd.d")
        arm.doc["io"]["joint_state"]["fields"] = {"name": "sensors.labels"}
        order = ["B", "A"]
        arm.state["sensors"] = {"labels": order}
    manifest = validate_manifest(arm.doc)
    if mode == "sensor":
        manifest = manifest.for_live("demo", calibration=True)
        assert manifest.permits_sensor_coordinates("demo")
    reference, actual = encoders(manifest, frame, monkeypatch)
    first = None
    for tick in range(3):
        order.reverse()
        frame = replace(frame, targets=frame.targets[::-1])
        arm.args["sequence"] = tick
        arm.args["stamp"]["nanosec"] += 1
        arm.state["header"]["meas_stamp"]["nanosec"] += 1
        expected = reference(frame, **arm.args)
        with monkeypatch.context() as compiled:
            compiled.setattr(commands, "_names", lambda *_: pytest.fail("command used Python fallback"))
            result = actual(frame, **arm.args)
        assert result == expected
        if tick == 0:
            first, saved = result, copy.deepcopy(result)
        assert first == saved
        if mode == "sensor" and layout == "rows":
            assert type(next(row for row in result["joints"] if row["name"] == "A")["effort"]) is int


@pytest.mark.parametrize("bad", ["duplicate", "missing", "gains", "bounds", "precision", "overflow", "header"])
def test_native_rejection_preserves_diagnostics_and_does_not_poison_next_frame(arm, monkeypatch, bad):
    arm.spec["units"].update(position="deg")
    reference, actual = encoders(validate_manifest(arm.doc), arm.frame, monkeypatch)
    frame, args = arm.frame, copy.deepcopy(arm.args)
    if bad == "duplicate":
        args["joint_state"]["joints"][1]["name"] = "B"
    elif bad == "missing":
        del args["joint_state"]["joints"][1]["name"]
    elif bad == "header":
        args["sequence"] = 2**32
    else:
        invalid = {
            "gains": pd(kp=-1),
            "bounds": pd(tau_min=3, tau_max=2),
            "precision": pd(tau_min=2**53 + 1, tau_max=2**53),
            "overflow": pd(1e308),
        }[bad]
        frame = replace(frame, targets=(frame.targets[0], ("joint1", invalid)))
    errors = []
    for encode in (reference, actual):
        with pytest.raises(AdapterError) as exc:
            encode(frame, **args)
        errors.append(str(exc.value))
    assert errors[0] == errors[1]
    assert actual(arm.frame, **arm.args) == reference(arm.frame, **arm.args)
