"""Rejected commands name their reason, and the next valid frame still encodes (portable encoder)."""
import copy
from dataclasses import replace

import pytest

from omo._errors import AdapterError
from omo.adapter.manifest import _validate_profile
from omo.real import commands
from tests.omo.conftest import pd
from tests.omo.test_real_commands import arm as arm  # noqa: F401

MESSAGES = {
    "duplicate": "missing, extra or duplicate vendor joints",
    "missing": "message missing field name",
    "gains": "B: invalid PD gains or torque bounds",
    "bounds": "B: invalid PD gains or torque bounds",
    "precision": "B: invalid PD gains or torque bounds",
    "overflow": "expected a finite number, got -inf",
    "header": "sequence must be an unsigned 32-bit integer",
}


@pytest.mark.parametrize("bad", ["duplicate", "missing", "gains", "bounds", "precision", "overflow", "header"])
def test_rejection_keeps_its_diagnostic_and_does_not_poison_the_next_frame(arm, bad):  # noqa: F811
    arm.spec["units"].update(position="deg")
    encoder = commands.CommandEncoder(_validate_profile(arm.doc))
    encoder.prepare(arm.frame.target_id, arm.frame.mode)
    good = encoder(arm.frame, **arm.args)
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
    with pytest.raises(AdapterError) as exc:
        encoder(frame, **args)
    assert str(exc.value) == MESSAGES[bad]
    assert encoder(arm.frame, **arm.args) == good
