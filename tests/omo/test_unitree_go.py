"""Independent Go2 protocol vectors. No ROS, hardware or SDK required."""
from __future__ import annotations

from copy import deepcopy

import pytest

from omo.encoders.unitree_go import ENCODERS

LOWCMD = ENCODERS["lowcmd.v1"]
FIELDS = dict(items="motor_cmd", position="q", velocity="dq", effort="tau", kp="kp", kd="kd")
JOINTS = [f"joint_{i}" for i in range(12)]
SI = dict(position="rad", velocity="rad/s", effort="Nm", kp="Nm/rad", kd="Nm/(rad/s)")
HEADER = dict(head=[254, 239], level_flag=255, gpio=0)
CONSTANTS = dict(packet=HEADER, joints={"mode": 1})
STOP = dict(q=2146000000., dq=16000., tau=0., kp=0., kd=0.)


def _binding(**overrides):
    spec = dict(type="unitree_go/msg/LowCmd", fields=FIELDS, joints=JOINTS,
                constants=CONSTANTS, unused=list(range(12, 20)))
    return {**spec, **overrides}


def _packet(moving=False):
    rows = []
    for i in range(12):
        if moving:
            rows.append(dict(mode=1, q=(i - 6) / 10, dq=-(i + 1) / 20, tau=(i % 3 - 1) / 7,
                             kp=25. + i, kd=.7 + i / 100))
        else:
            rows.append(dict(mode=1, q=0., dq=0., tau=0., kp=0., kd=0.))
    rows.extend(dict(mode=1, **STOP) for _ in range(8))
    return dict(head=[254, 239], level_flag=255, gpio=0, motor_cmd=rows)


def test_lowcmd_defaults_and_explicit_routes():
    assert LOWCMD.message_type == "unitree_go/msg/LowCmd"
    assert LOWCMD.fields == {
        "head": {"constant": [254, 239]},
        "level_flag": {"constant": 255},
        "gpio": {"constant": 0},
        "joints": {**FIELDS, "mode": {"constant": 1}},
    }
    assert LOWCMD.unused == dict(mode=1, **STOP)
    LOWCMD.validate((_binding(),))
    LOWCMD.validate((_binding(selectors=[{"index": i} for i in range(12)], units=SI),))


@pytest.mark.parametrize("overrides", [
    {"type": "unitree_hg/msg/LowCmd"},
    {"joints": JOINTS[:-1]},
    {"joints": JOINTS[:-1] + JOINTS[:1]},
    {"selectors": [{"id": i} for i in range(12)]},
    {"selectors": [{"index": i} for i in reversed(range(12))]},
    {"fields": {**FIELDS, "sequence": "sn"}},
    {"fields": {**FIELDS, "position": "dq"}},
    {"fields": {k: v for k, v in FIELDS.items() if k != "effort"}},
    {"units": {**SI, "position": "deg"}},
])
def test_reject_incompatible_binding(overrides):
    with pytest.raises(ValueError, match="Go2 LowCmd"):
        LOWCMD.validate((_binding(**overrides),))


def test_lowcmd_owns_whole_topic():
    with pytest.raises(ValueError, match="single output binding"):
        LOWCMD.validate((_binding(), _binding()))


@pytest.mark.parametrize("constants", [
    {},
    {**CONSTANTS, "extra": {}},
    {**CONSTANTS, "joints": {"mode": 0}},
    {**CONSTANTS, "joints": {"mode": True}},
    {**CONSTANTS, "joints": {"mode": 1.}},
    {**CONSTANTS, "joints": {"mode": 1, "reserve": 0}},
    {**CONSTANTS, "packet": {**HEADER, "head": [254., 239]}},
    {**CONSTANTS, "packet": {**HEADER, "level_flag": 255.}},
    {**CONSTANTS, "packet": {**HEADER, "gpio": False}},
    {**CONSTANTS, "packet": {**HEADER, "crc": 42}},
    {**CONSTANTS, "packet": {**HEADER, "bms_cmd.off": 1}},
])
def test_reject_modified_or_extra_constants(constants):
    with pytest.raises(ValueError, match="built-in constants"):
        LOWCMD.validate((_binding(constants=constants),))


@pytest.mark.parametrize("unused", [
    None, [], list(range(12, 19)), list(range(11, 20)), list(range(11, 19)),
    [12, *range(12, 19)], [12., *range(13, 20)],
])
def test_unused_motors_must_be_declared_exactly_once(unused):
    spec = _binding(unused=unused)
    if unused is None:
        del spec["unused"]
    with pytest.raises(ValueError, match="explicit unused motor indices"):
        LOWCMD.validate((spec,))


# Known answers from unitreerobotics/unitree_sdk2_python@814556d15970dd2ecf1c9984e845ca02ab07e206
# unitree_sdk2py/utils/crc.py, CRC.__PackLowCmd and CRC._crc_py with other ROS fields zero.
@pytest.mark.parametrize(("moving", "expected"), [(False, 0x90D4C714), (True, 0x74107060)])
def test_lowcmd_sdk2_checksum(moving, expected):
    packet = _packet(moving)
    before = deepcopy(packet)
    LOWCMD.encode(packet)
    assert packet == {**before, "crc": expected}


@pytest.mark.parametrize("change", [
    {"head": [239, 254]}, {"level_flag": 255.}, {"gpio": False},
    {"reserve": 1}, {"motor_cmd": _packet()["motor_cmd"][:12]},
])
def test_reject_incompatible_packet(change):
    with pytest.raises(ValueError, match="Go2 LowCmd"):
        LOWCMD.encode({**_packet(), **change})


@pytest.mark.parametrize(("index", "change"), [
    (0, {"mode": True}), (0, {"reserve": [1, 2, 3]}), (1, {"q": float("nan")}),
    (2, {"dq": float("inf")}), (3, {"tau": 1e40}), (4, {"kd": -1.}),
    (5, {"kp": False}), (12, {"q": 0.}), (19, {"tau": .01}),
])
def test_reject_invalid_motor_before_checksum(index, change):
    packet = _packet()
    packet["motor_cmd"][index].update(change)
    with pytest.raises(ValueError, match=rf"motor_cmd\[{index}\]"):
        LOWCMD.encode(packet)
    assert "crc" not in packet
