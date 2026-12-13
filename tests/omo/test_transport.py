"""The JSON transport: every message comes back exactly as it went, and what
cannot be understood arrives as something the gate or the host refuses."""
import dataclasses
import json
import math

import pytest

from omo import transport
from omo._errors import AdapterError
from omo.contract import (
    ACTIVE,
    EFFORT,
    MODES,
    Actuation,
    AdapterInfo,
    Effort,
    Gate,
    ImuSample,
    InputStatus,
    JointLimits,
    JointSample,
    Range,
    Receipt,
    RobotState,
    check_frame,
)
from omo.transport import UNREADABLE
from tests.omo.conftest import control, pd, stop

INFO = AdapterInfo(
    "sim", ("joint0", "joint1"), {"joint0": Actuation(0, 0, 0), "joint1": Actuation(1, 1, 1)}
)


def state(**changes) -> RobotState:
    return dataclasses.replace(
        RobotState(
            "sim", 2, 7, 0.14, ACTIVE,
            (
                JointSample("joint0", 0.1, -0.25, 3.5),
                JointSample("joint1", -0.3, 0.0, -1.25),
            ),
            (InputStatus("joint_state", True), InputStatus("imu", True)),
            ImuSample((1.0, 0.0, 0.0, 0.0), (0.01, -0.02, 0.03), (0.0, 0.1, 9.81)),
        ),
        **changes,
    )


def gate() -> Gate:
    return Gate("sim", 1, MODES, {"joint0": JointLimits(), "joint1": JointLimits()})


AWKWARD = (0.1 + 0.2, 1e-300, -3.7258293e15, 5e-324, -0.0)


@pytest.mark.parametrize("value", AWKWARD)
def test_a_float_crosses_exactly(value):
    frame = control(targets=(
        ("joint0", pd(q_des=value, kp=value + 1, tau_min=value, tau_max=-value)),
        ("joint1", pd(dq_des=value, kd=value + 1, tau_ff=value)),
    ))
    assert transport.decode_frame(transport.encode_frame(frame)) == frame
    effort = control(mode=EFFORT, targets=(("joint0", Effort(tau=value)), ("joint1", Effort(tau=-value))))
    assert transport.decode_frame(transport.encode_frame(effort)) == effort


def test_every_message_comes_back_as_it_went():
    assert transport.decode_info(transport.encode_info(INFO)) == INFO
    for sample in (state(), state(imu=None, reason="command 3 expired at 0.5 s")):
        assert transport.decode_state(transport.encode_state(sample)) == sample
    for receipt in (
        Receipt(True, 4, None, 0.08),
        Receipt(False, None, "frame: not a CommandFrame", 0.0),
        Receipt(False, 4, "expired at 0.04 s; the adapter clock reads 0.04 s", 0.04),
    ):
        assert transport.decode_receipt(transport.encode_receipt(receipt)) == receipt
    frame = control(targets=(("joint0", pd(q_des=0.3)), ("joint1", pd(q_des=-0.2, kp=20.0, kd=0.8))))
    assert transport.decode_frame(transport.encode_frame(frame)) == frame
    assert transport.decode_frame(transport.encode_frame(control(mode=EFFORT))) == control(mode=EFFORT)
    assert transport.decode_reset(transport.encode_reset(5)) == 5


def test_v2_preserves_capabilities_full_state_and_stop_binding():
    info = dataclasses.replace(
        INFO, protocol=2, control_period=0.02, timestep=0.005, modes=MODES,
        limits={"joint0": JointLimits(effort=Range(-2, 3)), "joint1": JointLimits()},
    )
    assert transport.decode_info(transport.encode_info(info)) == info
    sample = state(session="s1", qpos=(0.1, -0.3), qvel=(-0.25, 0.0))
    assert transport.decode_state(transport.encode_state(sample)) == sample
    answer = Receipt(True, 1, None, 0.02, "sim", 1, "s1", "stop")
    receipt = transport.decode_receipt(transport.encode_receipt(answer))
    assert receipt == answer
    assert receipt.answers(stop(1))
    assert not receipt.answers(control(1))
    malformed = json.loads(transport.encode_info(info))
    malformed["limits"]["joint0"]["effort"]["high"] = -3
    with pytest.raises(AdapterError, match="effort limits"):
        transport.decode_info(json.dumps(malformed))


def test_refusing_a_malformed_frame_cannot_crash_the_receipt_encoder():
    refusal = Receipt(False, math.inf, "bad frame", 0.0, "sim", math.inf, "s1", "control")
    text = transport.encode_receipt(refusal)
    assert transport.decode_receipt(text) == Receipt(False, None, "bad frame", 0.0)


def test_the_wire_is_standard_json():
    for text in (
        transport.encode_frame(control()),
        transport.encode_frame(stop()),
        transport.encode_state(state()),
        transport.encode_info(INFO),
        transport.encode_receipt(Receipt(True, 1, None, 0.0)),
    ):
        json.loads(text, parse_constant=_fail)  # no NaN, no Infinity
    document = json.loads(transport.encode_frame(stop()))
    assert document["expires_at"] is None  # "no expiry" on the wire
    assert (document["mode"], document["targets"]) == ("", [])


def test_a_stop_frame_needs_no_expiry_and_a_control_frame_does():
    received = transport.decode_frame(transport.encode_frame(stop(sequence=3)))
    assert received.expires_at == math.inf
    assert check_frame(received, gate(), now=1000.0) is None

    forever = control(expires_at=math.inf)
    received = transport.decode_frame(transport.encode_frame(forever))
    assert received.expires_at is None
    assert check_frame(received, gate(), now=0.0) == "frame.expires_at: must be a number of seconds"


def test_a_sound_frame_passes_the_gate_as_it_arrives():
    received = transport.decode_frame(transport.encode_frame(control()))
    assert check_frame(received, gate(), now=0.0) is None


def test_a_number_that_is_not_finite_travels_as_null_and_is_refused():
    broken = control(targets=(
        ("joint0", pd(q_des=float("nan"))),
        ("joint1", pd(tau_min=float("-inf"))),
    ))
    text = transport.encode_frame(broken)
    assert "NaN" not in text and "null" in text
    received = transport.decode_frame(text)
    assert check_frame(received, gate(), now=0.0) == "joint 'joint0': q_des must be a finite number"


@pytest.mark.parametrize("text", [
    "",
    "stop",
    "[1, 2]",
    "{",
    '{"kind": NaN}',
    '{"kind": "stop", "expires_at": Infinity}',
    "[" * 200000 + "]" * 200000,
])
def test_what_is_not_a_json_object_is_refused_by_the_gate(text):
    received = transport.decode_frame(text)
    assert check_frame(received, gate(), now=0.0) == "frame: not a CommandFrame"


def frame_document(**changes) -> str:
    document = json.loads(transport.encode_frame(control()))
    document.update(changes)
    return json.dumps(document)


PD = dict(q_des=0.0, dq_des=0.0, kp=10.0, kd=0.5, tau_ff=0.0, tau_min=-5.0, tau_max=5.0)

# An integer JSON carries and a float cannot hold.
HUGE = 10**400


@pytest.mark.parametrize(("changes", "reason"), [
    ({"sequence": "1"}, "frame.sequence: must be a non-negative integer"),
    ({"sequence": 1.0}, "frame.sequence: must be a non-negative integer"),
    ({"sequence": True}, "frame.sequence: must be a non-negative integer"),
    ({"generation": -1}, "frame.generation: must be a non-negative integer"),
    ({"session": ""}, "frame.session: must be a non-empty string"),
    ({"kind": "halt"}, "frame.kind: 'halt' is not one of control, stop"),
    ({"mode": "velocity"}, "frame.mode: 'velocity' is not one of effort, position_pd, mujoco_ctrl, botlab"),
    ({"targets": []}, "frame.targets: must be a non-empty list of (joint name, target)"),
    ({"targets": [["joint0"]]},
     "frame.targets: each entry is a (joint name, target) pair"),
    ({"targets": [["joint0", [0.0, 0.0, 10.0, 0.5, 0.0, -5.0, 5.0]]]},
     "joint 'joint0': position_pd frames carry PositionPd targets"),
    ({"targets": [["joint0", dict(PD, extra=1.0)]]},
     "joint 'joint0': position_pd frames carry PositionPd targets"),
    ({"targets": [["joint0", dict(PD, q_des="0.2")]]},
     "joint 'joint0': q_des must be a finite number"),
    ({"targets": [["joint0", dict(PD, q_des=HUGE)]]},
     "joint 'joint0': q_des must be a finite number"),
    ({"expires_at": HUGE}, "frame.expires_at: must be a number of seconds"),
])
def test_a_field_that_is_not_what_it_should_be_is_named_by_the_gate(changes, reason):
    received = transport.decode_frame(frame_document(**changes))
    assert check_frame(received, gate(), now=0.0) == reason


def document(**changes) -> str:
    document_ = json.loads(transport.encode_state(state()))
    document_.update(changes)
    return json.dumps(document_)


UNREADABLE_STATES = [
    document(stamp=None),
    document(stamp=HUGE),
    document(status=None),
    document(sequence=1.5),
    document(session=""),
    document(qpos=[0, 0]),
    document(qpos=[0, None], qvel=[0, 0]),
    document(joints=[{"name": "joint0", "position": None, "velocity": 0.0, "effort": 0.0}]),
    document(joints="joint0"),
    document(joints=None),
    document(inputs=[{"name": "joint_state", "valid": 1}]),
    document(imu={"orientation": [1, 0, 0, 0], "angular_velocity": [0, 0, 0]}),
    "not json",
    "[]",
]


@pytest.mark.parametrize("text", UNREADABLE_STATES)
def test_a_state_that_cannot_be_read_carries_an_invalid_input(text):
    received = transport.decode_state(text)  # never raises
    assert received.inputs[-1] == InputStatus(UNREADABLE, False)


@pytest.mark.parametrize("bad", [True, None, "3", HUGE, "overflow"])
@pytest.mark.parametrize("field", ["qpos", "qvel", "ctrl"])
def test_long_simulation_vectors_reject_non_numeric_or_unrepresentable_elements(field, bad):
    row = [0.0, 1] * 11
    broken = [*row[:-1], bad]
    values = {name: broken if name == field else row for name in ("qpos", "qvel", "ctrl")}
    ctrl = values.pop("ctrl")
    text = document(**values, sim_data={"ctrl": ctrl}).replace('"overflow"', '1e400')
    assert transport.decode_state(text).inputs[-1] == InputStatus(UNREADABLE, False)


def test_long_mixed_numeric_vectors_are_still_read_as_floats():
    row = [1, -0.5] * 11
    text = document(qpos=row, qvel=row, sim_data={"ctrl": row})
    received = transport.decode_state(text)
    assert all(item.valid for item in received.inputs)
    for values in (received.qpos, received.qvel, received.sim_data["ctrl"]):
        assert values == tuple(row) and all(type(x) is float for x in values)


def test_the_rest_of_a_partly_unreadable_state_stays_readable():
    received = transport.decode_state(document(stamp=None))
    assert (received.stamp, received.status, received.imu) == (0.0, ACTIVE, state().imu)
    assert [item.name for item in received.joints] == ["joint0", "joint1"]
    assert received.inputs == (
        InputStatus("joint_state", True), InputStatus("imu", True), InputStatus(UNREADABLE, False),
    )


def test_an_input_the_adapter_reported_invalid_is_named_before_the_unreadable_one():
    received = transport.decode_state(document(inputs=[{"name": "imu", "valid": False}]))
    assert received.inputs == (InputStatus("imu", False),)


def test_a_field_that_is_new_is_ignored():
    text = document(temperature=30)
    assert transport.decode_state(text) == state()


NOT_UNDERSTOOD = "the adapter's description is not understood"


@pytest.mark.parametrize("text", [
    "",
    "[]",
    json.dumps({"target_id": "sim", "joints": ["joint0"]}),
    json.dumps({"target_id": "sim", "joints": [], "actuation": {}}),
    json.dumps({"target_id": "sim", "joints": ["joint0", "joint0"], "actuation": {}}),
    json.dumps({"target_id": "", "joints": ["joint0"], "actuation": {"joint0": {}}}),
    json.dumps({"target_id": "sim", "joints": ["joint0"], "actuation": {"joint1": {}}}),
    json.dumps({"target_id": "sim", "joints": ["joint0"], "actuation": {"joint0": {"actuator": "0"}}}),
    json.dumps({
        "target_id": "sim", "joints": ["joint0", "joint1"],
        "actuation": {"joint0": {"actuator": 0, "qpos": 0, "dof": 0},
                      "joint1": {"actuator": 0, "qpos": 1, "dof": 1}},
    }),
])
def test_a_description_that_is_not_understood_cannot_be_driven(text):
    with pytest.raises(AdapterError, match=NOT_UNDERSTOOD):
        transport.decode_info(text)


@pytest.mark.parametrize("text", [
    "", "[]", "{}", '{"accepted": 1}', '{"accepted": true, "sequence": 1.5}',
    '{"accepted": true, "stamp": NaN}',
    '{"accepted": true, "reason": null, "stamp": 1' + "0" * 400 + "}",
    '{"accepted": true, "reason": 3}',
])
def test_a_receipt_that_is_not_understood_is_no_receipt(text):
    assert transport.decode_receipt(text) is None


@pytest.mark.parametrize("text", ["", "{}", '{"generation": -1}', '{"generation": 1, "more": 2}'])
def test_a_reset_request_that_is_not_understood_is_no_request(text):
    assert transport.decode_reset(text) is None


def _fail(token: str):
    raise AssertionError(f"{token} is not JSON")
