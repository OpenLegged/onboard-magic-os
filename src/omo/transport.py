"""The first transport encoding: the contract as JSON on ``std_msgs/String``.

Chosen on 2026-12-10 so the ROS 2 node shells could start without a message
package. It is meant to be replaced by ``omo_msgs`` once the interface
settles. The host and the adapters only know the contract's dataclasses, so
that replacement is this module and nothing else — keep it that way: nothing
else may parse or build this JSON.

Rules. Standard JSON only, so a float that is not finite travels as ``null``
and is refused or reported where it arrives. A ``null`` expiry means "no
expiry" and is read as that only for a stop frame. Decoding never raises for
what arrives on a stream: a frame it cannot understand becomes what the gate
refuses, a state becomes one with an invalid input, a receipt or a reset
request becomes nothing. Only an adapter's description, which arrives once,
raises.
"""

from __future__ import annotations

import json
import math

from ._errors import AdapterError
from .contract import (
    POSITION_PD,
    STOP,
    Actuation,
    AdapterInfo,
    CommandFrame,
    Effort,
    ImuSample,
    InputStatus,
    JointSample,
    PositionPd,
    Receipt,
    RobotState,
)

#: The input a host finds invalid in a state that could not be read.
UNREADABLE = "state"

_PD_FIELDS = tuple(PositionPd.__dataclass_fields__)
_EFFORT_FIELDS = tuple(Effort.__dataclass_fields__)
_VECTORS = (("orientation", 4), ("angular_velocity", 3), ("linear_acceleration", 3))


# -- adapter -> host ----------------------------------------------------------


def encode_info(info: AdapterInfo) -> str:
    return _dump(
        {
            "target_id": info.target_id,
            "joints": list(info.joints),
            "actuation": {
                name: {"actuator": entry.actuator, "qpos": entry.qpos, "dof": entry.dof}
                for name, entry in info.actuation.items()
            },
        }
    )


def encode_state(state: RobotState) -> str:
    return _dump(
        {
            "target_id": state.target_id,
            "generation": state.generation,
            "sequence": state.sequence,
            "stamp": _number(state.stamp),
            "status": state.status,
            "reason": state.reason,
            "joints": [
                {
                    "name": item.name,
                    "position": _number(item.position),
                    "velocity": _number(item.velocity),
                    "effort": _number(item.effort),
                }
                for item in state.joints
            ],
            "inputs": [{"name": item.name, "valid": item.valid} for item in state.inputs],
            "imu": _imu(state.imu),
        }
    )


def encode_receipt(receipt: Receipt) -> str:
    return _dump(
        {
            "accepted": receipt.accepted,
            "sequence": receipt.sequence,
            "reason": receipt.reason,
            "stamp": _number(receipt.stamp),
        }
    )


def decode_info(text: str) -> AdapterInfo:
    """The adapter's description. Raises :class:`AdapterError` naming the
    field that is not understood: nothing can be driven without it."""
    document = _object(text)
    target_id = document.get("target_id")
    joints = document.get("joints")
    actuation = document.get("actuation")
    problem = None
    entries: dict[str, Actuation] = {}
    if not _text(target_id):
        problem = "target_id"
    elif not (
        isinstance(joints, list)
        and joints
        and all(_text(name) for name in joints)
        and len(set(joints)) == len(joints)
    ):
        problem = "joints"
    elif not isinstance(actuation, dict) or set(actuation) != set(joints):
        problem = "actuation"
    else:
        for name in joints:
            entry = actuation[name]
            if not (
                isinstance(entry, dict)
                and all(_count(entry.get(field)) for field in ("actuator", "qpos", "dof"))
            ):
                problem = f"actuation[{name!r}]"
                break
            entries[name] = Actuation(entry["actuator"], entry["qpos"], entry["dof"])
        if problem is None and len({entry.actuator for entry in entries.values()}) != len(entries):
            problem = "actuation: two joints share one actuator"
    if problem is not None:
        raise AdapterError(f"the adapter's description is not understood: {problem}")
    return AdapterInfo(target_id, tuple(joints), entries)


def decode_state(text: str) -> RobotState:
    """The latest state. Whatever in it is not understood — a missing field,
    a number that is not finite — leaves the rest readable and adds one
    invalid input, so the host stops instead of computing on a guess."""
    document = _object(text)
    bad = not document
    target_id = document.get("target_id")
    if not _text(target_id):
        target_id, bad = "", True
    counts = []
    for field in ("generation", "sequence"):
        value = document.get(field)
        if not _count(value):
            value, bad = 0, True
        counts.append(value)
    stamp = _number(document.get("stamp"))
    if stamp is None:
        stamp, bad = 0.0, True
    status = document.get("status")
    if not _text(status):
        status, bad = "", True
    reason = document.get("reason")
    if reason is not None and not isinstance(reason, str):
        reason, bad = None, True
    items = document.get("joints")
    if not isinstance(items, list):
        items, bad = [], True
    joints = []
    for item in items:
        sample = _joint_sample(item)
        if sample is None:
            bad = True
        else:
            joints.append(sample)
    items = document.get("inputs")
    if not isinstance(items, list):
        items, bad = [], True
    inputs = []
    for item in items:
        if isinstance(item, dict) and _text(item.get("name")) and isinstance(item.get("valid"), bool):
            inputs.append(InputStatus(item["name"], item["valid"]))
        else:
            bad = True
    imu = _imu_sample(document.get("imu"))
    if document.get("imu") is not None and imu is None:
        bad = True
    if bad:
        inputs.append(InputStatus(UNREADABLE, False))
    return RobotState(
        target_id, counts[0], counts[1], float(stamp), status,
        tuple(joints), tuple(inputs), imu, reason,
    )


def decode_receipt(text: str) -> Receipt | None:
    """``None`` when the receipt is not understood."""
    document = _object(text)
    sequence = document.get("sequence")
    reason = document.get("reason")
    if (
        not document
        or not isinstance(document.get("accepted"), bool)
        or (sequence is not None and not _count(sequence))
        or (reason is not None and not isinstance(reason, str))
        or _number(document.get("stamp")) is None
    ):
        return None
    return Receipt(document["accepted"], sequence, reason, float(document["stamp"]))


# -- host -> adapter ----------------------------------------------------------


def encode_frame(frame: CommandFrame) -> str:
    targets = []
    for name, target in frame.targets:
        if isinstance(target, Effort):
            body = {field: _number(getattr(target, field)) for field in _EFFORT_FIELDS}
        else:
            body = {field: _number(getattr(target, field)) for field in _PD_FIELDS}
        targets.append([name, body])
    return _dump(
        {
            "target_id": frame.target_id,
            "generation": frame.generation,
            "session": frame.session,
            "controller": frame.controller,
            "task": frame.task,
            "sequence": frame.sequence,
            "expires_at": _number(frame.expires_at),
            "kind": frame.kind,
            "mode": frame.mode,
            "targets": targets,
        }
    )


def encode_reset(generation: int) -> str:
    return _dump({"generation": generation})


def decode_frame(text: str):
    """One command frame, built as far as the text allows. What is missing or
    wrong stays missing or wrong in the object, and the gate names it."""
    document = _object(text)
    if not document:
        return text
    kind = document.get("kind")
    expires_at = document.get("expires_at")
    if expires_at is None and kind == STOP:
        expires_at = math.inf
    mode = document.get("mode")
    return CommandFrame(
        target_id=document.get("target_id"),
        generation=document.get("generation"),
        session=document.get("session"),
        controller=document.get("controller"),
        task=document.get("task"),
        sequence=document.get("sequence"),
        expires_at=expires_at,
        kind=kind,
        mode=mode,
        targets=_targets(document.get("targets"), mode),
    )


def decode_reset(text: str) -> int | None:
    """The generation the request was sent for, or ``None`` when it is not
    understood."""
    document = _object(text)
    generation = document.get("generation")
    return generation if len(document) == 1 and _count(generation) else None


# -- internals ----------------------------------------------------------------


def _targets(value, mode):
    if not isinstance(value, list):
        return value
    targets = []
    for item in value:
        target = _target(item, mode)
        targets.append(target if target is not None else item)
    return tuple(targets)


def _target(item, mode):
    """``(name, target)`` for a well-shaped entry, else ``None``."""
    if not (isinstance(item, list) and len(item) == 2 and _text(item[0]) and isinstance(item[1], dict)):
        return None
    if mode == POSITION_PD:
        fields, build = _PD_FIELDS, PositionPd
    elif mode == "effort":
        fields, build = _EFFORT_FIELDS, Effort
    else:
        return None
    if set(item[1]) != set(fields):
        return None
    return (item[0], build(**{field: item[1][field] for field in fields}))


def _joint_sample(item) -> JointSample | None:
    if not (isinstance(item, dict) and _text(item.get("name"))):
        return None
    values = [_number(item.get(field)) for field in ("position", "velocity", "effort")]
    if any(value is None for value in values):
        return None
    return JointSample(item["name"], float(values[0]), float(values[1]), float(values[2]))


def _imu(sample: ImuSample | None) -> dict | None:
    """An IMU sample as JSON, or ``None`` for no sample."""
    if sample is None:
        return None
    return {
        "orientation": [_number(value) for value in sample.orientation],
        "angular_velocity": [_number(value) for value in sample.angular_velocity],
        "linear_acceleration": [_number(value) for value in sample.linear_acceleration],
    }


def _imu_sample(item) -> ImuSample | None:
    """``None`` when ``item`` is not a readable IMU sample."""
    if not isinstance(item, dict):
        return None
    vectors = []
    for field, size in _VECTORS:
        vector = item.get(field)
        if not (isinstance(vector, list) and len(vector) == size):
            return None
        if any(_number(value) is None for value in vector):
            return None
        vectors.append(tuple(float(value) for value in vector))
    return ImuSample(*vectors)


def _dump(document: dict) -> str:
    return json.dumps(document, allow_nan=False, separators=(",", ":"))


def _object(text) -> dict:
    """The JSON object in ``text``; ``{}`` when the text is not one."""
    try:
        value = json.loads(text, parse_constant=_reject)
    except (TypeError, ValueError, RecursionError):
        return {}
    return value if isinstance(value, dict) else {}


def _reject(token: str):
    """``NaN`` and ``Infinity`` are not JSON."""
    raise ValueError(f"{token} is not JSON")


def _text(value) -> bool:
    return isinstance(value, str) and value != ""


def _count(value) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _number(value):
    """A finite number as it is; ``None`` for anything else, which is also
    what JSON cannot carry."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        finite = math.isfinite(value)
    except OverflowError:  # an integer with more digits than a float has
        finite = False
    return value if finite else None
