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

import base64
import json
import math
from dataclasses import asdict

from botlab.compat import cache

from ._errors import AdapterError
from .contract import (
    _OUTPUT_KEYS,
    ACTIVE,
    BOTLAB,
    CONTROL,
    FAULT,
    IDLE,
    MUJOCO_CTRL,
    PROTOCOL,
    SIM_DATA_SHAPES,
    SIMULATION_INPUTS,
    STOP,
    STOPPED,
    TARGET_TYPES,
    WEB_PROTOCOL,
    Actuation,
    AdapterInfo,
    CommandFrame,
    ImuSample,
    InputStatus,
    JointLimits,
    JointSample,
    Range,
    Receipt,
    RobotState,
    _float_column,
)
from .hil_subscription import SCENE_NODES

#: The input a host finds invalid in a state that could not be read.
UNREADABLE = "state"

_VECTORS = (("orientation", 4), ("angular_velocity", 3), ("linear_acceleration", 3))


# -- adapter -> host ----------------------------------------------------------


def encode_info(info: AdapterInfo) -> str:
    if info.protocol == WEB_PROTOCOL:
        document = {
            "target_id": info.target_id, "protocol": info.protocol, "modes": list(info.modes),
            "control_period": info.control_period, "timestep": info.timestep, "dimensions": info.dimensions,
        }
        if info.wire is not None:
            document["wire"] = info.wire
        if info.protocol_minor is not None:
            document["protocol_minor"] = info.protocol_minor
        if info.clock_modes is not None:
            document["clock_modes"] = list(info.clock_modes)
        if info.default_clock_mode is not None:
            document["default_clock_mode"] = info.default_clock_mode
        if info.max_step_substeps is not None:
            document["max_step_substeps"] = info.max_step_substeps
        return _dump(document)
    return _dump(
        {
            "target_id": info.target_id,
            "joints": list(info.joints),
            "actuation": {
                name: {"actuator": entry.actuator, "qpos": entry.qpos, "dof": entry.dof}
                for name, entry in info.actuation.items()
            },
            **({
                "protocol": info.protocol,
                "control_period": info.control_period,
                "timestep": info.timestep,
                "modes": list(info.modes),
                **({"limits": {name: asdict(limit) for name, limit in info.limits.items()}}
                   if info.limits is not None else {}),
            } if info.protocol != 1 else {}),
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
            **({"paused": True} if state.paused else {}),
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
            **({
                "qpos": [_number(v) for v in state.qpos],
                "qvel": [_number(v) for v in state.qvel],
            } if state.qpos is not None and state.qvel is not None else {}),
            **({
                "sim_data": {name: [_number(v) for v in values] for name, values in state.sim_data.items()},
            } if state.sim_data is not None else {}),
            **({"controls": state.controls} if state.controls is not None else {}),
            **({"parameters": {name: _number(v) for name, v in state.parameters.items()}}
               if state.parameters is not None else {}),
            **({"sensors": {name: [base64.b64encode(raw).decode("ascii") for raw in slots]
                            for name, slots in state.sensors.items()}} if state.sensors is not None else {}),
            **({"session": state.session} if state.session is not None or state.qpos is not None else {}),
            **({"last_applied_command_seq": state.last_applied_command_seq}
               if state.last_applied_command_seq is not None else {}),
        }
    )


def encode_receipt(receipt: Receipt) -> str:
    # A rejection can refer to a malformed frame. Never re-serialize an
    # arbitrary JSON fragment (or e.g. a 1e400 exponent) as its identity.
    bound = _valid_binding(receipt.target_id, receipt.generation, receipt.session, receipt.kind)
    return _dump(
        {
            "accepted": receipt.accepted,
            "sequence": receipt.sequence if isinstance(receipt.sequence, int) else None,
            "reason": receipt.reason,
            "stamp": _number(receipt.stamp),
            **({
                "target_id": receipt.target_id,
                "generation": receipt.generation,
                "session": receipt.session,
                "kind": receipt.kind,
            } if bound else {}),
        }
    )


def _valid_binding(target_id, generation, session, kind):
    return _text(target_id) and _count(generation) and _text(session) and kind in (CONTROL, STOP)


def _limits(value, joints) -> dict[str, JointLimits]:
    if not isinstance(value, dict) or set(value) != set(joints):
        raise AdapterError("adapter limits must name exactly the commanded joints")
    limits = {}
    for name, fields in value.items():
        if not isinstance(fields, dict) or set(fields) != set(JointLimits.__dataclass_fields__):
            raise AdapterError(f"invalid limits for joint {name!r}")
        ranges = {}
        for key, span in fields.items():
            if span is None:
                continue
            if (not isinstance(span, dict) or set(span) != {"low", "high"}
                    or any(_number(x) is None for x in span.values()) or span["low"] > span["high"]):
                raise AdapterError(f"invalid {key} limits for joint {name!r}")
            ranges[key] = Range(**span)
        limits[name] = JointLimits(**ranges)
    return limits


#: What a page's description is made of on this, its protocol.
_PAGE = frozenset({"target_id", "protocol", "modes", "control_period", "timestep", "dimensions"})
#: What a page running BotLab's binary wire adds to it: the wire it speaks and the camera encodings
#: it has and, with ``protocol_minor``, the clocks it can run on. This host commands in lockstep,
#: which needs none of them: they are checked, and read no further.
_PAGE_WIRE = frozenset({
    "wire", "camera_encodings", "protocol_minor", "clock_modes", "default_clock_mode", "max_step_substeps",
})


def _page_wire(document) -> str | None:
    """The name of what a page added that is not understood, or ``None``."""
    if "wire" in document and not _text(document["wire"]):
        return "wire"
    encodings = document.get("camera_encodings")
    if "camera_encodings" in document and not (isinstance(encodings, list) and all(map(_text, encodings))):
        return "camera_encodings"
    if "protocol_minor" in document and not _count(document["protocol_minor"]):
        return "protocol_minor"
    modes = document.get("clock_modes")
    if "clock_modes" in document and not (
        isinstance(modes, list) and modes and all(map(_text, modes)) and len(set(modes)) == len(modes)
    ):
        return "clock_modes"
    if "default_clock_mode" in document and document["default_clock_mode"] not in (modes or []):
        return "default_clock_mode"
    if "max_step_substeps" in document and not (
        _count(document["max_step_substeps"]) and document["max_step_substeps"] > 0
    ):
        return "max_step_substeps"
    return None


def _clock(value) -> bool:
    """The clock a host asks a page to run on, as the page reads it: lockstep, with an optional
    default number of physics steps a period; or realtime at a state rate, a command held for a time."""
    if not isinstance(value, dict) or value.get("mode") not in ("lockstep", "realtime"):
        return False
    if value["mode"] == "lockstep":
        return not value.keys() - {"mode", "default_substeps"} and (
            "default_substeps" not in value
            or (_count(value["default_substeps"]) and value["default_substeps"] > 0)
        )
    return value.keys() == {"mode", "state_rate_hz", "command_timeout_s"} and all(
        _number(value[name]) is not None and value[name] > 0
        for name in ("state_rate_hz", "command_timeout_s")
    )


def decode_info(text: str) -> AdapterInfo:
    """The adapter's description. Raises :class:`AdapterError` naming the
    field that is not understood: nothing can be driven without it."""
    document = _object(text)
    target_id = document.get("target_id")
    protocol = document.get("protocol", 1)
    period, step = document.get("control_period"), document.get("timestep")
    modes = document.get("modes")
    if _count(protocol) and protocol == WEB_PROTOCOL:
        dimensions = document.get("dimensions")
        if (target_id != "sim" or modes != [BOTLAB]
                or document.keys() - _PAGE - _PAGE_WIRE):
            raise AdapterError("web HIL requires BotLab project outputs")
        problem = _page_wire(document)
        if problem is not None:
            raise AdapterError(f"the adapter's description is not understood: {problem}")
        if (_number(period) is None or _number(step) is None or not 0 < step <= period):
            raise AdapterError("invalid simulation control_period/timestep")
        if (not isinstance(dimensions, dict) or dimensions.keys() != {"nq", "nv", "nu"}
                or not all(map(_count, dimensions.values()))):
            raise AdapterError("invalid simulation dimensions")
        clock_modes = document.get("clock_modes")
        return AdapterInfo.browser(
            **dimensions, control_period=period, timestep=step,
            wire=document.get("wire"),
            protocol_minor=document.get("protocol_minor"),
            clock_modes=None if clock_modes is None else tuple(clock_modes),
            default_clock_mode=document.get("default_clock_mode"),
            max_step_substeps=document.get("max_step_substeps"),
        )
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
        if problem is None:
            for field in ("actuator", "qpos", "dof"):
                if len({getattr(entry, field) for entry in entries.values()}) != len(entries):
                    problem = f"actuation: two joints share one {field}"
                    break
    if not _count(protocol) or protocol not in (1, PROTOCOL):
        problem = "protocol"
    elif protocol == PROTOCOL:
        if _number(period) is None or _number(step) is None or not 0 < step <= period:
            problem = "control_period/timestep"
        elif not (isinstance(modes, list) and modes
                  and all(isinstance(mode, str) and mode in TARGET_TYPES for mode in modes)):
            problem = "modes"
        elif MUJOCO_CTRL in modes and modes != [MUJOCO_CTRL]:
            problem = "modes"
    if problem is not None:
        raise AdapterError(f"the adapter's description is not understood: {problem}")
    if protocol == 1:
        return AdapterInfo(target_id, tuple(joints), entries)
    limits = _limits(document["limits"], joints) if "limits" in document else None
    return AdapterInfo(target_id, tuple(joints), entries, protocol, period, step, tuple(modes), limits)


@cache
def _input_parser():
    from botlab.display import parse_input_snapshot

    return parse_input_snapshot


def decode_controls(value) -> tuple:
    """The page's user input as the contract carries it. Raises for what is not a snapshot."""
    return _input_parser()(value)


def _sensor_buffers(document, previous):
    if not isinstance(document, dict) or not document:
        raise ValueError("expected sensor samples")
    buffers = {}
    for name, slots in document.items():
        if not _text(name) or not isinstance(slots, list) or not slots:
            raise ValueError("invalid sensor node")
        old = previous.sensors.get(name, ()) if previous and previous.sensors else ()
        decoded = []
        for i, slot in enumerate(slots):
            if slot is None and i < len(old):
                decoded.append(old[i])
            elif _text(slot):
                raw = base64.b64decode(slot, validate=True)
                if not raw or len(raw) % 4:
                    raise ValueError("invalid float32 slot")
                decoded.append(raw)
            else:
                raise ValueError("missing sensor slot")
        buffers[name] = tuple(decoded)
    return buffers


def decode_state(text: str, *, previous: RobotState | None = None) -> RobotState:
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
    if status not in (IDLE, ACTIVE, STOPPED, FAULT):
        status, bad = "", True
    paused = document.get("paused", False)
    if not isinstance(paused, bool):
        paused, bad = False, True
    reason = document.get("reason")
    if reason is not None and not isinstance(reason, str):
        reason, bad = None, True
    items = document.get("joints", [] if target_id == "sim" and "qpos" in document else None)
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
    if (len(items) == 1 and isinstance(items[0], dict)
            and items[0].get("name") == "simulation" and items[0].get("valid") is True):
        inputs = SIMULATION_INPUTS
    else:
        parsed = []
        for item in items:
            if isinstance(item, dict) and _text(item.get("name")) and isinstance(item.get("valid"), bool):
                parsed.append(InputStatus(item["name"], item["valid"]))
            else:
                bad = True
        inputs = tuple(parsed)
    imu = _imu_sample(document.get("imu"))
    if document.get("imu") is not None and imu is None:
        bad = True
    session = document.get("session")
    if session is not None and not _text(session):
        session, bad = None, True
    last_applied = None
    if "last_applied_command_seq" in document:
        value = document["last_applied_command_seq"]
        if value is None:
            pass
        elif _count(value):
            last_applied = value
        else:
            bad = True
    qpos = qvel = None
    if "qpos" in document or "qvel" in document:
        qpos = _float_column(document.get("qpos"))
        qvel = _float_column(document.get("qvel")) if qpos is not None else None
        if qvel is None:
            qpos = None
            bad = True
    sim_data = None
    if "sim_data" in document:
        fields = document["sim_data"]
        if qpos is None or not isinstance(fields, dict):
            bad = True
        else:
            sim_data = {}
            for name, values in fields.items():
                column = _float_column(values) if name in SIM_DATA_SHAPES else None
                if column is None:
                    sim_data = None
                    bad = True
                    break
                sim_data[name] = column
    controls = None
    if "controls" in document:
        if qpos is None:
            bad = True
        else:
            try:
                controls = decode_controls(document["controls"])
            except (ImportError, ValueError, OverflowError):
                bad = True
    # Only the ordered page connection may reuse a slot. Internal subscribers
    # can skip states, so the bridge always forwards self-contained samples.
    if previous and ("sensors" in document or "parameters" in document) and (
        previous.target_id != target_id or previous.generation != counts[0]
        or counts[1] < previous.sequence or not all(i.valid for i in previous.inputs)
    ):
        previous = None
    parameters = None
    if "parameters" in document:
        values = document["parameters"]
        if values is None and previous:
            values = previous.parameters
        if (qpos is None or not isinstance(values, dict)
                or any(not _text(k) or _number(v) is None for k, v in values.items())):
            bad = True
        else:
            parameters = values
    sensors = None
    if "sensors" in document:
        try:
            sensors = _sensor_buffers(document["sensors"], previous)
        except ValueError:
            bad = True
        if qpos is None:
            bad = True
    if bad:
        inputs += (InputStatus(UNREADABLE, False),)
    return RobotState(
        target_id, counts[0], counts[1], float(stamp), status,
        tuple(joints), inputs, imu, reason, qpos, qvel, session, sim_data, controls,
        parameters, sensors, paused, None, last_applied,
    )


def decode_receipt(text: str) -> Receipt | None:
    """``None`` when the receipt is not understood."""
    document = _object(text)
    sequence = document.get("sequence")
    reason = document.get("reason")
    identity = ("target_id", "generation", "session", "kind")
    binding = tuple(document.get(key) for key in identity)
    if any(key in document for key in identity) and not _valid_binding(*binding):
        return None
    if (
        not document
        or not isinstance(document.get("accepted"), bool)
        or (sequence is not None and not _count(sequence))
        or (document.get("accepted") and (sequence is None or reason is not None))
        or (reason is not None and not isinstance(reason, str))
        or _number(document.get("stamp")) is None
    ):
        return None
    return Receipt(document["accepted"], sequence, reason, float(document["stamp"]), *binding)


# -- host -> adapter ----------------------------------------------------------


def encode_frame(frame: CommandFrame, *, telemetry=None) -> str:
    targets = []
    for name, target in frame.targets:
        body = {field: _number(getattr(target, field)) for field in target.__dataclass_fields__}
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
            **({"output": frame.output} if frame.output is not None else {}),
            **({"telemetry": telemetry} if telemetry is not None and frame.kind == CONTROL else {}),
        }
    )


def encode_reset(generation: int, *, project=None) -> str:
    request = {"generation": generation}
    if project is not None:
        # Both host and relay send this subscription before physics starts.
        # Load the optional SDK here, not during the first keypress in a run.
        _input_parser()
        request["project"] = project
    return _dump(request)


def decode_frame(text: str):
    """One command frame, built as far as the text allows. What is missing or
    wrong stays missing or wrong in the object, and the gate names it."""
    return frame_from_document(_object(text), text)


def decode_web_command(text: str):
    """Keep optional display data out of the command contract and the gate."""
    return _web_command(_object(text), text)


_FRAME_FIELDS = frozenset(CommandFrame.__dataclass_fields__)


class RelayCommand(str):
    """A command's JSON text, with the frame and display data the relay read from it.
    The page's binary wire writes those. Reading the text again would double the work."""

    __slots__ = ("frame", "telemetry")

    def __new__(cls, text, frame, telemetry):
        command = super().__new__(cls, text)
        command.frame, command.telemetry = frame, telemetry
        return command


def decode_relay_command(text: str):
    """Decode once and identify unchanged BotLab controls for the web relay.

    Reuse still requires the normal frame gate (including all output buffers)
    and an unchanged generation. Other messages use the sanitized encoder.
    """
    reusable = isinstance(text, str)

    def fields(pairs):
        # Keep the decoder's last-key-wins behavior, but never forward a
        # shadowed value, even inside a nested output or display object.
        nonlocal reusable
        obj = dict(pairs)
        if len(obj) != len(pairs):
            reusable = False
        return obj

    document = _object(text, object_pairs_hook=fields)
    frame, display = _web_command(document, text)
    if "telemetry" in document and (display is None or document.pop("telemetry") != display):
        return frame, display, False
    reusable = (
        reusable and document.keys() == _FRAME_FIELDS
        and frame.kind == CONTROL and frame.mode == BOTLAB and frame.targets == ()
        and frame.target_id == "sim" and _count(frame.generation) and _count(frame.sequence)
        and _text(frame.session) and _text(frame.controller) and _text(frame.task)
        and _number(frame.expires_at) is not None
        and isinstance(frame.output, dict) and bool(frame.output)
        and frame.output.keys() <= _OUTPUT_KEYS
        and ("ctrl" not in frame.output or isinstance(frame.output["ctrl"], list))
        and ("substepPd" not in frame.output or isinstance(frame.output["substepPd"], dict))
    )
    return frame, display, reusable


_DISPLAY_KEYS = ("calls", "inference_ms", "compute_ms", "receipt_ms", "metrics", "readback")
_DISPLAY_FIELDS = frozenset(_DISPLAY_KEYS)
#: What a telemetry may carry beside the display fields, in the order the page is shown them.
_EXTRA_KEYS = ("claimedKeys", "sceneEvents", "decisions")


def _web_command(document, text):
    return frame_from_document(document, text), display_data(document.get("telemetry"), document.get("kind"))


def display_document(text: str, kind) -> tuple[dict, dict | None]:
    """A telemetry document's JSON text: the object it is (``{}`` when it is
    not one) and the display data in it, as :func:`display_data` reads it."""
    document = _object(text)
    return document, display_data(document, kind)


def display_order(telemetry) -> dict:
    """A telemetry as the page is shown its display data, key by key — the
    order :func:`display_data` lays out — with nothing read or checked: the
    service reads it (:mod:`omo.wire.omob`). A telemetry that is already in
    that order is given back as it is."""
    if not isinstance(telemetry, dict) or telemetry.keys() == _DISPLAY_FIELDS:
        return telemetry
    shown = {name: telemetry.get(name) for name in _DISPLAY_KEYS}
    shown.update((name, telemetry[name]) for name in _EXTRA_KEYS if name in telemetry)
    return shown


def display_data(telemetry, kind) -> dict | None:
    """The display data a control may carry, or ``None``: as it is when it is
    exactly what the page shows, reduced to that when it is more, and nothing
    when it is not readable. Display data is optional: none of this decides a
    command. The local HIL link reads a control's telemetry off BotLab's wire
    with the same rules (:mod:`omo.wire.omob`)."""
    if not isinstance(telemetry, dict) or kind != CONTROL:
        return None
    # An invalid display sample must never prevent the next command or stop.
    if (not _count(telemetry.get("calls"))
            or _number(telemetry.get("inference_ms")) is None
            or _number(telemetry.get("compute_ms")) is None
            or (telemetry.get("receipt_ms") is not None and _number(telemetry["receipt_ms"]) is None)):
        return None
    for name in ("metrics", "readback"):
        values = telemetry.get(name)
        if not isinstance(values, dict):
            return None
        for value in values.values():
            if _number(value) is None:
                return None
    if telemetry.keys() == _DISPLAY_FIELDS:
        return telemetry
    display = {k: telemetry.get(k) for k in _DISPLAY_KEYS}
    decisions = telemetry.get("decisions")
    events = telemetry.get("sceneEvents")
    keys = telemetry.get("claimedKeys")
    if isinstance(keys, list) and keys and all(map(_text, keys)):
        display["claimedKeys"] = keys
    if isinstance(events, list) and events and all(isinstance(item, dict) for item in events):
        # Event payloads are the only free-form display values. JSON exponent
        # overflow inside one must not break the command or other metrics.
        try:
            _dump(events)
        except (ValueError, RecursionError):
            pass
        else:
            display["sceneEvents"] = events
    if isinstance(decisions, list) and all(
        isinstance(item, dict) and set(item) == {"nodeId", "stateCode", "elapsedSteps", "simTime"}
        and _text(item["nodeId"]) and type(item["stateCode"]) is int and _count(item["elapsedSteps"])
        and _number(item["simTime"]) is not None for item in decisions
    ):
        display["decisions"] = decisions
    return display


def frame_from_document(document, fallback=None):
    """Build a frame from a decoded message without parsing its JSON a second time."""
    if not document:
        return fallback
    kind = document.get("kind")
    expires_at = document.get("expires_at")
    if expires_at is None and kind == STOP:
        expires_at = math.inf
    mode = document.get("mode")
    return CommandFrame(
        document.get("target_id"), document.get("generation"), document.get("session"),
        document.get("controller"), document.get("task"), document.get("sequence"),
        expires_at, kind, mode, _targets(document.get("targets"), mode), document.get("output"),
    )


def decode_reset(text: str) -> int | None:
    """The generation the request was sent for, or ``None`` when it is not
    understood."""
    document = _object(text)
    generation = document.get("generation")
    return generation if len(document) == 1 and _count(generation) else None


def decode_web_reset(text: str) -> tuple[int, dict | None] | None:
    """The browser also accepts the controller's input and observation subscription, and the clock
    the host asks it to run on."""
    document = _object(text)
    generation = document.get("generation")
    if not _count(generation):
        return None
    if len(document) == 1:
        return generation, None
    project = document.get("project")
    if (len(document) != 2 or not isinstance(project, dict) or not {"plans", "fields"} <= project.keys()
            or project.keys() - {"plans", "fields", "robot", "clock", "sensors", "parameters", "motionReset"}):
        return None
    if "clock" in project and not _clock(project["clock"]):
        return None
    if "motionReset" in project:
        spec = project["motionReset"]
        if (not isinstance(spec, dict)
                or spec.keys() - {"motionId", "robotId", "frame", "rootBody", "jointIndices"}
                or not _text(spec.get("motionId"))
                or ("robotId" in spec and not _text(spec["robotId"]))
                or not _count(spec.get("frame")) or not _count(spec.get("rootBody"))):
            return None
        if "jointIndices" in spec:
            indices = spec["jointIndices"]
            if (not isinstance(indices, list) or not indices or not all(map(_count, indices))
                    or len(set(indices)) != len(indices)):
                return None
    if "parameters" in project:
        names = project["parameters"]
        if (not isinstance(names, list) or not names or not all(map(_text, names))
                or len(set(names)) != len(names)):
            return None
    if "sensors" in project:
        nodes = project["sensors"]
        if not isinstance(nodes, list) or not nodes:
            return None
        seen = set()
        for node in nodes:
            if (not isinstance(node, dict)
                    or not {"id", "type", "dims", "data"} <= node.keys()
                    or node.keys() - {"id", "type", "dims", "data", "rate_hz"}
                    or not _text(node["id"]) or node["id"] in seen or not isinstance(node["data"], dict)
                    or node["type"] not in SCENE_NODES
                    or not isinstance(node["dims"], list) or not node["dims"]
                    or any(not _count(n) or not n for n in node["dims"])
                    or ("rate_hz" in node and (
                        _number(node["rate_hz"]) is None or node["rate_hz"] <= 0))):
                return None
            seen.add(node["id"])
    fields, plans = project["fields"], project["plans"]
    if (not isinstance(fields, list) or any(not _text(name) or name not in SIM_DATA_SHAPES for name in fields)
            or len(set(fields)) != len(fields) or not isinstance(plans, list)):
        return None
    if "robot" in project:
        robot = project["robot"]
        if (not isinstance(robot, dict) or robot.keys() != {"nq", "nv"}
                or not all(map(_count, robot.values()))):
            return None
    owners, commands = set(), set()
    for plan in plans:
        if (not isinstance(plan, dict) or set(plan) != {"owner", "nodes"}
                or not isinstance(plan["nodes"], list)):
            return None
        owner = plan["owner"]
        if not (_text(owner) or (owner is None and len(plans) == 1)) or owner in owners:
            return None
        owners.add(owner)
        for node in plan["nodes"]:
            if (not isinstance(node, dict) or set(node) != {"id", "type", "data"}
                    or not _text(node["id"]) or node["id"] in commands
                    or node["type"] != "obs-commands" or not isinstance(node["data"], dict)):
                return None
            commands.add(node["id"])
    # Node data is opaque here. An overflowing JSON exponent must not break
    # forwarding when the bridge serializes the updated page generation.
    try:
        _dump(project)
    except (ValueError, RecursionError):
        return None
    return generation, project


# -- internals ----------------------------------------------------------------


def _targets(value, mode):
    if not isinstance(value, list):
        return value
    if not value:
        return ()
    targets = []
    for item in value:
        target = _target(item, mode)
        targets.append(target if target is not None else item)
    return tuple(targets)


def _target(item, mode):
    """``(name, target)`` for a well-shaped entry, else ``None``."""
    if not (isinstance(item, list) and len(item) == 2 and _text(item[0]) and isinstance(item[1], dict)):
        return None
    if not isinstance(mode, str) or mode not in TARGET_TYPES:
        return None
    build = TARGET_TYPES[mode]
    fields = build.__dataclass_fields__
    if item[1].keys() != fields.keys():
        return None
    return (item[0], build(**item[1]))


def _joint_sample(item) -> JointSample | None:
    if not (isinstance(item, dict) and _text(item.get("name"))):
        return None
    position = _number(item.get("position"))
    velocity = _number(item.get("velocity"))
    effort = _number(item.get("effort"))
    if position is None or velocity is None or effort is None:
        return None
    return JointSample(item["name"], float(position), float(velocity), float(effort))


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


def _reject(token: str):
    """``NaN`` and ``Infinity`` are not JSON."""
    raise ValueError(f"{token} is not JSON")


_encode = json.JSONEncoder(allow_nan=False, separators=(",", ":")).encode
_decode = json.JSONDecoder(parse_constant=_reject).decode


def _dump(value):
    return _encode(value)


def _object(text, *, object_pairs_hook=None) -> dict:
    """The JSON object in ``text``; ``{}`` when the text is not one."""
    try:
        if object_pairs_hook is None and isinstance(text, str):
            value = _decode(text)
        else:
            value = json.loads(text, parse_constant=_reject, object_pairs_hook=object_pairs_hook)
    except (TypeError, ValueError, RecursionError):
        return {}
    return value if isinstance(value, dict) else {}


def _text(value) -> bool:
    return isinstance(value, str) and value != ""


def _count(value) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _number(value):
    """A finite number as it is; ``None`` for anything else, which is also
    what JSON cannot carry."""
    if type(value) is not float and (isinstance(value, bool) or not isinstance(value, (int, float))):
        return None
    try:
        finite = math.isfinite(value)
    except OverflowError:  # an integer with more digits than a float has
        finite = False
    return value if finite else None
