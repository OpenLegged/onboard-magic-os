"""Golden files for a port of OMO's adapter logic to another language.

The hosted BotLab page runs the simulated adapter in the browser, written in
TypeScript: the output gate, the receipts, the state. It must do what the
Python does — the same reason for the same frame, a state the host on the
board cannot tell from ``omo wire sim``'s — so Python says what is right,
once, into JSON files the port's tests read:

    PYTHONPATH=src python scripts/export_port_golden.py OUT_DIR

    omo-format.json    Python's text forms: ``repr`` of a float and of a
                       string, the ``g`` format, JSON of a string (each
                       string given as its UTF-16 code units)
    omo-gate.json      ``check_frame``, gate by gate, over a frame's own text
    omo-torque.json    ``torque()`` of one validated target
    omo-models.json    the commanded joints a model declares, or why not
    omo-adapter.json   the MuJoCo adapter: receipts, states, resets, step by step
    omo-run.json       a scripted run: the state after every control period
    omo-bundle.json    a deployment's archive, file by file (the page builds
                       the same bytes: the digest that names a deployment
                       is of them), and the names a deployment refuses

A port's test compares text, not parsed values: what reaches the other side
of a bus is text. Everything is generated from the package, so a change in
behavior shows in every port at once. A float JSON cannot carry — not finite
— is written by name: ``nan``, ``inf``, ``-inf``; a string as its UTF-16
code units: Python's strings hold a lone surrogate, which some JSON readers
refuse written as an escape.

A JSON number is an int or a float by its text (``1.0`` is not a count), and
an integer has no size limit. A port on JavaScript's numbers reads the text
otherwise — every number a double — so it has to look at the text to tell
the two apart; ``omo-gate.json`` has those cases. An integer past 2**53 is
not exact there, and no file here depends on one.

The run is native MuJoCo's numbers. An engine built otherwise — the
browser's WebAssembly — may leave them in the last bits, so a port on another
build compares the trajectory numerically and the rest, the receipts and the
statuses and reasons, as text.

Needs MuJoCo. The two-joint arm is fictional and carries nothing of any
vendor. Every random choice is seeded: the same package writes the same files.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import random
import struct
from pathlib import Path

import mujoco

from omo import manage, transport
from omo._errors import AdapterError
from omo.contract import (
    CONTROL,
    EFFORT,
    MODES,
    POSITION_PD,
    STOP,
    Actuation,
    AdapterInfo,
    CommandFrame,
    Effort,
    Gate,
    InputStatus,
    JointLimits,
    JointSample,
    PositionPd,
    Range,
    Receipt,
    RobotState,
    check_frame,
    torque,
)
from omo.sim import SimAdapter
from omo.wire import bus as wire

# -- the model ----------------------------------------------------------------

#: A fixed two-joint arm under gravity. Only the first joint and its motor
#: declare limits, so the tests tell a declared limit from an undeclared one.
ARM = """<mujoco>
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81"/>
  <worldbody><body name="root" pos="0 0 1">
    <geom type="sphere" size="0.05" mass="1"/>
    <body pos="0 0 -0.2"><joint name="joint0" axis="0 1 0" range="-1 2" limited="true"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="1"/>
      <body pos="0 0 -0.2"><joint name="joint1" axis="1 0 0"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="1"/>
      </body>
    </body>
  </body></worldbody>
  <actuator>{actuators}</actuator>
  {extra}
</mujoco>
"""

MOTORS = '<motor joint="joint0" ctrlrange="-5 7"/><motor joint="joint1"/>'
JOINT0 = '<joint name="joint0" axis="0 1 0" range="-1 2" limited="true"/>'

PD0 = {"q_des": 0.3, "dq_des": 0.0, "kp": 10.0, "kd": 0.5, "tau_ff": 0.0, "tau_min": -5.0, "tau_max": 5.0}
PD1 = {"q_des": -0.2, "dq_des": 0.1, "kp": 20.0, "kd": 0.8, "tau_ff": 0.01, "tau_min": -7.0, "tau_max": 7.0}
EFFORT0, EFFORT1 = {"tau": 0.7}, {"tau": -1.2}


def arm(actuators=MOTORS, extra="") -> str:
    return ARM.format(actuators=actuators, extra=extra)


def build(xml: str, **options) -> SimAdapter:
    model = mujoco.MjModel.from_xml_string(xml)
    return SimAdapter(model, mujoco.MjData(model), mujoco=mujoco, **options)


# -- what JSON carries --------------------------------------------------------

NAN, INF = float("nan"), float("inf")


def carried(value):
    """A number as JSON carries it: finite as it is, the rest by name."""
    if isinstance(value, float) and not math.isfinite(value):
        return "nan" if math.isnan(value) else "inf" if value > 0 else "-inf"
    return value


def resolved(value):
    """A number as :func:`carried` wrote it."""
    return {"nan": NAN, "inf": INF, "-inf": -INF}.get(value, value) if isinstance(value, str) else value


def units_of(value: str) -> list[int]:
    """A string as JSON always carries it: its UTF-16 code units.

    Python's strings hold a lone surrogate; written as a JSON escape, some
    readers refuse it.
    """
    raw = value.encode("utf-16-le", "surrogatepass")
    return [int.from_bytes(raw[at : at + 2], "little") for at in range(0, len(raw), 2)]


def span_of(span: Range | None) -> list | None:
    return None if span is None else [carried(span.low), carried(span.high)]


def limits_of(limits: JointLimits) -> dict:
    return {
        name: span_of(getattr(limits, name))
        for name in ("position", "velocity", "effort", "kp", "kd")
    }


def table_of(adapter: SimAdapter) -> list:
    """The commanded joints as a port builds its adapter from."""
    return [
        [name, entry.actuator, entry.qpos, entry.dof, limits_of(adapter.limits[name])]
        for name, entry in adapter.actuation.items()
    ]


def info_text(adapter: SimAdapter) -> str:
    return transport.encode_info(AdapterInfo(adapter.target_id, adapter.joints, adapter.actuation))


# -- omo-format.json -----------------------------------------------------------


def numbers() -> list[float]:
    out = [
        0.0, -0.0, 1.0, -1.0, 0.5, 100.0, 1e15, 1e16, 9999999999999998.0, 1e-4, 1e-5, 9.999e-5,
        0.0001, 0.000123456789, 1e-6, 1.5e-7, 1e21, 1.7976931348623157e308, 5e-324, 2.2250738585072014e-308,
        0.1, 0.2, 0.1 + 0.2, 1 / 3, 2 / 3, 1e6, 999999.0, 999999.5, 123456.7, 1234567.0, 0.000999999,
        1.015625, 107.8125, 0.015625, 63.984375, 2.5, 1.0000005, 1.0000015, 123.4565, 123.4555,
        999999.499999, 0.0000999999, 0.0001000001, 4.9999995e-5, 4.9999996e-6, 1.0000004999, 100000.499999,
        NAN, INF, -INF,
    ]
    # Exactly representable with seven significant digits ending in five: a
    # tie the g format rounds to even.
    for denominator in (8, 16, 32, 64, 128):
        for numerator in range(1, 4 * denominator, 7):
            for power in (-3, -2, -1, 0, 1, 2):
                out.append(numerator / denominator * 10.0**power)
    rng = random.Random(20261211)
    for _ in range(400):  # random bit patterns, finite only
        while True:
            value = struct.unpack("<d", struct.pack("<Q", rng.getrandbits(64)))[0]
            if math.isfinite(value):
                break
        out.append(value)
    for exponent in range(-300, 309, 7):  # around every power of ten
        out.append(math.ldexp(1.0 + rng.random(), exponent))
    for integer in range(0, 20000, 411):
        out.append(float(integer))
        out.append(integer / 7)
    return out


def strings() -> list[str]:
    out = [
        "", "a", "it's", 'say "hi"', 'both \' and "', "back\\slash", "tab\there", "line\nbreak", "ret\rurn",
        "ctrl\x00\x01\x1b\x1f\x7f", "low\udc00", "中文", "naïve", "emoji 😀", "nbsp ", "zwsp​", "sur\ud800", "del\x7f",
        "quote'inside", 'dq"inside', "\x0b\x0c", "a''b", 'a""b', "'\"", "mixed ' \" end", " ﻿ ",
        "\U0001f600\U000e0001", "é", "​", " ", "soft­hyphen 关'节", "linesepnext",
    ]
    rng = random.Random(7)
    alphabet = "ab'\"\\\n\t\x00\x7f中文 😀​"
    for _ in range(200):
        out.append("".join(rng.choice(alphabet) for _ in range(rng.randint(0, 8))))
    return out


def format_file() -> dict:
    return {
        "floats": [[carried(value), repr(value), format(value, "g")] for value in numbers()],
        "strings": [[units_of(value), repr(value), json.dumps(value)] for value in strings()],
    }


# -- omo-gate.json -------------------------------------------------------------


def gate_of(name: str) -> Gate:
    arm_limits = {
        "joint0": JointLimits(position=Range(-1.0, 2.0), effort=Range(-5.0, 7.0)),
        "joint1": JointLimits(),
    }
    every_limit = {
        "j0": JointLimits(
            position=Range(-1.0, 1.0), velocity=Range(-0.5, 0.5), effort=Range(-3.0, 3.0),
            kp=Range(0.0, 50.0), kd=Range(0.0, 5.0),
        )
    }
    return {
        "open": Gate("sim", 1, MODES, arm_limits, None, -1),
        "bound": Gate("sim", 1, MODES, arm_limits, "s1", 10),
        "fresh": Gate("sim", 4, MODES, arm_limits, None, -1),
        "pd_only": Gate("sim", 1, (POSITION_PD,), every_limit, None, -1),
        "unicode": Gate(
            "仿真器", 1, MODES,
            {"关节零": JointLimits(effort=Range(-1.0, 1.0)), "it's": JointLimits()},
            "会话'一\"", -1,
        ),
    }[name]


GATES = ("open", "bound", "fresh", "pd_only", "unicode")


def gate_document(gate: Gate) -> dict:
    return {
        "target_id": gate.target_id,
        "generation": gate.generation,
        "modes": list(gate.modes),
        "session": gate.session,
        "last_sequence": gate.last_sequence,
        "joints": [[name, limits_of(limits)] for name, limits in gate.joints.items()],
    }


class Drop:
    """A field the frame does not carry."""


DROP = Drop()


def without_dropped(value):
    """`value` with every field marked :data:`DROP` gone, at any depth."""
    if isinstance(value, dict):
        return {name: without_dropped(item) for name, item in value.items() if item is not DROP}
    if isinstance(value, list):
        return [without_dropped(item) for item in value]
    return value


def frame_text(document: dict) -> str:
    """A frame as text — ``NaN`` and ``Infinity`` included, for the gate to meet."""
    return json.dumps(without_dropped(document), allow_nan=True)


def control_document(**changes) -> dict:
    document = {
        "target_id": "sim", "generation": 1, "session": "s1", "controller": "omo", "task": "run",
        "sequence": 1, "expires_at": 1.0, "kind": CONTROL, "mode": POSITION_PD,
        "targets": [["joint0", dict(PD0)], ["joint1", dict(PD1)]],
    }
    for name, value in changes.items():
        if value is DROP:
            del document[name]
        else:
            document[name] = value
    return document


def effort_document(**changes) -> dict:
    document = control_document(mode=EFFORT, targets=[["joint0", EFFORT0], ["joint1", EFFORT1]])
    document.update(changes)
    return document


def stop_document(**changes) -> dict:
    document = control_document(kind=STOP, mode="", targets=[], expires_at=None)
    for name, value in changes.items():
        if value is DROP:
            del document[name]
        else:
            document[name] = value
    return document


def target(index: int, **changes) -> list:
    body = dict(PD0 if index == 0 else PD1)
    for name, value in changes.items():
        if value is DROP:
            del body[name]
        else:
            body[name] = value
    return ["joint0" if index == 0 else "joint1", body]


def gate_cases() -> list:
    cases = []

    def case(gate: str, now: float, text: str) -> None:
        frame = transport.decode_frame(text)
        reason = check_frame(frame, gate_of(gate), now=now)
        echoed = frame.sequence if isinstance(frame, CommandFrame) and isinstance(frame.sequence, int) else None
        cases.append([gate, carried(now), text, reason, carried(echoed)])

    written = transport.encode_frame(CommandFrame(
        "sim", 1, "s1", "omo", "run", 1, 1.0, CONTROL, POSITION_PD,
        (("joint0", PositionPd(**PD0)), ("joint1", PositionPd(**PD1))),
    ))
    case("open", 0.0, written)  # as the host's transport writes it
    case("open", 0.0, frame_text(control_document()))
    case("open", 0.999, written)  # executed strictly before its expiry
    case("open", 1.0, written)
    case("bound", 0.0, written)
    case("bound", 0.0, frame_text(control_document(sequence=11)))
    case("fresh", 0.0, written)
    case("open", 0.0, frame_text(effort_document()))
    # A number the text wrote as a float: a float, not a count
    rewritten = (
        ('"sequence":1,', '"sequence":1.0,'), ('"sequence":1,', '"sequence":1e0,'), ('"sequence":1,', '"sequence":1E+000,'),
        ('"sequence":1,', '"sequence":-0.0,'), ('"sequence":1,', ' "sequence" : 1.0,'),
        ('"sequence":1,', '"sequen\\u0063e":1.0,'), ('"generation":1,', '"generation":0.0,'),
        ('"generation":1,', '"generation":2e0,'), ('"generation":1,', '"generation":-0.0,'),
        ('"kind":"control"', '"kind":1.0'), ('"kind":"control"', '"kind":-0.0'),
        ('"kind":"control"', '"kind":1e20'), ('"kind":"control"', '"kind":1e400'),
        ('"mode":"position_pd"', '"mode":0.0'), ('"mode":"position_pd"', '"mode":-0.0'),
        ('"mode":"position_pd"', '"mode":1e+20'), ('"mode":"position_pd"', '"mode":2.5'),
        ('"expires_at":1.0,', '"expires_at":1,'), ('"expires_at":1.0,', '"expires_at":1e0,'),
    )
    for before, after in rewritten:
        assert before in written, before
        case("open", 0.0, written.replace(before, after))
    case("open", 0.0, '{"generation":1.0,' + written[1:])  # the first of a repeated name: not the one read
    case("open", 0.0, '{"generation":1,' + written[1:].replace('"generation":1,', '"generation":1.0,'))
    # Who the frame is for
    for value in ("arm", "", DROP, None, 5, ["sim"]):
        case("open", 0.0, frame_text(control_document(target_id=value)))
    for name in ("session", "controller", "task"):
        for value in ("", DROP, 7):
            case("bound", 0.0, frame_text(control_document(**{name: value})))
    case("bound", 0.0, frame_text(control_document(session="s2")))
    case("bound", 0.0, frame_text(control_document(session="it's\n")))
    for name in ("generation", "sequence"):
        for value in (DROP, -1, None, "1", True):
            case("open", 0.0, frame_text(control_document(**{name: value})))
    case("open", 0.0, frame_text(control_document(generation=2)))
    case("fresh", 0.0, frame_text(control_document(generation=3)))
    # A stop is checked like any frame up to its kind
    case("open", 0.0, frame_text(stop_document(target_id="arm")))
    case("fresh", 0.0, frame_text(stop_document(generation=1)))
    case("bound", 0.0, frame_text(stop_document(session="s2")))
    case("bound", 0.0, frame_text(stop_document(sequence=DROP)))
    case("open", 0.0, frame_text(stop_document(sequence=0, expires_at=0.0)))  # whatever its sequence, its expiry
    case("bound", 5.0, frame_text(stop_document(sequence=3, expires_at=-4.0)))
    for value in (POSITION_PD, None):
        case("open", 0.0, frame_text(stop_document(mode=value)))
    for value in ([["joint0", PD0]], None, ""):
        case("open", 0.0, frame_text(stop_document(targets=value)))
    # The order of the gate's questions
    case("bound", 5.0, frame_text(control_document()))  # old before expired
    case("open", 5.0, frame_text(control_document()))  # expired before the targets
    # Expiry, on the adapter clock
    for value in (DROP, None, "1.0", 0, 1, 1e400, -1e400, 1e-400, NAN, INF, -INF):
        case("open", 0.0, frame_text(control_document(expires_at=value)))
    # Kind and mode
    for value in (DROP, None, "Control", 5, 5.5, [], {}, True):
        case("open", 0.0, frame_text(control_document(kind=value)))
    for value in (DROP, None, "other", ["effort"], EFFORT):
        case("open", 0.0, frame_text(control_document(mode=value)))
    case("pd_only", 0.0, frame_text(effort_document(targets=[["j0", EFFORT0]])))
    # Targets
    for value in (DROP, [], {}, None, "joint0"):
        case("open", 0.0, frame_text(control_document(targets=value)))
    for targets in ([target(0)], [target(1)], [target(0), target(0)]):
        case("open", 0.0, frame_text(control_document(targets=targets)))
    for name in ("hip", "关节", "joint0 ", ""):
        case("open", 0.0, frame_text(control_document(targets=[target(0), [name, PD1]])))
    for item in ([1, PD0], ["joint0"], ["joint0", PD0, 1], [None, PD0], [5, PD0], PD0, "joint0", None, 5):
        case("open", 0.0, frame_text(control_document(targets=[item, target(1)])))
    for body in (
        "x", None, 5, [], {}, {"tau": 1.0}, {"q_des": 0.3}, dict(PD0, kp=DROP), dict(PD0, extra=1.0),
        dict(PD0, q_des="0.3"), dict(PD0, q_des=None), dict(PD0, q_des=True), dict(PD0, q_des=[0.3]),
        dict(PD0, tau_ff=NAN), dict(PD0, tau_max=INF), dict(PD0, q_des=0),
    ):
        case("open", 0.0, frame_text(control_document(targets=[["joint0", body], target(1)])))
    case("open", 0.0, frame_text(effort_document(targets=[target(0), target(1)])))
    case("open", 0.0, frame_text(effort_document(targets=[["joint0", {"tau": "1"}], ["joint1", EFFORT1]])))
    # What this adapter declares
    case("open", 0.0, frame_text(control_document(targets=[target(0, q_des=2.0), target(1)])))  # on the limit
    for changes in (
        {"q_des": 2.5}, {"q_des": -1.5}, {"q_des": 1.015625}, {"kp": -1.0}, {"kd": -0.5}, {"tau_min": 5.0},
        {"tau_min": 1e-05, "tau_max": -1e-05}, {"tau_min": -5.0, "tau_max": 7.0}, {"tau_min": -5.0, "tau_max": 7.00001},
        {"tau_min": -6.0, "tau_max": 5.0}, {"q_des": 107.8125, "kp": 63.984375, "kd": -0.00001},
    ):
        case("open", 0.0, frame_text(control_document(targets=[target(0, **changes), target(1, q_des=1.9)])))
    for tau in (-5.0, -5.5, 7.0, 7.5, 1e308 * 10):
        case("open", 0.0, frame_text(effort_document(targets=[["joint0", {"tau": tau}], ["joint1", EFFORT1]])))
    # An adapter that declares every limit
    body = {"q_des": 0.2, "dq_des": 0.1, "kp": 10.0, "kd": 0.5, "tau_ff": 0.0, "tau_min": -2.0, "tau_max": 2.0}
    for changes in (
        {}, {"q_des": 1.0}, {"q_des": -1.0000001}, {"q_des": -1.5}, {"dq_des": 0.5}, {"dq_des": -0.51},
        {"kp": 50.0}, {"kp": 50.0001}, {"kd": 5.0}, {"kd": 5.5}, {"kp": -0.0}, {"kd": -0.0},
        {"tau_min": -3.0, "tau_max": 3.0}, {"tau_min": -3.0, "tau_max": 3.1}, {"tau_min": -2.0, "tau_max": -1.0},
        {"tau_min": 1.0, "tau_max": 0.5}, {"tau_ff": 100.0},  # feed-forward is not limited
    ):
        case("pd_only", 0.0, frame_text(control_document(targets=[["j0", dict(body, **changes)]])))
    # Another adapter
    unicode_frame = control_document(
        target_id="仿真器", session="会话'一\"", targets=[["关节零", dict(PD0)], ["it's", dict(PD1)]],
    )
    case("unicode", 0.0, frame_text(control_document()))
    case("unicode", 0.0, frame_text(unicode_frame))
    case("unicode", 0.0, frame_text(dict(unicode_frame, session="会话二")))
    case("unicode", 0.0, frame_text(dict(unicode_frame, targets=[["关节零", dict(PD0, tau_min=-5.0)], ["it's", PD1]])))
    case("unicode", 0.0, frame_text(dict(unicode_frame, targets=[["it's", PD1], ["no'ne", PD0]])))
    # Text that is not a frame
    for text in (
        "", "not json", "{}", "[]", "null", '"control"', "123", "true", '{"a": 1}', "{", "NaN", "Infinity",
        frame_text(control_document(expires_at=NAN)),
        frame_text(control_document(targets=[["joint0", dict(PD0, kp=INF)], target(1)])),
        written[:-1] + ",}",
        "﻿" + written,
        " " + written + "\n",
        '{"kind":"control","kind":"stop","target_id":"sim","generation":1,"session":"s1","controller":"o",'
        '"task":"r","sequence":1,"expires_at":1.0,"mode":"","targets":[]}',
    ):
        case("open", 0.0, text)
    return cases


def reset_cases() -> list:
    """A reset request's generation as Python reads it: an int, written as one."""
    texts = [
        '{"generation":4}', '{"generation":0}', '{"generation":4} ', '{ "generation" : 4 }',
        '{"generation":4.0,"generation":4}', '{"generation":4.0}', '{"generation":4e0}', '{"generation":-0.0}',
        '{"generation":-1}', '{"generation":true}', '{"generation":"4"}', '{"generation":4,"generation":4.0}',
        '{"gener\\u0061tion":4}', '{"gener\\u0061tion":4.0}', "{}", '{"generation":4,"again":4}', "not json", "[]",
        "null", "﻿" + '{"generation":4}',
    ]
    return [[text, transport.decode_reset(text)] for text in texts]


def gate_file() -> dict:
    return {
        "gates": {name: gate_document(gate_of(name)) for name in GATES},
        "cases": gate_cases(),
        "resets": reset_cases(),
    }


# -- omo-torque.json -----------------------------------------------------------


def torque_cases() -> list:
    rows = []

    def row(mode: str, body: dict, position: float, velocity: float) -> None:
        value = torque(mode, Effort(**body) if mode == EFFORT else PositionPd(**body), position, velocity)
        rows.append([mode, body, carried(position), carried(velocity), carried(value)])

    row(POSITION_PD, PD0, 0.3, 0.0)  # at the target: feed-forward only
    row(POSITION_PD, dict(PD0, tau_min=5.0, tau_max=5.0), 0.0, 0.0)  # held to one value
    row(POSITION_PD, dict(PD0, tau_min=0.0, tau_max=5.0, tau_ff=0.0, kp=0.0), -0.0, 0.0)  # which zero
    row(POSITION_PD, dict(PD0, kp=-0.0, q_des=-0.0, tau_min=-5.0, tau_max=-0.0), 0.0, 0.0)
    row(POSITION_PD, dict(PD0, kp=1e308, q_des=1e308, tau_max=1e308), -1e308, 0.0)  # overflows, then held
    row(POSITION_PD, dict(PD0, kp=1e308, kd=1e308, q_des=1e308, dq_des=-1e308), -1.0, 1.0)  # not a number
    row(POSITION_PD, PD0, NAN, 0.0)
    row(POSITION_PD, PD0, 0.0, INF)
    row(POSITION_PD, {**PD0, "q_des": 0, "tau_ff": 1}, 0, 0)  # integers read as numbers
    row(EFFORT, {"tau": 0.7}, 0.0, 0.0)  # the state does not matter
    row(EFFORT, {"tau": -0.0}, 0.0, 0.0)
    row(EFFORT, {"tau": 1}, 0.0, 0.0)
    rng = random.Random(4242)
    for _ in range(160):
        position = rng.uniform(-3.0, 3.0)
        velocity = rng.uniform(-8.0, 8.0)
        if rng.random() < 0.3:
            row(EFFORT, {"tau": rng.uniform(-10.0, 10.0)}, position, velocity)
            continue
        low, high = sorted((rng.uniform(-8.0, 0.0), rng.uniform(0.0, 8.0)))
        body = {
            "q_des": rng.uniform(-3.0, 3.0), "dq_des": rng.uniform(-8.0, 8.0), "kp": rng.uniform(0.0, 300.0),
            "kd": rng.uniform(0.0, 30.0), "tau_ff": rng.uniform(-4.0, 4.0), "tau_min": low, "tau_max": high,
        }
        if rng.random() < 0.2:  # a tight clamp: the bounds decide
            body["tau_min"], body["tau_max"] = -1e-6, 1e-6
        row(POSITION_PD, body, position, velocity)
    return rows


# -- omo-models.json -----------------------------------------------------------


def model_cases() -> list:
    cases = []

    def read(xml: str) -> None:
        try:
            adapter = build(xml)
        except AdapterError as error:
            cases.append([xml, {"error": str(error)}])
            return
        cases.append([xml, {"joints": table_of(adapter), "info": info_text(adapter)}])

    read(arm())
    read(arm('<motor joint="joint1"/><motor joint="joint0" ctrlrange="-5 7"/>'))  # actuator order
    read(arm('<motor joint="joint0" ctrlrange="-5 7" forcerange="-2 10"/><motor joint="joint1"/>'))
    read(arm('<motor joint="joint0" ctrlrange="-5 2" forcerange="0 9"/><motor joint="joint1"/>'))
    read(arm('<motor joint="joint0" forcerange="-2 10"/><motor joint="joint1" ctrlrange="-1 1"/>'))
    tendon = '<tendon><fixed name="pull"><joint joint="joint1" coef="1"/></fixed></tendon>'
    read(arm('<motor joint="joint0"/><motor tendon="pull"/>', tendon))  # what drives no joint is not commanded
    read(arm('<motor tendon="pull"/>', tendon))
    read(arm(""))
    read(arm('<position joint="joint0" kp="10"/><motor joint="joint1"/>'))
    read(arm('<motor joint="joint0" gear="2"/><motor joint="joint1"/>'))
    read(arm('<motor joint="joint0"/><motor joint="joint0"/><motor joint="joint1"/>'))
    read(arm('<general joint="joint0" dyntype="filter" dynprm="0.1"/><motor joint="joint1"/>'))
    read(arm('<general joint="joint0" gainprm="2"/><motor joint="joint1"/>'))
    read(arm('<general joint="joint0" biastype="affine"/><motor joint="joint1"/>'))
    read(arm('<motor joint="ball"/>').replace(JOINT0, '<joint name="ball" type="ball"/>'))
    return cases


# -- omo-adapter.json ----------------------------------------------------------

STATE_DOCUMENTS = [
    {
        "target_id": "sim", "generation": 1, "sequence": 0, "stamp": 0.0, "status": "idle", "reason": None,
        "joints": [["joint0", 0.0, 0.0, 0.0], ["joint1", 0.0, 0.0, 0.0]], "inputs": [["joint_state", True]],
    },
    {
        "target_id": "仿真器", "generation": 2, "sequence": 7, "stamp": 1e-07, "status": "stopped",
        "reason": "命令 1 到期\n",
        "joints": [
            ["关节零", 0.1, -0.0, 1.5], ["it's", -1.015625, 107.8125, -2.5e16], ["none", 5e-324, 1.7976931348623157e308, 1e16],
        ],
        "inputs": [["joint_state", False], ["imu", False]],
    },
    {
        "target_id": "sim", "generation": 1, "sequence": 1, "stamp": -0.0, "status": "fault",
        "reason": "joint '关节': torque is not finite; motors are off",
        "joints": [["joint0", "nan", 0.0, "inf"], ["joint1", 0.0, "-inf", -0.0]],
        "inputs": [["joint_state", False]],
    },
]

INFO_DOCUMENTS = [
    {
        "target_id": "sim", "joints": ["joint0", "joint1"],
        "actuation": {"joint0": [0, 0, 0], "joint1": [1, 1, 1]},
    },
    {
        "target_id": "仿真器 'x'", "joints": ["关节零", "it's"],
        "actuation": {"关节零": [3, 7, 6], "it's": [0, 1, 2]},
    },
]

RECEIPT_ROWS = [
    (True, 1, None, 0.0),
    (False, None, "frame: not a CommandFrame", 0.5),
    (False, True, "frame.sequence: must be a non-negative integer", 0.0),  # a bool is an int in Python
    (True, 0, None, 1e-07),
    (False, 12, "joint '关节': kp and kd must not be negative", -0.0),
    (False, 7, "it's\n\x00", NAN),
    (True, 9007199254740991, None, INF),
]


#: Messages as the wire bus frames them: length and envelope, ASCII and not,
#: kept and not, a body past one length byte.
WIRE_MESSAGES = [
    ("state", transport.encode_state(RobotState(
        "仿真器", 2, 7, 1e-07, "stopped", (), (InputStatus("joint_state", True),), None, "命令 1 到期\n",
    )), False),
    ("info", transport.encode_info(AdapterInfo("sim", ("joint0", "joint1"), {"joint0": Actuation(0, 0, 0)})), True),
    ("receipt", transport.encode_receipt(Receipt(False, True, "frame.sequence: must be a non-negative integer", 0.0)), False),
    ("command", "x" * 300, False),
    ("reset", '{"generation":4}', False),
    ("命令", "", False),
]


def receipt_case(accepted: bool, sequence, reason: str | None, stamp: float) -> list:
    return [
        [accepted, carried(sequence), reason, carried(stamp)],
        transport.encode_receipt(Receipt(accepted, sequence, reason, stamp)),
    ]


def message_cases() -> dict:
    def state_of(document: dict) -> RobotState:
        return RobotState(
            document["target_id"], document["generation"], document["sequence"], document["stamp"],
            document["status"],
            tuple(JointSample(name, *map(resolved, values)) for name, *values in document["joints"]),
            tuple(InputStatus(name, valid) for name, valid in document["inputs"]),
            None, document["reason"],
        )

    def info_of(document: dict) -> AdapterInfo:
        return AdapterInfo(
            document["target_id"], tuple(document["joints"]),
            {name: Actuation(*where) for name, where in document["actuation"].items()},
        )

    return {
        "info": [[document, transport.encode_info(info_of(document))] for document in INFO_DOCUMENTS],
        "states": [[document, transport.encode_state(state_of(document))] for document in STATE_DOCUMENTS],
        "receipts": [receipt_case(*row) for row in RECEIPT_ROWS],
        "wire": [
            [topic, text, keep, base64.b64encode(wire.encode(topic, text, keep=keep)).decode()]
            for topic, text, keep in WIRE_MESSAGES
        ],
    }


def adapter_file() -> dict:
    adapter = build(arm())
    data = adapter.data
    steps = []

    def show(**step) -> None:
        step["state"] = transport.encode_state(adapter.state())
        steps.append(step)

    def take(document: dict) -> str:
        text = frame_text(document)
        receipt = adapter.command(transport.decode_frame(text))
        show(command=text, receipt=transport.encode_receipt(receipt))
        return text

    def place(time: float, qpos: list, qvel: list, ctrl: list) -> None:
        data.time = time
        data.qpos[:] = [resolved(v) for v in qpos]
        data.qvel[:] = [resolved(v) for v in qvel]
        data.ctrl[:] = [resolved(v) for v in ctrl]
        show(set={
            "time": carried(time), "qpos": [carried(v) for v in qpos], "qvel": [carried(v) for v in qvel],
            "ctrl": [carried(v) for v in ctrl],
        })

    hold = dict(sequence=1, expires_at=0.5)
    take(control_document(**hold))  # accepted: the command is active
    take(control_document(**hold))  # a resend does not extend it
    take(control_document(sequence=2, session="s2"))
    for changes in ({"target_id": "arm"}, {"generation": 2}, {"controller": ""}, {"kind": STOP}):
        take(control_document(**dict(hold, sequence=2, **changes)))
    place(0.5, [0.25, -0.5], [0.1, -0.2], [1.5, -2.5])
    take(control_document(sequence=2, expires_at=0.5))  # expired on the adapter clock
    take(control_document(sequence=2, expires_at=0.6))
    take(control_document(sequence=1, expires_at=0.6))  # an old sequence
    take(effort_document(sequence=3, expires_at=0.6))
    for text in ("not json", "", "{}", "[]", "null", '{"kind":"stop"}'):
        show(command=text, receipt=transport.encode_receipt(adapter.command(transport.decode_frame(text))))
    for sequence in (True, -1, None):
        take(control_document(sequence=sequence, expires_at=0.6))
    take(control_document(sequence=4, expires_at=0.6, targets=[target(0, q_des=1.015625)]))
    take(control_document(sequence=4, expires_at=0.6, targets=[target(0, tau_min=1e-05, tau_max=2e-05)]))
    take(control_document(sequence=4, expires_at=0.6, targets=[target(0, tau_max=7.5), target(1)]))
    written = transport.encode_frame(CommandFrame(
        "sim", 1, "s3", "omo", "run", 4, 0.6, CONTROL, POSITION_PD,
        (("joint0", PositionPd(**PD0)), ("joint1", PositionPd(**PD1))),
    ))
    show(command=written, receipt=transport.encode_receipt(adapter.command(transport.decode_frame(written))))
    take(stop_document(sequence=0))
    take(stop_document(sequence=9, session="whoever"))  # a stop is anyone's to send
    take(stop_document(sequence=0, target_id="arm"))
    place(0.75, [0.0, 0.0], [0.0, 0.0], [0.0, 0.0])
    adapter.release()
    show(release=True)
    take(control_document(sequence=1, expires_at=1.0, session="s9"))  # nobody holds control
    place(0.1 + 0.2, ["nan", 1.5], ["inf", -0.0], ["-inf", 1e-07])
    take(control_document(sequence=1, expires_at=1.0))  # the gate reads the frame, not the state
    generation = adapter.reset()
    show(reset=True, generation=generation, info=info_text(adapter))
    take(control_document(sequence=5, expires_at=1.0, session="s10"))
    take(control_document(sequence=1, expires_at=1.0, generation=1))
    take(control_document(sequence=6, expires_at=1.0, session="s10", target_id="仿真器"))
    return {
        "target_id": adapter.target_id,
        "initial": {"info": info_text(adapter), "state": transport.encode_state(build(arm()).state())},
        "joints": table_of(adapter),
        "steps": steps,
        "messages": message_cases(),
    }


# -- omo-run.json --------------------------------------------------------------


def run_file() -> dict:
    decimation = 10
    adapter = build(arm(), decimation=decimation)
    model, data = adapter.model, adapter.data
    period = decimation * model.opt.timestep
    turns = []
    step = [0]  # the period the run is on

    def frame(sequence: int, seconds: float, session: str, **changes) -> str:
        """A frame as the host writes it: `seconds` of life from now, a stop bare."""
        kind = changes.get("kind", CONTROL)
        mode = changes.get("mode", "" if kind == STOP else POSITION_PD)
        targets = changes.get("targets", [] if kind == STOP else [
            ["joint0", dict(PD0, q_des=0.3)], ["joint1", dict(PD1, q_des=-0.4)],
        ])
        return transport.encode_frame(CommandFrame(
            "sim", adapter.generation, session, "omo", "run", sequence, adapter.time + seconds,
            kind, mode,
            tuple((name, Effort(**body) if mode == EFFORT else PositionPd(**body)) for name, body in targets),
        ))

    def turn(text: str | None = None) -> None:
        record = {}
        if text is not None:
            receipt = adapter.command(transport.decode_frame(text))
            record.update(command=text, receipt=transport.encode_receipt(receipt))
        adapter.advance()
        record["state"] = transport.encode_state(adapter.state())
        turns.append(record)
        step[0] += 1

    #: A PD gain so large the torque leaves the numbers: the adapter faults.
    not_a_number = ["joint1", dict(PD1, kp=1e308, kd=1e308, q_des=1e308, dq_des=-1e308, tau_max=7.0)]
    stiff = [["joint0", dict(PD0, kp=150.0, kd=0.0)], ["joint1", dict(PD1, q_des=1.0)]]
    far = [["joint0", dict(PD0, q_des=2.0)], ["joint1", dict(PD1, q_des=-2.5)]]
    clamped = [["joint0", dict(PD0, tau_min=-1.0, tau_max=1.0, tau_ff=0.5)], ["joint1", dict(PD1, tau_min=0.0, tau_max=7.0)]]
    # Up to period 22 the run is scripted, to meet everything that can happen
    # to a command; from 23 on a frame arrives every period, as a host sends
    # them — with what the scripted periods still meet on the way.
    scripted = {
        0: lambda: frame(1, 0.5, "a"),  # one command, twenty-five periods
        5: lambda: frame(1, 0.5, "a"),  # a resend does not extend it
        8: lambda: frame(2, 0.5, "a"),
        11: lambda: frame(3, math.inf, "a", kind=STOP),  # its expiry, blank, reads as none
        12: lambda: frame(4, 0.5, "a"),
        20: lambda: frame(5, period, "a"),  # active for exactly one period
        21: lambda: None,  # the command ran out: zero torque, the arm falls
        22: lambda: None,
        24: lambda: frame(1024, 0.5, "a", mode=EFFORT, targets=[["joint0", EFFORT0], ["joint1", EFFORT1]]),
        30: lambda: frame(3, 0.5, "a"),  # an old sequence
        31: lambda: frame(1031, 0.5, "b"),  # another session
        32: lambda: frame(1032, 0.0, "a"),  # expired as it arrives
        33: lambda: frame(1033, 0.5, "a", targets=[["joint0", PD0], not_a_number]),
        34: lambda: None,  # faulted: the motors are off until a new command
        35: lambda: frame(1035, 0.5, "a"),
        60: lambda: frame(1060, 0.5, "c", targets=stiff),
        75: lambda: frame(1075, 0.5, "c", targets=far),
        90: lambda: frame(1090, 0.5, "c", mode=EFFORT, targets=[["joint0", {"tau": -5.0}], ["joint1", {"tau": 7.0}]]),
        110: lambda: frame(1110, 0.5, "c", targets=clamped),
    }
    while step[0] < 120:
        index = step[0]
        if index == 45:
            adapter.release()
            turns.append({"release": transport.encode_state(adapter.state())})
            step[0] += 1
        elif index == 46:
            mujoco.mj_resetData(model, data)
            turns.append({"reset": adapter.reset(), "info": info_text(adapter)})
            step[0] += 1
        elif index in scripted:
            turn(scripted[index]())
        elif index >= 23:
            turn(frame(1000 + index, 0.04, "a" if index < 45 else "c"))
        else:
            turn()
    adapter.release()
    turns.append({"release": transport.encode_state(adapter.state())})
    return {
        "target_id": "sim", "decimation": decimation, "timestep": model.opt.timestep,
        "initial": {"info": info_text(adapter), "state": transport.encode_state(build(arm()).state())},
        "turns": turns,
    }


# -- omo-bundle.json ------------------------------------------------------------


#: Bytes, as a file of a deployment holds them: text as text, the rest by name.
def held(content: bytes) -> dict | str:
    try:
        return content.decode("utf-8")
    except UnicodeDecodeError:
        return {"base64": base64.b64encode(content).decode()}


def bundle_case(name: str, files: list[tuple[str, str | bytes]]) -> dict:
    files = [(path, content.encode("utf-8") if isinstance(content, str) else content) for path, content in files]
    archive = manage.pack_archive(files)
    return {
        "name": name,
        "files": [[path, held(content)] for path, content in files],
        "bytes": len(archive),
        "sha256": hashlib.sha256(archive).hexdigest(),
        "archive": base64.b64encode(archive).decode(),
    }


def bundle_file() -> dict:
    """The device's archive of a deployment, for the page to build the same:
    one block and many, text and bytes, a name the header has to split, a
    name not in ASCII, and — refused on both sides — the names a deployment
    does not take."""
    cases = [
        bundle_case("page", [
            ("main.py", b"from botlab import Simulation\n"),
            ("controller.py", "robot = Robot('assets/robot.xml')\n"),
            ("assets/robot.xml", b"<mujoco/>\n"),
        ]),
        bundle_case("bytes", [
            ("main.py", "print('héllo')\n".encode()),
            ("assets/robot.xml", b"<mujoco/>\n"),
            ("models/policy.onnx", bytes(range(256)) * 3),
            ("a/deep/path/with/a/long/name/and/more/than/one/hundred/characters/in/all/weights.bin", b"\x00\x01\x02"),
            ("empty.txt", b""),
            ("资产/机器人.xml", b"<mujoco/>\n"),
        ]),
        bundle_case("past-one-record", [
            ("main.py", b"x" * 10239),
            ("assets/robot.xml", bytes(range(256)) * 200),
            ("controller.py", b"\n" * 1024),
        ]),
    ]
    rng = random.Random(20261211)
    many = [(f"pkg/module{number}.py", bytes(rng.getrandbits(8) for _ in range(rng.randint(0, 900)))) for number in range(60)]
    cases.append(bundle_case("many", many))
    refused = [
        "", "/etc/passwd", "../out.py", "a/../b", "./a", "a//b", "a/./b", "a\\b", "a/",
        "x" * 256, "x/" + "c" * 101, "c" * 101,
    ]
    for name in refused:
        try:
            manage.pack_archive([(name, b"x")])
        except manage.Refused:
            continue
        raise AssertionError(f"{name!r} was not refused")
    return {"cases": cases, "refused": refused, "chunk": manage.CHUNK, "limits": {
        "archive": manage.MAX_ARCHIVE, "files": manage.MAX_FILES, "path": manage.MAX_PATH,
    }}


FILES = {
    "omo-format.json": format_file,
    "omo-gate.json": gate_file,
    "omo-torque.json": lambda: {"cases": torque_cases()},
    "omo-models.json": lambda: {"cases": model_cases()},
    "omo-adapter.json": adapter_file,
    "omo-run.json": run_file,
    "omo-bundle.json": bundle_file,
}


def main() -> None:
    parser = argparse.ArgumentParser(description="Write golden files for a port of OMO's adapter logic.")
    parser.add_argument("out_dir", type=Path, help="where the golden files are written")
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    for name, build_file in FILES.items():
        path = args.out_dir / name
        path.write_text(json.dumps(build_file(), ensure_ascii=True) + "\n", encoding="utf-8")
        print(f"{path.name} {path.stat().st_size} bytes")


if __name__ == "__main__":
    main()
