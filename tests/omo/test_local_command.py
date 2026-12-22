"""A BotLab control crosses the local HIL link as the frames the page reads — never as JSON
for the service to parse and encode again. What the service checks on the way is what it
forwards, byte for byte as the JSON path forwarded it, and it refuses the same frames for the
same reasons.
"""

from __future__ import annotations

import contextlib
import json
import math
import os
import pickle
import random
import socket
import struct
import threading
import time
from dataclasses import replace

import numpy as np
import pytest

from omo import contract, local, transport
from omo._errors import AdapterError
from omo.bus import COMMAND, INFO, RECEIPT, STATE
from omo.contract import (
    BOTLAB,
    CONTROL,
    EFFORT,
    STOP,
    CommandFrame,
    Effort,
    Gate,
    Receipt,
    check_frame,
    check_output,
)
from omo.remote import RemoteAdapter
from omo.wire import WireBus, omob
from omo.wire.bus import encode as envelope
from tests.omo.test_local import Browser
from tests.omo.test_web_sim import BROWSER, INITIAL
from tests.omo.test_wire import soon

if omob.load() is None:  # a broken pin or install, never a reason to skip (see test_omob_wire.py)
    pytest.fail(f"the OMOB v1 codec cannot be loaded: {omob.missing()}", pytrace=False)

CODEC = omob.load().frames
DIMENSIONS = {"nq": 36, "nv": 36, "nu": 12}
TELEMETRY = {"metrics": {"score": 0.25, "mode": 2}, "readback": {"speed": 0.5}, "calls": 1,
             "inference_ms": 1.5, "compute_ms": 0.25, "receipt_ms": None}
# The same display data, with what else a step may tell, as a host happens to order it.
EXTENDED = {"compute_ms": 0.25, "receipt_ms": None, "metrics": {}, "readback": {"x": -0.0}, "calls": 0,
            "inference_ms": 0.0, "decisions": [{"nodeId": "n", "stateCode": 1, "elapsedSteps": 2, "simTime": 0.04}],
            "claimedKeys": ["KeyW", "KeyA"], "sceneEvents": [{"name": "scored", "data": [1.5]}]}
CTRL = {"ctrl": [0.25] * 12}
#: The scene the page shows in these tests: as wide as the controls above need.
SCENE = replace(BROWSER, dimensions=DIMENSIONS)


def control(output, **change) -> CommandFrame:
    return replace(CommandFrame("sim", 1, "session", "omo", "run", 1, 0.04, CONTROL, BOTLAB, (), output), **change)


def pd(n, **change) -> dict:
    columns = {"target": [0.1 * i for i in range(n)], "kps": [20.0] * n, "kds": [0.5] * n,
               "effortMin": [-5.0] * n, "effortMax": [5.0] * n, "ctrlIndices": list(range(n)),
               "qposIndices": list(range(n)), "qvelIndices": list(range(n))}
    columns.update(change)
    return columns


def alike(first, second) -> bool:
    """Whether two frames read off the wire say the same. Their buffers are arrays, which do not
    compare, and an expiry may well be a NaN, which does not equal itself."""
    if not isinstance(first, CommandFrame):
        return repr(first) == repr(second)
    listed = lambda frame: repr(replace(frame, output=omob._listed(frame.output)))  # noqa: E731
    return listed(first) == listed(second)


def old_frames(link, frame, telemetry) -> list:
    """What the JSON path wrote for a control: its text read once, then put on BotLab's wire —
    or, for a text it had to sanitize, what the service wrote for the control again."""
    text = transport.encode_frame(frame, telemetry=telemetry)
    wire, shown, reusable = transport.decode_relay_command(text)
    if not reusable:
        wire, shown = transport.decode_web_command(transport.encode_frame(wire, telemetry=shown))
    return link.encode(COMMAND, transport.RelayCommand(text, wire, shown))


def gate_for(frame) -> Gate:
    return Gate("sim", frame.generation, (BOTLAB,), {}, None, -1,
                {**DIMENSIONS, "nu": len((frame.output or {}).get("ctrl") or [])})


def judged(frame, telemetry=None):
    """The JSON wire's own verdict on a control: on the frame its text says — or, for an output
    no JSON text can carry (the controller's own writing of it raises), on the frame as it is."""
    try:
        wired, shown = transport.decode_web_command(transport.encode_frame(frame, telemetry=telemetry))
    except ValueError:
        return check_frame(frame, gate_for(frame), now=0.0), transport.display_data(telemetry, CONTROL)
    return check_frame(wired, gate_for(frame), now=0.0), shown


def broken_column(key, n, rng) -> list:
    """A substepPd column with what the gate refuses in it, or of another length."""
    size = rng.choice([n, max(n, 1)])
    if key in contract._PD_INDICES:
        return [rng.choice([0, 1, 2, 40, -1]) for _ in range(size)]
    return [rng.choice([float("nan"), float("-inf"), 7.5, -0.0]) for _ in range(size)]


def random_frame(rng: random.Random) -> tuple[CommandFrame, object]:
    """A BotLab control as a host sends it — and as a broken one would: too short, not finite,
    an expiry the JSON wire cannot carry, telemetry the page cannot show."""
    n = rng.choice([0, 1, 2, 12, 29])
    kind = rng.random()
    if kind < 0.4:
        output = {"ctrl": [rng.uniform(-50, 50) for _ in range(n)]}
    elif kind < 0.8:
        output = {"substepPd": pd(n)}
    elif kind < 0.9:
        output = {"ctrl": [0.5] * n, "substepPd": pd(3)}
    else:
        output = rng.choice([None, {"ctrl": []}, {"substepPd": pd(0)}])
    if output and rng.random() < 0.2 and output.get("ctrl"):
        output = {**output, "ctrl": output["ctrl"][:-1] + [rng.choice([float("nan"), float("inf")])]}
    if output and "substepPd" in output and rng.random() < 0.25:
        key = rng.choice(sorted(contract._PD_KEYS))
        output = {**output, "substepPd": pd(n, **{key: broken_column(key, n, rng)})}
    frame = control(output, generation=rng.randint(0, 5), sequence=rng.randint(0, 100),
                    session="s" * rng.randint(1, 20),
                    expires_at=rng.choice([rng.uniform(0.01, 2.0), float("inf"), 1, -0.0, None, 0.02]))
    telemetry = rng.choice([None, TELEMETRY, EXTENDED, {**TELEMETRY, "calls": -1},
                            {**TELEMETRY, "receipt_ms": "soon"}, {**TELEMETRY, "extra": 1},
                            {**TELEMETRY, "metrics": {"a": "x"}}, [1, 2], {**TELEMETRY, "claimedKeys": [7]},
                            {k: v for k, v in reversed(list(TELEMETRY.items()))},
                            {name: value for name, value in TELEMETRY.items() if name != "receipt_ms"}])
    return frame, telemetry


# -- what the controller writes and what the service reads ---------------------


@pytest.mark.parametrize("seed", range(8))
def test_the_frames_are_byte_for_byte_what_the_json_path_wrote(seed, monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    rng, link = random.Random(seed), omob.OmobLink(omob.load())
    for _ in range(400):
        frame, telemetry = random_frame(rng)
        read = omob.read_command(b"".join(omob.command_frames(frame, telemetry)))
        reason, shown = judged(frame, telemetry)
        assert read.problem(gate_for(frame), now=0.0) == reason, frame
        assert read.telemetry == shown
        try:
            reference = old_frames(link, frame, telemetry)
        except ValueError:  # no JSON text carries this output: the wire does, and the gate names it there
            assert reason is not None
            continue
        assert read.send(frame.generation).frames == reference
        if isinstance(telemetry, dict) and transport.display_data(telemetry, CONTROL) == telemetry:
            assert omob.command_frames(frame, telemetry) == reference  # nothing for the service to rewrite
        # BotLab's own reader takes them as the command, behind the telemetry it announced.
        whole = CODEC.OmoWireReader().push(b"".join(reference))
        assert [item.header.type for item in whole] == [CODEC.OMO_COMMAND] + [CODEC.OMO_TELEMETRY] * (len(reference) - 1)
        page, arrived = omob.OmobLink(omob.load()), []
        page.receive(bytearray(b"".join(reference)), arrived)
        assert arrived and [topic for topic, _, _ in arrived] == [COMMAND]
        wire, display = transport.decode_web_command(arrived[0][1])
        assert (wire.session, wire.sequence, wire.generation) == (frame.session, frame.sequence, frame.generation)
        assert display == shown


def test_the_values_are_written_as_the_codec_writes_them(monkeypatch):
    """Lists of numbers and values past float32: the codec's own bytes. What the gate would
    refuse for its shape — nested, not numbers, an index that is not whole — the writer refuses;
    so does anything but a list, which the host sends as JSON instead."""
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    rng = random.Random(11)
    document = {"kind": "control", "mode": "botlab", "target_id": "sim", "session": "session", "controller": "omo",
                "task": "run", "sequence": 1, "stamp": 1.0, "generation": 1, "expires_at": 0.04,
                "telemetry_follows": False, "output": None, "targets": []}
    for values in ([0.1, -2.5, 3], [0.5, 1e-40, -0.0], [rng.uniform(-1, 1) * 10 ** rng.randint(-44, 38) for _ in range(300)],
                   [rng.uniform(-1, 1) for _ in range(2000)], [1e39, -1e39, 5], [float("inf"), 1.0, -0.0, float("nan")],
                   [], [0, 1, -7, 2 ** 53 + 1]):
        document.update(output={"ctrl": values})
        with np.errstate(over="ignore"):  # the codec's own overflow warning, for the values past float32
            expected = bytes(CODEC.encode_omo_command_frame(document))
        assert omob.command_frames(control({"ctrl": values}), None) == [expected], values
    for values in (list(range(29)), [2 ** 31 - 1, 0], [], [7, 7, 3]):
        document.update(output={"substepPd": pd(2, ctrlIndices=values)})
        expected = bytes(CODEC.encode_omo_command_frame(document))
        assert omob.command_frames(control({"substepPd": pd(2, ctrlIndices=values)}), None) == [expected], values
    for columns in ({"ctrl": [1.0], "substepPd": pd(1)}, {"ctrl": [1.0]}, {"substepPd": pd(1)},
                    {"ctrl": [0.5, 1e39], "substepPd": pd(1, kps=[2.0], target=[0.25])}):
        document.update(output=columns)
        with np.errstate(over="ignore"):
            expected = bytes(CODEC.encode_omo_command_frame(document))
        assert omob.command_frames(control(columns), None) == [expected], columns
    for bad in ([[1.0, 2.0], [3.0, 4.0]], (1, 2), ["a"], [None], [1 + 2j], 5, np.asarray([0.5, 0.25]), [10 ** 400],
                ["1"], [0.5, "x"]):
        with pytest.raises(ValueError):
            omob.command_frames(control({"ctrl": bad}), None)
    for bad in ([1.0], [0.5, 1], [2 ** 40], [-2 ** 31 - 1], [[1]], ["1"], 1.0, np.asarray([1, 2]), (1, 2)):
        with pytest.raises(ValueError):
            omob.command_frames(control({"substepPd": pd(2, ctrlIndices=bad)}), None)


def test_the_expiry_is_the_one_the_page_was_told(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    link = omob.OmobLink(omob.load())
    for expires in (0.04, 1, 10 ** 400, -0.0, float("inf"), -float("inf"), None, float("nan"), True, 0.02):
        frame = control({"ctrl": [0.0]}, expires_at=expires)
        read = omob.read_command(omob.command_frames(frame, None)[0])
        assert read.send(1).frames == old_frames(link, frame, None), expires
        reason, _ = judged(frame)
        assert read.problem(gate_for(frame), now=0.0) == reason, expires


def test_a_stop_or_joint_targets_are_not_written_on_the_wire():
    stop = control(None, kind=STOP, mode="", expires_at=float("inf"))
    joint = CommandFrame("robot", 1, "s", "omo", "run", 1, 0.04, CONTROL, EFFORT, (("hip", Effort(0.5)),))
    for frame in (stop, joint):
        with pytest.raises(ValueError, match="BotLab control"):
            omob.command_frames(frame, None)
    for bad in (control({"ctrl": [0.0]}, sequence=True), control({"ctrl": [0.0]}, sequence=1.0),
                control({"ctrl": [0.0]}, generation=-1), control({"ctrl": [0.0]}, sequence=2 ** 32),
                control({"ctrl": [0.0]}, session=5), control({"ctrl": [0.0]}, target_id=None)):
        with pytest.raises(ValueError):
            omob.command_frames(bad, None)
    with pytest.raises(ValueError):
        omob.command_frames(control({"ctrl": [0.0]}), {**TELEMETRY, "metrics": {"a": float("nan")}})


# -- the buffers as the wire carries them ----------------------------------------


@pytest.mark.parametrize("seed", range(6))
def test_the_buffers_are_judged_as_check_output_judges_them(seed):
    """Every verdict of ``check_output`` on random float32 and int32 columns — not finite, empty,
    of another length, duplicated, out of range, missing — and in its order."""
    rng, seen = random.Random(seed), set()
    for _ in range(8000):
        nu, n = rng.choice([0, 1, 3, 12]), rng.choice([0, 1, 3, 12, 13])
        ctrl = None
        if rng.random() >= 0.2:
            with np.errstate(over="ignore"):  # 1e39 is an infinity, as the wire makes it
                ctrl = np.asarray([rng.choice([rng.uniform(-9, 9), float("nan"), float("inf"), -0.0, 0.0, 1e39])
                                   for _ in range(n)], dtype="<f4")
        keys = list(contract._PD_KEYS)
        if rng.random() < 0.3:
            keys = rng.sample(keys, rng.randint(0, len(keys)))
        columns = {}
        for key in keys:
            size = rng.choice([n, max(1, n - 1), n + 1])
            if key in contract._PD_INDICES:
                values = [rng.choice([0, 1, 2, nu - 1, nu, nu + 5, -1, 2 ** 31 - 1]) for _ in range(size)]
                columns[key] = np.asarray(values, dtype="<i4")
            else:
                with np.errstate(over="ignore"):
                    values = [rng.choice([rng.uniform(-9, 9), float("nan"), float("-inf"), -0.0, 0.0, 10, 1e39])
                              for _ in range(size)]
                    columns[key] = np.asarray(values, dtype="<f4")
        if ctrl is None and not columns:
            continue  # nothing on the wire: the gate's first verdict, checked below
        output = {} if ctrl is None else {"ctrl": ctrl.tolist()}
        if columns:
            output["substepPd"] = {name: column.tolist() for name, column in columns.items()}
        dimensions = {"nq": rng.choice([3, 36]), "nv": rng.choice([3, 36]), "nu": nu}
        expected = check_output(output, dimensions)
        seen.add(expected)
        assert omob._buffers_problem(ctrl, columns or None, dimensions) == expected, (output, dimensions)
    for nothing in (None, {}):
        assert omob._buffers_problem(None, None, DIMENSIONS) == check_output(nothing, DIMENSIONS)
    assert {None, "incomplete substepPd buffers", "non-finite substepPd value",
            *(f"expected finite ctrl[{nu}]" for nu in (0, 1, 3, 12))} <= seen


@pytest.mark.parametrize("change", [
    {}, {"ctrlIndices": [0, 0, 2]}, {"qposIndices": [0, 1, 36]}, {"qvelIndices": [-1, 1, 2]},
    {"effortMin": [-5.0, 6.0, -5.0]}, {"effortMax": [-6.0, -5.0, 5.0]}, {"kds": [0.5, float("nan"), 0.5]},
    {"kps": [20.0, float("inf"), 20.0]}, {"target": []}, {"target": [0.1, 0.2]}, {"kds": None},
    {"target": [-0.0, 0.0, 1e-7]}, {"ctrlIndices": [2 ** 31 - 1, 0, 1]}, {"effortMax": [-0.0, 0.0, -0.0]},
])
def test_each_verdict_of_check_output_is_the_buffers_verdict(change):
    columns = pd(3, **change)
    arrays = {key: np.asarray(value, dtype="<i4" if key in contract._PD_INDICES else "<f4")
              for key, value in columns.items() if value is not None}
    output = {"ctrl": [0.0] * 12, "substepPd": columns}
    verdict = omob._buffers_problem(np.zeros(12, dtype="<f4"), arrays, DIMENSIONS)
    assert verdict == check_output(output, DIMENSIONS), (change, verdict)


# -- what is not exactly a control's frames is not read --------------------------


def structural(packet: bytes) -> set:
    """Every byte of a control's frames that is not the control's own data: the headers'
    definitions, the tables, what aligns them, and the telemetry frame's header. A byte of it
    changed is a layout this wire does not lay out; a byte anywhere else is another control."""
    positions, at = set(), 0
    while at < len(packet):
        header = CODEC.read_omo_wire_header(packet[at:])
        positions.update(range(at + 4, at + 8))  # the version, the flags, the type, the header's size
        positions.update(range(at + 12, at + 16))  # the payload's size
        if header.type != CODEC.OMO_COMMAND:
            positions.update(range(at + 8, at + 12))  # the sequence it repeats
            positions.update(range(at + 16, at + 32))  # its stamp, its generation, its meta size
            at += 32 + header.payload_size
            continue
        _, count, strings_at, strings_size, descriptors_at = CODEC.COMMON_META_STRUCT.unpack_from(packet, at + 32)
        positions.update(range(at + 28, at + 50))  # the meta, the kind, the mode; the flags are half the control's
        positions.update(range(at + 51, at + 52))  # the output kind
        positions.update(range(at + 60, at + 112))  # the substeps, the names' references, the counts
        positions.update(range(at + strings_at + strings_size, at + descriptors_at))  # what aligns the descriptors
        spans = []
        for index in range(count):
            offset, length = CODEC.DESCRIPTOR_STRUCT.unpack_from(packet, at + descriptors_at + 32 * index)[-2:]
            positions.update(range(at + descriptors_at + 32 * index, at + descriptors_at + 32 * (index + 1)))
            spans.append((at + offset, at + offset + length))
        for (_, stop), (start, _) in zip(spans, spans[1:]):
            positions.update(range(stop, start))  # what aligns the next section
        at += 32 + header.payload_size
    return positions


def test_what_is_not_exactly_a_control_s_frames_is_refused_and_never_misread(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    rng, taken = random.Random(7), 0
    for frame, telemetry in ((control({"ctrl": [0.5] * 12}), TELEMETRY),
                             (control({"ctrl": [0.5] * 3, "substepPd": pd(5)}), None),
                             (control({"substepPd": pd(1)}), EXTENDED), (control(None), None)):
        packet = b"".join(omob.command_frames(frame, telemetry))
        whole = omob.read_command(packet)
        assert whole.telemetry == transport.display_data(telemetry, CONTROL)
        layout = structural(packet)
        assert layout and len(layout) < len(packet)
        # Cut anywhere, a byte behind, a byte missing: never read as anything.
        for cut in range(len(packet)):
            for other in (packet[:cut], packet + b"\0", packet[:-1]):
                with pytest.raises(ValueError):
                    omob.read_command(other)
        # A byte that is not the control's own data, changed any way at all: another layout.
        for at in sorted(layout):
            for value in (0, 1, 0x7F, 0xFF, packet[at] ^ 0x01, packet[at] ^ 0x80, packet[at] ^ 0xFF):
                if value == packet[at]:
                    continue
                changed = bytearray(packet)
                changed[at] = value
                with pytest.raises(ValueError):
                    omob.read_command(bytes(changed)), (at, value)
        # Bytes changed at random: refused, or the control's own data — and then read stably.
        for _ in range(4000):
            changed = bytearray(packet)
            for at in [rng.randrange(len(changed)) for _ in range(rng.randint(1, 3))]:
                changed[at] = rng.randrange(256)
            spots = [at for at in range(len(changed)) if changed[at] != packet[at]]
            if not spots:
                continue
            try:
                read = omob.read_command(bytes(changed))
            except ValueError:
                continue
            assert not layout.intersection(spots), (spots, bytes(changed))
            sent = read.send(read.frame.generation).frames
            again = omob.read_command(b"".join(sent))
            assert alike(again.frame, read.frame) and again.telemetry == read.telemetry
            assert again.send(read.frame.generation).frames == sent
            taken += 1
        # The flags are half the control's own: the bit that says there is an expiry may be
        # set or not — the stored one is then read, or not — and nothing else about them may change.
        own = (0x01 if frame.output is not None else 0) | (0x02 if whole.telemetry is not None else 0)
        for value in range(256):
            changed = bytearray(packet)
            changed[50] = value
            if value in (own, own | 0x08):
                read = omob.read_command(bytes(changed))
                again = omob.read_command(b"".join(read.send(1).frames))
                assert alike(again.frame, read.frame) and (read.frame.expires_at == 0.04) == bool(value & 0x08)
                continue
            with pytest.raises(ValueError):
                omob.read_command(bytes(changed)), value
        # Two bytes that are not the control's own data, changed together: still another layout.
        ordered = sorted(layout)
        for _ in range(6000):
            changed = bytearray(packet)
            first, second = rng.sample(ordered, 2)
            changed[first], changed[second] = rng.randrange(256), rng.randrange(256)
            if (changed[first], changed[second]) == (packet[first], packet[second]):
                continue
            with pytest.raises(ValueError):
                omob.read_command(bytes(changed)), (first, second, changed[first], changed[second])
        if frame.output is None:  # said to carry a ctrl that is not there
            changed = bytearray(packet)
            changed[50] |= CODEC.OMO_COMMAND_HAS_OUTPUT
            changed[51] = 1
            with pytest.raises(ValueError):
                omob.read_command(bytes(changed))
    assert taken  # a control's own data may change and still be a control: the gate reads it there

    document = {"kind": "control", "mode": "botlab", "target_id": "sim", "session": "session", "controller": "omo",
                "task": "run", "sequence": 1, "stamp": 0.0, "generation": 1, "expires_at": 0.04,
                "telemetry_follows": False, "output": {"ctrl": [0.5] * 12}, "targets": []}
    for change in ({"kind": "stop"}, {"mode": "effort"}, {"mode": "substep_pd"},
                   {"targets": [["hip", {"tau": 1.0}]]}, {"step_substeps": 4}):
        with pytest.raises(ValueError):
            omob.read_command(bytes(CODEC.encode_omo_command_frame({**document, **change})))


def test_the_layout_the_wire_lays_out_is_the_only_one_read(monkeypatch):
    """One-value sections leave padding, tables have their places and every field its value:
    each moved, widened or dirtied is refused; a name that is null or empty is the gate's to name."""
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    document = {"kind": "control", "mode": "botlab", "target_id": "sim", "session": "s", "controller": "omo",
                "task": "run", "sequence": 1, "stamp": 0.0, "generation": 1, "expires_at": 0.04,
                "telemetry_follows": False, "output": {
                    "ctrl": [0.5], "substepPd": {"target": [1.0], "kps": [2.0], "kds": [0.1], "effortMin": [-1],
                                                 "effortMax": [1], "ctrlIndices": [0], "qposIndices": [0],
                                                 "qvelIndices": [0]}}, "targets": []}
    frame = bytes(CODEC.encode_omo_command_frame(document))
    read = omob.read_command(frame)
    assert read.frame.output["ctrl"].tolist() == [0.5]
    assert read.frame.output["substepPd"]["kds"].tolist() == [float(np.float32(0.1))]
    _, count, strings_at, strings_size, descriptors_at = CODEC.COMMON_META_STRUCT.unpack_from(frame, 32)
    word = lambda at: struct.unpack_from("<I", frame, at)[0]  # noqa: E731
    edits = [(32, 1), (34, count + 1), (36, strings_at + 8), (40, strings_size + 1), (44, descriptors_at + 8),
             (28, word(28) + 8), (12, word(12) + 8), (12, word(12) - 8), (60, 1), (96, 2), (100, 2), (104, 1),
             (108, 1)]  # meta flags, a count, the string table, the descriptors, the meta size, the payload,
    #            the substeps, nu, pd_count, targets, reserved
    for at, value in edits:
        changed = bytearray(frame)
        struct.pack_into("<I", changed, at, value)
        with pytest.raises(ValueError):
            omob.read_command(bytes(changed)), (at, value)
    for at, value in ((4, 2), (5, 1), (6, CODEC.OMO_RECEIPT), (7, 40), (48, 2), (49, 1), (50, 0x14), (51, 1),
                      (50, 0x00)):
        changed = bytearray(frame)
        changed[at] = value
        with pytest.raises(ValueError):
            omob.read_command(bytes(changed)), (at, value)
    for index in range(count):
        at = descriptors_at + 32 * index
        for where, value in ((0, word(at) + 1), (4, 0), (6, CODEC.OMOB_F64LE), (7, 2), (8, word(at + 8) + 1),
                             (12, 1), (24, word(at + 24) + 8), (28, word(at + 28) + 4)):
            changed = bytearray(frame)
            struct.pack_into("<I" if where != 4 and where not in (6, 7) else "<H" if where == 4 else "<B",
                             changed, at + where, value)
            with pytest.raises(ValueError):
                omob.read_command(bytes(changed)), (index, where, value)
    spans = [(word(at + 24), word(at + 24) + word(at + 28)) for at in (descriptors_at + 32 * i for i in range(count))]
    for (start, end), (following, _) in zip(spans, spans[1:]):
        assert following - end == 4  # four bytes of padding align the next one-value section
        for at in (start, end, following - 1):
            changed = bytearray(frame)
            changed[at] ^= 0x80
            if at == start:  # the section's own value: still a control, another one
                assert omob.read_command(bytes(changed)).frame.output["ctrl" if start == spans[0][0] else "substepPd"] is not None
                continue
            with pytest.raises(ValueError):
                omob.read_command(bytes(changed))
    for cut in (8, 4, 1):
        with pytest.raises(ValueError):
            omob.read_command(frame[:-cut])
        with pytest.raises(ValueError):
            omob.read_command(frame + bytes(cut))
    # A name that is null or empty is a frame the wire lays out; the gate names it, as the JSON
    # wire's ``null`` or ``""``.
    for field in ("target_id", "session", "controller", "task"):
        for value in (None, ""):
            read = omob.read_command(bytes(CODEC.encode_omo_command_frame({**document, field: value})))
            assert getattr(read.frame, field) == value
            assert read.problem(gate_for(read.frame), now=0.0) == f"frame.{field}: must be a non-empty string"


def test_the_telemetry_frame_must_be_the_one_the_command_announced(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    link = omob.OmobLink(omob.load())
    frame = control({"ctrl": [0.5] * 12})
    alone, telemetry = omob.command_frames(frame, TELEMETRY)
    assert [alone, telemetry] == link.encode(COMMAND, transport.encode_frame(frame, telemetry=TELEMETRY))
    flagged = bytes(alone[:50]) + bytes([alone[50] | CODEC.OMO_COMMAND_TELEMETRY_FOLLOWS]) + bytes(alone[51:])

    def header(seq, generation, **other) -> bytes:
        return CODEC.HEADER_STRUCT.pack(CODEC.OMOB_MAGIC, other.get("version", 1), other.get("flags", 0),
                                        other.get("type", CODEC.OMO_TELEMETRY), other.get("header", 32), seq,
                                        other.get("size", len(b'{"calls":1}')), other.get("stamp", 0.0), generation,
                                        other.get("meta", 0))

    body = b'{"calls":1}'
    for other in (alone, telemetry, alone + telemetry + telemetry, flagged + telemetry[:-1],
                  flagged + telemetry[:40], flagged + header(2, 1) + body, flagged + header(1, 2) + body,
                  flagged + header(1, 1, flags=1) + body, flagged + header(1, 1, stamp=0.5) + body,
                  flagged + header(1, 1, meta=8) + body, flagged + header(1, 1, type=CODEC.OMO_INFO) + body,
                  flagged + header(1, 1, size=10) + body, flagged + header(1, 1, header=40) + body,
                  flagged + header(1, 1, version=2) + body, flagged + telemetry + b"\0", flagged + telemetry[:31]):
        with pytest.raises(ValueError):
            omob.read_command(other)


def test_the_telemetry_the_page_cannot_show_is_dropped_or_reduced_and_the_control_goes(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    link = omob.OmobLink(omob.load())
    frame = control({"ctrl": [0.25] * 12})
    for telemetry in (TELEMETRY, EXTENDED, {**TELEMETRY, "receipt_ms": 3}, {**TELEMETRY, "extra": 1},
                      {k: v for k, v in reversed(list(TELEMETRY.items()))}, {**TELEMETRY, "claimedKeys": []},
                      {**TELEMETRY, "decisions": [{"nodeId": "missing"}]},
                      {**TELEMETRY, "sceneEvents": [{"data": {"speed": 10 ** 400}}]},
                      {**TELEMETRY, "calls": -1}, {**TELEMETRY, "metrics": {"a": True}},
                      {**TELEMETRY, "compute_ms": None}, [1, 2], "text", {**TELEMETRY, "receipt_ms": "soon"},
                      {name: value for name, value in TELEMETRY.items() if name != "receipt_ms"}):
        reason, shown = judged(frame, telemetry)
        read = omob.read_command(b"".join(omob.command_frames(frame, telemetry)))
        assert reason is None and read.telemetry == shown
        assert read.send(1).frames == old_frames(link, frame, telemetry)
    # A telemetry frame whose text is not what the page shows: the control goes, shown what can be.
    alone = omob.command_frames(frame, None)[0]
    flagged = bytes(alone[:50]) + bytes([alone[50] | CODEC.OMO_COMMAND_TELEMETRY_FOLLOWS]) + bytes(alone[51:])
    for payload in (b"{}", b"[]", b"null", b"NaN", b"\xff\xfe", b'{"calls":1}', b'{"calls":true}'):
        read = omob.read_command(flagged + CODEC.HEADER_STRUCT.pack(
            CODEC.OMOB_MAGIC, 1, 0, CODEC.OMO_TELEMETRY, 32, 1, len(payload), 0.0, 1, 0) + payload)
        assert read.telemetry is None and read.send(1).frames == [alone], payload
    payload = json.dumps({**EXTENDED, "extra": 1}).encode()
    read = omob.read_command(flagged + CODEC.HEADER_STRUCT.pack(
        CODEC.OMOB_MAGIC, 1, 0, CODEC.OMO_TELEMETRY, 32, 1, len(payload), 0.0, 1, 0) + payload)
    assert read.telemetry == transport.display_data({**EXTENDED, "extra": 1}, CONTROL)
    [reduced] = [item for item in read.send(1).frames[1:]]
    [reference] = [item for item in old_frames(link, frame, {**EXTENDED, "extra": 1})[1:]]
    assert bytes(reduced) == bytes(reference)


# -- through the link: the page reads what the JSON path sent, the gate refuses alike --


class Stream:
    """What the service writes to the page on its raw socket end, read whole and split."""

    def __init__(self, sock):
        self.sock, self.reader = sock, CODEC.OmoWireReader()
        sock.settimeout(0.01)

    def read(self, seconds=0.1) -> list:
        """Every whole frame that comes within ``seconds``."""
        frames, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                data = self.sock.recv(65536)
            except (TimeoutError, socket.timeout):
                continue
            if not data:
                break
            frames.extend(self.reader.push(data))
        return frames


@contextlib.contextmanager
def served():
    """BotLab's page on its raw socket end, the service behind it and a controller behind the
    service: as `omo serve` and a host process stand, with nothing in between."""
    left, right = socket.socketpair()
    wire = WireBus()
    wire.attach(right)
    page = omob.OmobLink(omob.load())
    sim = local.LocalSimulation(wire, timeout=2)
    spinning = threading.Thread(target=wire.spin_forever, daemon=True)
    spinning.start()

    def publish(topic, message, **options):
        left.sendall(b"".join(page.encode(topic, message, **options)))

    try:
        publish(INFO, transport.encode_info(SCENE), keep=True)
        publish(STATE, INITIAL)
        soon(lambda: sim.state == INITIAL)
        yield sim, publish, Stream(left)
    finally:
        sim.disconnect()
        wire.close()
        spinning.join(5)
        left.close()
        right.close()


@contextlib.contextmanager
def controller(sim):
    with sim.attach(sim.page.connection) as fd:
        port = local.HostPort(os.dup(fd), 2)  # the link's own end closes with the attach
    try:
        yield port, RemoteAdapter(port, timeout_s=2)
    finally:
        port.close()


def exchange(send, stream, publish, state):
    """One command out of the controller while the page answers it as BotLab's page does:
    what the controller got for it, and every frame the page read."""
    result = []
    worker = threading.Thread(target=lambda: result.append(send()), daemon=True)
    worker.start()
    frames, deadline = [], time.monotonic() + 3
    while worker.is_alive() and time.monotonic() < deadline:
        frames += stream.read(0.02)
        commands = [frame for frame in frames if frame.header.type == CODEC.OMO_COMMAND]
        if commands:
            command = CODEC.decode_omo_command_frame(commands[0].bytes)
            publish(RECEIPT, transport.encode_receipt(Receipt(
                True, command.sequence, None, state.stamp, "sim", command.generation, command.session,
                command.kind)))
            break
    worker.join(5)
    assert not worker.is_alive(), "the controller was not answered"
    return result[0], frames + stream.read(0.05)


def as_json(port, frame, telemetry):
    """The JSON path, as the controller used to send: its text, then the wait for its receipt."""
    replies = []
    port.subscribe(RECEIPT, replies.append)
    port.publish(COMMAND, transport.encode_frame(frame, telemetry=telemetry))
    deadline = time.monotonic() + 3
    while not replies:
        assert time.monotonic() < deadline, "no receipt came"
        port.spin(0.05)
    return replies[0]


CASES = [
    ("accepted", control(CTRL), TELEMETRY, None),
    ("accepted with pd", control({**CTRL, "substepPd": pd(12)}), EXTENDED, None),
    ("accepted pd only", control({"substepPd": pd(12)}), None, None),
    ("accepted extra telemetry", control(CTRL), {**TELEMETRY, "extra": 1}, None),
    ("accepted invalid telemetry", control(CTRL), {**TELEMETRY, "calls": -1}, None),
    ("accepted no session yet", control(CTRL, session="later"), TELEMETRY, None),
    ("stale generation", control(CTRL, generation=2), TELEMETRY,
     "stale generation: the frame is from generation 2, the adapter is on 1"),
    ("other target", control(CTRL, target_id="robot"), None,
     "target mismatch: the frame is for 'robot', this adapter is 'sim'"),
    ("empty session", control(CTRL, session=""), None, "frame.session: must be a non-empty string"),
    ("no expiry", control(CTRL, expires_at=None), TELEMETRY, "frame.expires_at: must be a number of seconds"),
    ("expired", control(CTRL, expires_at=0.0), TELEMETRY, "expired at 0 s; the adapter clock reads 0 s"),
    ("no output", control(None), TELEMETRY, "expected BotLab ctrl and/or substepPd"),
    ("unknown output", control({**CTRL, "other": 1}), None, "expected BotLab ctrl and/or substepPd"),
    ("short ctrl", control({"ctrl": [1, 2]}), TELEMETRY, "expected finite ctrl[12]"),
    ("long ctrl", control({"ctrl": [0.0] * 13}), TELEMETRY, "expected finite ctrl[12]"),
    ("nan ctrl", control({"ctrl": [float("nan")] + [0.0] * 11}), TELEMETRY, "expected finite ctrl[12]"),
    ("inf ctrl", control({"ctrl": [0.0] * 11 + [float("inf")]}), None, "expected finite ctrl[12]"),
    ("incomplete pd", control({"substepPd": pd(12, kds=None)}), TELEMETRY, "incomplete substepPd buffers"),
    ("empty pd", control({"substepPd": pd(0)}), TELEMETRY, "incomplete substepPd buffers"),
    ("ctrl nothing beside pd", control({"ctrl": None, "substepPd": pd(12)}), TELEMETRY, "expected finite ctrl[12]"),
    ("pd nothing", control({"ctrl": [0.25] * 12, "substepPd": None}), TELEMETRY, "incomplete substepPd buffers"),
    ("pd tuple", control({"ctrl": [0.25] * 12, "substepPd": {**pd(12), "kds": tuple([0.5] * 12)}}), None, None),
    ("float index pd", control({"substepPd": pd(12, ctrlIndices=[float(index) for index in range(12)])}), None,
     "invalid substepPd.ctrlIndices index"),
    ("ragged pd", control({"substepPd": pd(12, kps=[20.0] * 11)}), TELEMETRY, "incomplete substepPd buffers"),
    ("nan pd", control({"substepPd": pd(12, kds=[0.5] * 11 + [float("nan")])}), None, "non-finite substepPd value"),
    ("effort pd", control({"substepPd": pd(12, effortMin=[-5.0] * 11 + [6.0])}), None,
     "substepPd effortMin exceeds effortMax"),
    ("index pd", control({"substepPd": pd(12, qvelIndices=list(range(11)) + [36])}), None,
     "invalid substepPd.qvelIndices index"),
    ("negative index pd", control({"substepPd": pd(12, ctrlIndices=[-1] + list(range(1, 12)))}), None,
     "invalid substepPd.ctrlIndices index"),
    ("duplicate pd", control({"substepPd": pd(12, ctrlIndices=[0] + list(range(11)))}), None,
     "duplicate substepPd actuator"),
]


#: The cases whose output is exactly the columns botlab-python hands over — whatever the gate
#: then says of their values. Every other case's output is one the JSON wire carries instead.
COLUMNS = ("accepted", "accepted with pd", "accepted pd only", "accepted extra telemetry",
           "accepted invalid telemetry", "accepted no session yet", "stale generation", "other target",
           "empty session", "no expiry", "expired", "no output", "short ctrl", "long ctrl", "nan ctrl",
           "inf ctrl", "empty pd", "ragged pd", "nan pd", "effort pd", "index pd", "negative index pd",
           "duplicate pd")


def test_only_what_the_wire_says_whole_goes_on_the_wire():
    """The writer takes a BotLab control whose buffers are the columns botlab-python hands over —
    whatever the gate then says of their values. A ``None`` buffer, a key the gate names, a column
    the codec would drop or flatten, a stop, joint targets: JSON, where the gate reads them as it
    always did — never an exception, never a half-said control."""
    assert {case[0] for case in CASES} - set(COLUMNS) == {
        "ctrl nothing beside pd", "pd nothing", "pd tuple", "float index pd", "incomplete pd", "unknown output"}
    for name, frame, telemetry, _ in CASES:
        coded = local.HostPort.encode_command(None, frame, telemetry)
        if name in COLUMNS:
            assert isinstance(coded, omob.Encoded), name
            continue
        assert type(coded) is str and coded == transport.encode_frame(frame, telemetry=telemetry), name
        with pytest.raises(omob.NotOnTheWire):
            omob.command_frames(frame, telemetry)
    stop = control(None, kind=STOP, mode="", expires_at=float("inf"))
    joint = CommandFrame("robot", 1, "s", "omo", "run", 1, 0.04, CONTROL, EFFORT, (("hip", Effort(0.5)),))
    for frame, telemetry in ((stop, {**TELEMETRY, "metrics": {"a": float("nan")}}), (joint, None),
                             (control(CTRL, mode=EFFORT), None), (control({**CTRL, "substep_pd": pd(2)}), None),
                             (control({"ctrl": (0.1,) * 12}), None),
                             (control({"substepPd": pd(2, ctrlIndices=[float(index) for index in range(2)])}), None),
                             (control({"ctrl": [0.0] * 12}, sequence=True), TELEMETRY)):
        text = local.HostPort.encode_command(None, frame, telemetry)
        assert type(text) is str and text == transport.encode_frame(frame, telemetry=telemetry)
    with pytest.raises(ValueError):  # a telemetry no JSON carries raises, as the JSON wire's did
        local.HostPort.encode_command(None, control(CTRL), {**TELEMETRY, "metrics": {"a": float("nan")}})
    with pytest.raises(omob.NotOnTheWire, match="flat column"):
        omob._payload([0.5], "<i4")


@pytest.mark.parametrize("case", [case[0] for case in CASES])
def test_the_page_reads_what_the_json_path_sent_and_the_gate_refuses_alike(case, monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    _, frame, telemetry, reason = next(item for item in CASES if item[0] == case)
    try:
        transport.encode_frame(frame, telemetry=telemetry)
    except ValueError:  # no JSON text carries this output: the controller's own writing of it raises
        legacy = None
    else:
        legacy = True
    runs = []
    for wire in ("json", "binary"):
        if wire == "json" and legacy is None:
            continue
        with served() as (sim, publish, stream), controller(sim) as (port, adapter):
            if wire == "json":
                receipt, frames = exchange(lambda: as_json(port, frame, telemetry), stream, publish, sim.state)
            else:
                receipt, frames = exchange(lambda: adapter.command(frame, telemetry=telemetry), stream, publish, sim.state)
            runs.append((receipt, [bytes(item.bytes) for item in frames], sim._command_count, sim._session,
                         sim._pending is None))
    coded = runs[-1]
    assert (reason is None) == coded[0].accepted and (coded[0].reason or "").startswith(reason or ""), coded[0]
    assert coded[2:] == [(1, frame.session, True), (0, None, True)][reason is not None]  # answered, or never sent
    assert len(coded[1]) == (2 if reason is None and telemetry is not None and transport.display_data(telemetry, CONTROL)
                             else 1 if reason is None else 0)
    if legacy:
        assert coded == runs[0], (coded[0], runs[0][0])
    whole = CODEC.OmoWireReader().push(b"".join(coded[1]))
    assert [item.header.stamp for item in whole if item.header.type == CODEC.OMO_COMMAND] == [1.0] * (reason is None)


def test_what_float32_cannot_carry_is_refused_instead_of_sent_on(monkeypatch):
    """The JSON wire checked a float64 and sent its float32: 1e39 passed the gate and reached the
    page as an infinity. On this wire what is checked is what is sent."""
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    with served() as (sim, publish, stream), controller(sim) as (port, adapter):
        frame = control({"ctrl": [0.0] * 11 + [1e39]})
        receipt, frames = exchange(lambda: adapter.command(frame), stream, publish, sim.state)
        assert not receipt.accepted and receipt.reason == "expected finite ctrl[12]" and frames == []
        assert sim.idle_marker() == (1, 0)
        (legacy,) = [item for item in exchange(lambda: as_json(port, frame, None), stream, publish, sim.state)[1]
                     if item.header.type == CODEC.OMO_COMMAND]
        assert math.isinf(CODEC.decode_omo_command_frame(legacy.bytes).output.ctrl[-1])


def test_the_generation_is_rewritten_in_both_frames(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    frame, telemetry = control({**CTRL, "substepPd": pd(4)}), EXTENDED
    with served() as (sim, publish, stream):
        # The page reloads and counts from 1 again; the service counts on from where it was.
        publish(INFO, transport.encode_info(SCENE), keep=True)
        publish(STATE, INITIAL)
        soon(lambda: sim._offset == 1 and sim.state.generation == 2)
        with controller(sim) as (port, adapter):
            assert adapter.generation == 2
            receipt, frames = exchange(lambda: adapter.command(replace(frame, generation=2), telemetry=telemetry),
                                       stream, publish, sim.state)
            assert receipt.accepted and receipt.generation == 2
            assert [item.header.generation for item in frames] == [1, 1]
            assert frames == CODEC.OmoWireReader().push(b"".join(omob.command_frames(frame, telemetry)))
            # The page steps once, in its own numbering, and the host follows it there.
            publish(STATE, replace(INITIAL, generation=1, sequence=1, stamp=0.02, session="session", status="active"))
            assert adapter.advance().sequence == 1 and sim.state.generation == 2
            again, frames = exchange(lambda: adapter.command(replace(frame, generation=1, sequence=2)), stream,
                                     publish, sim.state)
            assert not again.accepted and frames == []
            assert "stale generation: the frame is from generation 1, the adapter is on 2" in again.reason


def test_controls_run_in_lockstep_and_the_stop_is_answered(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    stop = replace(control(None), kind=STOP, mode="", sequence=3, expires_at=float("inf"))
    outcome = []

    def host(adapter):
        try:
            for sequence in (1, 2, 3):
                frame = control({"ctrl": [0.1 * sequence] * 12}, sequence=sequence,
                                expires_at=0.04 + 0.02 * sequence)
                assert adapter.command(frame, telemetry=EXTENDED).accepted
                assert adapter.advance().sequence == sequence
            assert adapter.command(stop).accepted
            outcome.append("done")
        except Exception as error:  # told to the test, not lost with the thread
            outcome.append(error)

    with served() as (sim, publish, stream), controller(sim) as (_, adapter):
        state, seen, answered = INITIAL, [], []
        worker = threading.Thread(target=host, args=(adapter,), daemon=True)
        worker.start()
        deadline = time.monotonic() + 10
        while worker.is_alive() and time.monotonic() < deadline:
            seen += stream.read(0.02)
            for frame in [item for item in seen if item.header.type == CODEC.OMO_COMMAND]:
                if frame in answered:
                    continue
                answered.append(frame)
                command = CODEC.decode_omo_command_frame(frame.bytes)
                publish(RECEIPT, transport.encode_receipt(Receipt(
                    True, command.sequence, None, state.stamp, "sim", 1, command.session, command.kind)))
                if command.kind != STOP:
                    state = replace(state, sequence=command.sequence, stamp=state.stamp + 0.02,
                                    session="session", status="active")
                    publish(STATE, state)
        worker.join(5)
        assert outcome == ["done"] and not worker.is_alive()
        assert sim._stop == stop and sim._confirmed and sim._pending is None
    page, arrived = omob.OmobLink(omob.load()), []
    page.receive(bytearray(b"".join(bytes(frame.bytes) for frame in seen)), arrived)
    assert [topic for topic, _, _ in arrived] == [COMMAND] * 4
    controls = [transport.decode_web_command(text) for _, text, _ in arrived]
    assert [(wire.sequence, wire.kind, wire.expires_at) for wire, _ in controls] == [
        (1, CONTROL, 0.06), (2, CONTROL, 0.08), (3, CONTROL, 0.1), (3, STOP, float("inf"))]
    assert [shown for _, shown in controls] == [EXTENDED, EXTENDED, EXTENDED, None]


def test_nothing_of_a_control_is_json_on_the_way(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    for name in ("encode_frame", "decode_relay_command", "decode_web_command", "decode_frame"):
        monkeypatch.setattr(transport, name, lambda *_, what=name, **__: pytest.fail(f"{what} on the local link"))
    with served() as (sim, publish, stream), controller(sim) as (_, adapter):
        receipt, frames = exchange(lambda: adapter.command(control(CTRL), telemetry=TELEMETRY),
                                   stream, publish, sim.state)
        assert receipt.accepted
        assert [item.header.type for item in frames] == [CODEC.OMO_COMMAND, CODEC.OMO_TELEMETRY]
        assert CODEC.decode_omo_control_frame(frames[1].bytes).document == TELEMETRY


def deliver(page, done):
    """Spin a page of this process until ``done`` holds, in real time: the service runs in a
    thread of its own."""
    deadline = time.monotonic() + 5
    while not done():
        assert time.monotonic() < deadline, "nothing arrived"
        page.spin(0.01)
        time.sleep(0.002)


def test_a_page_on_the_json_envelope_reads_the_control_as_text():
    page, commands, results = Browser(), [], []
    web = local.LocalSimulation(page, timeout=2)
    page.subscribe(COMMAND, commands.append)
    scene = replace(BROWSER, dimensions={"nq": 2, "nv": 2, "nu": 2})
    page.publish(INFO, transport.encode_info(scene))
    page.publish(STATE, transport.encode_state(INITIAL))
    page.spin(0.01)
    assert web.info == scene
    answer = lambda: page.publish(  # noqa: E731  the page answers in the numbering the service counts in
        RECEIPT, transport.encode_receipt(Receipt(True, 1, None, 0, "sim", web.state.generation, "session", CONTROL)))
    frame = control({"ctrl": [0.25, -0.5]}, expires_at=0.04)
    with controller(web) as (port, adapter):
        worker = threading.Thread(target=lambda: results.append(adapter.command(frame, telemetry=TELEMETRY)), daemon=True)
        worker.start()
        deliver(page, lambda: commands)
        assert commands == [transport.encode_frame(frame, telemetry=TELEMETRY)]
        answer()
        deliver(page, lambda: not worker.is_alive())
        worker.join(5)
    assert results == [Receipt(True, 1, None, 0, "sim", 1, "session", CONTROL)]
    # What float32 carries is what it reads: the numbers are the frames'.
    commands.clear()
    soon(lambda: web._host is None)  # the service saw the controller's end go
    page.publish(INFO, transport.encode_info(scene))  # and the page loads its model again
    page.publish(STATE, transport.encode_state(INITIAL))
    page.spin(0.01)
    with controller(web) as (port, adapter):
        worker = threading.Thread(target=adapter.command, args=(
            control({"ctrl": [0.1, 0.2]}, generation=web.state.generation, expires_at=0.04),), daemon=True)
        worker.start()
        deliver(page, lambda: commands)
        answer()
        deliver(page, lambda: not worker.is_alive())
        worker.join(5)
    generation = web.state.generation - web._offset  # as the page counts generations, as the JSON wire wrote it
    rounded = control({"ctrl": np.asarray([0.1, 0.2], dtype="<f4").tolist()}, generation=generation, expires_at=0.04)
    exact = control({"ctrl": [0.1, 0.2]}, generation=generation, expires_at=0.04)
    assert commands == [transport.encode_frame(rounded)] != [transport.encode_frame(exact)]


@pytest.mark.parametrize("body", [b"", b"OMOB", bytes(200), b"C{}", b"B", pickle.dumps(control(CTRL))])
def test_what_is_not_a_control_s_frames_ends_the_link_and_reaches_no_page(body):
    with served() as (sim, publish, stream), controller(sim) as (port, _):
        local._send(port._socket, b"B" + body)
        with pytest.raises(AdapterError, match="disconnected"):
            port.spin(2)
        assert sim._host is None and sim.idle_marker() == (1, 0)
        assert stream.read(0.1) == []


def test_a_frame_cut_short_or_stretched_ends_the_link():
    frame = b"".join(omob.command_frames(control(CTRL), TELEMETRY))
    for body in (frame[:-1], frame + b"\0", frame[:112], frame[:200] + frame[200:-4]):
        with served() as (sim, publish, stream), controller(sim) as (port, _):
            local._send(port._socket, b"B" + body)
            with pytest.raises(AdapterError, match="disconnected"):
                port.spin(2)
            assert sim._host is None and sim.idle_marker() == (1, 0) and stream.read(0.1) == []


def test_a_stop_and_joint_targets_are_sent_as_json():
    parent, child = socket.socketpair()
    stop = control(None, kind=STOP, mode="", expires_at=float("inf"))
    joint = CommandFrame("robot", 1, "s", "omo", "run", 1, 0.04, CONTROL, EFFORT, (("hip", Effort(0.5)),))
    with parent, child, contextlib.closing(local.HostPort(child.detach(), 1)) as port:
        for frame in (stop, joint):
            text = port.encode_command(frame, None)
            assert type(text) is str and text == transport.encode_frame(frame)
            port.publish(COMMAND, text)
        port.publish(COMMAND, port.encode_command(control(CTRL), TELEMETRY))
        inbox = local._Inbox(parent)
        assert inbox.receive(1) == b"H"
        assert [inbox.receive(1)[:1] for _ in range(3)] == [b"C", b"C", b"B"]


def test_a_peer_on_the_json_envelope_takes_what_is_on_botlab_wire_as_text(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    frame = control({"ctrl": [0.25]})
    bus = WireBus()
    assert bus.page_wire is False
    read = omob.read_command(b"".join(omob.command_frames(frame, TELEMETRY)))
    assert bus._encode(COMMAND, read.send(1), keep=False) == [
        envelope(COMMAND, transport.encode_frame(frame, telemetry=TELEMETRY))]
    link = omob.OmobLink(omob.load())
    assert link.encode(COMMAND, read.send(1)) == omob.command_frames(frame, TELEMETRY)


