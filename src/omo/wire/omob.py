"""BotLab's wire on the controller pipe: OMOB v1 (OMO Binary).

The BotLab page speaks OMOB v1 and nothing else (BotLab's
``dev-docs/omo-binary-wire-spec.md``): every frame is a 32-byte little-endian
header and one payload — a binary data plane for the state, the command, the
receipt and the sensors, and a control plane of one JSON document. OMO's own
peers — its tests, ``omo wire sim``, ``omo ros relay`` — still speak the JSON
envelope. A link reads which one the peer speaks in the peer's first four
bytes and keeps to it for as long as that peer is there.

The frames are ``botlab.hil.omob``'s, checked frame for frame against
BotLab's golden. What crosses the bus is what always did: the OMO topics and
the management ones. A control-plane document is handed over as its JSON
text, as on the JSON wire. The data plane is handed over as the contract's
own objects — a :class:`~omo.contract.RobotState` with its sensors, a
:class:`~omo.contract.Receipt` — never as a document to be parsed again.

Sensors travel in frames of their own, each naming the state it was read
with. The latest sample of every slot is kept for the generation it came in,
and the state is handed over with them. Nothing on the wire says when a
state's sensors have all arrived, so the page sends them before the state
they belong to: a state is complete when it is read.
"""

from __future__ import annotations

import dataclasses
import json
import math
import struct
import threading
import time

import numpy as np

from .. import transport
from .._errors import OmoError
from ..bus import (
    COMMAND,
    DETACH,
    INFO,
    MANAGE_EVENT,
    MANAGE_REPLY,
    MANAGE_REQUEST,
    RECEIPT,
    RESET,
    STATE,
)
from ..contract import (
    SIMULATION_INPUTS,
    CommandFrame,
    FloatVector,
    InputStatus,
    Receipt,
    RobotState,
)

#: What an OMOB v1 frame begins with: the magic ``0x424F4D4F`` as the little-endian header writes it.
MAGIC = b"OMOB"
HEADER_BYTES = 32
#: Binary upload frame carrying UTF-8 JSON metadata (length in header meta_size) followed by raw/gzip bytes.
OMO_BLOB_PUT = 0x18

_PROMISED = "a command that announced telemetry was not followed by a telemetry frame"
_STRAY = "a telemetry frame is not the one its command announced"


class Frames:
    """``botlab.hil.omob`` once loaded, with the topic each of its control frames carries."""

    def __init__(self, frames):
        self.frames = frames
        self.topics = {
            frames.OMO_INFO: INFO,
            frames.OMO_RESET: RESET,
            frames.OMO_MANAGE_REQUEST: MANAGE_REQUEST,
            frames.OMO_MANAGE_REPLY: MANAGE_REPLY,
            frames.OMO_MANAGE_EVENT: MANAGE_EVENT,
            frames.OMO_SIM_DETACH: DETACH,
        }


_loaded = None  # the codec once loaded, or why it cannot be


def load() -> Frames | None:
    """The frame codec, or ``None`` where it cannot be imported: then this board has no BotLab
    page to serve, and :func:`missing` says why. The pinned botlab-python imports on every Python
    OMO supports, so one that does not is a broken pin or install, not an old interpreter."""
    global _loaded
    if _loaded is None:
        try:
            from botlab.hil import omob
        except Exception as error:  # ImportError, or a module that does not finish importing
            _loaded = f"{type(error).__name__}: {error}"
        else:
            _loaded = Frames(omob)
    return None if isinstance(_loaded, str) else _loaded


def missing() -> str | None:
    """Why :func:`load` answers ``None`` on this board, when it does."""
    load()
    return _loaded if isinstance(_loaded, str) else None


def speaks_omob(buffer) -> bool:
    """Whether what a peer sent begins as an OMOB v1 frame. The JSON envelope begins with a
    four-byte length, and the magic read as one is far past the frame limit: no JSON peer
    begins with it."""
    return len(buffer) >= len(MAGIC) and bytes(memoryview(buffer)[: len(MAGIC)]) == MAGIC


def _text(message) -> str:
    if not isinstance(message, str):
        raise ValueError(f"[omo] a control-plane document is text, not {type(message).__name__}")
    return message


def _count(value) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _floats(values):
    """A section's values as the contract's column of floats — ``None`` without one, or with a
    value that is not finite. The column is checked in C and kept as the array
    :class:`~omo.contract.FloatVector` wraps: its own copy, so it holds nothing of the frame
    it came in, and no element is boxed into a Python float on the hot path."""
    if values is None:
        return None
    if values.dtype == np.float32:
        if not math.isfinite(float(values.sum(dtype=np.float64))):
            return None
    elif not bool(np.isfinite(values).all()):
        return None
    array = values.copy()
    array.flags.writeable = False
    return FloatVector(array)


def _column(values):
    """A section's values as the JSON wire's text carries them: a tuple of floats, or ``None``
    — ``null`` on the wire — for a column that is not finite."""
    column = _floats(values)
    return None if column is None else tuple(column)


def _finite(values) -> bool:
    """Whether a column is finite as it came: a list or a tuple value by value, with no array
    made of it, an array in one call."""
    if isinstance(values, (list, tuple)):
        try:
            return all(map(math.isfinite, values))
        except TypeError:  # not a number: not a finite one either
            return False
    return values.ndim == 1 and bool(np.isfinite(values).all())


def _broken(detail: str) -> ValueError:
    return ValueError(f"[omo] what came from the peer is not an OMOB v1 frame: {detail}")


def _shortest(value) -> float:
    """The number the page's slider showed. A float32 0.85 widens to 0.8500000238, over a
    limit of 0.85. Its shortest spelling is the 0.85 that was sent."""
    return float(str(value))


def _float32(values) -> bytes:
    """Values as the float32 bytes a sensor slot is made of."""
    return np.ascontiguousarray(values, dtype="<f4").tobytes()


_F32 = np.dtype("<f4")


def _normalized(values, scale: int) -> bytes:
    """Whole-number pixels as float32 in [0, 1]: one pass, the conversion and the division
    together, where a cast and then a division each go over the image once."""
    return np.divide(values, scale, dtype=_F32).tobytes()


def _image(entry) -> bytes:
    """A camera image as the controller reads it: RGB and depth as float32 normalized to [0, 1]."""
    size = entry.height * entry.width
    kind = entry.kind
    if kind in ("jpeg", "rgb8"):
        # A JPEG is decoded by the fastest decoder installed; one that cannot be read whole is refused.
        pixels = load().frames.decode_rgb_jpeg(entry.data) if kind == "jpeg" else entry.data
        if pixels.size != size * 3:
            raise ValueError(f"[omo] a {kind} frame of {pixels.size} bytes is not {entry.width}x{entry.height}")
        return _normalized(pixels, 255)
    data = entry.data
    if data.size != size:
        raise ValueError(f"[omo] a {kind} frame of {data.size} values is not {entry.width}x{entry.height}")
    if kind == "depth16":
        return _normalized(data, 65535)
    return _float32(data)


class _Samples:
    """The latest sample of each of one sensor's slots, in the order the controller reads them: a
    float sensor's slots by index; a camera's images by channel, then the frame's age, then its
    gimbal angles. The order is found again only when a slot the sensor never had arrives. In
    realtime a new sample goes into a copy: a state that waits keeps the table it came with."""

    __slots__ = ("floats", "images", "age", "angles", "order")

    def __init__(self) -> None:
        self.floats = {}
        self.images = {}
        self.age = None
        self.angles = None
        self.order = None  # (the floats' channels, the images'), in order

    def copied(self) -> _Samples:
        other = _Samples()
        other.floats = dict(self.floats)
        other.images = dict(self.images)
        other.age = self.age
        other.angles = self.angles
        other.order = self.order
        return other

    def keep(self, entry) -> None:
        # An image is 2-D, whatever carries it: a camera's depth goes out as 16-bit or as the floats
        # the renderer read. A float sensor's slot is 1-D, whatever its index.
        if entry.kind != "float" or len(entry.dims) == 2:
            if self.order is not None and entry.channel not in self.images:
                self.order = None
            self.images[entry.channel] = _image(entry)
        else:
            if self.order is not None and entry.channel not in self.floats:
                self.order = None
            self.floats[entry.channel] = _float32(entry.data)
        if entry.age_steps is not None:
            self.age = _float32(np.array([entry.age_steps]))
        if entry.gimbal is not None:
            self.angles = _float32(np.array([entry.gimbal["pan"], entry.gimbal["tilt"]]))

    def slots(self) -> tuple:
        if self.order is None:
            self.order = (sorted(self.floats), sorted(self.images))
        floats, images = self.order
        slots = [self.floats[index] for index in floats]
        slots += [self.images[channel] for channel in images]
        if self.age is not None:
            slots.append(self.age)
        if self.angles is not None:
            slots.append(self.angles)
        return tuple(slots)


def _inputs(items, bad: bool):
    if not bad and len(items) == 1 and items[0].name == "simulation" and items[0].valid:
        return SIMULATION_INPUTS  # the one descriptor a valid browser sample has, made once
    parsed = tuple(InputStatus(item.name, item.valid) for item in items)
    if bad:
        parsed += (InputStatus(transport.UNREADABLE, False),)
    return SIMULATION_INPUTS if parsed == SIMULATION_INPUTS else parsed


def _receipt(view) -> Receipt:
    return Receipt(
        view.accepted, view.sequence, view.reason, view.stamp,
        view.target_id, view.generation, view.session, view.kind,
    )


_TELEMETRY_HEADER = struct.Struct("<BBHHHIddd")
_TELEMETRY_NAME_LEN = struct.Struct("<H")
_TELEMETRY_FLOAT = struct.Struct("<d")
_OMOB_WIRE_HEADER = struct.Struct("<IBBBBIIdII")
_TELEMETRY_BIN_VERSION = 1
_TELEMETRY_FLAG_RECEIPT_MS = 0x01
_TELEMETRY_FLAG_EXTRA_JSON = 0x02


def _encode_binary_telemetry(omob, telemetry: dict, seq: int, generation: int) -> bytes:
    """Compact binary OMO_TELEMETRY frame: zero JSON on the 200 Hz hot path unless extra fields exist."""
    metrics = telemetry.get("metrics") or {}
    readback = telemetry.get("readback") or {}
    receipt_ms = telemetry.get("receipt_ms")
    extra = {
        key: telemetry[key]
        for key in ("sceneEvents", "decisions", "claimedKeys")
        if key in telemetry and telemetry[key] is not None
    }
    flags = (_TELEMETRY_FLAG_RECEIPT_MS if receipt_ms is not None else 0) | (
        _TELEMETRY_FLAG_EXTRA_JSON if extra else 0
    )
    parts = [
        _TELEMETRY_HEADER.pack(
            _TELEMETRY_BIN_VERSION,
            flags,
            len(metrics),
            len(readback),
            0,
            int(telemetry.get("calls", 0)),
            float(telemetry.get("inference_ms", 0.0)),
            float(telemetry.get("compute_ms", 0.0)),
            float(receipt_ms) if receipt_ms is not None else 0.0,
        )
    ]
    for scalars in (metrics, readback):
        for name, value in scalars.items():
            encoded = name.encode("utf-8")
            parts.append(_TELEMETRY_NAME_LEN.pack(len(encoded)))
            parts.append(encoded)
            parts.append(_TELEMETRY_FLOAT.pack(float(value)))
    if extra:
        parts.append(json.dumps(extra, separators=(",", ":"), allow_nan=False).encode("utf-8"))
    payload = b"".join(parts)
    header = _OMOB_WIRE_HEADER.pack(
        omob.OMOB_MAGIC,
        omob.OMOB_VERSION,
        0,
        omob.OMO_TELEMETRY,
        omob.OMOB_HEADER_BYTES,
        seq,
        len(payload),
        0.0,
        generation,
        0,
    )
    return header + payload


def _decode_binary_telemetry(payload: memoryview) -> dict:
    version, flags, metric_count, readback_count, _, calls, inference_ms, compute_ms, receipt_val = (
        _TELEMETRY_HEADER.unpack_from(payload, 0)
    )
    if version != _TELEMETRY_BIN_VERSION:
        raise ValueError(f"unsupported binary telemetry version {version}")
    offset = _TELEMETRY_HEADER.size

    def read_scalars(count: int) -> dict[str, float]:
        nonlocal offset
        out: dict[str, float] = {}
        for _ in range(count):
            (name_len,) = _TELEMETRY_NAME_LEN.unpack_from(payload, offset)
            offset += 2
            name = bytes(payload[offset:offset + name_len]).decode("utf-8")
            offset += name_len
            (val,) = _TELEMETRY_FLOAT.unpack_from(payload, offset)
            offset += 8
            out[name] = val
        return out

    metrics = read_scalars(metric_count)
    readback = read_scalars(readback_count)
    doc: dict = {
        "metrics": metrics,
        "readback": readback,
        "calls": calls,
        "inference_ms": inference_ms,
        "compute_ms": compute_ms,
        "receipt_ms": receipt_val if (flags & _TELEMETRY_FLAG_RECEIPT_MS) else None,
    }
    if flags & _TELEMETRY_FLAG_EXTRA_JSON:
        doc.update(json.loads(bytes(payload[offset:]).decode("utf-8")))
    return doc


def _command_text(command, telemetry=None) -> str:
    """The JSON wire's text of an OMOB command: the document a JSON peer would
    have sent for it, so that every reader reads it the same way — and what
    is wrong in it stays wrong there, for the gate to name."""
    output = command.output
    document = {}
    if output is not None:
        if output.ctrl is not None:
            document["ctrl"] = _column(output.ctrl)
        if output.substep_pd:
            document["substepPd"] = {
                field: [int(value) for value in values] if field.endswith("Indices") else _column(values)
                for field, values in output.substep_pd.items()
            }
    return json.dumps({
        "target_id": command.target_id, "generation": command.generation, "session": command.session,
        "controller": command.controller, "task": command.task, "sequence": command.sequence,
        "expires_at": None if command.expires_at == math.inf else command.expires_at,
        "kind": command.kind, "mode": command.mode, "targets": [[joint, dict(fields)] for joint, fields in command.targets],
        "output": document or None,
        **({"telemetry": telemetry} if telemetry is not None else {}),
    }, allow_nan=False, separators=(",", ":"))


def _declared(project):
    """The parameters a reset subscribed, in the order the page then sends their values."""
    return list(project["parameters"]) if project and "parameters" in project else None


_STATE_STRING_TABLE = 32
_STATE_FIXED_AT = 48
_STATE_TAIL_AT = 48 + 48
_STATE_RESERVED_AT = 48 + 56
_STATE_INPUTS_AT = 112
_STATE_STR_REF = struct.Struct("<II")
_STATE_FIXED = struct.Struct("<BBHIIIII")
_STATE_TAIL = struct.Struct("<qII")
_STATE_RESERVED = struct.Struct("<II")


class PendingState:
    """A realtime STATE frame read only at its fixed header and string references.

    The board receives states faster than the controller consumes them. An intermediate state
    is checked and stored as its original bytes with the sensor snapshot it was sampled with;
    only the state actually delivered to the controller is decoded whole. ``decode()`` builds
    that state from the same frame and the same sensor snapshot, never from newer samples."""

    __slots__ = (
        "frame", "target_id", "generation", "sequence", "stamp", "status", "paused",
        "reason", "session", "last_applied_command_seq", "_link", "_samples", "_parameters",
    )

    def __init__(self, link, frame, target_id, generation, sequence, stamp, status, paused,
                 reason, session, last_applied_command_seq, samples, parameters):
        self._link = link
        self.frame = frame
        self.target_id = target_id
        self.generation = generation
        self.sequence = sequence
        self.stamp = stamp
        self.status = status
        self.paused = paused
        self.reason = reason
        self.session = session
        self.last_applied_command_seq = last_applied_command_seq
        self._samples = samples
        self._parameters = parameters

    def await_sensors(self, expected: frozenset[str], timeout: float = 0.5) -> None:
        """Wait briefly for the dedicated omo-sensor lane to deliver the initial generation's
        subscribed sensors when STATE arrives ahead of SENSOR across the two TCP sockets."""
        if not expected:
            return
        if self._samples is not None and expected <= self._samples.keys():
            return
        waited = self._link.wait_for_sensors(self.generation, expected, timeout=timeout)
        if waited is not None:
            self._samples = waited

    def decode(self) -> RobotState:
        """The whole state, with references of its own to its images."""
        return self._link._decode_pending(self)
def _command_document(frame: CommandFrame, telemetry, stamp: float) -> dict:
    """The document BotLab's codec encodes a command frame from."""
    return {
        "kind": frame.kind, "mode": frame.mode, "target_id": frame.target_id,
        "session": frame.session, "controller": frame.controller, "task": frame.task,
        "sequence": frame.sequence, "stamp": stamp, "generation": frame.generation,
        "expires_at": frame.expires_at, "telemetry_follows": telemetry is not None,
        "output": frame.output,
        "targets": [(name, {field: getattr(target, field) for field in target.__dataclass_fields__})
                    for name, target in frame.targets],
    }


def _has_expiry(expires) -> bool:
    """Whether the codec writes an expiry: a stop frame's infinity is written as none."""
    return expires is not None and not (isinstance(expires, float) and math.isinf(expires) and expires > 0)


def _offsets(spec) -> list:
    """The byte offset of every field of a ``struct.Struct``, in its order."""
    offsets, at, count = [], 0, ""
    for code in spec.format.lstrip("<>=!"):
        if code.isdigit():
            count += code
            continue
        for _ in range(int(count or 1)):
            offsets.append(at)
            at += struct.calcsize(code)
        count = ""
    return offsets


def _structure(frame: CommandFrame):
    """What of a command decides the layout of its frame: the keys of its output and the length of
    every column of it — or ``None`` for a frame the codec keeps to itself: one with joint targets,
    with numbers of a type the gate would not pass, or with columns that are not lists."""
    output = frame.output
    if frame.targets != () or type(frame.sequence) is not int or type(frame.generation) is not int:
        return None
    if output is None:
        return ()
    if type(output) is not dict or not output or not output.keys() <= {"ctrl", "substepPd", "substep_pd"}:
        return None
    ctrl, columns = output.get("ctrl"), output.get("substep_pd", output.get("substepPd"))
    if ctrl is not None and (type(ctrl) is not list or not ctrl):
        return None
    if columns is not None and (type(columns) is not dict or not columns
                                or any(type(column) is not list for column in columns.values())):
        return None
    return (tuple(output), None if ctrl is None else len(ctrl),
            None if columns is None else (tuple(columns), *(len(column) for column in columns.values())))


def _layout(frame: CommandFrame, telemetry):
    """What of a command decides the layout of its frame, as a key — or ``None`` for a frame the
    codec keeps to itself: one with numbers of a type the gate would not pass."""
    structure = _structure(frame)
    if structure is None or (frame.expires_at is not None and type(frame.expires_at) not in (int, float)):
        return None
    return (frame.kind, frame.mode, frame.target_id, frame.session, frame.controller, frame.task,
            telemetry is not None, _has_expiry(frame.expires_at), structure)


_PD_PREFIX = "substepPd."


class _CommandShape:
    """One layout of command frame, as BotLab's codec wrote it once, and what changes per command.

    Of the commands of one layout only the sequence, the stamp, the generation, the expiry and
    the output's columns change; the strings, the descriptors and every other field are the
    codec's bytes of the first one, copied. The frame is read with the codec's own structure
    definitions, and proved against the codec on a second command of the layout before it is used:
    what it patches is what the codec encodes, byte for byte. A column is written by the
    ``struct.Struct`` of its own, made once with the layout: a command makes no array and no
    bytes of its columns.

    A link keeps one per layout of the session in hand (``_layout``): a command that carries
    telemetry is another layout from one that does not, and in a run they alternate — at the
    telemetry's rate — so one shape for the last command alone would be made again every other beat.
    """

    __slots__ = ("frame", "structure", "kind", "mode", "target_id", "session", "controller", "task",
                 "follows", "expiry", "_varying", "_payload", "_at", "_double", "_expiry_at", "_columns",
                 "_header")

    @classmethod
    def of(cls, codec, frame: CommandFrame, telemetry, stamp: float, layout: tuple):
        """The layout ``layout`` (``_layout``), holding the codec's bytes of ``frame`` — or
        ``None``: a frame the layout does not cover, which the codec keeps."""
        self = cls(codec, frame, telemetry, stamp, layout[-1])
        return self if self.frame is not None else None

    def __init__(self, codec, frame: CommandFrame, telemetry, stamp: float, structure):
        if codec.HEADER_STRUCT.format.lstrip("<>=!")[5:9] != "IIdI":
            raise OmoError("[omo] the OMOB header does not carry sequence, size, stamp and generation in a row")
        self._varying, self._double = struct.Struct("<IIdI"), struct.Struct("<d")
        self._at = _offsets(codec.HEADER_STRUCT)[5]
        self.structure = structure
        self.kind, self.mode, self.task = frame.kind, frame.mode, frame.task
        self.target_id, self.session, self.controller = frame.target_id, frame.session, frame.controller
        self.follows, self.expiry = telemetry is not None, _has_expiry(frame.expires_at)
        base = bytearray(codec.encode_omo_command_frame(_command_document(frame, telemetry, stamp)))
        self.frame = None
        self._header = codec.HEADER_STRUCT.unpack_from(base)
        self._payload = self._header[6]
        self._expiry_at = codec.FIXED_META_AT + _offsets(codec.COMMAND_FIXED_STRUCT)[4]
        _, count, str_off, str_len, desc_off = codec.COMMON_META_STRUCT.unpack_from(base, codec.META_FLAGS_AT)
        strings = base[str_off:str_off + str_len]
        self._columns = []  # (the column of the output, its packer, the dtype the codec gave it, where it lies, how many values it holds)
        for index in range(count):
            fields = codec.DESCRIPTOR_STRUCT.unpack_from(base, desc_off + index * codec.DESCRIPTOR_BYTES)
            name = bytes(strings[fields[0]:fields[0] + fields[1]]).decode("utf-8")
            if name == "ctrl" and fields[2] == codec.OMOB_F32LE:
                field, dtype, code = "ctrl", "<f4", "f"
            elif name.startswith(_PD_PREFIX) and fields[2] in (codec.OMOB_F32LE, codec.OMOB_I32LE):
                field = name[len(_PD_PREFIX):]
                dtype, code = ("<f4", "f") if fields[2] == codec.OMOB_F32LE else ("<i4", "i")
            else:
                return  # a section this does not patch: the codec encodes this layout
            length = fields[4]  # the descriptor's one dimension
            self._columns.append((field, struct.Struct(f"<{length}{code}"), dtype, fields[8], length))
        self.frame = base
        self._prove(codec, frame, telemetry, stamp)

    def _prove(self, codec, frame: CommandFrame, telemetry, stamp: float):
        """Patch a second command of this layout and hold it against what the codec makes of it."""
        output = frame.output or {}
        probe = dict(output)
        if "ctrl" in probe:
            probe["ctrl"] = [-1e30 - i for i in range(len(probe["ctrl"]))]
        columns = output.get("substep_pd", output.get("substepPd"))
        if columns is not None:
            probe["substep_pd" if "substep_pd" in output else "substepPd"] = {
                field: [3.5 + i for i in range(len(column))] if field in codec.PD_VALUE_FIELDS
                else [7 + i for i in range(len(column))] for field, column in columns.items()}
        expires = frame.expires_at
        other = dataclasses.replace(
            frame, sequence=(frame.sequence + 1) & 0xFFFFFFFF, generation=(frame.generation + 1) & 0xFFFFFFFF,
            expires_at=expires + 0.5 if self.expiry and type(expires) is float else expires,
            output=probe if output else None,
        )
        stamp += 0.5
        if self.encode(other, stamp) != codec.encode_omo_command_frame(_command_document(other, telemetry, stamp)):
            raise OmoError("[omo] the OMOB command frame of this layout does not patch as the codec encodes it")

    def encode(self, frame: CommandFrame, stamp: float) -> bytearray:
        """The codec's frame of ``frame``: its first one of this layout with what changed written over."""
        sequence, generation = frame.sequence, frame.generation
        if not 0 <= sequence <= 0xFFFFFFFF or not 0 <= generation <= 0xFFFFFFFF:
            raise ValueError(f"[omo] sequence {sequence!r} or generation {generation!r} is not a u32")
        out = bytearray(self.frame)
        self._varying.pack_into(out, self._at, sequence, self._payload, stamp, generation)
        if self.expiry:
            self._double.pack_into(out, self._expiry_at, float(frame.expires_at))
        output = frame.output
        if output is not None:
            columns = output.get("substep_pd", output.get("substepPd"))
            for field, packer, dtype, at, length in self._columns:
                values = output["ctrl"] if field == "ctrl" else columns[field]
                if field == "tauFf" and not _finite(values):
                    raise ValueError("[omo] invalid substepPd.tauFf")
                try:
                    packer.pack_into(out, at, *values)
                except (OverflowError, struct.error):
                    # What the packer refuses — a float64 past float32, which the codec writes as
                    # the infinity NumPy casts it to; a float where an index goes — is the codec's
                    # own conversion, over whatever the packer wrote before it refused.
                    array = np.asarray(values, dtype=dtype)
                    if field == "tauFf" and (array.ndim != 1 or not np.isfinite(array).all()):
                        raise ValueError("[omo] invalid substepPd.tauFf") from None
                    out[at:at + 4 * length] = array.tobytes()
        return out


class OmobLink:
    """One peer's OMOB link: what came off it, decoded; what goes onto it, encoded."""

    def __init__(self, frames: Frames):
        codec = frames.frames
        self._omob = codec
        self._header = codec.HEADER_STRUCT  # the 32-byte head, as the codec reads it
        self._magic = codec.OMOB_MAGIC
        self._max_payload = codec.OMOB_MAX_PAYLOAD_BYTES
        self._topics = frames.topics  # control frame type -> topic
        self._types = {topic: kind for kind, topic in frames.topics.items()}  # topic -> control frame type
        self._samples = {}  # sensor id -> its latest samples
        self._sensor_lock = threading.Condition()
        self._generation = None  # the generation those samples and the last state are of
        self._parameters = None
        self._awaiting = None  # (command, sequence, generation): one that announced a telemetry frame
        self._sample_seq = 0
        self._shape = None  # the layout of the last command frame the codec wrote, when it wrote one
        self._shapes = {}  # the layouts of the session in hand, each as the codec wrote it once
        self._shape_session = None
        self._realtime = False

    def set_realtime(self, enabled: bool) -> None:
        """In realtime a STATE is checked at its fixed meta on arrival and decoded
        whole only when the service hands it to the controller (or forwards it)."""
        self._realtime = bool(enabled)

    # -- what the peer sent ----------------------------------------------------

    def receive(self, buffer, arrived: list) -> bytes:
        """Take the whole frames off the start of ``buffer`` — cut and glued
        anywhere — and append ``(topic, payload, keep)`` to ``arrived`` for
        each one that is a message. A sensor frame is not one: it is kept for
        the state it names. What is left does not form a whole frame yet: it
        is returned for the caller to keep with what comes next — unless
        ``buffer`` is a ``bytearray``, whose frames are cut off it, and
        nothing is returned. What is not a frame this wire defines raises
        :class:`OmoError`: it ends the link."""
        try:
            return self._receive(buffer, arrived)
        except ValueError as error:  # the codec's every refusal
            raise OmoError(str(error)) from error
        except ImportError as error:  # no JPEG decoder on this board
            raise OmoError(str(error)) from error

    def receive_sensor(self, buffer) -> bytes:
        """Read OMO_SENSOR frames arriving on the dedicated sensor lane without
        touching the main lane's framing or awaiting state."""
        view = memoryview(buffer)
        at, size = 0, len(buffer)
        omob = self._omob
        while size - at >= HEADER_BYTES:
            magic, _, _, kind, _, _, payload, _, generation, _ = self._header.unpack_from(buffer, at)
            if magic != self._magic:
                raise OmoError("[omo] what came on the sensor lane is not an OMOB v1 frame")
            if payload > self._max_payload:
                raise OmoError("[omo] sensor frame exceeds gateway limit")
            end = at + HEADER_BYTES + payload
            if end > size:
                break
            if kind != omob.OMO_SENSOR:
                raise OmoError(f"[omo] unexpected frame type 0x{kind:02x} on sensor lane")
            try:
                self._sensor(bytes(view[at:end]), generation)
            except (ValueError, ImportError) as error:
                raise OmoError(str(error)) from error
            at = end
        return bytes(view[at:]) if at < size else b""

    def _receive(self, buffer, arrived: list) -> bytes:
        """The frames of an immutable ``buffer`` are read through views of it:
        nothing they leave behind keeps the record alive or the caller from
        letting it go. Those of a ``bytearray`` are copied out before it is
        cut: a refusal keeps the frame it was raised in alive in its
        traceback, and a view held there would keep the caller from clearing
        the buffer. Each frame's head is read once here, for what frames it;
        the codec reads it again, whole, when it decodes the frame."""
        cut = isinstance(buffer, bytearray)
        view = None if cut else memoryview(buffer)
        at, size = 0, len(buffer)
        while size - at >= HEADER_BYTES:
            magic, _, flags, kind, _, seq, payload, _, generation, meta_size = self._header.unpack_from(buffer, at)
            if magic != self._magic:
                raise OmoError("[omo] what came from the peer is not an OMOB v1 frame")
            if payload > self._max_payload:
                raise OmoError(
                    f"[omo] a frame of {HEADER_BYTES + payload} bytes is past the "
                    f"{HEADER_BYTES + self._max_payload} byte gateway limit"
                )
            end = at + HEADER_BYTES + payload
            if end > size:
                break
            message = self._take(
                bytes(buffer[at:end]) if cut else view[at:end], kind, seq, generation, flags, meta_size,
            )
            at = end
            if message is not None:
                arrived.append(message)
        if cut:
            del buffer[:at]
            return b""
        return bytes(view[at:])

    def _take(self, frame, kind: int, seq: int, generation: int, flags: int, meta_size: int = 0):
        omob = self._omob
        if kind == OMO_BLOB_PUT:
            if frame[4] != 1 or frame[7] != HEADER_BYTES or flags:
                raise OmoError("[omo] invalid blob put frame header")
            payload_view = memoryview(frame)[HEADER_BYTES:]
            if meta_size <= 0 or meta_size > len(payload_view):
                raise OmoError("[omo] blob put frame carries an invalid metadata length")
            try:
                meta = json.loads(bytes(payload_view[:meta_size]).decode("utf-8"))
            except (UnicodeDecodeError, ValueError) as error:
                raise OmoError(f"[omo] blob put frame metadata is not UTF-8 JSON: {error}") from error
            if not isinstance(meta, dict) or meta.get("op") not in ("blob.put", "system.put"):
                raise OmoError("[omo] blob put frame requires upload metadata")
            return MANAGE_REQUEST, (meta, bytes(payload_view[meta_size:])), False
        if kind == omob.OMO_SENSOR:
            self._sensor(frame, generation)
            return None
        if kind == omob.OMO_STATE:
            if self._awaiting is not None:
                raise OmoError(_PROMISED)
            if self._realtime:
                return STATE, self._read_pending(frame, seq, generation), False
            return STATE, self._read_state(frame), False
        if kind == omob.OMO_RECEIPT:
            return RECEIPT, _receipt(omob.decode_omo_receipt_frame(frame)), False
        if kind == omob.OMO_COMMAND:
            if self._awaiting is not None:
                raise OmoError(_PROMISED)
            command = omob.decode_omo_command_frame(frame)
            if command.telemetry_follows:
                self._awaiting = (command, seq, generation)
                return None
            return COMMAND, _command_text(command), False
        if kind == omob.OMO_TELEMETRY:
            waiting = self._awaiting
            if waiting is None or (seq, generation) != waiting[1:]:
                raise OmoError(_STRAY)
            self._awaiting = None
            payload = memoryview(frame)[omob.OMOB_HEADER_BYTES:]
            if payload and payload[0] == _TELEMETRY_BIN_VERSION:
                telemetry = _decode_binary_telemetry(payload)
            else:
                telemetry = omob.decode_omo_control_frame(frame).document
            return COMMAND, _command_text(waiting[0], telemetry), False
        topic = self._topics.get(kind)
        if topic is None:
            raise OmoError(f"[omo] a frame of type 0x{kind:02x} is not defined")
        text = omob.decode_omo_control_frame(frame).text
        if topic == RESET:
            request = transport.decode_web_reset(text)
            if request is None:
                raise ValueError("[omo] the reset request is not understood")
            self._parameters = _declared(request[1])
        return topic, text, bool(flags & omob.OMOB_FLAG_KEEP)

    def _read_state(self, frame: bytes) -> RobotState:
        """The state, with the sensors read for it. What in it cannot be read
        — a number that is not finite, a control it does not know — leaves
        the rest readable and adds one invalid input, as on the JSON wire, so
        the host stops instead of computing on a guess."""
        view = self._omob.decode_omo_state_frame(frame)
        # A state of a generation with no sample yet — a device that restarted — is told without the
        # one before it, and so is a state queued from before a reset: neither may use the other's.
        sensors = self._sensors() if self._generation == view.generation else None
        if self._generation is None or view.generation > self._generation:
            self._samples.clear()
            self._generation = view.generation
        return self._state_from_view(view, sensors, self._parameters)

    def _state_from_view(self, view, sensors, names) -> RobotState:
        bad = []
        qpos = _floats(view.qpos)
        qvel = _floats(view.qvel)
        if (qpos is None) != (qvel is None):
            bad.append("coordinates")
        sim_data = None
        if view.sim_data is not None:
            sim_data = {}
            for name, values in view.sim_data.items():
                column = _floats(values)
                if column is None:
                    bad.append(name)
                else:
                    sim_data[name] = column
        controls = None
        if view.controls is not None:
            try:
                controls = transport.decode_controls(list(view.controls))
            except (ImportError, ValueError, OverflowError):
                bad.append("controls")
        parameters = None
        if view.parameters is not None:
            values = _floats(view.parameters)
            if names is None or values is None or len(names) != len(values):
                bad.append("parameters")
            else:
                parameters = dict(zip(names, map(_shortest, view.parameters)))
        return RobotState(
            view.target_id, view.generation, view.sequence, view.stamp, view.status,
            (), _inputs(view.inputs, bool(bad)), None, view.reason, qpos, qvel, view.session,
            sim_data, controls, parameters, sensors, view.paused, None,
            view.last_applied_command_seq,
        )

    def _read_pending(self, frame: bytes, seq: int, generation: int) -> PendingState:
        """Read a realtime state's fixed meta and keep the frame for a later full decode."""
        omob = self._omob
        mv = memoryview(frame)
        if len(mv) < _STATE_INPUTS_AT:
            raise _broken("STATE is shorter than its fixed meta")
        head = self._header.unpack_from(mv)
        stamp, meta_size = head[7], head[9]
        meta_flags, desc_count, str_off, str_len, desc_off = struct.unpack_from("<HHIII", mv, _STATE_STRING_TABLE)
        input_count = struct.unpack_from("<H", mv, _STATE_FIXED_AT + 2)[0]
        fixed_end = _STATE_INPUTS_AT + input_count * _STATE_STR_REF.size
        meta_end = HEADER_BYTES + meta_size
        if meta_end < fixed_end:
            raise _broken("the meta block ends before the fixed meta does")
        if meta_flags != 0:
            raise _broken(f"meta_flags 0x{meta_flags:x} sets bits v1 does not define")
        if str_off < fixed_end or str_off + str_len > meta_end:
            raise _broken("the string table lies outside the meta block")
        if desc_off < str_off + str_len or desc_off % 8 != 0 or desc_off + desc_count * 32 > meta_end:
            raise _broken("the descriptor table lies outside the meta block or is not aligned")
        (status_code, flags, _header_inputs, _njoints, _nq, _nv, _parameters, _controls) = (
            _STATE_FIXED.unpack_from(mv, _STATE_FIXED_AT))
        reserved0, reserved1 = _STATE_RESERVED.unpack_from(mv, _STATE_RESERVED_AT)
        if status_code >= len(omob.STATUS_NAMES):
            raise _broken(f"STATE status {status_code} is not one of idle, active, stopped, fault")
        if flags & 0xC0 or reserved0 or reserved1:
            raise _broken("STATE sets reserved bits")

        def string(at):
            offset, length = _STATE_STR_REF.unpack_from(mv, at)
            if offset == 0xFFFFFFFF:
                if length:
                    raise _broken("a null string reference has a length")
                return None
            if offset + length > str_len:
                raise _broken("a string reference lies outside the string table")
            try:
                return bytes(mv[str_off + offset:str_off + offset + length]).decode("utf-8")
            except UnicodeDecodeError as error:
                raise _broken("a string reference is not UTF-8") from error

        target_id = string(_STATE_FIXED_AT + 24)
        if target_id is None or target_id == "":
            raise _broken("STATE names no target")
        reason = string(_STATE_FIXED_AT + 32)
        session = string(_STATE_FIXED_AT + 40)
        if bool(flags & 0x08) != (reason is not None) or bool(flags & 0x04) != (session is not None):
            raise _broken("STATE flags and string references disagree on its reason or session")
        last_applied = (_STATE_TAIL.unpack_from(mv, _STATE_TAIL_AT)[0]
                        if flags & 0x02 else None)
        with self._sensor_lock:
            samples = dict(self._samples) if self._generation == generation else None
            if self._generation is None or generation > self._generation:
                self._samples.clear()
                self._generation = generation
        return PendingState(
            self, frame, target_id, generation, seq, stamp,
            omob.STATUS_NAMES[status_code], bool(flags & 0x01), reason, session,
            last_applied, samples, self._parameters,
        )

    def _decode_pending(self, pending: PendingState) -> RobotState:
        """Decode a realtime state whole against the sensor snapshot it was sampled with."""
        view = self._omob.decode_omo_state_frame(pending.frame)
        return self._state_from_view(
            view, self._sensors_of(pending._samples), pending._parameters)

    def _sensor(self, frame: bytes, generation: int) -> None:
        """Keep the latest sample of every slot the frame carries, for its generation."""
        omob = self._omob
        if generation == omob.OMOB_NO_GENERATION:
            raise ValueError("[omo] a sensor frame names no generation")
        decoded = omob.decode_omo_sensor_frame(frame)
        with self._sensor_lock:
            if self._generation is None or generation > self._generation:
                self._samples.clear()
                self._generation = generation
            elif generation < self._generation:
                return  # of a generation the robot has left
            samples = self._samples
            for entry in decoded:
                kept = samples.get(entry.id)
                if kept is None:
                    kept = samples[entry.id] = _Samples()
                elif self._realtime:
                    kept = samples[entry.id] = kept.copied()
                kept.keep(entry)
            self._sensor_lock.notify_all()

    def wait_for_sensors(self, generation: int, expected: frozenset[str], timeout: float = 0.5):
        """Wait up to ``timeout`` seconds for ``expected`` sensor ids of ``generation``."""
        if not expected:
            return None
        deadline = time.monotonic() + timeout
        with self._sensor_lock:
            while True:
                if self._generation == generation and expected <= self._samples.keys():
                    return dict(self._samples)
                if self._generation is not None and self._generation > generation:
                    return None
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return dict(self._samples) if self._generation == generation and self._samples else None
                self._sensor_lock.wait(remaining)

    def _sensors(self):
        """Every sensor's slots in the order the controller reads them, or ``None`` with no sample."""
        with self._sensor_lock:
            return self._sensors_of(dict(self._samples))

    @staticmethod
    def _sensors_of(samples):
        if not samples:
            return None
        sensors = {}
        for name, sample in samples.items():
            slots = sample.slots()
            if slots:
                sensors[name] = slots
        return sensors or None

    # -- changing hands ---------------------------------------------------------

    def export(self) -> dict:
        """What another reader of the same page needs to read on where this
        one stopped: the samples kept for the generation, the generation, the
        parameters a reset declared, and the samples' numbering. A command
        whose telemetry is still awaited is not carried: the link changes
        hands only between runs."""
        return {
            "samples": {name: {"floats": s.floats, "images": s.images, "age": s.age, "angles": s.angles}
                        for name, s in self._samples.items()},
            "generation": self._generation, "parameters": self._parameters, "seq": self._sample_seq,
        }

    def restore(self, record: dict) -> None:
        """Read on from where the process that exported ``record`` stopped."""
        self._samples.clear()
        for name, kept in record["samples"].items():
            samples = _Samples()
            samples.floats, samples.images = dict(kept["floats"]), dict(kept["images"])
            samples.age, samples.angles = kept["age"], kept["angles"]
            self._samples[name] = samples
        self._generation, self._parameters, self._sample_seq = record["generation"], record["parameters"], record["seq"]
        self._awaiting = None

    # -- what goes to the peer -------------------------------------------------

    def encode(self, topic: str, message, *, keep: bool = False) -> list:
        """The frames that carry one publication. A control-plane document
        is the text it is; the data plane is the contract's object. A state
        is more than one frame: its sensors go first, the state last."""
        try:
            return self._encode(topic, message, keep)
        except ValueError as error:
            raise OmoError(str(error)) from error

    def _encode(self, topic: str, message, keep: bool) -> list:
        omob = self._omob
        if topic == COMMAND:
            return self._write_command(message)
        if topic == STATE:
            return self._write_state(message)
        if topic == RECEIPT:
            receipt = message if isinstance(message, Receipt) else transport.decode_receipt(_text(message))
            if receipt is None:
                raise ValueError("[omo] what was published as a receipt is not one")
            return [omob.encode_omo_receipt_frame(receipt)]
        kind = self._types.get(topic)
        if kind is None:
            raise ValueError(f"[omo] the topic {topic!r} does not travel on BotLab's wire")
        text = _text(message)
        if topic == RESET:
            request = transport.decode_web_reset(text)
            if request is None:
                raise ValueError("[omo] what was published as a reset is not understood")
            self._parameters = _declared(request[1])
            return [omob.encode_omo_control_frame(kind, text=text, generation=request[0])]
        if topic in (MANAGE_REQUEST, MANAGE_REPLY):
            document = json.loads(text)
            identifier = document.get("id") if isinstance(document, dict) else None
            if not _count(identifier) or identifier > 0xFFFFFFFF:
                raise ValueError("[omo] a management request or reply names no id")
            return [omob.encode_omo_control_frame(kind, text=text, seq=identifier)]
        return [omob.encode_omo_control_frame(kind, text=text, keep=keep)]

    def _write_command(self, message) -> list:
        """A command as BotLab's page reads it: the frame, then the telemetry
        it announces in a frame of its own."""
        omob = self._omob
        if isinstance(message, transport.RelayCommand):  # the relay already read and checked it
            frame, telemetry = message.frame, message.telemetry
        else:
            frame, telemetry = transport.decode_web_command(_text(message))
        if not isinstance(frame, CommandFrame):
            raise ValueError("[omo] what was published as a command is not one")
        layout = _layout(frame, telemetry)
        shape = self._shapes.get(layout) if layout is not None else None
        if shape is not None:
            frames = [shape.encode(frame, time.time())]  # the codec's bytes of this layout, patched
        else:
            # Older botlab-python encoders silently skip columns they do not know.
            output = frame.output or {}
            pd = output.get("substep_pd", output.get("substepPd"))
            if pd is not None and "tauFf" in pd and not hasattr(omob, "OMO_COMMAND_HAS_TAU_FF"):
                raise OmoError("[omo] substepPd.tauFf requires a botlab-python codec with feedforward support")
            stamp = time.time()
            shape = _CommandShape.of(omob, frame, telemetry, stamp, layout) if layout is not None else None
            if layout is not None:
                if self._shape_session != frame.session:
                    self._shapes.clear()  # another session: its layouts are not this one's
                    self._shape_session = frame.session
                self._shapes[layout] = shape
            self._shape = shape
            frames = [shape.frame if shape is not None else
                      omob.encode_omo_command_frame(_command_document(frame, telemetry, stamp))]
        if telemetry is not None:
            frames.append(omob.encode_omo_control_frame(
                omob.OMO_TELEMETRY, document=telemetry, seq=frame.sequence, generation=frame.generation,
            ))
        return frames

    def _write_state(self, message) -> list:
        """A state as BotLab's wire carries it, for a page OMO plays: one
        sensor frame per sensor, then the state. A slot is float32 bytes, or
        — described as the wire carries it, a camera's JPEG or 16-bit depth —
        a mapping."""
        omob = self._omob
        state = message if isinstance(message, RobotState) else transport.decode_state(_text(message))
        if state.imu is not None:
            raise ValueError("[omo] OMOB v1 carries no IMU sample")
        document = {
            "target_id": state.target_id, "generation": state.generation, "sequence": state.sequence,
            "stamp": state.stamp, "status": state.status, "paused": state.paused,
            "reason": state.reason, "session": state.session,
            "inputs": list(state.inputs), "joints": list(state.joints),
            "qpos": state.qpos, "qvel": state.qvel,
            "sim_data": None if state.sim_data is None else dict(state.sim_data),
            "controls": None if state.controls is None else list(state.controls),
            "parameters": None,
        }
        if state.last_applied_command_seq is not None:
            document["last_applied_command_seq"] = state.last_applied_command_seq
        if state.parameters is not None:
            names = self._parameters
            if names is None or set(names) != set(state.parameters):
                raise ValueError("[omo] the state's parameters are not those the reset declared")
            document["parameters"] = [state.parameters[name] for name in names]
        frames = []
        for name, slots in (state.sensors or {}).items():
            entries = []
            for raw in slots:
                self._sample_seq += 1
                if isinstance(raw, dict):
                    entries.append({"id": name, "sample_seq": self._sample_seq, **raw})
                    continue
                entries.append({
                    "id": name, "kind": "float", "dims": [len(raw) // 4],
                    "data": np.frombuffer(raw, dtype="<f4"), "sample_seq": self._sample_seq,
                })
            frames.append(omob.encode_omo_sensor_frame(
                entries, seq=state.sequence, stamp=state.stamp, generation=state.generation,
            ))
        frames.append(omob.encode_omo_state_frame(document))
        return frames
