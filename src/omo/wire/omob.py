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

import json
import math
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
from ..contract import SIMULATION_INPUTS, CommandFrame, InputStatus, Receipt, RobotState

#: What an OMOB v1 frame begins with: the magic ``0x424F4D4F`` as the little-endian header writes it.
MAGIC = b"OMOB"
HEADER_BYTES = 32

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
    """A section's values as the contract's tuple of floats — ``None`` without one, or with a
    value that is not finite. The check is the column's sum: a NaN or an infinity reaches it
    whatever else the column holds, and float32 values cannot overflow it."""
    if values is None:
        return None
    column = values.tolist()
    if not math.isfinite(sum(column)):
        return None
    return tuple(column)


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
    gimbal angles. The order is found again only when a slot the sensor never had arrives."""

    __slots__ = ("floats", "images", "age", "angles", "order")

    def __init__(self) -> None:
        self.floats = {}
        self.images = {}
        self.age = None
        self.angles = None
        self.order = None  # (the floats' channels, the images'), in order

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


def _command_text(command, telemetry=None) -> str:
    """The JSON wire's text of an OMOB command: the document a JSON peer would
    have sent for it, so that every reader reads it the same way — and what
    is wrong in it stays wrong there, for the gate to name."""
    output = command.output
    document = {}
    if output is not None:
        if output.ctrl is not None:
            document["ctrl"] = _floats(output.ctrl)
        if output.substep_pd:
            document["substepPd"] = {
                field: [int(value) for value in values] if field.endswith("Indices") else _floats(values)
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
        self._generation = None  # the generation those samples and the last state are of
        self._parameters = None
        self._awaiting = None  # (command, sequence, generation): one that announced a telemetry frame
        self._sample_seq = 0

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
            magic, _, flags, kind, _, seq, payload, _, generation, _ = self._header.unpack_from(buffer, at)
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
            message = self._take(bytes(buffer[at:end]) if cut else view[at:end], kind, seq, generation, flags)
            at = end
            if message is not None:
                arrived.append(message)
        if cut:
            del buffer[:at]
            return b""
        return bytes(view[at:])

    def _take(self, frame, kind: int, seq: int, generation: int, flags: int):
        omob = self._omob
        if kind == omob.OMO_SENSOR:
            self._sensor(frame, generation)
            return None
        if kind == omob.OMO_STATE:
            if self._awaiting is not None:
                raise OmoError(_PROMISED)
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
            names = self._parameters
            values = _floats(view.parameters)
            if names is None or values is None or len(names) != len(values):
                bad.append("parameters")
            else:
                parameters = dict(zip(names, map(_shortest, view.parameters)))
        # A state of a generation with no sample yet — a device that restarted — is told without the
        # one before it, and so is a state queued from before a reset: neither may use the other's.
        sensors = self._sensors() if self._generation == view.generation else None
        if self._generation is None or view.generation > self._generation:
            self._samples.clear()
            self._generation = view.generation
        return RobotState(
            view.target_id, view.generation, view.sequence, view.stamp, view.status,
            (), _inputs(view.inputs, bool(bad)), None, view.reason, qpos, qvel, view.session,
            sim_data, controls, parameters, sensors, view.paused,
        )

    def _sensor(self, frame: bytes, generation: int) -> None:
        """Keep the latest sample of every slot the frame carries, for its generation."""
        omob = self._omob
        if generation == omob.OMOB_NO_GENERATION:
            raise ValueError("[omo] a sensor frame names no generation")
        if self._generation is None or generation > self._generation:
            self._samples.clear()
            self._generation = generation
        elif generation < self._generation:
            return  # of a generation the robot has left
        samples = self._samples
        for entry in omob.decode_omo_sensor_frame(frame):
            kept = samples.get(entry.id)
            if kept is None:
                kept = samples[entry.id] = _Samples()
            kept.keep(entry)

    def _sensors(self):
        """Every sensor's slots in the order the controller reads them, or ``None`` with no sample."""
        sensors = {}
        for name, samples in self._samples.items():
            slots = samples.slots()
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
        document = {
            "kind": frame.kind, "mode": frame.mode, "target_id": frame.target_id,
            "session": frame.session, "controller": frame.controller, "task": frame.task,
            "sequence": frame.sequence, "stamp": time.time(), "generation": frame.generation,
            "expires_at": frame.expires_at, "telemetry_follows": telemetry is not None,
            "output": frame.output,
            "targets": [(name, {field: getattr(target, field) for field in target.__dataclass_fields__})
                         for name, target in frame.targets],
        }
        frames = [omob.encode_omo_command_frame(document)]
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
