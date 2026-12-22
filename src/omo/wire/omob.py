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

The service's own link to its controller is not the page's. On it a control
goes as these frames themselves, written by the controller and read back whole
by the service (:func:`command_frames`, :func:`read_command`).
"""

from __future__ import annotations

import json
import math
import struct
import sys
import time
from array import array as _array
from dataclasses import replace

import numpy as np

from .. import transport
from .._errors import OmoError
from .._shared_images import SharedImage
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
    _PD_COLUMNS,
    _PD_INDICES,
    _PD_KEYS,
    BOTLAB,
    CONTROL,
    SIMULATION_INPUTS,
    CommandFrame,
    InputStatus,
    Receipt,
    RobotState,
    check_frame_header,
)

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
    value that is not finite."""
    if values is None or not np.isfinite(values).all():
        return None
    return tuple(values.tolist())


def _broken(detail: str) -> ValueError:
    return ValueError(f"[omo] what came from the peer is not an OMOB v1 frame: {detail}")


def _shortest(value) -> float:
    """The number the page's slider showed. A float32 0.85 widens to 0.8500000238, over a
    limit of 0.85. Its shortest spelling is the 0.85 that was sent."""
    return float(str(value))


def _float32(values) -> bytes:
    """Values as the float32 bytes a sensor slot is made of."""
    return np.ascontiguousarray(values, dtype="<f4").tobytes()


def _image(entry, store=None, *, release=None):
    """A camera image as the controller reads it: RGB and depth as float32 normalized to [0, 1].

    With a local shared store every image is written straight into its channel's
    slot group and returned as a descriptor. Without one (non-Linux or another
    page link) images stay on the original bytes path. ``release`` retires a
    replaced shared sample in the same locked write.
    """
    size = entry.height * entry.width
    kind = entry.kind
    if kind in ("jpeg", "rgb8"):
        # A JPEG is decoded by the fastest decoder installed; one that cannot be read whole is refused.
        pixels = load().frames.decode_rgb_jpeg(entry.data) if kind == "jpeg" else entry.data
        if pixels.size != size * 3:
            raise ValueError(f"[omo] a {kind} frame of {pixels.size} bytes is not {entry.width}x{entry.height}")
        if store is not None:
            return store.write_array((entry.id, entry.channel), pixels, 255, release)
        return (pixels.astype("<f4") / np.float32(255)).tobytes()
    data = entry.data
    if data.size != size:
        raise ValueError(f"[omo] a {kind} frame of {data.size} values is not {entry.width}x{entry.height}")
    if store is not None:
        if kind == "depth16":
            return store.write_array((entry.id, entry.channel), data, 65535, release)
        return store.write_array((entry.id, entry.channel), data, None, release)
    if kind == "depth16":
        return (data.astype("<f4") / np.float32(65535)).tobytes()
    return _float32(data)


class _Samples:
    """The latest sample of each of one sensor's slots, in the order the controller reads them: a
    float sensor's slots by index; a camera's images by channel, then the frame's age, then its
    gimbal angles. Kept as an immutable snapshot: a new sample copies the old slot table rather
    than mutating a state's snapshot in place."""

    __slots__ = ("floats", "images", "age", "angles", "store")

    def __init__(self) -> None:
        self.floats = {}
        self.images = {}
        self.age = None
        self.angles = None
        self.store = None

    def copied(self) -> _Samples:
        other = _Samples()
        other.floats = dict(self.floats)
        other.images = dict(self.images)
        other.age = self.age
        other.angles = self.angles
        other.store = self.store
        return other

    def keep(self, entry, store=None) -> None:
        # An image is 2-D, whatever carries it: a camera's depth goes out as 16-bit or as the floats
        # the renderer read. A float sensor's slot is 1-D, whatever its index.
        if entry.kind != "float" or len(entry.dims) == 2:
            previous = self.images.get(entry.channel)
            release = previous if type(previous) is SharedImage else None
            value = _image(entry, store, release=release)
            self.images[entry.channel] = value
            if type(value) is SharedImage:
                self.store = store
                if release is not None and store is not None:
                    release = None
            if release is not None:
                owner = self.store if self.store is not None else store
                owner.release_service(release)
        else:
            self.floats[entry.channel] = _float32(entry.data)
        if entry.age_steps is not None:
            self.age = _float32(np.array([entry.age_steps]))
        if entry.gimbal is not None:
            self.angles = _float32(np.array([entry.gimbal["pan"], entry.gimbal["tilt"]]))

    def clear(self, store=None) -> None:
        images, self.images = self.images, {}
        owner = self.store if self.store is not None else store
        for value in images.values():
            if type(value) is SharedImage:
                owner.release_service(value)
        self.store = None

    def slots(self) -> tuple:
        slots = [self.floats[index] for index in sorted(self.floats)]
        slots += [self.images[channel] for channel in sorted(self.images)]
        if self.age is not None:
            slots.append(self.age)
        if self.angles is not None:
            slots.append(self.angles)
        return tuple(slots)


def _inputs(items, bad: bool):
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


_STATE_STRING_TABLE = 32
_STATE_FIXED_AT = 48
_STATE_TAIL_AT = 48 + 48
_STATE_RESERVED_AT = 48 + 56
_STATE_INPUTS_AT = 112
_STATE_STR_REF = struct.Struct("<II")
_STATE_FIXED = struct.Struct("<BBHIIIII")
_STATE_TAIL = struct.Struct("<qII")
_STATE_RESERVED = struct.Struct("<II")
_STATE_DESCRIPTOR = struct.Struct("<IHBBIIIIII")
_STATE_ELEMENT_BYTES = (1, 2, 4, 8, 4, 4, 1, 1, 2, 2, 1)
_STATE_SIZED_BY_CONTENT = frozenset((7, 10))
_STATE_SECTIONS = frozenset(("joints", "qpos", "qvel", "inputs_valid", "parameters", "controls"))
_STATE_ACTUATORS = frozenset(("ctrl", "actuator_force", "actuator_length", "actuator_velocity"))
_STATE_INCOMPLETE = "incomplete simulation sample"
_STATE_DIMENSIONS = "simulation coordinates exceed scene dimensions"
_STATE_ACTUATOR = "simulation actuator buffers do not match the adapter"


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

    def decode(self) -> RobotState:
        """The whole state, with references of its own to its images."""
        return self._link._decode_pending(self)

    def release(self) -> None:
        """Drop this state's references to its images: once, when it is replaced or delivered."""
        samples, self._samples = self._samples, None
        self._link._release_sensors(self._link._sensors_of(samples))

    def content_reason(self, dimensions=None):
        """Why this frame's content needs immediate delivery, without a full decode.

        Realtime scheduling may hold intermediate states until their control period.
        A state whose content is incomplete or malformed must still reach the
        controller at once instead of being merged or dropped. The full contract
        state is built only when the state is actually delivered.
        """
        return self._link._pending_content_reason(self, dimensions)


class OmobLink:
    """One peer's OMOB link: what came off it, decoded; what goes onto it, encoded."""

    def __init__(self, frames: Frames, shared_images=None):
        self._omob = frames.frames
        self._topics = frames.topics  # control frame type -> topic
        self._types = {topic: kind for kind, topic in frames.topics.items()}  # topic -> control frame type
        self._samples = {}  # sensor id -> its latest samples
        self._shared = shared_images  # local service slots; None keeps sensor bytes
        self._generation = None  # the generation those samples and the last state are of
        self._parameters = None
        self._awaiting = None  # (command, sequence, generation): one that announced a telemetry frame
        self._sample_seq = 0
        self._realtime = False

    def set_realtime(self, enabled: bool) -> None:
        """In realtime a STATE is checked at its fixed meta on arrival and decoded
        whole only when the service hands it to the controller (or forwards it)."""
        self._realtime = bool(enabled)

    def set_shared_images(self, store) -> None:
        """Use shared slots for images decoded from now on (service private link)."""
        self._shared = store

    def _clear_samples(self) -> None:
        samples, self._samples = self._samples, {}
        for item in samples.values():
            item.clear(self._shared)

    def close(self) -> None:
        """Release any shared slots held by this link's cached samples."""
        self._clear_samples()

    def _retain_sensors(self, sensors) -> None:
        if self._shared is None or not sensors:
            return
        retained = []
        try:
            for image in self._shared.descriptors_for(sensors):
                self._shared.retain_service(image)
                retained.append(image)
        except BaseException:
            for image in retained:
                self._shared.release_service(image)
            raise

    def _release_sensors(self, sensors) -> None:
        if self._shared is None or not sensors:
            return
        for image in self._shared.descriptors_for(sensors):
            self._shared.release_service(image)

    def release_message(self, topic: str, message) -> None:
        """Release a state that will never be handed to this service."""
        if topic != STATE or self._shared is None:
            return
        if isinstance(message, PendingState):
            message.release()
        elif isinstance(message, RobotState):
            self._release_sensors(message.sensors)

    def _discard_arrived(self, arrived: list, start: int) -> None:
        for message in arrived[start:]:
            self.release_message(message[0], message[1])
        del arrived[start:]

    # -- what the peer sent ----------------------------------------------------

    def receive(self, buffer: bytearray, arrived: list) -> None:
        """Take the whole frames off the start of ``buffer`` — cut and glued
        anywhere — and append ``(topic, payload, keep)`` to ``arrived`` for
        each one that is a message. A sensor frame is not one: it is kept for
        the state it names. What is not a frame this wire defines raises
        :class:`OmoError`: it ends the link."""
        start = len(arrived)
        try:
            self._receive(buffer, arrived)
        except ValueError as error:  # the codec's every refusal
            self._discard_arrived(arrived, start)
            raise OmoError(str(error)) from error
        except ImportError as error:  # no JPEG decoder on this board
            self._discard_arrived(arrived, start)
            raise OmoError(str(error)) from error
        except BaseException:
            self._discard_arrived(arrived, start)
            raise

    def _receive(self, buffer: bytearray, arrived: list) -> None:
        omob = self._omob
        while len(buffer) >= HEADER_BYTES:
            # Copies, never views of the buffer: a refusal keeps the frame it was raised in alive
            # in its traceback, and a view held there would keep the bus from clearing the buffer.
            header = omob.read_omo_wire_header(bytes(memoryview(buffer)[:HEADER_BYTES]))
            size = HEADER_BYTES + header.payload_size
            if len(buffer) < size:
                return
            message = self._take(bytes(memoryview(buffer)[:size]), header)
            del buffer[:size]
            if message is not None:
                arrived.append(message)

    def _take(self, frame: bytes, header):
        omob = self._omob
        kind = header.type
        if kind == omob.OMO_SENSOR:
            self._sensor(frame, header.generation)
            return None
        if kind == omob.OMO_STATE:
            if self._awaiting is not None:
                raise OmoError(_PROMISED)
            if self._realtime:
                return STATE, self._read_pending(frame, header), False
            return STATE, self._read_state(frame), False
        if kind == omob.OMO_RECEIPT:
            return RECEIPT, _receipt(omob.decode_omo_receipt_frame(frame)), False
        if kind == omob.OMO_COMMAND:
            if self._awaiting is not None:
                raise OmoError(_PROMISED)
            command = omob.decode_omo_command_frame(frame)
            if command.telemetry_follows:
                self._awaiting = (command, header.seq, header.generation)
                return None
            return COMMAND, _command_text(command), False
        if kind == omob.OMO_TELEMETRY:
            waiting = self._awaiting
            if waiting is None or (header.seq, header.generation) != waiting[1:]:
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
        return topic, text, bool(header.flags & omob.OMOB_FLAG_KEEP)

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
            self._clear_samples()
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
        state = RobotState(
            view.target_id, view.generation, view.sequence, view.stamp, view.status,
            (), _inputs(view.inputs, bool(bad)), None, view.reason, qpos, qvel, view.session,
            sim_data, controls, parameters, sensors, view.paused, None,
            view.last_applied_command_seq,
        )
        self._retain_sensors(sensors)
        return state

    def _read_pending(self, frame: bytes, header) -> PendingState:
        """Read a realtime state's fixed meta and keep the frame for a later full decode."""
        omob = self._omob
        mv = memoryview(frame)
        if len(mv) < _STATE_INPUTS_AT:
            raise _broken("STATE is shorter than its fixed meta")
        meta_flags, desc_count, str_off, str_len, desc_off = struct.unpack_from("<HHIII", mv, _STATE_STRING_TABLE)
        input_count = struct.unpack_from("<H", mv, _STATE_FIXED_AT + 2)[0]
        fixed_end = _STATE_INPUTS_AT + input_count * _STATE_STR_REF.size
        meta_end = HEADER_BYTES + header.meta_size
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
        generation = header.generation
        samples = dict(self._samples) if self._generation == generation else None
        if self._generation is None or generation > self._generation:
            self._clear_samples()
            self._generation = generation
        pending = PendingState(
            self, frame, target_id, generation, header.seq, header.stamp,
            omob.STATUS_NAMES[status_code], bool(flags & 0x01), reason, session,
            last_applied, samples, self._parameters,
        )
        self._retain_sensors(self._sensors_of(samples))
        return pending

    def _pending_content_reason(self, pending: PendingState, dimensions):
        """Cheap structural and content check of a pending STATE frame.

        It mirrors the checks a delivered state would fail, but keeps the frame
        raw: no RobotState, contract tuples or sensor images are built here.
        A structural refusal returns a marker; delivery then decodes the frame
        and reports the codec's own error as the run fault.
        """
        mv = memoryview(pending.frame)
        meta_end = HEADER_BYTES + struct.unpack_from("<I", mv, 28)[0]
        meta_flags, desc_count, str_off, str_len, desc_off = struct.unpack_from(
            "<HHIII", mv, _STATE_STRING_TABLE)
        input_count = struct.unpack_from("<H", mv, _STATE_FIXED_AT + 2)[0]
        fixed_end = _STATE_INPUTS_AT + input_count * _STATE_STR_REF.size
        if (meta_flags != 0 or str_off < fixed_end or str_off + str_len > meta_end
                or desc_off < str_off + str_len or desc_off % 8 != 0
                or desc_off + desc_count * _STATE_DESCRIPTOR.size > meta_end):
            return "invalid state frame"
        status_code, flags, _header_inputs, njoints, nq, nv, nparam, control_count = (
            _STATE_FIXED.unpack_from(mv, _STATE_FIXED_AT))

        def text(offset, length):
            if offset + length > str_len:
                raise ValueError("string outside table")
            return bytes(mv[str_off + offset:str_off + offset + length]).decode("utf-8")

        def reference(at):
            offset, length = _STATE_STR_REF.unpack_from(mv, at)
            if offset == 0xFFFFFFFF:
                if length:
                    raise ValueError("null string has length")
                return None
            return text(offset, length)

        try:
            sections = {}
            end = meta_end
            for index in range(desc_count):
                at = desc_off + index * _STATE_DESCRIPTOR.size
                name_off, name_len, dtype, rank, d0, d1, d2, d3, offset, byte_length = (
                    _STATE_DESCRIPTOR.unpack_from(mv, at))
                dims = (d0, d1, d2, d3)
                if dtype >= len(_STATE_ELEMENT_BYTES) or not 1 <= rank <= 4:
                    raise ValueError("bad descriptor")
                if any(value != 0 for value in dims[rank:]):
                    raise ValueError("dimension past rank")
                shape = dims[:rank]
                elements = 1
                for value in shape:
                    elements *= value
                if (dtype not in _STATE_SIZED_BY_CONTENT
                        and byte_length != elements * _STATE_ELEMENT_BYTES[dtype]):
                    raise ValueError("section size mismatch")
                if (offset < meta_end or offset % 8 != 0 or offset + byte_length > len(mv)
                        or offset < end):
                    raise ValueError("section outside data area")
                end = offset + byte_length
                name = text(name_off, name_len)
                if name in sections:
                    raise ValueError("duplicate section")
                sections[name] = (dtype, shape, offset, byte_length)

            def section(name, dtype=None, rank=None, shape=None, *, required=False):
                item = sections.get(name)
                if item is None:
                    if required:
                        raise ValueError("missing section")
                    return None
                actual_dtype, actual_shape, offset, byte_length = item
                if ((dtype is not None and actual_dtype != dtype)
                        or (rank is not None and len(actual_shape) != rank)
                        or (shape is not None and actual_shape != tuple(shape))):
                    raise ValueError("section shape mismatch")
                return item

            section("joints", 2, 2, (njoints, 3), required=njoints > 0)
            qpos_section = section("qpos", 2, 1, (nq,), required=nq > 0)
            qvel_section = section("qvel", 2, 1, (nv,), required=nv > 0)
            if bool(flags & 0x10) != (nparam > 0 and "parameters" in sections):
                raise ValueError("parameters flag mismatch")
            parameter_section = section(
                "parameters", 2, 1, (nparam,), required=nparam > 0)
            if bool(flags & 0x20) != ("controls" in sections):
                raise ValueError("controls flag mismatch")
            if bool(flags & 0x20) != (control_count > 0):
                raise ValueError("controls count mismatch")

            names = []
            for index in range(input_count):
                name = reference(_STATE_INPUTS_AT + index * _STATE_STR_REF.size)
                if name is None:
                    raise ValueError("null input name")
                names.append(name)

            def finite(item):
                dtype = "<f4" if item[0] == 2 else "<f8"
                offset, byte_length = item[2], item[3]
                values = np.frombuffer(mv[offset:offset + byte_length], dtype=dtype)
                return bool(np.isfinite(values).all())

            bad = False
            all_inputs_valid = input_count > 0
            if input_count > 0:
                valid_section = section("inputs_valid", 0, 1, (input_count,))
                if valid_section is None:
                    raise ValueError("missing inputs_valid")
                offset, byte_length = valid_section[2], valid_section[3]
                valid_bytes = mv[offset:offset + byte_length]
                if any(value > 1 for value in valid_bytes):
                    raise ValueError("bad inputs_valid value")
                all_inputs_valid = all(value == 1 for value in valid_bytes)
            complete_inputs = (
                input_count > 0 and "simulation" in names and len(set(names)) == len(names)
                and all_inputs_valid)
            if qpos_section is not None and not finite(qpos_section):
                bad = True
            if qvel_section is not None and not finite(qvel_section):
                bad = True
            if parameter_section is not None and not finite(parameter_section):
                bad = True
            sim_lengths = {}
            for name, item in sections.items():
                if name in _STATE_SECTIONS:
                    continue
                if not name.startswith("sim_data."):
                    raise ValueError("unknown section")
                if item[0] not in (2, 3) or len(item[1]) != 1:
                    raise ValueError("bad sim_data section")
                field = name[len("sim_data."):]
                sim_lengths[field] = item[1][0]
                if not finite(item):
                    bad = True
            controls = section("controls")
            if controls is not None:
                offset, byte_length = controls[2], controls[3]
                try:
                    parsed = transport.decode_controls(
                        list(self._omob.decode_omo_controls(mv[offset:offset + byte_length])))
                except (ImportError, ValueError, OverflowError):
                    raise ValueError("bad controls") from None
                if len(parsed) != control_count:
                    raise ValueError("controls count mismatch")
        except (ValueError, UnicodeDecodeError, struct.error):
            return "invalid state frame"

        if bad or not complete_inputs or njoints > 0 or nq == 0 or nv == 0:
            return _STATE_INCOMPLETE
        if dimensions is not None:
            if nq > dimensions["nq"] or nv > dimensions["nv"]:
                return _STATE_DIMENSIONS
            nu = dimensions["nu"]
            if any(sim_lengths[name] != nu for name in _STATE_ACTUATORS if name in sim_lengths):
                return _STATE_ACTUATOR
        return None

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
        if self._generation is None or generation > self._generation:
            self._clear_samples()
            self._generation = generation
        elif generation < self._generation:
            return  # of a generation the robot has left
        for entry in omob.decode_omo_sensor_frame(frame):
            samples = self._samples.get(entry.id)
            if samples is None:
                samples = _Samples()
            elif self._realtime:
                # Copy on write: a pending state that holds the old table keeps it. The table's
                # own references move to the copy; a pending state holds references of its own.
                samples = samples.copied()
            samples.keep(entry, self._shared)
            self._samples[entry.id] = samples

    def _sensors(self):
        """Every sensor's slots in the order the controller reads them, or ``None`` with no sample."""
        return self._sensors_of(self._samples)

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
        if isinstance(message, Encoded):  # already on this wire, checked as it came
            return message.frames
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


# -- a BotLab control on the local HIL link ------------------------------------
#
# The service and its controller are two processes, and a control crosses the
# link between them once every period. It goes as the frames the page will
# read — never as JSON for the service to parse and encode again. The
# controller writes them (:func:`command_frames`); the service reads a frame
# back whole (:func:`read_command`) and checks it: what it checked is exactly
# what it forwards (:meth:`Command.send`), with the generation and the stamp
# rewritten. The numbers are float32 and int32 on the wire, so that is what is
# checked — as it is what the page always received.

_NOT_A_CONTROL = "[omo] what came on the local link is not a BotLab control's frames"
_NOT_ON_THIS_WIRE = "[omo] the local link carries a BotLab control whose buffers are columns, and no joint targets"
_PAD = b"\0" * 4  # a section of 4-byte values leaves at most this much to align the next one
_ZERO_STAMP = bytes(8)  # the codec writes a telemetry frame without a stamp


class NotOnTheWire(ValueError):
    """What the controller's writer refuses: a frame or a buffer that this
    wire does not carry as the gate reads it. It goes as JSON instead
    (:meth:`omo.local.HostPort.encode_command`), where the gate names it."""


class Encoded:
    """A command already on BotLab's wire: the frames that carry it. The
    controller hands one to the service (:class:`omo.local.HostPort`); the
    service hands one to the page. A peer on the JSON envelope takes the
    command as that text instead, from ``as_text``."""

    __slots__ = ("frames", "as_text")

    def __init__(self, frames, as_text=None):
        self.frames = frames
        self.as_text = as_text


def _align(value: int) -> int:
    return (value + 7) & ~7


def _offsets(layout) -> tuple:
    """Where each field of a compiled ``Struct`` begins. Its format names one
    type per field, as the codec's own do."""
    at, offsets = 0, []
    for code in layout.format.lstrip("<>=!"):
        offsets.append(at)
        at += struct.calcsize("<" + code)
    return tuple(offsets)


class _Codec:
    """The codec's compiled structs and what a command frame is made of, bound once."""

    def __init__(self, omob):
        self.header, self.descriptor = omob.HEADER_STRUCT, omob.DESCRIPTOR_STRUCT
        self.meta, self.fixed, self.counts, self.ref = (omob.COMMON_META_STRUCT, omob.COMMAND_FIXED_STRUCT,
                                                        omob.COMMAND_COUNTS_STRUCT, omob.STR_REF_STRUCT)
        self.magic, self.version, self.bytes = omob.OMOB_MAGIC, omob.OMOB_VERSION, omob.OMOB_HEADER_BYTES
        self.command, self.telemetry = omob.OMO_COMMAND, omob.OMO_TELEMETRY
        self.write_telemetry = omob.encode_omo_control_frame
        self.fixed_at = omob.FIXED_META_AT
        self.fixed_end = omob.FIXED_META_AT + omob.COMMAND_META_BYTES
        self.strings_at = omob.FIXED_META_AT + self.fixed.size
        self.counts_at = self.strings_at + 4 * self.ref.size
        self.null = omob.STRREF_NULL
        self.control, self.botlab = 1, omob.OMO_COMMAND_MODES[BOTLAB]
        (self.has_output, self.follows, self.has_expires) = (omob.OMO_COMMAND_HAS_OUTPUT,
                                                              omob.OMO_COMMAND_TELEMETRY_FOLLOWS,
                                                              omob.OMO_COMMAND_HAS_EXPIRES_AT)
        self.allowed = self.has_output | self.follows | self.has_expires
        self.f32, self.i32 = omob.OMOB_F32LE, omob.OMOB_I32LE
        header = _offsets(self.header)
        self.stamp, self.stamp_at = struct.Struct("<" + self.header.format[8]), header[7]
        self.generation, self.generation_at = struct.Struct("<" + self.header.format[9]), header[8]
        self.flags, self.flags_at = struct.Struct("<B"), self.fixed_at + _offsets(self.fixed)[2]
        self.pd_keys = tuple(omob.PD_FIELDS)
        self.pd_names = tuple(b"substepPd." + field.encode() for field in self.pd_keys)
        self.pd_fields = {name: index for index, name in enumerate(self.pd_names)}
        self.values = len(omob.PD_VALUE_FIELDS)  # the fields before this many are float32; the rest int32


_bound = None


def _layout() -> _Codec:
    global _bound
    if _bound is None:
        frames = load()
        if frames is None:
            raise OmoError(f"a BotLab control cannot be written on BotLab's wire: {missing()}")
        _bound = _Codec(frames.frames)
    return _bound


def _u32(value, what) -> int:
    if type(value) is not int or not 0 <= value <= 0xFFFFFFFF:
        raise NotOnTheWire(f"[omo] {what} {value!r} is not a u32")
    return value


def _finite(value):
    """A finite number as it is, ``None`` for anything else — what the JSON
    wire writes for a frame's expiry, and so what the page was told."""
    try:
        return value if type(value) in (int, float) and math.isfinite(value) else None
    except OverflowError:  # an integer with more digits than a float has
        return None


# A list of numbers packs straight into the section's bytes where the machine
# runs the codec's little-endian 4-byte values natively; the rounding is the
# one the codec's conversion makes.
_PACK = ({"<f4": "f", "<i4": "i"} if sys.byteorder == "little" and _array("i").itemsize == 4 else {})
_NOT_A_COLUMN = "[omo] a buffer of a BotLab control is a flat column of numbers"


def _payload(values, dtype) -> bytes:
    """A section's bytes as the codec writes them from a column of the
    contract's — a list of numbers, as botlab-python hands a step's buffers
    over. A float past what float32 holds is the infinity the codec writes for
    it, and what the service then refuses. Anything nested is refused here, as
    the gate refuses it (:func:`omo.contract.check_output`): the codec would
    flatten it instead.
    """
    whole = dtype == "<i4"
    try:
        if _PACK:
            try:
                return _array(_PACK[dtype], values).tobytes()
            except OverflowError:
                if whole:
                    raise
        if whole and not all(type(value) is int for value in values):
            raise TypeError
        with np.errstate(over="ignore"):  # a float past float32 casts to its infinity, as the codec writes it
            array = np.asarray(values, dtype=dtype)
        if array.ndim == 1 and array.dtype.kind == ("i" if whole else "f"):
            return array.tobytes()
    except (TypeError, OverflowError) as error:
        raise NotOnTheWire(_NOT_A_COLUMN) from error
    raise NotOnTheWire(_NOT_A_COLUMN)


def _wire_output(output) -> bool:
    """Whether BotLab's wire says of an output all that its gate reads of
    it: the buffers as botlab-python hands them over, each a column that is
    written whole. A ``None`` buffer, an unknown key or a column the codec
    would drop or flatten is not: the JSON wire carries it, where the gate
    reads it as it is and refuses it as it did.
    """
    if output is None:
        return True
    if type(output) is not dict or not output.keys() <= {"ctrl", "substepPd"}:
        return False
    if "ctrl" in output and type(output["ctrl"]) is not list:
        return False
    pd = output.get("substepPd")
    return "substepPd" not in output or (type(pd) is dict and pd.keys() == _PD_KEYS
                                         and all(type(column) is list for column in pd.values()))


def _listed(value):
    """Buffers as the contract's own lists, for the JSON wire."""
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, dict):
        return {name: _listed(item) for name, item in value.items()}
    return value


def command_frames(frame: CommandFrame, telemetry) -> list:
    """A BotLab control as :meth:`OmobLink._write_command` writes it for the
    page — the command, then the telemetry it announces — laid out straight
    from the frame, for the controller to hand the service
    (:class:`omo.local.HostPort`). Nothing is put into JSON for the service to
    read back: it reads the frames themselves (:func:`read_command`). Only a
    BotLab control whose buffers are columns, and no joint targets, goes this
    way; anything else raises :class:`NotOnTheWire` and is sent as JSON, as
    before, for the gate to read there.
    """
    codec = _layout()
    if frame.kind != CONTROL or frame.mode != BOTLAB or frame.targets != () or not _wire_output(frame.output):
        raise NotOnTheWire(_NOT_ON_THIS_WIRE)
    if telemetry is not None:
        telemetry = transport.display_order(telemetry)
    sequence, generation = _u32(frame.sequence, "sequence"), _u32(frame.generation, "generation")
    strings = []
    for name in (frame.target_id, frame.session, frame.controller, frame.task):
        if not isinstance(name, str):
            raise NotOnTheWire(f"[omo] expected a string, got {type(name).__name__}")
        strings.append(name.encode("utf-8"))
    output = frame.output or {}
    ctrl, pd = output.get("ctrl"), output.get("substepPd")
    sections = []  # (name, dtype, values)
    nu = 0
    if ctrl is not None:
        payload = _payload(ctrl, "<f4")
        sections.append((b"ctrl", codec.f32, payload))
        nu = len(payload) // 4
    count = 0  # what the codec counts: a target column's values
    if pd is not None:
        for index, field in enumerate(codec.pd_keys):
            value = index < codec.values
            sections.append((codec.pd_names[index], codec.f32 if value else codec.i32,
                             _payload(pd[field], "<f4" if value else "<i4")))
        count = len(pd["target"])
    strings += [name for name, _, _ in sections]
    table = b"".join(strings)
    descriptors_at = _align(codec.fixed_end + len(table))
    count_at = descriptors_at + codec.descriptor.size * len(sections)
    at = count_at
    offsets = []
    for _, _, values in sections:
        at = _align(at)
        offsets.append(at)
        at += len(values)
    expires = _finite(frame.expires_at)
    flags = ((codec.has_output if ctrl is not None or pd is not None else 0)
             | (codec.follows if telemetry is not None else 0)
             | (codec.has_expires if expires is not None else 0))
    written = bytearray(at)
    codec.header.pack_into(written, 0, codec.magic, codec.version, 0, codec.command, codec.bytes,
                           sequence, at - codec.bytes, time.time(), generation, count_at - codec.bytes)
    codec.meta.pack_into(written, codec.bytes, 0, len(sections), codec.fixed_end, len(table), descriptors_at)
    codec.fixed.pack_into(written, codec.fixed_at, codec.control, codec.botlab, flags,
                          (ctrl is not None) + 2 * (pd is not None), float(expires) if expires is not None else 0.0, 0)
    codec.counts.pack_into(written, codec.counts_at, nu, count, 0, 0)
    written[codec.fixed_end:codec.fixed_end + len(table)] = table
    cursor = 0
    for index, raw in enumerate(strings):
        if index < 4:  # the frame's own names; a section's name is referenced by its descriptor
            codec.ref.pack_into(written, codec.strings_at + codec.ref.size * index, cursor, len(raw))
        else:
            _, dtype, values = sections[index - 4]
            codec.descriptor.pack_into(written, descriptors_at + codec.descriptor.size * (index - 4), cursor,
                                       len(raw), dtype, 1, len(values) // 4, 0, 0, 0, offsets[index - 4], len(values))
        cursor += len(raw)
    for index, (_, _, values) in enumerate(sections):
        written[offsets[index]:offsets[index] + len(values)] = values
    frames = [bytes(written)]
    if telemetry is not None:
        # The codec's control frame is its header, then the compact JSON of the document.
        encoded = json.dumps(telemetry, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode("utf-8")
        frames.append(codec.header.pack(codec.magic, codec.version, 0, codec.telemetry, codec.bytes,
                                        sequence, len(encoded), 0.0, generation, 0) + encoded)
    return frames


def _buffers_problem(ctrl, pd, dimensions) -> str | None:
    """:func:`omo.contract.check_output` over buffers as the wire carries
    them — float32 and int32 arrays — with its verdicts, in its order. No
    column becomes a list: each is read at once."""
    if ctrl is None and pd is None:
        return "expected BotLab ctrl and/or substepPd"
    nu = dimensions["nu"]
    if ctrl is not None and (ctrl.size != nu or not np.isfinite(ctrl).all()):
        return f"expected finite ctrl[{nu}]"
    if pd is None:
        return None
    if pd.keys() != _PD_KEYS:
        return "incomplete substepPd buffers"
    sizes = {column.size for column in pd.values()}
    if len(sizes) != 1 or 0 in sizes:
        return "incomplete substepPd buffers"
    for name in _PD_COLUMNS:
        if not np.isfinite(pd[name]).all():
            return "non-finite substepPd value"
    if (pd["effortMin"] > pd["effortMax"]).any():
        return "substepPd effortMin exceeds effortMax"
    for name, dimension in _PD_INDICES.items():
        indices = pd[name]
        if indices.size and (indices.min() < 0 or indices.max() >= dimensions[dimension]):
            return f"invalid substepPd.{name} index"
    if len(set(pd["ctrlIndices"].tolist())) != pd["ctrlIndices"].size:
        return "duplicate substepPd actuator"
    return None


class Command:
    """A BotLab control the controller wrote on BotLab's wire, as the service
    read it: what the frames say, and the frames themselves. What
    :meth:`problem` checks is what :meth:`send` gives the page — the frames as
    they came, with the generation and the stamp rewritten."""

    __slots__ = ("frame", "telemetry", "_written", "_shown", "_ctrl", "_pd")

    def __init__(self, frame, ctrl, pd, written, shown, telemetry):
        self.frame, self.telemetry = frame, telemetry
        self._written, self._shown = written, shown
        self._ctrl, self._pd = ctrl, pd

    def problem(self, gate, *, now) -> str | None:
        """:func:`omo.contract.check_frame` on the frame read, the buffers
        checked as the arrays they are."""
        reason = check_frame_header(self.frame, gate, now=now)
        return reason if reason is not None else _buffers_problem(self._ctrl, self._pd, gate.dimensions)

    def send(self, generation: int, *, page_wire: bool = True):
        """The control for the page, with the generation rewritten as the
        service counts them: the frames as they came, with the stamp
        rewritten too — or, for a page on the JSON envelope, the command as
        that text."""
        if not page_wire:
            return self.text(generation)
        codec = _layout()
        written = bytearray(self._written)
        codec.stamp.pack_into(written, codec.stamp_at, time.time())
        codec.generation.pack_into(written, codec.generation_at, generation)
        frames = [bytes(written)]
        if self._shown is not None:
            shown = self._shown
            if generation != self.frame.generation:
                shown = bytearray(shown)
                codec.generation.pack_into(shown, codec.generation_at, generation)
            frames.append(bytes(shown))
        return Encoded(frames, lambda: self.text(generation))

    def text(self, generation: int) -> str:
        """The command on the JSON wire, for a page that speaks OMO's envelope
        rather than BotLab's. Its numbers are the float32 the frames carry."""
        frame = replace(self.frame, generation=generation, output=_listed(self.frame.output))
        return transport.encode_frame(frame, telemetry=self.telemetry)


def read_command(packet) -> Command:
    """What :func:`command_frames` wrote, read back: the frame it carries, its
    telemetry, and the bytes themselves. A frame is taken only as exactly what
    this wire defines for a BotLab control — its header, its tables, every
    section, nothing behind the last — and every length and offset in it is
    checked before it is used: the bytes are the controller's, not ours. What
    is not raises :class:`ValueError` and ends the link as a malformed stream.
    Telemetry is display data only: what the page cannot show is dropped or
    reduced to what it can, and the control still goes.
    """
    codec = _layout()
    if type(packet) is not bytes:
        packet = bytes(packet)
    end = len(packet)
    if end < codec.fixed_end:
        raise ValueError(_NOT_A_CONTROL)
    (magic, version, flags, kind, header_bytes, sequence, payload, _, generation,
     meta_size) = codec.header.unpack_from(packet, 0)
    if (magic != codec.magic or version != codec.version or header_bytes != codec.bytes
            or kind != codec.command or flags or payload > end - codec.bytes or meta_size > payload):
        raise ValueError(_NOT_A_CONTROL)
    meta_flags, count, strings_at, strings_size, descriptors_at = codec.meta.unpack_from(packet, codec.bytes)
    if (meta_flags or strings_at != codec.fixed_end
            or descriptors_at != _align(codec.fixed_end + strings_size)
            or descriptors_at + codec.descriptor.size * count != codec.bytes + meta_size):
        raise ValueError(_NOT_A_CONTROL)
    table = packet[strings_at:strings_at + strings_size]
    if packet[strings_at + strings_size:descriptors_at].strip(b"\0"):
        raise ValueError(_NOT_A_CONTROL)  # the alignment padding behind the names
    names, cursor = [], 0
    for index in range(4):
        offset, length = codec.ref.unpack_from(packet, codec.strings_at + codec.ref.size * index)
        if offset == codec.null:
            names.append(None)
            if length:
                raise ValueError(_NOT_A_CONTROL)
            continue
        if offset != cursor or length > strings_size - cursor:
            raise ValueError(_NOT_A_CONTROL)
        names.append(table[cursor:cursor + length].decode("utf-8"))
        cursor += length
    kind, mode, flags, output_kind, expires, substeps = codec.fixed.unpack_from(packet, codec.fixed_at)
    if (kind != codec.control or mode != codec.botlab or substeps or flags & ~codec.allowed
            or output_kind > 3 or bool(flags & codec.has_output) != bool(output_kind)):
        raise ValueError(_NOT_A_CONTROL)
    has_ctrl, has_pd = bool(output_kind & 1), bool(output_kind & 2)
    sections = []  # (name, dtype, values, offset)
    for index in range(count):
        at = descriptors_at + codec.descriptor.size * index
        name_at, name_size, dtype, rank, width, d1, d2, d3, offset, byte_length = codec.descriptor.unpack_from(packet, at)
        if (name_at != cursor or name_size > strings_size - cursor or rank != 1 or d1 or d2 or d3
                or byte_length != width * 4):
            raise ValueError(_NOT_A_CONTROL)
        name = table[cursor:cursor + name_size]
        cursor += name_size
        sections.append((name, dtype, width, offset))
    if cursor != strings_size:
        raise ValueError(_NOT_A_CONTROL)
    # Every section lies where this wire lays it: after the one before, aligned, nothing between.
    frame_end = codec.bytes + payload
    expected = codec.bytes + meta_size
    for _, _, width, offset in sections:
        if offset != _align(expected) or (expected < offset and packet[expected:offset] != _PAD):
            raise ValueError(_NOT_A_CONTROL)
        expected = offset + width * 4
    if expected != frame_end:
        raise ValueError(_NOT_A_CONTROL)
    ctrl = pd = None
    if has_ctrl:
        if not sections:
            raise ValueError(_NOT_A_CONTROL)
        name, dtype, width, offset = sections[0]
        if name != b"ctrl" or dtype != codec.f32:
            raise ValueError(_NOT_A_CONTROL)
        ctrl = np.frombuffer(packet, dtype="<f4", count=width, offset=offset)
        sections = sections[1:]
    if has_pd:
        pd = {}
    previous = -1
    for name, dtype, width, offset in sections:
        index = codec.pd_fields.get(name)
        value = index is not None and index < codec.values
        if (index is None or index <= previous or pd is None
                or dtype != (codec.f32 if value else codec.i32)):
            raise ValueError(_NOT_A_CONTROL)
        previous = index
        pd[codec.pd_keys[index]] = np.frombuffer(packet, dtype="<f4" if value else "<i4", count=width, offset=offset)
    nu, count, targets, reserved = codec.counts.unpack_from(packet, codec.counts_at)
    if (targets or reserved or nu != (0 if ctrl is None else ctrl.size)
            or count != (0 if pd is None or "target" not in pd else pd["target"].size)):
        raise ValueError(_NOT_A_CONTROL)
    written, shown, telemetry = packet[:frame_end], None, None
    if flags & codec.follows:
        if end - frame_end < codec.bytes:
            raise ValueError(_NOT_A_CONTROL)
        header = codec.header.unpack_from(packet, frame_end)
        if (header[:7] != (codec.magic, codec.version, 0, codec.telemetry, codec.bytes, sequence,
                           end - frame_end - codec.bytes)
                or header[8] != generation or header[9]
                or packet[frame_end + codec.stamp_at:frame_end + codec.stamp_at + codec.stamp.size] != _ZERO_STAMP):
            raise ValueError(_NOT_A_CONTROL)  # the codec writes a telemetry frame without a stamp
        try:
            document, telemetry = transport.display_document(packet[frame_end + codec.bytes:].decode("utf-8"), CONTROL)
        except UnicodeDecodeError:
            document, telemetry = {}, None
        if telemetry == document:
            shown = packet[frame_end:]
        elif telemetry is not None:
            shown = bytes(codec.write_telemetry(codec.telemetry, document=telemetry, seq=sequence, generation=generation))
        else:
            # The page cannot show it: the control goes without, as it announces.
            written = bytearray(written)
            codec.flags.pack_into(written, codec.flags_at, flags & ~codec.follows)
    elif frame_end != end:
        raise ValueError(_NOT_A_CONTROL)
    expires = expires if flags & codec.has_expires else math.inf
    output = None if not has_ctrl and not has_pd else {
        **({"ctrl": ctrl} if has_ctrl else {}), **({"substepPd": pd} if has_pd else {}),
    }
    frame = CommandFrame(names[0], generation, names[1], names[2], names[3], sequence, expires,
                         CONTROL, BOTLAB, (), output)
    return Command(frame, ctrl, pd, written, shown, telemetry)
