"""Private, per-run link from WebSimulation to an isolated control host.

Only the service writes typed samples. The reverse direction accepts command
and reset JSON, a reset acknowledgement — and a BotLab control as the frames
the page will read, in BotLab's own binary wire (omo.wire.omob), which the
service reads back whole and checks before it forwards them — never Python
objects or management. Each end has one reader. The simulation lock
serializes service writes.
"""

from __future__ import annotations

import array
import io
import mmap
import os
import pickle
import select
import socket
import struct
import sys
import threading
import time
from collections import deque
from concurrent.futures import Future
from concurrent.futures import TimeoutError as FutureTimeout
from contextlib import contextmanager, suppress
from pathlib import Path

from botlab.hil.protocol import MAX_FRAME_BYTES

from . import contract, transport
from ._errors import AdapterError
from ._shared_images import (
    ACK_STRUCT,
    HEADER_BYTES,
    SLOTS_PER_CHANNEL,
    SharedImage,
    SharedImageError,
    SharedImagePool,
    checked_image,
    decode_closed,
    decode_group,
    decode_group_request,
    encode_closed,
    encode_group,
    encode_group_request,
)
from .bus import COMMAND, INFO, RECEIPT, RESET, STATE
from .manage import Refused
from .web_sim import WebSimulation
from .wire import omob
from .wire.bus import FrameTooLarge

_LENGTH = struct.Struct("!I")
_TYPES = {contract.AdapterInfo: INFO, contract.RobotState: STATE, contract.Receipt: RECEIPT}
_CLASSES = {cls.__name__: cls for cls in (*_TYPES, contract.InputStatus, contract.JointSample, contract.ImuSample)}
_OPERATIONS = {COMMAND: b"C", RESET: b"R"}
#: A BotLab control on BotLab's wire, as the controller wrote it for the page (omo.wire.omob).
_BINARY = b"B"
#: A service -> controller packet describing one slot group; its fds follow by SCM_RIGHTS.
_FDS = b"S"
#: A controller -> service request for the fds of one slot group.
_GROUP_REQUEST = b"Q"
#: A service -> controller packet saying one slot group was retired and its mapping can close.
_CLOSED = b"U"


@contextmanager
def hil_cpus():
    """Keep the service and its controllers on the small cores of asymmetric Linux boards.

    Models run on the NPU, so the big cores stay free for the robot's other software.
    Start the service under ``taskset`` to choose the cores yourself.

    Only narrow the launching thread's allowed set. New gateway threads and the
    host inherit that set. Never change priorities, other services or governors.
    """
    previous = None
    if sys.platform == "linux":
        try:
            allowed = os.sched_getaffinity(0)
            capacity = {
                n: int(Path(f"/sys/devices/system/cpu/cpu{n}/cpu_capacity").read_text())
                for n in allowed
            }
            least = min(capacity.values())
            # Allow a near-equal small cluster, leave homogeneous or very small
            # CPU sets alone. Missing topology means no preference.
            small = {n for n, value in capacity.items() if value * 3 <= least * 4}
            if least > 0 and 2 <= len(small) < len(allowed):
                os.sched_setaffinity(0, small)
                previous = allowed
        except (AttributeError, OSError, ValueError):
            pass
    try:
        yield
    finally:
        if previous is not None:
            with suppress(OSError):
                os.sched_setaffinity(0, previous)


class _SampleReader(pickle.Unpickler):
    """Only invoked by the host, on the inherited socket from its parent."""

    def find_class(self, module, name):
        if module == contract.__name__ and name in _CLASSES:
            return _CLASSES[name]
        if module == SharedImage.__module__ and name == SharedImage.__name__:
            return SharedImage
        raise pickle.UnpicklingError("unexpected type in local HIL sample")


def _pack(value):
    # The private channel always runs both endpoints from the same release.
    # Pack ordinary simulation samples positionally, without class and field
    # descriptors. All dynamic columns still belong to this exact sequence.
    if (type(value) is contract.RobotState and value.target_id == "sim"
            and not value.joints and value.imu is None and value.inputs is contract.SIMULATION_INPUTS):
        value = (value.generation, value.sequence, value.stamp, value.status, value.reason,
                 value.qpos, value.qvel, value.session, value.sim_data, value.controls,
                 value.parameters, value.sensors, value.paused, value.measurements,
                 value.last_applied_command_seq)
    return pickle.dumps(value, protocol=5)


def _unpack(packet, resolve_sensors=None):
    value = _SampleReader(io.BytesIO(packet)).load()
    if type(value) is tuple:
        if len(value) == 13:  # snapshots written before realtime metadata
            value = value + (None, None)
        if len(value) != 15:
            raise ValueError("invalid simulation snapshot")
        if resolve_sensors is not None and value[11]:
            value = value[:11] + (resolve_sensors(value[11]),) + value[12:]
        return contract.RobotState("sim", *value[:4], (), contract.SIMULATION_INPUTS, None, *value[4:])
    if (resolve_sensors is not None and type(value) is contract.RobotState
            and value.sensors):
        value = HostPort._with_sensors(value, resolve_sensors(value.sensors))
    return value


def _check_body(body):
    if len(body) > MAX_FRAME_BYTES:
        raise FrameTooLarge("local HIL message exceeds the gateway frame limit")


def _frame(body):
    _check_body(body)
    return _LENGTH.pack(len(body)) + body


def _send(sock, body, *, snapshot=False):
    packet = _frame(body)
    if not snapshot:
        sock.sendall(packet)
        return
    # The service uses a timed socket, hence a nonblocking descriptor.
    # Try the state snapshot immediately and poll only for the unsent tail.
    try:
        written = os.write(sock.fileno(), packet)
    except BlockingIOError:
        written = 0
    if written < len(packet):
        sock.sendall(memoryview(packet)[written:])


def _send_fds(sock, body, fds):
    """Send one small packet with its shared image descriptors attached."""
    packet = _frame(body)
    rights = getattr(socket, "SCM_RIGHTS", None)
    if rights is None or not hasattr(sock, "sendmsg"):
        raise SharedImageError("this platform cannot pass shared image descriptors")
    ancillary = [(socket.SOL_SOCKET, rights, array.array("i", fds))]
    sent = sock.sendmsg([packet], ancillary)
    if sent < len(packet):
        sock.sendall(memoryview(packet)[sent:])


_ANC_SPACE = socket.CMSG_SPACE(4096) if hasattr(socket, "CMSG_SPACE") else 4096


class _Inbox:
    """One read for common frames. Keep any following receipt or state in order.

    Ordinary traffic uses the original os.read(8192)/recv path.  recvmsg is
    used only while a controller explicitly waits for a shared-slot group's
    fds, so small-image projects pay none of its syscall overhead.
    """

    def __init__(self, sock):
        self.sock = sock
        self.tail = b""
        self._fds = []

    def _read_fds(self, size):
        data, ancillary, flags, _ = self.sock.recvmsg(size, _ANC_SPACE)
        received = []
        try:
            if flags & getattr(socket, "MSG_CTRUNC", 0):
                raise ValueError("local HIL ancillary data was truncated")
            rights = getattr(socket, "SCM_RIGHTS", None)
            for level, kind, payload in ancillary:
                if rights is not None and level == socket.SOL_SOCKET and kind == rights:
                    fds = array.array("i")
                    fds.frombytes(payload[:len(payload) - len(payload) % fds.itemsize])
                    received.extend(fds)
            for fd in received:
                os.set_inheritable(fd, False)
            self._fds.extend(received)
            received = []
        finally:
            for fd in received:
                with suppress(OSError):
                    os.close(fd)
        return data

    def _read_some(self, size, fds):
        if fds:
            return self._read_fds(size)
        return os.read(self.sock.fileno(), size)

    def receive(self, wait=None, *, fds=False):
        sock = self.sock
        data = self.tail
        if not data:
            if not select.select([sock], [], [], wait)[0]:
                return None
            # Single reader on a POSIX socketpair. A timed recv would poll
            # the same descriptor again after select has reported readiness.
            data = self._read_some(8192, fds)
            if not data:
                raise EOFError
        if len(data) < _LENGTH.size:
            data = self._complete(data, _LENGTH.size, fds)
        length, = _LENGTH.unpack_from(data)
        if not 0 < length <= MAX_FRAME_BYTES:
            raise ValueError("invalid local HIL message size")
        end = _LENGTH.size + length
        if len(data) < end:
            data = self._complete(data, end, fds)
        self.tail = data[end:]
        return data[_LENGTH.size:end]

    def _complete(self, data, end, fds):
        # Large or fragmented packets retain the socket's progress timeout.
        result = bytearray(data)
        while len(result) < end:
            if fds:
                chunk = self._read_fds(end - len(result))
            else:
                chunk = self.sock.recv(end - len(result))
            if not chunk:
                raise EOFError
            result.extend(chunk)
        return result

    def take_fds(self, count):
        if count < 0 or len(self._fds) != count:
            raise ValueError("shared image descriptors did not arrive")
        fds, self._fds = self._fds, []
        return fds

    def discard_fds(self):
        fds, self._fds = self._fds, []
        for fd in fds:
            with suppress(OSError):
                os.close(fd)


class LocalSimulation(WebSimulation):
    """Keep the authoritative sample and command gate across project exits."""

    def __init__(self, page, *, timeout):
        self._pool = SharedImagePool() if sys.platform == "linux" else None
        self._state_images = set()
        self._sent_groups = set()
        self._host = None
        super().__init__(None, page, timeout=timeout)
        self._owner = None  # No samples until the child has finished importing.
        self._sample = None
        self._reset_done = None
        if self._pool is not None:
            setter = getattr(page, "set_shared_images", None)
            if setter is not None:
                setter(self._pool)
            listener = getattr(page, "on_disconnect", None)
            if listener is not None:
                listener(self._release_state_images)

    def _describe(self, text):
        with self._lock:
            clear = getattr(self.page, "clear_shared_images", None)
            if clear is not None:
                clear()
            super()._describe(text)
            self._flush_closed()

    def _reset(self, text):
        with self._lock:
            request = transport.decode_web_reset(text)
            if (request is not None and self._connected() and self.state is not None
                    and request[0] == self.state.generation
                    and (not self._stop or self._confirmed)):
                clear = getattr(self.page, "clear_shared_images", None)
                if clear is not None:
                    clear()
                if self._pool is not None:
                    self._pool.retire_channels()
                super()._reset(text)
                self._release_state_images()
            self._flush_closed()

    def _release_state_images(self):
        with self._lock:
            self._drop_latest()
            old, self._state_images = self._state_images, set()
            if self._pool is not None:
                self._pool.clear_descriptors()
                for image in old:
                    self._pool.release_service(image)
            self._flush_closed()

    def _flush_closed(self):
        pool = self._pool
        if pool is None:
            return
        closed = pool.drain_closed()
        if not closed:
            return
        if self._host is None:
            self._sent_groups.difference_update(closed)
            return
        for group_id in closed:
            if group_id not in self._sent_groups:
                continue
            self._sent_groups.discard(group_id)
            try:
                _send(self._host, _CLOSED + encode_closed(group_id))
            except OSError:
                self.disconnect()
                break

    def _clear(self, reason):
        self._release_state_images()
        super()._clear(reason)

    def _observe(self, text):
        with self._lock:
            try:
                super()._observe(text)
            finally:
                if self._pool is not None:
                    self._flush_closed()

    def _state_installed(self, old, new, owned):
        pool = self._pool
        if pool is None:
            return
        old_images = self._state_images
        new_images = set(pool.descriptors_for(new.sensors)) if new.sensors else set()
        if owned is not None:
            owned_images = set(pool.descriptors_for(owned.sensors)) if owned.sensors else set()
            if new_images != owned_images:
                acquired = []
                try:
                    for image in new_images:
                        pool.retain_service(image)
                        acquired.append(image)
                except BaseException:
                    for image in acquired:
                        pool.release_service(image)
                    raise
                for image in owned_images:
                    pool.release_service(image)
        elif old is not None and new.sensors is old.sensors:
            return  # A synthetic state sharing the old sample keeps its references.
        else:
            acquired = []
            try:
                for image in new_images:
                    pool.retain_service(image)
                    acquired.append(image)
            except BaseException:
                for image in acquired:
                    pool.release_service(image)
                raise
        for image in old_images:
            pool.release_service(image)
        self._state_images = new_images

    def _release_robot_state(self, state):
        pool = self._pool
        if pool is None or state is None or not state.sensors:
            return
        for image in set(pool.descriptors_for(state.sensors)):
            pool.release_service(image)

    @contextmanager
    def attach(self, connection):
        """Pass only this run's endpoint through exec. No listening address."""
        service, child = socket.socketpair()
        reader = threading.Thread(target=self._serve, args=(service, connection),
                                  name="omo-controller", daemon=True)
        with child:
            try:
                with self._lock:
                    self.check_ready()
                    if self._link != connection or not self.page.is_current(connection):
                        raise Refused("the simulation page disconnected")
                    if self._host is not None:
                        raise Refused("the simulation already has a control host")
                    # A stalled controller must not block page management indefinitely.
                    service.settimeout(min(self.timeout, 1.0))
                    self._host = service
                    reader.start()
                yield child.fileno()
            except BaseException:
                with self._lock:
                    if self._host is service:
                        self.disconnect()
                    if reader.ident is None:
                        service.close()
                raise

    def request_reset(self, connection):
        """Wake the current host even if it is waiting for a paused simulation."""
        with self._lock:
            self.check_ready()
            if (self._host is None or self._owner != connection or self._link != connection
                    or self._session is None or self._stop or self._reset_done is not None):
                raise Refused("the current simulation cannot be reset now")
            self._reset_done = done = Future()
            try:
                _send(self._host, b"X")
            except OSError:
                self.disconnect()
        # The page and the host need the simulation lock to finish the reset.
        # A late acknowledgement still belongs to this request until disconnect.
        try:
            done.result(timeout=self.timeout + 1)
        except FutureTimeout as error:
            raise Refused("the controller did not confirm the reset in time") from error

    def disconnect(self):
        with self._lock:
            sock, self._host, self._owner = self._host, None, None
            self._sample = None
            self._sent_groups.clear()
            if self._pool is not None:
                self._pool.detach_controller()
            if self._reset_done is not None:
                self._reset_done.set_exception(Refused("the controller disconnected during reset"))
                self._reset_done = None
            if sock is not None:
                with suppress(OSError):
                    sock.shutdown(socket.SHUT_RDWR)
            self._flush_closed()

    def _emit(self, topic, value, *, original=None):
        if self._owner is None:
            return
        if self._owner != self._link:
            self.disconnect()
            return
        if topic == STATE:
            # During project import the child cannot drain idle heartbeats.
            # A repeat can expand to many MiB of cached camera buffers. The
            # host ignores unchanged moments, except faults and pause renewals.
            moment = value.generation, value.sequence, value.stamp, value.session, value.status
            if (moment == self._sample and not value.paused and value.status != contract.FAULT
                    and (value.inputs is contract.SIMULATION_INPUTS or all(item.valid for item in value.inputs))):
                return
            self._sample = moment
        body = _pack(value)
        images = self._pool.descriptors_for(value.sensors) if topic == STATE and self._pool is not None else ()
        if not images:
            try:
                _send(self._host, body, snapshot=topic == STATE)
            except OSError:
                self.disconnect()
            return
        _check_body(body)
        retained = self._pool.retain_send(images)
        try:
            _send(self._host, body, snapshot=True)
        except OSError:
            self.disconnect()
        except BaseException:
            self._pool.undo_send(retained)
            self._flush_closed()
            raise

    def _serve(self, sock, connection):
        try:
            inbox = _Inbox(sock)
            if inbox.receive() != b"H":
                return
            with self._lock:
                if (self._host is not sock or self._link != connection
                        or not self.page.is_current(connection) or self.state is None):
                    return
                self._sent_groups.clear()
                self._owner = connection
                self._emit(INFO, self.info)
                self._publish_state()
                self._flush_closed()
            while True:
                packet = inbox.receive()
                with self._lock:
                    if (self._host is not sock or self._link != connection
                            or not self.page.is_current(connection)):
                        return
                    if packet[:1] == b"C":
                        self._command(packet[1:].decode("utf-8"))
                    elif packet[:1] == _BINARY:
                        # Read once, checked as it came, forwarded as it came (omo.wire.omob).
                        self._command(None, command=omob.read_command(packet[1:]))
                    elif packet[:1] == b"R":
                        self._reset(packet[1:].decode("utf-8"))
                    elif packet == b"A" and self._reset_done is not None:
                        self._reset_done.set_result(None)
                        self._reset_done = None
                    elif packet[:1] == _GROUP_REQUEST:
                        if self._pool is None:
                            return
                        group_id = decode_group_request(packet[1:])
                        gid, size, offset, fds = self._pool.group_fds(group_id)
                        try:
                            _send_fds(self._host, _FDS + encode_group(gid, size, offset), fds)
                        finally:
                            for fd in fds:
                                with suppress(OSError):
                                    os.close(fd)
                        self._sent_groups.add(gid)
                    else:
                        return
        except (EOFError, OSError, ValueError, FrameTooLarge, SharedImageError):
            pass  # A broken or malformed stream belongs to this run only.
        finally:
            with self._lock:
                if self._host is sock:
                    self.disconnect()
                sock.close()


class HostPort:
    """RemoteAdapter's synchronous endpoint in the project process."""

    def __init__(self, fd, timeout):
        os.set_inheritable(fd, False)
        self._socket = socket.socket(fileno=fd)
        self._socket.settimeout(timeout)
        self._inbox = _Inbox(self._socket)
        self._groups = {}  # group id -> (capacity in bytes, shared mappings, acks)
        self._pending = deque()
        self._callbacks = {}
        self.reset_requested = None
        _send(self._socket, b"H")

    @property
    def now(self):
        return time.monotonic()

    def subscribe(self, topic, callback, *, keep=False):
        self._callbacks[topic] = callback

    def encode_command(self, frame, telemetry):
        """What :meth:`publish` carries for a command: a BotLab control as
        the page reads it, on BotLab's wire. Anything the wire does not carry
        as the gate reads it — a stop, joint targets, a buffer that is not a
        column — goes as JSON, for the service to read as before
        (:func:`omo.wire.omob.command_frames`)."""
        try:
            return omob.Encoded(omob.command_frames(frame, telemetry))
        except omob.NotOnTheWire:
            return transport.encode_frame(frame, telemetry=telemetry)

    def publish(self, topic, text):
        encoded = isinstance(text, omob.Encoded)
        body = b"".join(text.frames) if encoded else text.encode("utf-8")
        try:
            _send(self._socket, (_BINARY if encoded else _OPERATIONS[topic]) + body)
        except OSError as error:
            raise AdapterError("local HIL service disconnected") from error

    def _discard(self):
        self._pending.clear()
        groups, self._groups = self._groups, {}
        self._inbox.discard_fds()
        for _size, mapping, _acks in groups.values():
            with suppress(OSError, BufferError):
                mapping.close()

    def _close_group(self, group_id):
        entry = self._groups.pop(group_id, None)
        if entry is None:
            raise ValueError("closing an unknown shared image group")
        entry[1].close()

    def _install_group(self, group_id):
        """Ask the service once for a slot group's fd and map its shared pages.

        The state naming the group is already here, so this waits as long as
        the link allows, not for what is left of the caller's spin."""
        deadline = time.monotonic() + self._socket.gettimeout()
        try:
            _send(self._socket, _GROUP_REQUEST + encode_group_request(group_id))
        except OSError as error:
            raise AdapterError("local HIL service disconnected") from error
        while True:
            packet = self._inbox.receive(max(0.0, deadline - time.monotonic()), fds=True)
            if packet is None:
                raise AdapterError("the local HIL service did not send shared image descriptors")
            if packet[:1] == _FDS:
                gid, nbytes, offset = decode_group(packet[1:])
                if gid != group_id:
                    raise ValueError("shared image descriptors for another slot group")
                [fd] = self._inbox.take_fds(1)
                try:
                    mapping = mmap.mmap(
                        fd, HEADER_BYTES + nbytes * SLOTS_PER_CHANNEL,
                        access=mmap.ACCESS_WRITE, offset=offset,
                    )
                finally:
                    with suppress(OSError):
                        os.close(fd)
                self._groups[group_id] = (nbytes, mapping, [0] * SLOTS_PER_CHANNEL)
                return
            self._pending.append(packet)

    def _read_slot(self, image):
        group_id, index = divmod(image.slot, SLOTS_PER_CHANNEL)
        entry = self._groups.get(group_id)
        if entry is None:
            self._install_group(group_id)
            entry = self._groups[group_id]
        nbytes, mapping, acks = entry
        if image.nbytes != nbytes:
            raise ValueError("shared image descriptor size does not match its slot group")
        start = HEADER_BYTES + index * nbytes
        value = mapping[start:start + nbytes]
        acks[index] += 1
        ACK_STRUCT.pack_into(mapping, index * ACK_STRUCT.size, acks[index])
        return value

    @staticmethod
    def _with_sensors(state, sensors):
        return contract.RobotState(
            state.target_id, state.generation, state.sequence, state.stamp,
            state.status, state.joints, state.inputs, state.imu, state.reason,
            state.qpos, state.qvel, state.session, state.sim_data,
            state.controls, state.parameters, sensors, state.paused,
            state.measurements, state.last_applied_command_seq,
        )

    def _materialize_sensors(self, state_sensors):
        """Copy shared slots to bytes and acknowledge each slot in shared memory."""
        if not state_sensors:
            return state_sensors
        if len(state_sensors) == 1:
            name, slots = next(iter(state_sensors.items()))
            if len(slots) == 1 and type(slots[0]) is SharedImage:
                image = checked_image(slots[0])
                return {name: (self._read_slot(image),)}
        sensors = {}
        resolved = {}
        changed = False
        for name, slots in state_sensors.items():
            items = []
            for raw in slots:
                if type(raw) is not SharedImage:
                    items.append(raw)
                    continue
                image = checked_image(raw)
                group_id, index = divmod(image.slot, SLOTS_PER_CHANNEL)
                key = (group_id, index)
                previous = resolved.get(key)
                if previous is not None:
                    if previous[1] != image:
                        raise ValueError("shared image descriptors disagree")
                    items.append(previous[0])
                    continue
                value = self._read_slot(image)
                resolved[key] = (value, image)
                items.append(value)
                changed = True
            sensors[name] = tuple(items)
        return sensors if changed else state_sensors

    def spin(self, seconds):
        deadline = None if seconds is None else time.monotonic() + seconds
        while True:
            wait = None if deadline is None else max(0.0, deadline - time.monotonic())
            try:
                if self._pending:
                    packet = self._pending.popleft()
                else:
                    packet = self._inbox.receive(wait)
                if packet is None:
                    return
                kind = packet[:1]
                if kind == _CLOSED:
                    self._close_group(decode_closed(packet[1:]))
                    continue
                if kind == _FDS:
                    raise ValueError("shared image descriptors without a request")
                if packet == b"X":
                    self.reset_requested = self._confirm_reset
                    return
                sample = _unpack(packet, self._materialize_sensors)
                topic = _TYPES[type(sample)]
            except AdapterError:
                self._discard()
                raise
            except (EOFError, OSError, KeyError, ValueError, pickle.UnpicklingError,
                    SharedImageError) as error:
                self._discard()
                raise AdapterError("local HIL service disconnected or sent an invalid sample") from error
            self._callbacks[topic](sample)
            return

    def _confirm_reset(self):
        self.reset_requested = None
        _send(self._socket, b"A")

    def close(self):
        self._discard()
        self._socket.close()
