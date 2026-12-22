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
from concurrent.futures import Future
from concurrent.futures import TimeoutError as FutureTimeout
from contextlib import contextmanager, suppress
from dataclasses import replace
from pathlib import Path

from botlab.hil.protocol import MAX_FRAME_BYTES

from . import contract, transport
from ._errors import AdapterError
from ._shared_images import (
    SharedImage,
    SharedImageError,
    SharedImagePool,
    checked_image,
    decode_fd_entries,
    descriptors,
    encode_fd_entries,
    encode_return,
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
#: A service -> controller packet listing shared image slots whose fds follow by SCM_RIGHTS.
_FDS = b"S"
#: A controller -> service packet returning the shared slots of one received state.
_RETURN = b"T"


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
                 value.parameters, value.sensors, value.paused)
    return pickle.dumps(value, protocol=5)


def _unpack(packet):
    value = _SampleReader(io.BytesIO(packet)).load()
    if type(value) is tuple:
        if len(value) != 13:
            raise ValueError("invalid simulation snapshot")
        return contract.RobotState("sim", *value[:4], (), contract.SIMULATION_INPUTS, None, *value[4:])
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
    """One read for common frames. Keep any following receipt or state in order."""

    def __init__(self, sock, *, allow_fds=False):
        self.sock = sock
        self.tail = b""
        self._allow_fds = allow_fds
        self._fds = []
        self._recvmsg = getattr(sock, "recvmsg", None)

    def _read_some(self, size):
        if self._recvmsg is None:
            return os.read(self.sock.fileno(), size)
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
            if received and not self._allow_fds:
                raise ValueError("unexpected shared descriptors on this channel")
            for fd in received:
                os.set_inheritable(fd, False)
            self._fds.extend(received)
            received = []
        finally:
            for fd in received:
                with suppress(OSError):
                    os.close(fd)
        return data

    def receive(self, wait=None):
        sock = self.sock
        data = self.tail
        if not data:
            if not select.select([sock], [], [], wait)[0]:
                return None
            # Single reader on a POSIX socketpair. A timed recv would poll
            # the same descriptor again after select has reported readiness.
            data = self._read_some(65536)
            if not data:
                raise EOFError
        if len(data) < _LENGTH.size:
            data = self._complete(data, _LENGTH.size)
        length, = _LENGTH.unpack_from(data)
        if not 0 < length <= MAX_FRAME_BYTES:
            raise ValueError("invalid local HIL message size")
        end = _LENGTH.size + length
        if len(data) < end:
            data = self._complete(data, end)
        self.tail = data[end:]
        return data[_LENGTH.size:end]

    def _complete(self, data, end):
        # Large or fragmented packets retain the socket's progress timeout.
        result = bytearray(data)
        while len(result) < end:
            chunk = self._read_some(end - len(result))
            if not chunk:
                raise EOFError
            result.extend(chunk)
        return result

    def take_fds(self, count):
        if count < 0 or len(self._fds) < count:
            raise ValueError("shared image descriptors did not arrive")
        taken = self._fds[:count]
        del self._fds[:count]
        return taken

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
        super().__init__(None, page, timeout=timeout)
        self._host = None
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

    def _release_state_images(self):
        with self._lock:
            old, self._state_images = self._state_images, set()
            if old and self._pool is not None:
                for image in old:
                    self._pool.release_service(image)

    def _clear(self, reason):
        self._release_state_images()
        super()._clear(reason)

    def _observe(self, text):
        pool = self._pool
        with self._lock:
            incoming = descriptors(text.sensors) if (
                pool is not None and type(text) is contract.RobotState) else ()
            try:
                super()._observe(text)
            finally:
                if pool is not None:
                    self._sync_state_images(pool, incoming)

    def _sync_state_images(self, pool, incoming):
        state = self.state
        new = set(descriptors(state.sensors)) if state is not None and state.sensors else set()
        old = self._state_images
        acquired = []
        try:
            for image in new:
                pool.retain_service(image)
                acquired.append(image)
        except BaseException:
            for image in acquired:
                pool.release_service(image)
            raise
        for image in old:
            pool.release_service(image)
        for image in incoming:
            pool.release_service(image)
        self._state_images = new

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
            if self._pool is not None:
                self._pool.detach_controller()
            if self._reset_done is not None:
                self._reset_done.set_exception(Refused("the controller disconnected during reset"))
                self._reset_done = None
            if sock is not None:
                with suppress(OSError):
                    sock.shutdown(socket.SHUT_RDWR)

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
        images = descriptors(value.sensors) if topic == STATE and self._pool is not None else ()
        if not images:
            try:
                _send(self._host, body, snapshot=topic == STATE)
            except OSError:
                self.disconnect()
            return
        _check_body(body)
        entries = self._pool.retain_send(images)
        descriptor_sent = False
        try:
            descriptor_body = _FDS + encode_fd_entries(entries)
            _send_fds(self._host, descriptor_body, [entry[3] for entry in entries])
            descriptor_sent = True
            _send(self._host, body, snapshot=True)
        except OSError:
            # disconnect forgets every state the gone controller had not returned.
            self.disconnect()
        except BaseException:
            if descriptor_sent:
                self.disconnect()
            else:
                self._pool.undo_sent(entries)
            raise

    def _serve(self, sock, connection):
        try:
            inbox = _Inbox(sock, allow_fds=False)
            if inbox.receive() != b"H":
                return
            with self._lock:
                if (self._host is not sock or self._link != connection
                        or not self.page.is_current(connection) or self.state is None):
                    return
                self._owner = connection
                self._emit(INFO, self.info)
                self._publish_state()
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
                    elif packet[:1] == _RETURN:
                        if self._pool is None:
                            return
                        self._pool.return_sent(packet[1:])
                    else:
                        return
        except (EOFError, OSError, ValueError, FrameTooLarge):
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
        self._inbox = _Inbox(self._socket, allow_fds=True)
        self._received = {}  # (slot, token) -> (capacity, fd)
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

    def _close_received(self):
        received, self._received = self._received, {}
        for _capacity, fd in received.values():
            with suppress(OSError):
                os.close(fd)
        self._inbox.discard_fds()

    def _accept_fds(self, packet):
        if self._received:
            raise ValueError("shared image descriptors arrived for another state")
        entries = decode_fd_entries(packet[1:])
        fds = self._inbox.take_fds(len(entries))
        try:
            for fd in fds:
                os.set_inheritable(fd, False)
        except BaseException:
            for fd in fds:
                with suppress(OSError):
                    os.close(fd)
            raise
        for (slot, token, capacity), fd in zip(entries, fds):
            self._received[(slot, token)] = (capacity, fd)

    def _materialize(self, state):
        """Copy shared image slots into ordinary bytes and return the slots."""
        if not self._received and (
                state.sensors is None
                or not any(type(raw) is SharedImage
                           for slots in state.sensors.values() for raw in slots)):
            return state
        used = []
        used_keys = set()
        resolved = {}
        sensors = {}
        try:
            if state.sensors is not None:
                for name, slots in state.sensors.items():
                    items = []
                    for raw in slots:
                        if type(raw) is SharedImage:
                            image = checked_image(raw)
                            key = (image.slot, image.token)
                            if key not in resolved:
                                pending = self._received.get(key)
                                if pending is None:
                                    raise ValueError("shared image descriptor arrived without its fd")
                                capacity, fd = pending
                                if image.nbytes > capacity:
                                    raise ValueError("shared image descriptor exceeds its slot")
                                mapping = mmap.mmap(fd, capacity, access=mmap.ACCESS_READ)
                                try:
                                    resolved[key] = mapping[:image.nbytes]
                                finally:
                                    mapping.close()
                            elif len(resolved[key]) != image.nbytes:
                                raise ValueError("shared image descriptors disagree on their size")
                            if key not in used_keys:
                                used_keys.add(key)
                                used.append(image)
                            items.append(resolved[key])
                        else:
                            items.append(raw)
                    sensors[name] = tuple(items)
            if used_keys != set(self._received):
                raise ValueError("shared image descriptors do not match their state")
        finally:
            self._close_received()
        if used:
            try:
                _send(self._socket, _RETURN + encode_return(used))
            except OSError as error:
                raise AdapterError("local HIL service disconnected") from error
        if not used:
            return state
        return replace(state, sensors=sensors)

    def spin(self, seconds):
        deadline = None if seconds is None else time.monotonic() + seconds
        while True:
            wait = None if deadline is None else max(0.0, deadline - time.monotonic())
            try:
                packet = self._inbox.receive(wait)
                if packet is None:
                    return
                if packet[:1] == _FDS:
                    self._accept_fds(packet)
                    continue
                if packet == b"X":
                    self.reset_requested = self._confirm_reset
                    return
                sample = _unpack(packet)
                topic = _TYPES[type(sample)]
                if topic == STATE:
                    sample = self._materialize(sample)
            except (EOFError, OSError, KeyError, ValueError, pickle.UnpicklingError,
                    SharedImageError) as error:
                self._close_received()
                raise AdapterError("local HIL service disconnected or sent an invalid sample") from error
            self._callbacks[topic](sample)
            return

    def _confirm_reset(self):
        self.reset_requested = None
        _send(self._socket, b"A")

    def close(self):
        self._close_received()
        self._socket.close()
