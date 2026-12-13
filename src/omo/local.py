"""Private, per-run link from WebSimulation to an isolated control host.

Only the service writes typed samples. The reverse direction accepts two
kinds of UTF-8 messages, never Python objects, management or gateway traffic.
Each end has one reader. The simulation lock serializes service writes.
"""

from __future__ import annotations

import io
import os
import pickle
import select
import socket
import struct
import threading
import time
from contextlib import contextmanager, suppress

from botlab.hil.protocol import MAX_FRAME_BYTES

from . import contract
from ._errors import AdapterError
from .bus import COMMAND, INFO, RECEIPT, RESET, STATE
from .manage import Refused
from .web_sim import WebSimulation
from .wire.bus import FrameTooLarge

_LENGTH = struct.Struct("!I")
_TYPES = {contract.AdapterInfo: INFO, contract.RobotState: STATE, contract.Receipt: RECEIPT}
_CLASSES = {cls.__name__: cls for cls in (*_TYPES, contract.InputStatus, contract.JointSample, contract.ImuSample)}
_OPERATIONS = {COMMAND: b"C", RESET: b"R"}


class _SampleReader(pickle.Unpickler):
    """Only invoked by the host, on the inherited socket from its parent."""

    def find_class(self, module, name):
        if module == contract.__name__ and name in _CLASSES:
            return _CLASSES[name]
        raise pickle.UnpicklingError("unexpected type in local HIL sample")


def _send(sock, body):
    if len(body) > MAX_FRAME_BYTES:
        raise FrameTooLarge("local HIL message exceeds the gateway frame limit")
    sock.sendall(_LENGTH.pack(len(body)) + body)


def _read(sock, length):
    chunk = sock.recv(length)
    if not chunk:
        raise EOFError
    if len(chunk) == length:
        return chunk
    data = bytearray(chunk)
    while len(data) < length:
        chunk = sock.recv(length - len(data))
        if not chunk:
            raise EOFError
        data.extend(chunk)
    return data


def _receive(sock):
    length, = _LENGTH.unpack(_read(sock, _LENGTH.size))
    if not 0 < length <= MAX_FRAME_BYTES:
        raise ValueError("invalid local HIL message size")
    return _read(sock, length)


class LocalSimulation(WebSimulation):
    """Keep the authoritative sample and command gate across project exits."""

    def __init__(self, page, *, timeout):
        super().__init__(None, page, timeout=timeout)
        self._host = None
        self._owner = None  # No samples until the child has finished importing.
        self._sample = None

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

    def disconnect(self):
        with self._lock:
            sock, self._host, self._owner = self._host, None, None
            self._sample = None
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
                    and all(item.valid for item in value.inputs)):
                return
            self._sample = moment
        try:
            _send(self._host, pickle.dumps(value, protocol=5))
        except OSError:
            self.disconnect()

    def _serve(self, sock, connection):
        try:
            select.select([sock], [], [])
            if _receive(sock) != b"H":
                return
            with self._lock:
                if (self._host is not sock or self._link != connection
                        or not self.page.is_current(connection) or self.state is None):
                    return
                self._owner = connection
                self._emit(INFO, self.info)
                self._publish_state()
            while True:
                select.select([sock], [], [])
                packet = _receive(sock)
                with self._lock:
                    if (self._host is not sock or self._link != connection
                            or not self.page.is_current(connection)):
                        return
                    if packet[:1] == b"C":
                        self._command(packet[1:].decode("utf-8"))
                    elif packet[:1] == b"R":
                        self._reset(packet[1:].decode("utf-8"))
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
        self._callbacks = {}
        _send(self._socket, b"H")

    @property
    def now(self):
        return time.monotonic()

    def subscribe(self, topic, callback, *, keep=False):
        self._callbacks[topic] = callback

    def publish(self, topic, text):
        try:
            _send(self._socket, _OPERATIONS[topic] + text.encode("utf-8"))
        except OSError as error:
            raise AdapterError("local HIL service disconnected") from error

    def spin(self, seconds):
        try:
            if not select.select([self._socket], [], [], seconds)[0]:
                return
            sample = _SampleReader(io.BytesIO(_receive(self._socket))).load()
            topic = _TYPES[type(sample)]
        except (EOFError, OSError, KeyError, ValueError, pickle.UnpicklingError) as error:
            raise AdapterError("local HIL service disconnected or sent an invalid sample") from error
        self._callbacks[topic](sample)

    def close(self):
        self._socket.close()
