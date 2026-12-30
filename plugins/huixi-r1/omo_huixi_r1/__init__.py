# SPDX-License-Identifier: Apache-2.0
# Adapted from HUIXI-AI/RhinoForge's WeVisOne PixelRefs (see NOTICE).
# Replace grid-specific dispatch and py_rrt_engine with our system SDK bridge.
"""Huixi R1 resident REF engine. Import and describe never initialize the device."""
from __future__ import annotations

import os
import socket
import struct
import subprocess
import threading
from contextlib import contextmanager
from pathlib import Path

import numpy as np

_device_lock = threading.Lock()
_device_file = None
_users = 0


@contextmanager
def _lease():
    """Share the board's advisory lock across all models in one controller."""
    import fcntl

    global _device_file, _users
    with _device_lock:
        if not _users:
            try:
                try:
                    fd = os.open("/run/r1-libero-rpu.lock", os.O_RDONLY | os.O_NOFOLLOW)
                except FileNotFoundError:
                    fd = os.open("/run/lock/omo-huixi-r1.lock", os.O_RDONLY | os.O_CREAT | os.O_NOFOLLOW, 0o644)
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BaseException:
                    os.close(fd)
                    raise
            except OSError as exc:
                raise RuntimeError(f"Huixi RPU is busy or cannot be locked: {exc}") from exc
            _device_file = fd
        _users += 1
    try:
        yield _device_file
    finally:
        with _device_lock:
            _users -= 1
            if not _users:
                os.close(_device_file)
                _device_file = None


def _receive(channel, target):
    view = memoryview(target).cast("B")
    while view:
        count = channel.recv_into(view)
        if not count:
            raise RuntimeError("Huixi RPU worker disconnected")
        view = view[count:]


def _read(channel, size):
    data = bytearray(size)
    _receive(channel, data)
    return data


def _word(channel):
    return struct.unpack("<I", _read(channel, 4))[0]


def _message(channel):
    size = _word(channel)
    if size > 4096:
        raise RuntimeError("Invalid RPU message length")
    return _read(channel, size).decode(errors="replace")


def _ports(channel, count):
    if not 1 <= count <= 256:
        raise ValueError("Invalid REF port count")
    ports, names = [], set()
    for _ in range(count):
        name = _message(channel)
        rank = _word(channel)
        if not name or name in names or not 1 <= rank <= 8:
            raise ValueError("Expected unique named REF ports of rank 1..8")
        names.add(name)
        shape = struct.unpack("<" + "Q" * rank, _read(channel, 8 * rank))
        if not all(shape):
            raise ValueError("Empty REF tensor")
        ports.append({"name": name, "shape": list(shape), "dtype": "float32"})
    return ports


class RhinoInferenceEngine:
    """One persistent native process per REF, in the model's actual tensor order."""

    def __init__(self, path):
        self._mutex = threading.Lock()
        self._channel = None
        self._worker = None
        self._lease = _lease()
        lock = self._lease.__enter__()
        try:
            self._channel, peer = socket.socketpair()
            with peer:
                self._worker = subprocess.Popen(
                    [str(Path(__file__).with_name("omo-r1-engine")), str(peer.fileno()), str(path)],
                    stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, pass_fds=(peer.fileno(), lock),
                )
            self._channel.settimeout(15)
            error = _message(self._channel)
            if error:
                raise RuntimeError(error)
            inputs, outputs = struct.unpack("<II", _read(self._channel, 8))
            self.inputs = _ports(self._channel, inputs)
            self.outputs = _ports(self._channel, outputs)
            self._channel.settimeout(2)
        except BaseException:
            self.cleanup()
            raise

    @staticmethod
    def _buffers(ports, arrays, *, writable):
        # Reordering or replacing entries must never change the unframed wire layout.
        if len(ports) != len(arrays):
            raise ValueError("Unexpected REF buffers")
        ordered = []
        for port in ports:
            array = arrays.get(port["name"])
            if (type(array) is not np.ndarray or array.shape != tuple(port["shape"])
                    or array.dtype != np.float32 or not array.flags.c_contiguous
                    or (writable and not array.flags.writeable)):
                raise ValueError(f"Invalid REF buffer for {port['name']}")
            ordered.append(array)
        return ordered

    def process(self, inputs, outputs):
        with self._mutex:
            if self._channel is None:
                raise RuntimeError("RPU engine is closed")
            inputs = self._buffers(self.inputs, inputs, writable=False)
            outputs = self._buffers(self.outputs, outputs, writable=True)
            try:
                self._channel.sendall(b"R")
                for array in inputs:
                    self._channel.sendall(array)
                error = _message(self._channel)
                if error:
                    raise RuntimeError(error)
                for array in outputs:
                    _receive(self._channel, array)
                    if not np.isfinite(array).all():
                        raise RuntimeError("Non-finite Huixi RPU output")
            except BaseException:
                # A partial response makes the stream unusable for subsequent control steps.
                self._channel.close()
                self._channel = None
                raise

    def cleanup(self):
        with self._mutex:
            if self._channel is not None:
                self._channel.close()
                self._channel = None
            if self._worker is not None:
                try:
                    self._worker.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self._worker.kill()
                    self._worker.wait()
                self._worker = None
            if self._lease is not None:
                self._lease.__exit__(None, None, None)
                self._lease = None


class _Bound:
    def __init__(self, engine):
        self.engine = engine
        self.inputs = {p["name"]: np.zeros(p["shape"], np.float32) for p in engine.inputs}
        self.outputs = {p["name"]: np.zeros(p["shape"], np.float32) for p in engine.outputs}

    def run(self):
        self.engine.process(self.inputs, self.outputs)


class HuixiR1:
    def describe(self):
        return {"backend": "huixi", "provider": "HuixiRhinoRT", "formats": [".ref"], "dtypes": ["float32"]}

    def load(self, path):
        engine = RhinoInferenceEngine(path)
        return engine, engine.inputs, engine.outputs

    def bind(self, engine):
        return _Bound(engine)

    def close(self, engine):
        engine.cleanup()


def create_backend():
    return HuixiR1()
