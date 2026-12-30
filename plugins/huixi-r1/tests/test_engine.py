# SPDX-License-Identifier: Apache-2.0
"""Run the real plugin protocol against a deterministic local worker without the R1 SDK."""
import importlib.util
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

fcntl = pytest.importorskip("fcntl")

WORKER = """#!/usr/bin/env python3
import socket, struct, sys
channel = socket.socket(fileno=int(sys.argv[1]))
mode = sys.argv[2]
def word(n):
    return struct.pack('<I', n)
def text(s):
    return word(len(s)) + s
def port(name):
    return text(name) + word(2) + struct.pack('<QQ', 1, 1)
if mode == 'bad':
    channel.sendall(text(b'incompatible REF'))
    sys.exit(1)
channel.sendall(word(0) + word(2) + word(2) + b''.join(map(port, [b'b', b'a', b'sum', b'diff'])))
with channel.makefile('rb') as data:
    while data.read(1) == b'R':
        b, a = struct.unpack('<ff', data.read(8))
        if mode == 'quit':
            sys.exit(1)
        if mode == 'nan':
            a = float('nan')
        channel.sendall(word(0) + struct.pack('<ff', a+b, a-b))
"""


@pytest.fixture
def plugin(tmp_path):
    path = Path(__file__).resolve().parents[1] / "omo_huixi_r1" / "__init__.py"
    spec = importlib.util.spec_from_file_location("omo_huixi_r1", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.__file__ = str(tmp_path / "__init__.py")
    module.os = SimpleNamespace(
        open=lambda path, flags: os.open(tmp_path / "lock", flags | os.O_CREAT, 0o600),
        close=os.close, O_NOFOLLOW=os.O_NOFOLLOW, O_RDONLY=os.O_RDONLY,
    )
    worker = tmp_path / "omo-r1-engine"
    worker.write_text(WORKER)
    worker.chmod(0o700)
    return module


def test_bound_port_order_and_frame_size(plugin):
    backend = plugin.create_backend()
    handle, inputs, outputs = backend.load("ok")
    try:
        assert [p["name"] for p in inputs] == ["b", "a"]
        assert [p["name"] for p in outputs] == ["sum", "diff"]
        bound = backend.bind(handle)
        bound.inputs = {"a": np.array([[5]], np.float32), "b": np.array([[2]], np.float32)}
        bound.outputs["sum"] = np.zeros(2, np.float32)
        with pytest.raises(ValueError, match="buffer"):
            bound.run()
        bound.outputs["sum"] = np.empty((1, 1), np.float32)
        for value in (5, 10):
            bound.inputs["a"].fill(value)
            bound.run()
            assert bound.outputs["sum"].item() == value + 2
            assert bound.outputs["diff"].item() == value - 2
    finally:
        backend.close(handle)
    backend.close(handle)
    assert plugin._device_file is None


@pytest.mark.parametrize("mode,error", [("nan", "Non-finite"), ("quit", "disconnected")])
def test_worker_failure_closes_stream(plugin, mode, error):
    backend = plugin.create_backend()
    handle, _, _ = backend.load(mode)
    try:
        bound = backend.bind(handle)
        with pytest.raises(RuntimeError, match=error):
            bound.run()
        with pytest.raises(RuntimeError, match="closed"):
            bound.run()
    finally:
        backend.close(handle)
    assert plugin._device_file is None


def test_model_load_failure_and_busy_board_release_lock(plugin, tmp_path):
    backend = plugin.create_backend()
    with (tmp_path / "lock").open("w") as held:
        fcntl.flock(held, fcntl.LOCK_EX)
        with pytest.raises(RuntimeError, match="busy"):
            backend.load("ok")
    with pytest.raises(RuntimeError, match="incompatible REF"):
        backend.load("bad")
    assert plugin._device_file is None
    first, _, _ = backend.load("ok")
    second, _, _ = backend.load("ok")
    backend.close(first)
    assert plugin._users == 1
    backend.close(second)
    assert plugin._device_file is None
