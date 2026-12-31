"""One-way driving-key snapshots for a paired live policy. No ROS access."""

from __future__ import annotations

import math
import os
import struct

# The browser echoes the board clock from the sample it is acting on. Neither a
# delayed WebSocket frame nor a queued IPC write earns a fresh lifetime.
INPUT_TTL = .25
KEYS = ("KeyW", "KeyS", "KeyA", "KeyD", "KeyQ", "KeyE",
        "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight")
_BITS = {code: 1 << i for i, code in enumerate(KEYS)}
_AXES = {"target_velocity", "target_lateral_velocity", "target_yaw_rate"}
_SAMPLE = struct.Struct("!dIHQQQ")  # echoed monotonic seconds, reset generation, held keys


def _drive_keys(data):
    # SDK bindings can name a parameter or its numeric axis index.
    names = data.get("parameterNames") or ()
    for axis, binding in (data.get("commandBindings") or {}).items():
        if str(axis).isdigit() and int(axis) < len(names):
            axis = names[int(axis)]
        if axis in _AXES:
            for direction in ("increase", "decrease"):
                code = binding.get(direction)
                if isinstance(code, str):
                    code = code.strip()
                    yield "Key" + code.upper() if len(code) == 1 else code


class KeyboardSender:
    """Keeper owns the write end. A new run gets a new pipe and sequence."""

    def __init__(self):
        reader, writer = os.pipe()
        self.reader = os.fdopen(reader, "rb", buffering=0)
        self.writer = os.fdopen(writer, "wb", buffering=0)
        os.set_blocking(reader, False)
        os.set_blocking(writer, False)
        self._seq = -1
        self._reset = 0

    def close(self):
        self.reader.close()
        self.writer.close()

    def motion(self, tick, seq, target, frame):
        try:
            return self.writer.write(_SAMPLE.pack(tick, 0, 0, seq, target, frame)) == _SAMPLE.size
        except (BrokenPipeError, ValueError):
            return False

    def receive(self, request, now):
        seq, tick = request.get("seq"), request.get("tick")
        pressed, reset = request.get("pressed"), request.get("reset")
        if (type(seq) is not int or seq <= self._seq
                or type(tick) not in (int, float) or not 0 < tick <= now
                or type(reset) is not bool or not isinstance(pressed, list)
                or len(pressed) > len(KEYS) or (reset and pressed)
                or any(not isinstance(k, str) or k not in _BITS for k in pressed)):
            return False
        self._seq = seq
        if now - tick >= INPUT_TTL and not reset:
            return False
        return self.send(pressed, tick, reset)

    def send(self, pressed, tick, reset=False):
        # Keep a loss-of-focus edge even if the next key arrives in the same step.
        if reset:
            self._reset += 1
        mask = sum(_BITS[k] for k in set(pressed))
        try:
            return self.writer.write(_SAMPLE.pack(tick, self._reset, mask, 0, 0, 0)) == _SAMPLE.size
        except (BrokenPipeError, ValueError):
            return False


class DriveKeys:
    """Policy process only. Use the deployed command bindings and SDK ramps."""

    def __init__(self, fd, plans):
        # Keep SDK runtime imports in the policy process, off the sender.
        from botlab.command_input import release_command_node, set_input_snapshot
        from botlab.display import parse_input_snapshot

        self._release = release_command_node
        self._install = set_input_snapshot
        self._parse = parse_input_snapshot
        self.fd = fd
        self.motion = None
        allowed = set()
        self.nodes = []
        for plan in plans:
            for node in plan["nodes"]:
                if node["type"] != "obs-commands":
                    continue
                keys = set(KEYS).intersection(_drive_keys(node["data"]))
                if keys:
                    self.nodes.append(node["id"])
                    allowed.update(keys)
        self.keys = tuple(k for k in KEYS if k in allowed)
        self._ready = math.inf
        self._tick = -math.inf
        self._reset = 0
        self._pressed = ()
        self._samples = ()

    def _clear(self):
        for node in self.nodes:
            self._release(node)
        self._pressed = self._samples = ()

    def report(self, metrics, tick):
        # The five-stage controller declares startup_phase. A controller without
        # a startup sequence can take input after its first successful step.
        if metrics.get("startup_phase", 5) != 5:
            if math.isfinite(self._ready):
                self._clear()
            self._ready = math.inf
            return (), tick
        self._ready = min(self._ready, tick)
        return self.keys, tick

    def install(self, now):
        latest = self.motion = None
        while True:
            try:
                data = os.read(self.fd, _SAMPLE.size * 256)
            except BlockingIOError:
                break
            if not data or len(data) % _SAMPLE.size:
                self.motion = None
                self._clear()
                return self._install(())
            for tick, generation, mask, seq, target, frame in _SAMPLE.iter_unpack(data):
                if seq:
                    self.motion = tick, seq, target, frame
                else:
                    latest = tick, generation, mask
        if self._pressed and now - self._tick >= INPUT_TTL:
            self._clear()
        if latest is not None:
            tick, reset, mask = latest
            if reset != self._reset:
                self._reset = reset
                self._clear()
            if max(self._ready, self._tick) <= tick <= now and now - tick < INPUT_TTL:
                self._tick = tick
                pressed = tuple(k for k in self.keys if mask & _BITS[k])
                if pressed != self._pressed:
                    self._pressed = pressed
                    self._samples = self._parse([{"type": "keys", "pressed": list(pressed)}])
        return self._install(self._samples)
