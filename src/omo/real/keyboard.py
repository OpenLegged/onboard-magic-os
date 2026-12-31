"""One-way driving-key snapshots for a paired live policy. No ROS access."""

from __future__ import annotations

import math
import os
import struct

from .._errors import ManifestError
from ..adapter.manifest import KeyboardTeleop, normalize_teleop_key

# The browser echoes the board clock from the sample it is acting on. Neither a
# delayed WebSocket frame nor a queued IPC write earns a fresh lifetime.
INPUT_TTL = .25
KEYS = ("KeyW", "KeyS", "KeyA", "KeyD", "KeyQ", "KeyE",
        "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight")
_AXES = {"target_velocity", "target_lateral_velocity", "target_yaw_rate"}
# The entire SDK key vocabulary fits in 128 bits. Each nonblocking pipe write
# remains atomic. parse_input_snapshot accepts up to 64 simultaneously held keys.
_MASK_BYTES = 16
_SAMPLE = struct.Struct(f"!dI{_MASK_BYTES}s")  # echoed monotonic seconds, reset generation, held keys


def _bits(keys):
    if len(keys) > 8 * _MASK_BYTES or len(set(keys)) != len(keys):
        raise ManifestError("invalid teleop key table")
    return {code: 1 << i for i, code in enumerate(keys)}


def _axis_keys(data):
    # SDK bindings can name a parameter or its numeric axis index.
    names = data.get("parameterNames") or ()
    for axis, binding in (data.get("commandBindings") or {}).items():
        if str(axis).isdigit() and int(axis) < len(names):
            axis = names[int(axis)]
        for direction in ("increase", "decrease"):
            code = binding.get(direction)
            if isinstance(code, str):
                yield axis, code


def _resolve(nodes, keyboard: KeyboardTeleop | None, respawn):
    """Resolve once against the deployed plans, before the sender takes control."""
    if keyboard is None:
        # Keep the original single-letter aliases, filter and ordering.
        active = []
        allowed = set()
        for node in nodes:
            keys = set()
            for axis, raw in _axis_keys(node["data"]):
                code = raw.strip()
                code = "Key" + code.upper() if len(code) == 1 else code
                if axis in _AXES and code in KEYS and code != respawn:
                    keys.add(code)
            if keys:
                active.append(node["id"])
                allowed.update(keys)
        return tuple(key for key in KEYS if key in allowed), active

    axes, actions = set(keyboard.axes), set(keyboard.actions)
    if not axes and not actions:
        return (), []
    from botlab._runtime._command_input import normalize_command_key_code

    allowed, active = set(), []
    bound_axes, bound_actions = set(), set()
    excluded = []
    for node in nodes:
        data = node["data"]
        selected = set()
        for axis, raw in _axis_keys(data):
            if axis in axes:
                selected.add(normalize_teleop_key(raw, f"teleop.keyboard.axes.{axis}"))
                bound_axes.add(axis)
            else:
                excluded.append({normalize_command_key_code(raw)})
        for mapping in data.get("commandMappings", ()):
            if "button" in mapping:
                continue
            raw = mapping["keys"] if "keys" in mapping else [mapping["key"]]
            keys = {normalize_command_key_code(code) for code in raw}
            if len(raw) == 1 and keys <= actions:
                selected.update(keys)
                bound_actions.update(keys)
            else:
                excluded.append(keys)
        if selected:
            allowed.update(selected)
            active.append(node["id"])

    for field, missing in (("axes", axes - bound_axes), ("actions", actions - bound_actions)):
        if missing:
            raise ManifestError(f"teleop.keyboard.{field}: no keyboard binding for {sorted(missing)}")
    if respawn in allowed:
        raise ManifestError(f"teleop.keyboard: {respawn} is reserved for simulation respawn")
    # SDK input is one snapshot shared by all nodes. A second binding or
    # a complete chord must not enable a command the project omitted.
    for trigger in excluded:
        if trigger <= allowed:
            raise ManifestError(f"teleop.keyboard: {sorted(trigger)} also activates an unauthorized binding")
    return tuple(sorted(allowed)), active


class KeyboardSender:
    """Keeper owns the write end. A new run gets a new pipe and sequence."""

    def __init__(self, keyboard: KeyboardTeleop | None = None):
        reader, writer = os.pipe()
        self.reader = os.fdopen(reader, "rb", buffering=0)
        self.writer = os.fdopen(writer, "wb", buffering=0)
        os.set_blocking(reader, False)
        os.set_blocking(writer, False)
        self._seq = -1
        self._reset = 0
        if keyboard is None:
            self._bits = _bits(KEYS)
        else:
            self._bits = None if keyboard.axes or keyboard.actions else {}

    @property
    def awaiting_keys(self):
        return self._bits is None

    def bind(self, keys):
        # The worker's first non-empty offer fixes the bit positions for this
        # run. No browser request can install or expand the table.
        if self.awaiting_keys and keys:
            self._bits = _bits(keys)

    def close(self):
        self.reader.close()
        self.writer.close()

    def receive(self, request, now):
        seq, tick = request.get("seq"), request.get("tick")
        pressed, reset = request.get("pressed"), request.get("reset")
        if (not self._bits or type(seq) is not int or seq <= self._seq
                or type(tick) not in (int, float) or not 0 < tick <= now
                or type(reset) is not bool or not isinstance(pressed, list)
                or len(pressed) > min(64, len(self._bits)) or (reset and pressed)
                or any(not isinstance(k, str) or k not in self._bits for k in pressed)):
            return False
        self._seq = seq
        if now - tick >= INPUT_TTL and not reset:
            return False
        return self.send(pressed, tick, reset)

    def send(self, pressed, tick, reset=False):
        # Keep a loss-of-focus edge even if the next key arrives in the same step.
        if reset:
            self._reset += 1
        mask = sum(self._bits[k] for k in set(pressed)).to_bytes(_MASK_BYTES, "big")
        try:
            return self.writer.write(_SAMPLE.pack(tick, self._reset, mask)) == _SAMPLE.size
        except (BrokenPipeError, ValueError):
            return False


class DriveKeys:
    """Policy process only. Use the deployed command bindings and SDK ramps."""

    def __init__(self, fd, plans, keyboard: KeyboardTeleop | None = None, respawn=None):
        # Keep SDK runtime imports in the policy process, off the sender.
        from botlab.command_input import release_command_node, set_input_snapshot
        from botlab.display import parse_input_snapshot

        self._release = release_command_node
        self._install = set_input_snapshot
        self._parse = parse_input_snapshot
        self.fd = fd
        nodes = (node for plan in plans for node in plan["nodes"] if node["type"] == "obs-commands")
        self.keys, self.nodes = _resolve(nodes, keyboard, respawn)
        self._bits = _bits(KEYS if keyboard is None else self.keys)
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
        latest = None
        while True:
            try:
                data = os.read(self.fd, _SAMPLE.size * 256)
            except BlockingIOError:
                break
            if not data or len(data) % _SAMPLE.size:
                self._clear()
                return self._install(())
            latest = _SAMPLE.unpack_from(data, len(data) - _SAMPLE.size)
        if self._pressed and now - self._tick >= INPUT_TTL:
            self._clear()
        if latest is not None:
            tick, reset, mask = latest
            if reset != self._reset:
                self._reset = reset
                self._clear()
            if max(self._ready, self._tick) <= tick <= now and now - tick < INPUT_TTL:
                self._tick = tick
                held = int.from_bytes(mask, "big")
                pressed = tuple(k for k in self.keys if held & self._bits[k])
                if pressed != self._pressed:
                    self._pressed = pressed
                    self._samples = self._parse([{"type": "keys", "pressed": list(pressed)}])
        return self._install(self._samples)
