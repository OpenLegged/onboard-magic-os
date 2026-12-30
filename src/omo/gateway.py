"""HIL v2 discovery and exclusive handoff to the OMO controller protocol."""

from __future__ import annotations

import platform

from botlab.hil.protocol import VERSION, receive, send
from botlab.inference import controller_inference_info

from .contract import WEB_PROTOCOL


def serve_controller(stream, wire, *, wrap=None, owner=None, sensor_owner=None, admit=None, allow_sensor=True) -> None:
    """Only discovery and opening the controller pipe belong on the outer wire.

    Keep the same stream (including any buffered bytes and the SSH lease)
    throughout. After the ack only WireBus may write to it — through ``wrap``
    when the service gives one: the paired service wraps the stream in its
    page link, which a run's controller process takes over.
    """
    stream.settimeout(120)
    message = receive(stream)
    if message.binary or message.get("op") != "hello":
        send(stream, {"ok": False, "error": "Expected HIL hello before opening the OMO pipe"})
        return
    multi = message.get("multi_client")
    if admit is not None and not admit(type(multi) is int and multi == 1):
        stream.websocket.close(1008, "device busy")
        return
    send(stream, {"ok": True, "device": {
        "hostname": platform.node(),
        "machine": platform.machine(),
        "protocol": VERSION,
        "execution_kind": "controller",
        "backend": "omo",
        # Only advertise `omo` until child-process socket handoff in `local.py` also transfers `omo-sensor`.
        "pipes": ["omo"],
        "capabilities": {"web_hil": WEB_PROTOCOL},
        **controller_inference_info(),
    }})
    message = receive(stream)
    if message.binary or message.get("op") != "pipe.open":
        send(stream, {"ok": False, "error": "Open the omo pipe for controller deployment and execution"})
        return
    name = message.get("name")
    if name == "omo-sensor" and allow_sensor:
        if sensor_owner is not None and not sensor_owner.acquire(blocking=False):
            stream.websocket.close(1008, "sensor pipe busy")
            return
        try:
            send(stream, {"ok": True, "pipe": "omo-sensor"})
            wire.serve_sensor_peer(stream)
        finally:
            if sensor_owner is not None:
                sensor_owner.release()
        return
    if name != "omo":
        send(stream, {"ok": False, "error": "Open the omo pipe for controller deployment and execution"})
        return
    if owner is not None and not owner.acquire(blocking=False):
        stream.websocket.close(1008, "device busy")
        return
    try:
        send(stream, {"ok": True, "pipe": "omo"})
        wire.serve_peer(wrap(stream) if wrap is not None else stream)
    finally:
        if owner is not None:
            owner.release()
