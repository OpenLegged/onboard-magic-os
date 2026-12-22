"""HIL v2 discovery and exclusive handoff to the OMO controller protocol."""

from __future__ import annotations

import platform

from botlab.hil.protocol import VERSION, receive, send
from botlab.inference import controller_inference_info

from .contract import WEB_PROTOCOL


def serve_controller(stream, wire, *, wrap=None) -> None:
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
    send(stream, {"ok": True, "device": {
        "hostname": platform.node(),
        "machine": platform.machine(),
        "protocol": VERSION,
        "execution_kind": "controller",
        "backend": "omo",
        "pipes": ["omo"],
        "capabilities": {"web_hil": WEB_PROTOCOL},
        **controller_inference_info(),
    }})
    message = receive(stream)
    if message.binary or message.get("op") != "pipe.open" or message.get("name") != "omo":
        send(stream, {"ok": False, "error": "Open the omo pipe for controller deployment and execution"})
        return
    send(stream, {"ok": True, "pipe": "omo"})
    wire.serve_peer(wrap(stream) if wrap is not None else stream)
