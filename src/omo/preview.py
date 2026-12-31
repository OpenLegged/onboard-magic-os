"""On-demand HIL preview. The control thread never queues or encodes an image."""
from __future__ import annotations

import base64
import json
import os
import socket
import threading
from contextlib import contextmanager

# Keep a reply small enough to share the management link with control traffic.
MAX_PIXELS = 320 * 240
MAX_REPLY = 4 * MAX_PIXELS + 256


@contextmanager
def _address(folder):
    # Linux sun_path limits also apply to deeply nested run directories.
    fd = os.open(folder, os.O_DIRECTORY | os.O_RDONLY)
    try:
        yield f"/proc/self/fd/{fd}/.omo-preview.sock"
    finally:
        os.close(fd)


def _frame(session, sensor):
    import numpy as np

    frame = session.latest_rgb_preview(sensor)
    if frame is None:
        return {"rgb": None}
    height, width, _ = frame.shape
    if width * height > MAX_PIXELS:
        return {"error": "RGB preview exceeds 76800 pixels"}
    pixels = np.rint(frame * 255).astype(np.uint8)
    return {"height": height, "width": width, "rgb": base64.b64encode(pixels).decode("ascii")}


@contextmanager
def serve(folder, session):
    with _address(folder) as path, socket.socket(socket.AF_UNIX) as listener:
        listener.bind(path)
        listener.listen(1)
        listener.settimeout(.1)
        done = threading.Event()

        def respond():
            while not done.is_set():
                try:
                    conn, _ = listener.accept()
                except socket.timeout:
                    continue
                with conn:
                    conn.settimeout(.1)
                    try:
                        with conn.makefile("rb") as src:
                            sensor = src.readline(257)
                        if sensor.endswith(b"\n"):
                            reply = _frame(session, sensor[:-1].decode())
                            conn.sendall(json.dumps(reply).encode())
                    except (OSError, UnicodeError):
                        # The reader disconnected or expired. Never retry an old frame.
                        continue

        thread = threading.Thread(target=respond, daemon=True)
        thread.start()
        try:
            yield
        finally:
            done.set()
            thread.join()
            os.unlink(path)


def read(folder, sensor):
    with _address(folder) as path, socket.socket(socket.AF_UNIX) as client:
        client.settimeout(.1)
        try:
            client.connect(path)
        except (FileNotFoundError, ConnectionRefusedError):
            # Host is still starting, or the graph has no custom controller.
            return {"rgb": None}
        client.sendall(sensor.encode() + b"\n")
        with client.makefile("rb") as src:
            reply = json.loads(src.read(MAX_REPLY + 1))
        if "error" in reply:
            raise ValueError(reply["error"])
        return reply
