"""BotLab's wire on the page link (OMOB v1): what the page sends is read as
the contract, what the host sends is read by the page, OMO's own JSON peers
are served as before, and what is not a frame ends the link.
"""

from __future__ import annotations

import contextlib
import io
import json
import math
import os
import pickle
import socket
import threading
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from omo import transport
from omo._errors import OmoError
from omo.bus import (
    COMMAND,
    DETACH,
    INFO,
    MANAGE_EVENT,
    MANAGE_REPLY,
    MANAGE_REQUEST,
    RECEIPT,
    RESET,
    STATE,
)
from omo.contract import (
    ACTIVE,
    CONTROL,
    SIMULATION_INPUTS,
    STOP,
    AdapterInfo,
    CommandFrame,
    Effort,
    FloatVector,
    Receipt,
    RobotState,
)
from omo.web_sim import WebSimulation
from omo.wire import WireBus, omob, ws
from omo.wire.bus import encode
from omo.wire.page import MAX_RECORD, PageLink
from tests.omo.test_ws import mask_frame

# Not a skip: OMO supports Python 3.8+, and the pinned botlab-python imports its codec on every one
# of them. A codec that does not import is a broken pin or install, and skipping here hid that.
if omob.load() is None:
    pytest.fail(f"the OMOB v1 codec cannot be loaded: {omob.missing()}", pytrace=False)

pytest.importorskip("PIL.Image")

GOLDEN = Path(__file__).parents[1] / "fixtures/omob-v1.json"
BROWSER = AdapterInfo.browser(nq=3, nv=2, nu=2, control_period=0.02, timestep=0.005)
SESSION = "s" * 36  # as long as the golden's
TELEMETRY = {"metrics": {"speed": 0.25}, "readback": {}, "calls": 1,
             "inference_ms": 1.5, "compute_ms": 0.25, "receipt_ms": None}


def soon(done, seconds: float = 5.0) -> None:
    """Wait for what another thread does."""
    limit = time.monotonic() + seconds
    while not done():
        assert time.monotonic() < limit, "it never happened"
        time.sleep(0.002)


@contextlib.contextmanager
def linked(*, page_wire: bool = True):
    """Two buses over one socket pair, each spun in its own thread: the page's
    and the service's. The page speaks BotLab's wire unless said otherwise."""
    left, right = socket.socketpair()
    page, service = WireBus(page_wire=page_wire), WireBus()
    page.attach(left)
    service.attach(right)
    threads = [threading.Thread(target=bus.spin_forever, daemon=True) for bus in (page, service)]
    for thread in threads:
        thread.start()
    try:
        yield page, service
    finally:
        page.close()
        service.close()
        for thread in threads:
            thread.join(5)


def floats(*values) -> bytes:
    return np.asarray(values, dtype="<f4").tobytes()


def f32(value) -> float:
    """A number as the wire carries it."""
    return float(np.float32(value))


def jpeg(pixels, width: int, height: int) -> bytes:
    """A camera's RGB as the page puts it on the wire: u8 pixels, JPEG-encoded."""
    from PIL import Image

    out = io.BytesIO()
    Image.fromarray(np.asarray(pixels, dtype=np.uint8).reshape(height, width, 3)).save(out, "JPEG", quality=92)
    return out.getvalue()


def decoded(frame: bytes) -> bytes:
    """What the controller reads of an RGB JPEG: its pixels, normalized."""
    from PIL import Image

    with Image.open(io.BytesIO(frame)) as image:
        return (np.asarray(image.convert("RGB"), dtype="<f4") / np.float32(255)).tobytes()


RGB = jpeg([[0, 255, 0], [0, 0, 64]], 2, 1)
DEPTH = np.asarray([32768, 65535], dtype="<u2")
SCAN = floats(1, 0.5)
DEPTH_READ = floats(f32(32768 / 65535), 1.0)


def page_state(**change) -> RobotState:
    """A state as BotLab's page shows a 2x1 RGBD camera on a gimbal, a depth
    camera that tells its frame's age, and a float sensor."""
    return replace(
        RobotState(
            "sim", 1, 0, 0.0, "idle", (), SIMULATION_INPUTS, None, None,
            qpos=(0.1, -0.25, 1e-7), qvel=(0.0, 3.5),
            controls=({"type": "keys", "pressed": ["KeyW"]},),
            sensors={
                "scan": (SCAN,),
                "front": (
                    {"kind": "jpeg", "width": 2, "height": 1, "data": RGB, "channel": 1,
                     "gimbal": {"pan": 0.25, "tilt": -0.5}},
                    {"kind": "depth16", "width": 2, "height": 1, "data": DEPTH, "channel": 2,
                     "depth_scale": 10.0},
                ),
                "down": (
                    {"kind": "depth16", "width": 2, "height": 1, "data": DEPTH, "channel": 2,
                     "depth_scale": 4.0, "age_steps": 2},
                ),
            },
        ),
        **change,
    )


class Link:
    """A page's link and a host's, joined in one process: what either writes
    the other reads, for as long as the test needs."""

    def __init__(self):
        self.page = omob.OmobLink(omob.load())
        self.host = omob.OmobLink(omob.load())

    def _cross(self, writer, reader, messages):
        arrived = []
        for topic, message in messages:
            for frame in writer.encode(topic, message):
                reader.receive(bytearray(frame), arrived)
        return [payload for _, payload, _ in arrived]

    def sent(self, *messages):
        """What the host reads of what the page publishes."""
        return self._cross(self.page, self.host, messages)

    def answered(self, *messages):
        """What the page reads of what the host publishes."""
        return self._cross(self.host, self.page, messages)


# -- the wire a link speaks -----------------------------------------------------


def test_the_page_wire_is_recognized_in_the_first_bytes_and_kept_for_that_peer():
    with linked() as (page, service):
        seen = []
        service.subscribe(INFO, seen.append)
        text = transport.encode_info(BROWSER)
        page.publish(INFO, text, keep=True)
        soon(lambda: seen)
        assert seen == [text]
        assert isinstance(service._link, omob.OmobLink)


def test_a_service_that_served_the_page_serves_its_own_peers_next():
    service = WireBus()
    service.listen("127.0.0.1", 0)
    seen = []
    service.subscribe(INFO, seen.append)
    spinning = threading.Thread(target=service.spin_forever, daemon=True)
    spinning.start()
    text = transport.encode_info(BROWSER)
    try:
        page = WireBus(page_wire=True)
        page.dial("127.0.0.1", service.port)
        page.publish(INFO, text, keep=True)
        soon(lambda: seen)
        page.close()
        soon(lambda: not service.connected)

        peer = WireBus()  # omo wire sim, omo ros relay: the JSON envelope
        peer.dial("127.0.0.1", service.port)
        peer.publish(INFO, text, keep=True)
        soon(lambda: len(seen) == 2)
        assert seen == [text, text]
        assert service._link is None
    finally:
        service.close()
        spinning.join(5)


def test_a_json_peer_is_read_as_before():
    with linked(page_wire=False) as (page, service):
        seen = []
        service.subscribe(INFO, seen.append)
        text = transport.encode_info(BROWSER)
        page.publish(INFO, text, keep=True)
        soon(lambda: seen)
        assert seen == [text]
        assert service._link is None


@pytest.mark.parametrize("name, header", [
    ("version", bytes([2, 0, 1, 32])),  # not v1
    ("type", bytes([1, 0, 0x7F, 32])),  # a type v1 does not define
    ("flags", bytes([1, 0x40, 1, 32])),  # a bit v1 reserves
])
def test_what_is_not_a_frame_ends_the_link_and_says_why(name, header):
    link, arrived = omob.OmobLink(omob.load()), []
    with pytest.raises(OmoError, match=name):
        link.receive(bytearray(omob.MAGIC + header + bytes(24)), arrived)

    class Stream:
        closed = False

        def settimeout(self, value):
            pass

        def recv(self, size):
            if Stream.closed:
                raise AssertionError("the link was read after it ended")
            return omob.MAGIC + header + bytes(24)

        def close(self):
            Stream.closed = True

    bus = WireBus()
    bus.subscribe(STATE, lambda state: pytest.fail("nothing of that frame is a state"))
    bus.serve_peer(Stream())  # ended as a link is: quietly, and for good
    assert Stream.closed and not bus.connected


def test_a_frame_cut_anywhere_is_read_whole():
    page = omob.OmobLink(omob.load())
    wire = b"".join(
        page.encode(INFO, transport.encode_info(BROWSER), keep=True) + page.encode(STATE, page_state())
    )
    for cut in (1, 3, 7, 64, len(wire)):
        link, arrived, buffer = omob.OmobLink(omob.load()), [], bytearray()
        for start in range(0, len(wire), cut):
            buffer += wire[start:start + cut]
            link.receive(buffer, arrived)
        assert [topic for topic, _, _ in arrived] == [INFO, STATE]


def test_a_frame_that_is_not_all_there_yet_is_no_frame_yet():
    page = omob.OmobLink(omob.load())
    link, arrived, buffer = omob.OmobLink(omob.load()), [], bytearray()
    frame = page.encode(STATE, page_state())[-1]
    buffer += frame[:31]  # not even a header
    link.receive(buffer, arrived)
    buffer += frame[31:40]  # a header that promises more than came
    link.receive(buffer, arrived)
    assert arrived == []
    buffer += frame[40:]
    link.receive(buffer, arrived)
    assert [topic for topic, _, _ in arrived] == [STATE]


# -- what the page sends --------------------------------------------------------


def test_what_the_page_sends_is_read_as_the_contract():
    with linked() as (page, service):
        seen = {topic: [] for topic in (INFO, STATE, RECEIPT, MANAGE_REQUEST, DETACH)}
        for topic, got in seen.items():
            service.subscribe(topic, got.append)
        state = page_state(sequence=7, stamp=1.5, status=ACTIVE, session="s", paused=True)
        receipt = Receipt(True, 7, None, 1.5, "sim", 1, "s", CONTROL)
        page.publish(INFO, transport.encode_info(BROWSER), keep=True)
        page.publish(STATE, state)
        page.publish(RECEIPT, receipt)
        page.publish(MANAGE_REQUEST, json.dumps({"id": 9, "op": "status"}))
        page.publish(DETACH, "{}")
        soon(lambda: seen[DETACH])

        assert seen[INFO] == [transport.encode_info(BROWSER)]
        assert seen[RECEIPT] == [receipt]
        assert json.loads(seen[MANAGE_REQUEST][0]) == {"id": 9, "op": "status"}
        assert seen[DETACH] == ["{}"]
        [got] = seen[STATE]
        # The wire carries float32; the rest is the state as it was sent, with every sensor.
        assert replace(got, sensors=None) == replace(
            state, sensors=None, qpos=tuple(map(f32, state.qpos)), qvel=tuple(map(f32, state.qvel)),
        )
        assert list(got.sensors) == ["scan", "front", "down"]


def test_a_camera_arrives_as_the_controller_reads_it():
    [state] = Link().sent((STATE, page_state()))
    assert state.sensors["scan"] == (SCAN,)
    # Each image by its channel, then the gimbal angles.
    assert state.sensors["front"] == (decoded(RGB), DEPTH_READ, floats(0.25, -0.5))
    # A depth frame's age follows the image.
    assert state.sensors["down"] == (DEPTH_READ, floats(2))


def test_sensors_are_kept_for_their_generation_and_their_state_is_told_with_them():
    link = Link()
    # A device that restarted sends its sensors first: its first state is told with them.
    [state] = link.sent((STATE, page_state(generation=5, sequence=1)))
    assert state.sensors["scan"] == (SCAN,)
    # A state that brings no new sample — a sensor read at a rate, a camera between frames — is told
    # with the last one.
    [state] = link.sent((STATE, page_state(generation=5, sequence=2, sensors=None)))
    assert state.sensors["scan"] == (SCAN,)
    # A new generation clears them: nothing of the old one is news once more.
    [state] = link.sent((STATE, replace(page_state(generation=6), sensors={"scan": (floats(9,),)})))
    assert state.sensors == {"scan": (floats(9,),)}
    # A state queued from before the reset borrows nothing from after it, and what came for it
    # replaces nothing of the new generation's.
    [stale, state] = link.sent(
        (STATE, page_state(generation=5, sequence=3, sensors={"scan": (floats(1,),)})),
        (STATE, page_state(generation=6, sequence=1, sensors=None)),
    )
    assert (stale.generation, stale.sensors) == (5, None)
    assert state.sensors == {"scan": (floats(9,),)}


def test_a_state_keeps_its_arrays_once_the_next_state_is_read_after_it():
    """Through the real link: a record's frames are read as views of it, and the framer unmasks
    the next record in the buffer the last one was read into. What a state hands on — its
    sensor slots, its columns — is its own, and is as it was once the next state has come."""
    ours, theirs = socket.socketpair()
    page = WireBus(page_wire=True)
    page.attach(PageLink(ws.Connection.attached(ours, b"", MAX_RECORD), None))
    page.seed_codec({"samples": {}, "generation": 1, "parameters": None, "seq": 0})
    seen = []
    page.subscribe(STATE, seen.append)
    peer = ws.Connection.attached(theirs, b"", MAX_RECORD)
    writer = omob.OmobLink(omob.load())
    depth = np.arange(6, dtype="<u2") * 9000
    try:
        records = []
        for step in (1, 2):
            pixels = depth * step
            state = page_state(sequence=step, qpos=(0.1 * step, -0.25, 1e-7),
                               sensors={"front": ({"kind": "depth16", "width": 3, "height": 2, "data": pixels,
                                                   "channel": 2, "depth_scale": 10.0},)})
            records.append(mask_frame(0x2, b"".join(bytes(frame) for frame in writer.encode(STATE, state))))
        theirs.sendall(b"".join(records))  # both records in one read: the second waits in the framer
        page.spin(1)
        page.spin(1)
        assert len(seen) == 2
        first, second = seen
        read = lambda pixels: (pixels.astype("<f4") / np.float32(65535)).tobytes()  # noqa: E731
        assert first.sensors == {"front": (read(depth),)}
        assert second.sensors == {"front": (read(depth * 2),)}
        assert first.sensors["front"] != second.sensors["front"]
        assert first.qpos == (f32(0.1), -0.25, f32(1e-7)) and second.qpos == (f32(0.2), -0.25, f32(1e-7))
        assert first.sim_data is None and second.sim_data is None
        assert (first.sequence, second.sequence) == (1, 2)
    finally:
        page.close()
        peer.finish()


def test_a_state_with_a_number_that_is_not_finite_says_so_with_an_invalid_input():
    [state] = Link().sent((STATE, page_state(qpos=(float("nan"), 0.0, 0.0))))
    assert [item.name for item in state.inputs if not item.valid] == [transport.UNREADABLE]


def test_a_jpeg_that_is_not_one_ends_the_link():
    link = Link()
    state = page_state(sensors={"front": ({"kind": "jpeg", "width": 2, "height": 1, "data": b"\xff\xd8\xff\xd9",
                                           "channel": 1},)})
    with pytest.raises(OmoError, match="JPEG"):
        link.sent((STATE, state))


def test_parameters_are_named_by_the_reset_that_declared_them():
    link = Link()
    # The page sends parameter values in the order the reset declared the names.
    [reset, state] = link.sent(
        (RESET, transport.encode_reset(1, project={"plans": [], "fields": [], "parameters": ["speed", "gain"]})),
        (STATE, page_state(parameters={"gain": 2, "speed": 0.5})),
    )
    assert reset == '{"generation":1,"project":{"plans":[],"fields":[],"parameters":["speed","gain"]}}'
    assert state.parameters == {"speed": 0.5, "gain": 2.0}


def test_a_slider_value_survives_the_wire_as_it_was_shown():
    link, shown = Link(), {"a": 0.85, "b": -0.6, "c": 0.1, "d": 180.0, "e": 1e-7, "f": -0.0}
    link.answered((RESET, transport.encode_reset(1, project={"plans": [], "fields": [], "parameters": list(shown)})))
    link.page._parameters = list(shown)
    (state,) = link.sent((STATE, page_state(parameters=shown)))
    assert state.parameters == shown


def test_a_state_with_parameters_no_reset_declared_is_not_read_as_one():
    # No page sends that: the frame is written for the codec alone.
    state = page_state()
    frame = omob.load().frames.encode_omo_state_frame({
        "target_id": "sim", "generation": 1, "sequence": 0, "stamp": 0.0, "status": "idle",
        "inputs": [{"name": "simulation", "valid": True}], "qpos": state.qpos, "qvel": state.qvel,
        "parameters": [0.5],
    })
    arrived = []
    Link().host.receive(bytearray(frame), arrived)
    [state] = [payload for _, payload, _ in arrived]
    assert state.parameters is None
    assert [item.name for item in state.inputs if not item.valid] == [transport.UNREADABLE]


# -- the page's columns: read as arrays, equal to their tuples ---------------------


def test_a_state_s_columns_are_read_as_vectors_that_equal_their_tuples():
    sent = page_state(sequence=3, status=ACTIVE, session="s", qpos=(0.125, -0.25, 1e-7), qvel=(0.5, 0.0),
                      sim_data={"ctrl": (0.25, 0.5), "xquat": (1.0, 0.0, 0.0, 0.0)})
    [state] = Link().sent((STATE, sent))
    qpos = (f32(0.125), -0.25, f32(1e-7))
    sim_data = {"ctrl": (0.25, 0.5), "xquat": (1.0, 0.0, 0.0, 0.0)}
    for column in (state.qpos, state.qvel, *state.sim_data.values()):
        assert type(column) is FloatVector
        assert column._array.dtype in (np.float32, np.float64) and not column._array.flags.writeable
        assert column._array.base is None  # its own copy: it holds nothing of the frame it came in
    # Either way round, and wherever a tuple of them meets another: as the tuples always did.
    assert state.qpos == qpos and qpos == state.qpos and state.sim_data == sim_data
    assert (state.qpos, state.sim_data) == (qpos, sim_data)
    assert replace(state, qpos=qpos, qvel=(0.5, 0.0), sim_data=sim_data) == state
    assert hash(state.qpos) == hash(qpos) and repr(state.qpos) == repr(qpos)
    assert (len(state.qpos), state.qpos[1], state.qpos[1:], list(state.qvel)) == (
        3, -0.25, (-0.25, f32(1e-7)), [0.5, 0.0])


def test_a_column_is_copied_into_a_buffer_in_c_with_no_float_boxed(monkeypatch):
    [state] = Link().sent((STATE, page_state(sim_data={"ctrl": (0.25, 0.5)})))
    expected = (f32(0.1), -0.25, f32(1e-7))

    def boxed(*_):
        pytest.fail("the column was read float by float")

    monkeypatch.setattr(FloatVector, "__iter__", boxed)
    monkeypatch.setattr(FloatVector, "_as_tuple", boxed)
    assert np.asarray(state.qpos) is state.qpos._array  # NumPy is handed the array itself
    qpos, place = np.zeros(3), np.zeros(5)
    np.copyto(qpos, state.qpos)  # the observation program's qpos
    place[1:4] = state.qpos  # a sim_data field's place in the program's buffer
    assert qpos.tolist() == [*expected] and place.tolist() == [0.0, *expected, 0.0]


def test_a_decoded_state_fills_the_observation_program_exactly_as_its_tuples_do():
    """Through the real observation program: the columns go into its float64 buffers in C, and
    what it computes from them is what it computes from the same values as tuples."""
    pytest.importorskip("mujoco")
    from omo.observations import Observations
    from tests.omo.test_observation_checks import good_state, nodes, run, scene

    model = scene()
    [state] = Link().sent((STATE, good_state(model)))
    assert all(type(column) is FloatVector for column in (state.qpos, state.qvel, *state.sim_data.values()))
    as_tuples = replace(state, qpos=tuple(state.qpos), qvel=tuple(state.qvel),
                        sim_data={name: tuple(values) for name, values in state.sim_data.items()})
    from_vectors, from_tuples = (Observations(model, None, nodes(), web=True) for _ in range(2))
    filled = run(from_vectors, lambda: from_vectors.fill(state, None, None, simulation=True))
    assert filled == run(from_tuples, lambda: from_tuples.fill(as_tuples, None, None, simulation=True))
    for name in ("qpos", "qvel"):
        assert getattr(from_vectors._data, name).tobytes() == getattr(from_tuples._data, name).tobytes()
    # The sim_data columns, each in its place in the program's one buffer.
    assert from_vectors._sim_last[1][0].tobytes() == from_tuples._sim_last[1][0].tobytes()
    assert from_vectors._data.fields["xquat"] == (0.5,) * from_vectors.model.nbody * 4


def test_a_state_read_as_vectors_is_written_again_as_its_tuples_are():
    """On to a JSON host, and on to another page of BotLab's wire: the same bytes as ever."""
    [state] = Link().sent((STATE, page_state(sensors=None, sim_data={"ctrl": (0.25, 0.5)})))
    as_tuples = replace(state, qpos=tuple(state.qpos), qvel=tuple(state.qvel), sim_data={"ctrl": (0.25, 0.5)})
    assert transport.encode_state(state) == transport.encode_state(as_tuples)
    link = Link()
    assert link.page.encode(STATE, state) == link.page.encode(STATE, as_tuples)


def test_a_state_crosses_the_page_link_s_hand_over_as_plain_tuples():
    from omo import local

    [state] = Link().sent((STATE, page_state(sim_data={"ctrl": (0.25, 0.5)})))
    # As the endpoint is handed over: its state and its latest one, as the page's wire read them.
    carried = local._unpack(local._pack({"state": state, "latest": state}))
    for read in carried.values():
        assert read == state
        assert type(read.qpos) is type(read.qvel) is type(read.sim_data["ctrl"]) is tuple
    assert pickle.loads(pickle.dumps(state)) == state  # a plain reader too
    # Nothing else is let in. A column on its own names the builtin tuple as its reducer, and
    # the strict reader admits this module's classes only: still refused, as any global is.
    with pytest.raises(pickle.UnpicklingError, match="unexpected type"):
        local._unpack(local._pack(state.qpos))


@pytest.mark.parametrize("field", ["qpos", "qvel", "sim_data"])
@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf])
def test_a_column_with_a_value_that_is_not_finite_is_not_read_as_one(field, value):
    change = {field: (value, 0.0) if field != "sim_data" else {"ctrl": (0.25, value)}}
    [state] = Link().sent((STATE, page_state(**change)))
    assert [item.name for item in state.inputs if not item.valid] == [transport.UNREADABLE]
    if field == "sim_data":
        assert "ctrl" not in state.sim_data  # the column is dropped; the rest of the state is read


def test_a_heartbeat_is_told_from_the_last_sample_without_a_truth_value_asked():
    """``WebSimulation`` reads what the page sends on BotLab's wire: a heartbeat that repeats
    the last sample is taken, and one that changed physics without a step is refused — column
    by column, with no NumPy truth value asked for."""
    ours, theirs = socket.socketpair()
    near, far = socket.socketpair()
    page, adapter, host = WireBus(), WireBus(), WireBus()
    page.attach(ours)
    adapter.attach(near)
    host.attach(far)
    seen = []
    host.subscribe(STATE, lambda text: seen.append(transport.decode_state(text)))
    sim = WebSimulation(adapter, page, timeout=5.0)
    spinning = [threading.Thread(target=bus.spin_forever, daemon=True) for bus in (page, adapter, host)]
    page_link = omob.OmobLink(omob.load())

    def send(*messages):
        theirs.sendall(b"".join(bytes(frame) for topic, message in messages for frame in page_link.encode(topic, message)))

    def shown(qpos):
        return lambda: seen and seen[-1].qpos == qpos

    browser = AdapterInfo.browser(nq=1, nv=1, nu=1, control_period=0.02, timestep=0.005)
    initial = RobotState("sim", 1, 0, 0.0, "idle", (), SIMULATION_INPUTS, qpos=(0.0,), qvel=(0.0,),
                         sim_data={"ctrl": (0.25,)})
    try:
        for thread in spinning:
            thread.start()
        send((INFO, transport.encode_info(browser)), (STATE, initial))
        soon(shown((0.0,)))
        sim.check_ready()
        assert type(sim.state.qpos) is FloatVector and type(sim.state.sim_data["ctrl"]) is FloatVector
        # The same heartbeat again: nothing changed without a step.
        for _ in range(3):
            send((STATE, initial))
        soon(lambda: len(seen) >= 4)
        assert all(item.valid for item in seen[-1].inputs) and sim.status()["reason"] is None
        # The same clock, other physics.
        send((STATE, replace(initial, qpos=(0.5,), sim_data={"ctrl": (0.75,)})))
        soon(shown((0.5,)))
        assert [item.name for item in seen[-1].inputs if not item.valid] == [transport.UNREADABLE]
        assert sim.status()["reason"] == "simulation sample changed without a step"
    finally:
        for bus in (page, adapter, host):
            bus.close()
        for thread in spinning:
            thread.join(5)


# -- what the host sends --------------------------------------------------------


def read_frames(sock, count: int) -> list:
    """Whole frames off the raw socket, as the page's own codec splits them."""
    reader, whole = omob.load().frames.OmoWireReader(), []
    while len(whole) < count:
        whole += reader.push(sock.recv(65536))
    return whole


def test_what_the_host_publishes_is_what_the_page_reads():
    left, right = socket.socketpair()
    right.settimeout(5)
    host = WireBus(page_wire=True)  # the side that speaks first says which wire it speaks
    host.attach(left)
    spinning = threading.Thread(target=host.spin_forever, daemon=True)
    spinning.start()
    frame = CommandFrame("sim", 1, "s", "omo", "run", 1, 0.06, mode="botlab", output={
        "ctrl": [0.125, -0.25], "substepPd": {"target": [0.5], "ctrlIndices": [1]},
    })
    subscription = {"plans": [], "fields": [], "parameters": ["speed"]}
    try:
        host.publish(COMMAND, transport.encode_frame(frame, telemetry=TELEMETRY))
        host.publish(COMMAND, transport.encode_frame(CommandFrame("sim", 1, "s", "omo", "run", 1, float("inf"), STOP, "", ())))
        host.publish(RESET, transport.encode_reset(1, project=subscription))
        host.publish(MANAGE_REPLY, json.dumps({"id": 9, "ok": True}))
        host.publish(MANAGE_EVENT, json.dumps({"event": "run.ended"}))
        got = read_frames(right, 6)
    finally:
        host.close()
        spinning.join(5)

    assert bytes(got[0].bytes[:4]) == omob.MAGIC  # not the JSON envelope's length
    assert [item.header.type for item in got] == [2, 22, 2, 17, 19, 20]  # command, telemetry, stop, reset, reply, event
    command, telemetry, stop, reset, reply, event = got
    assert (command.header.seq, command.header.generation) == (1, 1)
    assert (telemetry.header.seq, telemetry.header.generation) == (1, 1)  # the command it belongs to
    assert telemetry.document == TELEMETRY
    assert stop.header.seq == 1 and omob.load().frames.decode_omo_command_frame(stop.bytes).mode == ""
    assert reset.header.generation == 1
    assert (reply.header.seq, reply.document) == (9, {"id": 9, "ok": True})
    assert (event.header.seq, event.document) == (0, {"event": "run.ended"})

    # Read as the page reads it, a command is the frame its host published.
    page, arrived = omob.OmobLink(omob.load()), []
    for item in got:
        page.receive(bytearray(item.bytes), arrived)
    assert [topic for topic, _, _ in arrived] == [COMMAND, COMMAND, RESET, MANAGE_REPLY, MANAGE_EVENT]
    wire, shown = transport.decode_web_command(arrived[0][1])
    assert wire == frame and shown == TELEMETRY
    ended, shown = transport.decode_web_command(arrived[1][1])
    assert (ended.kind, ended.expires_at, shown) == (STOP, float("inf"), None)
    assert transport.decode_web_reset(arrived[2][1]) == (1, subscription)


def test_a_command_and_its_telemetry_leave_as_one_message():
    sent = []

    class Stream:
        def sendall(self, data):
            sent.append(bytes(data))

        def close(self):
            pass

    host = WireBus(page_wire=True)
    host.attach(Stream())
    frame = CommandFrame("sim", 1, "s", "omo", "run", 1, 0.06, mode="botlab", output={"ctrl": [0.5]})
    host.publish(COMMAND, transport.encode_frame(frame, telemetry=TELEMETRY))
    host.publish(COMMAND, transport.encode_frame(frame, telemetry={
        **TELEMETRY, "metrics": {f"metric {index}": 0.5 for index in range(5000)},
    }))
    host.close()
    kinds = [[item.header.type for item in omob.load().frames.OmoWireReader().push(data)] for data in sent]
    assert kinds == [[2, 22], [2], [22]]  # a large one is not worth copying


@pytest.mark.parametrize("telemetry", [None, TELEMETRY])
def test_a_relayed_command_is_the_frame_its_text_says(monkeypatch, telemetry):
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    output = {"substepPd": {"target": [0.5], "kps": [1], "kds": [0.1], "ctrlIndices": [1]}}
    text = transport.encode_frame(
        CommandFrame("sim", 1, "s", "omo", "run", 1, 0.06, mode="botlab", output=output), telemetry=telemetry)
    frame, shown, reusable = transport.decode_relay_command(text)
    assert reusable
    link = omob.OmobLink(omob.load())
    monkeypatch.setattr(omob.transport, "decode_web_command", lambda _: pytest.fail("read twice"))
    relayed = link.encode(COMMAND, transport.RelayCommand(text, frame, shown))
    monkeypatch.undo()
    monkeypatch.setattr(omob.time, "time", lambda: 1.0)
    assert relayed == link.encode(COMMAND, text)
    assert encode(COMMAND, transport.RelayCommand(text, frame, shown)) == encode(COMMAND, text)


STAMP = 1797983691.875
PD = {"target": [0.5, 1.5], "kps": [1.0, 2.0], "kds": [0.1, 0.2], "effortMin": [-1.0, -2.0],
      "effortMax": [1.0, 2.0], "ctrlIndices": [0, 1], "qposIndices": [0, 2], "qvelIndices": [0, 1]}
CTRL = [0.125, -0.25, 1e-8, 3.0e30, -7, 0, 0.1 + 0.2]


def codec_frame(frame, telemetry) -> bytes:
    """What the codec alone makes of a command, of the document OMO builds for it."""
    return bytes(omob.load().frames.encode_omo_command_frame(omob._command_document(frame, telemetry, STAMP)))


def encoded(link, frame, telemetry):
    return link.encode(COMMAND, transport.RelayCommand("", frame, telemetry))


def test_substep_feedforward_tracks_each_command_on_a_cached_layout(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: STAMP)
    link = omob.OmobLink(omob.load())
    frame = CommandFrame("sim", 1, SESSION, "omo", "run", 1, 0.1, mode="botlab", output={"substepPd": PD})
    ordinary, = encoded(link, frame, None)
    for values in ([0.125, -0.25], [0.0, 1.5]):
        message = replace(frame, output={"substepPd": {**PD, "tauFf": values}})
        raw, = encoded(link, message, None)
        assert raw == codec_frame(message, None)
        decoded = omob.load().frames.decode_omo_command_frame(raw)
        assert decoded.output.substep_pd["tauFf"].tolist() == values
        received, _ = transport.decode_web_command(omob._command_text(decoded))
        assert received.output["substepPd"]["tauFf"] == values
    assert encoded(link, frame, None)[0] == ordinary
    with pytest.raises(OmoError, match="substepPd.tauFf"):
        encoded(link, replace(frame, output={"substepPd": {**PD, "tauFf": [math.nan, 1.0]}}), None)


def test_a_codec_too_old_for_feedforward_cannot_silently_drop_it(monkeypatch):
    monkeypatch.delattr(omob.load().frames, "OMO_COMMAND_HAS_TAU_FF", raising=False)
    link = omob.OmobLink(omob.load())
    frame = CommandFrame("sim", 1, SESSION, "omo", "run", 1, 0.1, mode="botlab",
                         output={"substep_pd": {**PD, "tauFf": [0.125, -0.25]}})
    with pytest.raises(OmoError, match="substepPd.tauFf requires a botlab-python codec"):
        encoded(link, frame, None)


@pytest.mark.parametrize("output, shape", [
    ({"ctrl": CTRL}, True),
    ({"ctrl": list(range(29))}, True),
    ({"ctrl": [1], "substepPd": PD}, True),
    ({"ctrl": [1], "substepPd": {"target": [0.5], "ctrlIndices": [1]}}, True),
    ({"ctrl": [1], "substep_pd": {"target": [0.5], "effortMax": [1.0]}}, True),
    ({"substepPd": {"kds": [0.1, 0.2, 0.3]}}, True),
    (None, True),  # a stop frame
    ({"ctrl": np.array([1.0, 2.0])}, False),  # a column that is not a list: the codec's own work
    ({"ctrl": [1], "substepPd": {"target": np.array([0.5])}}, False),
    ({"ctrl": [1], "gains": [2.0]}, False),
    ({"ctrl": []}, False),
])
@pytest.mark.parametrize("expires", [0.0625, 5, None, math.inf])
def test_a_command_frame_is_the_codec_s_bytes_with_what_changed_written_over(monkeypatch, output, shape, expires):
    """Command after command of one layout, the frame is the codec's frame of the first with the
    sequence, the stamp, the generation, the expiry and the columns over it: byte for byte what the
    codec makes of each."""
    monkeypatch.setattr(omob.time, "time", lambda: STAMP)
    link = omob.OmobLink(omob.load())
    first = CommandFrame("sim-模拟器", 1, "s" * 36, "omo", "run", 1, expires, mode="botlab", output=output)
    for step in range(4):
        for telemetry in (None, TELEMETRY):
            varying = output if output is None or type(output.get("ctrl")) is not list else {
                **output, "ctrl": [value * (step + 1) + step for value in output["ctrl"]]}
            frame = replace(first, sequence=step * 1111 + 1, generation=step, expires_at=(
                expires + step / 8 if expires is not None and math.isfinite(expires) else expires),
                output=varying)
            (command, *rest) = encoded(link, frame, telemetry)
            assert command == codec_frame(frame, telemetry)
            assert len(rest) == (telemetry is not None)
    assert (link._shape is not None) is shape


def test_a_command_frame_layout_is_made_again_for_another_command_shape(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: STAMP)
    link = omob.OmobLink(omob.load())
    frame = CommandFrame("sim", 1, "s" * 36, "omo", "run", 1, 0.06, mode="botlab", output={"ctrl": [0.5, 1.5]})
    assert encoded(link, frame, TELEMETRY)[0] == codec_frame(frame, TELEMETRY)
    shape = link._shape
    # What is patched needs no new layout; what is copied does.
    for same in (replace(frame, sequence=2), replace(frame, generation=2), replace(frame, expires_at=0.07),
                 replace(frame, output={"ctrl": [0.25, 0.75]})):
        assert encoded(link, same, TELEMETRY)[0] == codec_frame(same, TELEMETRY)
        assert link._shape is shape
    for other in (replace(frame, session="t" * 36), replace(frame, controller="other"), replace(frame, task="walk"),
                  replace(frame, target_id="lab"), replace(frame, output={"ctrl": [0.5]}),
                  replace(frame, output={"ctrl": [0.5, 1.5], "substepPd": {"kps": [1.0]}})):
        assert encoded(link, other, TELEMETRY)[0] == codec_frame(other, TELEMETRY)
        assert link._shape is not shape
        shape = link._shape
    stop = replace(frame, kind=STOP, mode="", expires_at=math.inf, output=None)
    assert encoded(link, stop, None)[0] == codec_frame(stop, None)
    assert link._shape is not shape and link._shape.expiry is False  # a stop frame is a layout too
    joints = replace(frame, targets=[("hip", Effort(1.0))])  # joint targets are the codec's own work
    assert encoded(link, joints, None)[0] == codec_frame(joints, None)
    assert link._shape is None


def test_command_layouts_are_each_kept_across_the_telemetry_that_alternates(monkeypatch):
    """A command that carries telemetry and one that does not are two layouts of one run, and they
    alternate at the telemetry's rate: each is the codec's work once, and patched from then on."""
    monkeypatch.setattr(omob.time, "time", lambda: STAMP)
    made = []
    of = omob._CommandShape.of.__func__

    def counting(cls, codec, frame, telemetry, stamp, layout):
        made.append(frame.sequence)
        return of(cls, codec, frame, telemetry, stamp, layout)

    monkeypatch.setattr(omob._CommandShape, "of", classmethod(counting))
    link = omob.OmobLink(omob.load())
    frame = CommandFrame("sim", 1, "s" * 36, "omo", "run", 1, 0.06, mode="botlab", output={"ctrl": [0.5, 1.5]})
    for step in range(1, 13):
        telemetry = TELEMETRY if step % 5 == 0 else None
        varying = replace(frame, sequence=step, output={"ctrl": [0.5 * step, 1.5]})
        assert encoded(link, varying, telemetry)[0] == codec_frame(varying, telemetry)
    assert made == [1, 5]  # each layout once: the first command without telemetry, the first with
    # Another session: its layouts are not this one's.
    other = replace(frame, session="t" * 36)
    assert encoded(link, other, None)[0] == codec_frame(other, None)
    assert made == [1, 5, 1]


def test_a_command_frame_layout_is_proved_against_the_codec_before_it_is_used(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: STAMP)
    codec = omob.load().frames
    real = codec.encode_omo_command_frame
    calls = []

    def drifting(document):
        frame = real(document)
        calls.append(document["sequence"])
        if len(calls) == 2:  # the proof's second command: a codec that lays it out another way
            frame[60] ^= 1
        return frame

    monkeypatch.setattr(codec, "encode_omo_command_frame", drifting)
    link = omob.OmobLink(omob.load())
    frame = CommandFrame("sim", 1, "s", "omo", "run", 1, 0.06, mode="botlab", output={"ctrl": [0.5]})
    with pytest.raises(OmoError, match="does not patch as the codec encodes"):
        encoded(link, frame, TELEMETRY)
    assert calls == [1, 2]


def test_a_command_whose_numbers_the_frame_cannot_hold_is_refused_as_the_codec_refuses_it(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: STAMP)
    link = omob.OmobLink(omob.load())
    frame = CommandFrame("sim", 1, "s", "omo", "run", 1, 0.06, mode="botlab", output={"ctrl": [0.5]})
    assert encoded(link, replace(frame, sequence=0xFFFFFFFF), TELEMETRY)[0] == codec_frame(
        replace(frame, sequence=0xFFFFFFFF), TELEMETRY)
    with pytest.raises(OmoError, match="u32"):
        encoded(link, replace(frame, sequence=0x100000000), TELEMETRY)


OVERFLOW = [1e39, -1e39, 3.4028235e38, 1e-45, 0.1 + 0.2]  # past float32: the codec writes NumPy's infinities


@pytest.mark.parametrize("output", [
    {"ctrl": CTRL},
    {"ctrl": [1], "substepPd": PD},
    {"substepPd": {**PD, "tauFf": [0.125, -0.25]}},
    {"ctrl": OVERFLOW, "substepPd": {**PD, "ctrlIndices": [0.0, 1.0]}},  # and a float where an index goes
])
def test_a_command_s_columns_are_packed_straight_into_the_frame_as_the_codec_writes_them(monkeypatch, output):
    """Each column of a settled layout is written by the ``struct.Struct`` made for it: no array
    and no bytes made per command, and byte for byte what the codec makes — including what only
    its NumPy cast can hold, which falls back to that cast."""
    monkeypatch.setattr(omob.time, "time", lambda: STAMP)
    link = omob.OmobLink(omob.load())
    first = CommandFrame("sim", 1, SESSION, "omo", "run", 1, 0.06, mode="botlab", output=output)
    columns = output.get("substepPd", {})
    index_fields = omob.load().frames.PD_INDEX_FIELDS
    # One Struct per column, of the codec's own order and lengths: a float or an int each.
    formats = [("ctrl", f"<{len(output['ctrl'])}f")] if "ctrl" in output else []
    formats += [(field, f"<{len(columns[field])}{'i' if field in index_fields else 'f'}")
                for field in omob.load().frames.PD_VALUE_FIELDS + index_fields if field in columns]
    with np.errstate(over="ignore"):
        assert encoded(link, first, None)[0] == codec_frame(first, None)  # the codec's own frame
        assert [(field, packer.format) for field, packer, _, _, _ in link._shape._columns] == formats
        shape = link._shape
        for step in (2, 3):
            varying = {
                key: ([value * step for value in values] if key == "ctrl" else
                      {field: [value + step for value in column] for field, column in values.items()})
                for key, values in output.items()}
            frame = replace(first, sequence=step, output=varying)
            expected = codec_frame(frame, None)
            assert shape.encode(frame, STAMP) == expected
            assert encoded(link, frame, None)[0] == expected
            # What was written is what the frame still holds: the plain lists the gate reads.
            assert frame.output is varying and type(frame.output.get("ctrl", [])) is list
            assert all(type(column) is list for column in frame.output.get("substepPd", {}).values())


def test_a_command_of_a_settled_layout_makes_no_array_of_its_columns(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: STAMP)
    link = omob.OmobLink(omob.load())
    output = {"ctrl": CTRL, "substepPd": {**PD, "tauFf": [0.125, -0.25]}}
    frame = CommandFrame("sim", 1, SESSION, "omo", "run", 1, 0.06, mode="botlab", output=output)
    encoded(link, frame, None)  # the layout is made of the codec's own frame
    expected = codec_frame(replace(frame, sequence=2), None)

    def no_array(*_, **__):
        pytest.fail("a command of a settled layout made an array of its columns")

    with monkeypatch.context() as guarded:
        guarded.setattr(omob, "np", SimpleNamespace(asarray=no_array, array=no_array, isfinite=no_array))
        assert encoded(link, replace(frame, sequence=2), None)[0] == expected


def test_feedforward_the_wire_cannot_hold_is_refused_as_the_codec_refuses_it(monkeypatch):
    monkeypatch.setattr(omob.time, "time", lambda: STAMP)
    link = omob.OmobLink(omob.load())
    frame = CommandFrame("sim", 1, SESSION, "omo", "run", 1, 0.1, mode="botlab", output={"substepPd": PD})
    encoded(link, frame, None)  # the layout, made with the codec's own frame
    for values in ([1e39, 0.5], [math.nan, 1.0], [math.inf, -0.5]):
        beyond = replace(frame, output={"substepPd": {**PD, "tauFf": values}})
        with np.errstate(over="ignore"), pytest.raises(OmoError, match="substepPd.tauFf"):
            encoded(link, beyond, None)
        with np.errstate(over="ignore"), pytest.raises(ValueError, match="tauFf"):
            codec_frame(beyond, None)


def test_a_command_that_promised_telemetry_must_be_followed_by_it():
    link = Link()
    frame = CommandFrame("sim", 1, "s", "omo", "run", 1, 0.06, mode="botlab", output={"ctrl": [0.5]})
    command, telemetry = link.host.encode(COMMAND, transport.encode_frame(frame, telemetry=TELEMETRY))
    arrived = []
    link.page.receive(bytearray(command), arrived)
    assert arrived == []  # the page holds it until the telemetry it announced
    with pytest.raises(OmoError, match="telemetry"):
        link.page.receive(bytearray(command), arrived)
    reset = link.host.encode(RESET, transport.encode_reset(1))[0]  # a reset in between waits its turn
    link.page.receive(bytearray(reset), arrived)
    link.page.receive(bytearray(telemetry), arrived)
    assert [topic for topic, _, _ in arrived] == [RESET, COMMAND]
    assert transport.decode_web_command(arrived[1][1]) == (frame, TELEMETRY)


def test_a_telemetry_no_command_announced_ends_the_link():
    link = Link()
    telemetry = link.host.encode(COMMAND, transport.encode_frame(
        CommandFrame("sim", 1, "s", "omo", "run", 1, 0.06, mode="botlab", output={"ctrl": [0.5]}), telemetry=TELEMETRY,
    ))[1]
    with pytest.raises(OmoError, match="telemetry"):
        link.page.receive(bytearray(telemetry), [])


def test_what_does_not_travel_on_the_page_wire_is_refused_by_name():
    page = omob.OmobLink(omob.load())
    with pytest.raises(OmoError, match="does not travel"):
        page.encode("omo/other/topic", "{}")
    with pytest.raises(OmoError, match="names no id"):
        page.encode(MANAGE_REQUEST, json.dumps({"op": "status"}))


# -- BotLab's golden ------------------------------------------------------------


def test_omo_reads_the_frames_botlab_wrote():
    root = GOLDEN.parents[2]
    checkout = os.getenv("BOTLAB_CHECKOUT") or os.getenv("BOTLAB_ENGINE_REPO")
    engine = Path(checkout) if checkout else root.parent / "BotLab"
    if engine.is_dir() or checkout or os.getenv("BOTLAB_REQUIRE_ENGINE_REPO") == "1":
        golden = engine / "src/domain/hil/golden/omob-v1.json"
        assert golden.is_file(), f"BotLab checkout has no OMOB v1 golden at {golden}"
        assert json.loads(golden.read_text()) == json.loads(GOLDEN.read_text())
    written = {name: bytes.fromhex(hexed) for name, hexed in json.loads(GOLDEN.read_text())["frames"].items()}
    link, arrived = omob.OmobLink(omob.load()), []
    # A telemetry frame is read only behind the command that announced it. The sensor frames are the
    # codec's own vectors — their JPEG is four marker bytes, no image — and are no page's output.
    for name in ("info", "reset", "manage_request", "state", "state_with_controls", "receipt",
                 "command", "telemetry", "command_targets", "stop"):
        link.receive(bytearray(written[name]), arrived)
    assert [topic for topic, _, _ in arrived] == [
        INFO, RESET, MANAGE_REQUEST, STATE, STATE, RECEIPT, COMMAND, COMMAND, COMMAND,
    ]
    info, reset, request, state, controlled, receipt, command, targets, stop = [item[1] for item in arrived]
    assert info == '{"target_id":"sim","dimensions":{"nq":3,"nv":2,"nu":2},"protocol":3}'
    assert transport.decode_web_reset(reset) == (2, None)
    assert json.loads(request) == {"id": 9, "op": "status"}
    assert (state.target_id, state.generation, state.sequence, state.stamp) == ("仿真器", 2, 7, 1e-07)
    assert (state.status, state.paused, state.reason, state.session) == ("stopped", True, "stop command 9", SESSION)
    # A parameter no reset named cannot be read; the rest of the state still is.
    assert [(item.name, item.valid) for item in state.inputs] == [("simulation", True), ("pad", False), ("state", False)]
    assert state.qpos == (0.125, -0.25, 1.0000000116860974e-07)
    assert state.qvel == (0.5, 0.0)
    assert state.sim_data == {"ctrl": (0.25, 0.5), "xquat": (1.0, 0.0, 0.0, 0.0)}
    assert state.parameters is None
    # As on the JSON wire, the page's keys reach the contract as the SDK orders them.
    assert controlled.controls == ({"type": "keys", "pressed": ["ArrowUp", "KeyW"]},)
    assert receipt == Receipt(True, 1, "stale generation", 0.5, "sim", 2, SESSION, CONTROL)
    wire, shown = transport.decode_web_command(command)
    assert wire == CommandFrame("sim", 2, "s", "omo", "run", 1, 0.04, mode="botlab", output={
        "ctrl": [0.125, -0.25],
        "substepPd": {"target": [0.5], "kps": [8.0], "kds": [1.0], "effortMin": [-4.0], "effortMax": [4.0],
                      "ctrlIndices": [1], "qposIndices": [1], "qvelIndices": [1]},
    })
    assert shown is None  # the vector's telemetry names no timings: no display is made of it
    # A target with fields missing is left as it came, for the gate to name.
    assert transport.decode_web_command(targets)[0].targets == (
        ["hip", {"q_des": f32(0.3), "kp": 10.0}], ["knee", {"tau": f32(0.7)}],
    )
    ended, _ = transport.decode_web_command(stop)
    assert (ended.kind, ended.mode, ended.sequence, ended.expires_at) == (STOP, "", 2, float("inf"))


def test_blob_put_binary_frame_delivers_metadata_and_raw_bytes_without_base64():
    import struct

    meta = json.dumps({"id": 42, "op": "blob.put", "staging": "s", "sha256": "a" * 64}).encode("utf-8")
    raw = bytes(range(256))
    payload = meta + raw
    header = struct.pack(
        "<IBBBBIIdII",
        0x424F4D4F, 1, 0, omob.OMO_BLOB_PUT, 32, 42, len(payload), 0.0, 0, len(meta),
    )
    link, arrived = omob.OmobLink(omob.load()), []
    link.receive(bytearray(header + payload), arrived)
    assert len(arrived) == 1
    topic, body, keep = arrived[0]
    assert topic == MANAGE_REQUEST
    assert keep is False
    assert body == ({"id": 42, "op": "blob.put", "staging": "s", "sha256": "a" * 64}, raw)


@pytest.mark.parametrize("offset,value", [(4, 2), (5, 1), (7, 0), (28, 0)])
def test_blob_put_rejects_malformed_headers(offset, value):
    import struct

    meta = b'{"op":"blob.put","id":12}'
    frame = bytearray(struct.pack(
        "<IBBBBIIdII", 0x424F4D4F, 1, 0, omob.OMO_BLOB_PUT, 32, 12, len(meta) + 1, 0.0, 0, len(meta),
    ) + meta + b"x")
    frame[offset] = value
    with pytest.raises(OmoError, match="blob put"):
        omob.OmobLink(omob.load()).receive(frame, [])
