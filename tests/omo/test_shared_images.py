"""Local HIL camera images use fixed shared-memory slots with in-memory acknowledgements."""
from __future__ import annotations

import io
import os
import socket
import struct
import sys
import threading
from collections import deque
from contextlib import closing, contextmanager, suppress
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

import omo._shared_images as shared
from omo import local, transport
from omo._errors import AdapterError
from omo._shared_images import (
    ACK_STRUCT,
    GROUP_STRUCT,
    HEADER_BYTES,
    MAX_GROUP_OFFSET,
    MAX_SLOT_BYTES,
    SLOTS_PER_CHANNEL,
    SharedImage,
    SharedImageError,
    SharedImagePool,
    _memfd_create,
    checked_image,
    decode_closed,
    decode_group,
    decode_group_request,
    encode_closed,
    encode_group,
    encode_group_request,
)
from omo.bus import INFO, STATE
from omo.wire import WireBus, omob
from tests.omo.test_web_sim import BROWSER, INITIAL
from tests.omo.test_wire import soon

if omob.load() is None:
    pytest.fail(f"the OMOB v1 codec cannot be loaded: {omob.missing()}", pytrace=False)

#: A small frame that used to take the bytes path (160x120 rgb8).
SMALL = (160, 120)
#: A larger frame (320x240 rgb8).
LARGE = (320, 240)


def _rgb(w, h, seed=0):
    if seed is None:
        return (np.arange(w * h * 3, dtype=np.uint32) % 256).astype(np.uint8)
    return np.random.RandomState(seed).randint(0, 256, size=w * h * 3, dtype=np.uint8)


def _depth(w, h, seed=0):
    if seed is None:
        return (np.arange(w * h, dtype=np.uint32) % 65536).astype(np.uint16)
    return np.random.RandomState(seed).randint(0, 65536, size=w * h, dtype=np.uint16)


def _slot_bytes(pool, image):
    group_id, index = divmod(image.slot, SLOTS_PER_CHANNEL)
    with pool._lock:
        group = pool._groups[group_id]
        assert group.slots[index].seq == image.seq
        start = HEADER_BYTES + index * image.nbytes
        return bytes(group.mapping[start:start + image.nbytes])


def _set_ack(pool, image, value):
    group_id, index = divmod(image.slot, SLOTS_PER_CHANNEL)
    with pool._lock:
        group = pool._groups[group_id]
        ACK_STRUCT.pack_into(group.mapping, index * ACK_STRUCT.size, value)


def _entry(kind, width, height, data, *, sensor_id="cam", channel=0):
    return SimpleNamespace(kind=kind, width=width, height=height, data=data,
                           id=sensor_id, channel=channel)


@contextmanager
def _chain():
    """An OMOB page, the local service and a controller on a socketpair."""
    left, right = socket.socketpair()
    wire = WireBus()
    wire.attach(right)
    page = omob.OmobLink(omob.load())
    sim = local.LocalSimulation(wire, timeout=2)
    spinning = threading.Thread(target=wire.spin_forever, daemon=True)
    spinning.start()

    def publish(topic, message, **options):
        left.sendall(b"".join(page.encode(topic, message, **options)))

    try:
        yield sim, publish, wire, left
    finally:
        with suppress(OSError):
            left.close()
        wire.close()
        spinning.join(5)


@contextmanager
def _controller(sim):
    with sim.attach(sim.page.connection) as fd:
        with closing(local.HostPort(os.dup(fd), 2)) as port:
            yield port


def _camera(w, h, seed=0, channel=0):
    return {
        "cam": ({"kind": "rgb8", "width": w, "height": h,
                 "data": _rgb(w, h, seed), "channel": channel},)
    }


def _expected_rgb(w, h, seed=0):
    return (_rgb(w, h, seed).astype("<f4") / np.float32(255)).tobytes()


def _pending_sends(pool):
    with pool._lock:
        total = 0
        for group in pool._groups.values():
            for index, slot in enumerate(group.slots):
                try:
                    total += pool._pending(group, index, slot)
                except SharedImageError:
                    total += 1
        return total


def _mapping_count(port):
    return len(port._groups)


def _open_fds():
    return set(os.listdir("/proc/self/fd"))


def _expect(port, topic):
    got = []
    port.subscribe(topic, got.append)
    return got


# -- values: every image uses shared slots and matches bytes bit for bit --------


def test_small_images_use_shared_slots_and_match_the_byte_path():
    pool = SharedImagePool()
    try:
        rng = np.random.RandomState(3)
        values = rng.rand(64, 64).astype(np.float32)
        values[-1, -1] = -0.0
        values[0, 0] = np.nan
        values[0, 1] = np.inf
        cases = [
            _entry("rgb8", *SMALL, _rgb(*SMALL, 0)),
            _entry("depth16", *SMALL, _depth(*SMALL, 1)),
            _entry("float", 64, 64, values),
        ]
        for entry in cases:
            old = omob._image(entry)
            value = omob._image(entry, pool)
            assert type(value) is SharedImage
            assert _slot_bytes(pool, value) == old
            pool.release_service(value)
        assert len(pool) == 0
        assert SLOTS_PER_CHANNEL == 5
    finally:
        pool.close()


def test_shared_image_values_match_the_byte_path_for_random_and_special_inputs():
    pool = SharedImagePool()
    try:
        cases = [
            _entry("rgb8", *LARGE, _rgb(*LARGE, 2)),
            _entry("rgb8", 256, 256, _rgb(256, 256, None)),
            _entry("depth16", 256, 256, _depth(256, 256, None)),
        ]
        bits32 = b"".join(struct.pack("<I", value) for value in (
            0x00000000, 0x80000000, 0x7F800000, 0xFF800000,
            0x7FC12345, 0xFFC54321, 0x00000001, 0x7F7FFFFF, 0x3F800000,
        ))
        repeat = (256 * 256 + len(bits32) // 4 - 1) // (len(bits32) // 4)
        raw32 = np.frombuffer(bits32 * repeat, dtype="<f4")[:256 * 256].copy()
        cases.append(_entry("float", 256, 256, raw32))
        bits64 = b"".join(struct.pack("<Q", value) for value in (
            0x0000000000000000, 0x8000000000000000, 0x7FF0000000000000,
            0xFFF0000000000000, 0x7FF8000000001234, 0xFFF8000000004321,
            0x0000000000000001, 0x7FEFFFFFFFFFFFFF, 0x3FF0000000000000,
        ))
        repeat = (256 * 256 + len(bits64) // 8 - 1) // (len(bits64) // 8)
        raw64 = np.frombuffer(bits64 * repeat, dtype="<f8")[:256 * 256].copy()
        cases.append(_entry("float", 256, 256, raw64))
        with np.errstate(over="ignore", invalid="ignore"):
            for index, entry in enumerate(cases):
                old = omob._image(entry)
                image = omob._image(entry, pool)
                assert type(image) is SharedImage
                assert _slot_bytes(pool, image) == old, index
                pool.release_service(image)
        assert len(pool) == 0
    finally:
        pool.close()


def test_shared_jpeg_values_match_the_byte_path():
    pytest.importorskip("PIL.Image")
    from PIL import Image

    pool = SharedImagePool()
    try:
        for w, h, seed in ((2, 1, 0), (4, 3, 1), (7, 5, 2)):
            rng = np.random.RandomState(seed)
            pixels = rng.randint(0, 256, size=(h, w, 3), dtype=np.uint8)
            out = io.BytesIO()
            Image.fromarray(pixels).save(out, "JPEG", quality=92)
            entry = _entry("jpeg", w, h, out.getvalue())
            old = omob._image(entry)
            image = omob._image(entry, pool)
            assert type(image) is SharedImage
            assert _slot_bytes(pool, image) == old
            pool.release_service(image)
        assert len(pool) == 0
    finally:
        pool.close()


def test_wrong_shapes_are_refused_the_same_way_and_allocate_nothing():
    pool = SharedImagePool()
    try:
        bad = [
            _entry("rgb8", *SMALL, np.zeros(11, dtype=np.uint8)),
            _entry("depth16", *SMALL, np.zeros(3, dtype=np.uint16)),
            _entry("float", *SMALL, np.zeros(3, dtype=np.float32)),
        ]
        for entry in bad:
            with pytest.raises(ValueError) as before:
                omob._image(entry)
            with pytest.raises(ValueError) as after:
                omob._image(entry, pool)
            assert str(after.value) == str(before.value)
            assert len(pool) == 0
        # A large-looking image with a wrong payload also allocates nothing.
        wrong = _entry("rgb8", *LARGE, np.zeros(11, dtype=np.uint8))
        with pytest.raises(ValueError) as after:
            omob._image(wrong, pool)
        assert str(after.value) == str(pytest.raises(ValueError, omob._image, wrong).value)
        assert len(pool) == 0
    finally:
        pool.close()


# -- the private service -> controller link -----------------------------------


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_large_state_round_trip_returns_slots_and_handles_size_changes():
    baseline = _open_fds()
    with _chain() as (sim, publish, wire, _left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, None)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        assert type(sim.state.sensors["cam"][0]) is SharedImage
        assert len(sim._pool) == 1
        with _controller(sim) as port:
            infos, states = _expect(port, INFO), _expect(port, STATE)
            port.spin(2)
            port.spin(2)
            assert infos and len(states) == 1
            assert states[0].sensors["cam"] == (_expected_rgb(*LARGE, None),)
            first_bytes = states[0].sensors["cam"][0]
            soon(lambda: _pending_sends(sim._pool) == 0)
            assert len(sim._pool) == 1
            assert _mapping_count(port) == 1
            group_ids = set(port._groups)

            # A frame with a different byte size retires the old group and mapping.
            changed = (256, 256)
            publish(STATE, replace(INITIAL, sensors=_camera(*changed, 1)))
            states.clear()
            port.spin(2)
            assert len(states) == 1
            assert states[0].sensors["cam"] == (_expected_rgb(*changed, 1),)
            assert first_bytes == _expected_rgb(*LARGE, None)
            soon(lambda: _pending_sends(sim._pool) == 0)
            assert len(sim._pool) == 1
            # The old group is announced closed; the controller drops its mapping.
            for _ in range(200):
                if group_ids - set(port._groups):
                    break
                port.spin(0.02)
            assert group_ids - set(port._groups)
            assert _mapping_count(port) == 1
        _left.close()
        soon(lambda: not wire.connected and len(sim._pool) == 0)
    assert _open_fds() == baseline


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_memfd_count_does_not_grow_across_many_large_frames(monkeypatch):
    calls = []
    original = shared._memfd_create

    def counted(name):
        calls.append(name)
        return original(name)

    monkeypatch.setattr(shared, "_memfd_create", counted)
    with _chain() as (sim, publish, _wire, _left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        with _controller(sim) as port:
            states = _expect(port, STATE)
            port.subscribe(INFO, lambda _: None)
            port.spin(2)
            port.spin(2)
            assert states and _mapping_count(port) == 1
            first_group = set(port._groups)
            for index in range(1, 13):
                # Same moment with a changed sensor sample is a fault, but still sent.
                publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, index)))
                states.clear()
                port.spin(2)
                assert len(states) == 1, index
                assert states[0].sensors["cam"] == (_expected_rgb(*LARGE, index),)
                soon(lambda: _pending_sends(sim._pool) == 0)
            assert len(calls) == 1, calls
            assert len(sim._pool) == 1
            assert set(port._groups) == first_group
            assert _mapping_count(port) == 1
        _left.close()
        soon(lambda: len(sim._pool) == 0)


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_controller_restart_reuses_slots_and_passes_fds_once_per_controller(monkeypatch):
    calls = []
    original = shared._memfd_create

    def counted(name):
        calls.append(name)
        return original(name)

    monkeypatch.setattr(shared, "_memfd_create", counted)
    baseline = _open_fds()
    with _chain() as (sim, publish, _wire, left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        for _ in range(2):
            with _controller(sim) as port:
                states = _expect(port, STATE)
                port.subscribe(INFO, lambda _: None)
                port.spin(2)
                port.spin(2)
                assert states[0].sensors["cam"] == (_expected_rgb(*LARGE, 0),)
                soon(lambda: _pending_sends(sim._pool) == 0)
                assert len(port._groups) == 1
                assert _mapping_count(port) == 1
            soon(lambda: sim._host is None)
            assert len(sim._pool) == 1
            assert len(calls) == 1
        left.close()
        soon(lambda: not _wire.connected and len(sim._pool) == 0)
    assert _open_fds() == baseline


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
@pytest.mark.parametrize("packet", [
    b"T" + b"not a shared image return",
    b"Q" + struct.pack("<Q", 0),
    b"Q" + b"short",
])
def test_untrusted_controller_packets_disconnect_it(packet):
    with _chain() as (sim, publish, wire, left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        image = sim.state.sensors["cam"][0]
        assert type(image) is SharedImage
        with _controller(sim) as port:
            port.subscribe(INFO, lambda _: None)
            port.subscribe(STATE, lambda _: None)
            port.spin(2)
            port.spin(2)
            local._send(port._socket, packet)
            soon(lambda: sim._host is None)
            with pytest.raises(AdapterError, match="disconnected"):
                port.spin(2)
        left.close()
        soon(lambda: not wire.connected and len(sim._pool) == 0)


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_project_reload_and_generation_change_release_groups_and_mappings():
    baseline = _open_fds()
    with _chain() as (sim, publish, wire, left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        with _controller(sim) as port:
            states = _expect(port, STATE)
            port.subscribe(INFO, lambda _: None)
            port.spin(2)
            port.spin(2)
            assert len(states) == 1 and len(port._groups) == 1
            # New INFO (project reload) drops cached samples and the service state.
            publish(INFO, transport.encode_info(BROWSER), keep=True)
            for _ in range(200):
                port.spin(0.02)
                if len(sim._pool) == 0 and not port._groups:
                    break
            assert len(sim._pool) == 0 and not port._groups and sim._state_images == set()

            # The reloaded page starts its own generation; the service advances
            # the generation and a fresh group is created and mapped again.
            publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, 1)))
            soon(lambda: sim.state is not None and sim.state.sensors)
            assert sim.state.generation == 2
            states.clear()
            port.spin(2)
            assert states and states[-1].sensors["cam"] == (_expected_rgb(*LARGE, 1),)
            assert len(port._groups) == 1 and len(sim._pool) == 1

            # Another reload/restarted page advances the generation again and
            # releases the previous group and mapping before mapping the new one.
            publish(INFO, transport.encode_info(BROWSER), keep=True)
            for _ in range(200):
                port.spin(0.02)
                if len(sim._pool) == 0 and not port._groups:
                    break
            assert len(sim._pool) == 0 and not port._groups and sim._state_images == set()
            publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, 2)))
            soon(lambda: sim.state is not None and sim.state.generation == 3
                 and sim.state.sensors)
            states.clear()
            port.spin(2)
            assert states and states[-1].sensors["cam"] == (_expected_rgb(*LARGE, 2),)
            assert len(sim._pool) == 1 and len(port._groups) == 1
        left.close()
        soon(lambda: not wire.connected and len(sim._pool) == 0)
    assert _open_fds() == baseline


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_reset_retires_the_group_and_maps_the_next_project_freshly():
    baseline = _open_fds()
    with _chain() as (sim, publish, wire, left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        with _controller(sim) as port:
            states = _expect(port, STATE)
            port.subscribe(INFO, lambda _: None)
            port.spin(2)
            port.spin(2)
            assert len(states) == 1 and len(port._groups) == 1
            old_groups = set(port._groups)

            # The controller asks for a reset; the service drops its cached
            # samples, state references and the old group before the page reloads.
            reset = transport.encode_reset(sim.state.generation)
            local._send(port._socket, b"R" + reset.encode("utf-8"))
            soon(lambda: sim._host is not None)
            for _ in range(200):
                port.spin(0.02)
                if len(sim._pool) == 0 and not port._groups and sim._state_images == set():
                    break
            assert len(sim._pool) == 0 and not port._groups and sim._state_images == set()

            publish(INFO, transport.encode_info(BROWSER), keep=True)
            publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, 1)))
            soon(lambda: sim.state is not None and sim.state.generation == 2
                 and sim.state.sensors)
            states.clear()
            for _ in range(200):
                port.spin(0.02)
                if states:
                    break
            assert states and states[-1].sensors["cam"] == (_expected_rgb(*LARGE, 1),)
            assert not (old_groups & set(port._groups))
            assert len(sim._pool) == 1 and len(port._groups) == 1
        left.close()
        soon(lambda: not wire.connected and len(sim._pool) == 0)
    assert _open_fds() == baseline


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_controller_that_disconnects_before_acknowledging_releases_sent_reference():
    baseline = _open_fds()
    with _chain() as (sim, publish, wire, left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        with sim.attach(sim.page.connection) as fd:
            sock = socket.socket(fileno=os.dup(fd))
            sock.settimeout(2)
            inbox = local._Inbox(sock)
            try:
                local._send(sock, b"H")
                assert inbox.receive(2) is not None  # INFO
                packet = inbox.receive(2)
                while packet[:1] in (b"S", b"U"):
                    packet = inbox.receive(2)
                assert local._unpack(packet).sensors is not None
                # No group request, no materialize and no acknowledgement.
            finally:
                sock.close()
        soon(lambda: sim._host is None)
        soon(lambda: _pending_sends(sim._pool) == 0)
        assert len(sim._pool) == 1  # the cached camera still owns its group
        left.close()
        soon(lambda: not wire.connected and len(sim._pool) == 0)
    assert _open_fds() == baseline


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_no_image_project_creates_no_memfd_and_sends_the_same_state_bytes(monkeypatch):
    def forbidden(*_args, **_kwargs):
        pytest.fail("a project with no images must not create a memfd")

    monkeypatch.setattr(shared, "_memfd_create", forbidden)
    baseline = _open_fds()
    with _chain() as (sim, publish, wire, left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        state = INITIAL
        page_frames = omob.load()
        old_link = omob.OmobLink(page_frames)
        arrived = []
        for frame in omob.OmobLink(page_frames).encode(STATE, state):
            old_link.receive(bytearray(frame), arrived)
        [old_state] = [message for topic, message, _ in arrived if topic == STATE]
        expected = local._pack(old_state)
        publish(STATE, state)
        soon(lambda: sim.state is not None)
        assert sim.state.sensors is None
        assert len(sim._pool) == 0 and sim._pool._fd is None
        with sim.attach(sim.page.connection) as fd:
            sock = socket.socket(fileno=os.dup(fd))
            sock.settimeout(2)
            inbox = local._Inbox(sock)
            try:
                local._send(sock, b"H")
                assert inbox.receive(2) is not None  # INFO
                packet = inbox.receive(2)
                assert packet == expected
                assert inbox.receive(0.05) is None
            finally:
                sock.close()
        soon(lambda: sim._host is None)
        assert len(sim._pool) == 0
        left.close()
        soon(lambda: not wire.connected)
    assert _open_fds() == baseline


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_small_image_state_uses_shared_slots_and_arrives_as_bytes():
    with _chain() as (sim, publish, wire, left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(*SMALL, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        assert type(sim.state.sensors["cam"][0]) is SharedImage
        assert len(sim._pool) == 1
        with _controller(sim) as port:
            port.subscribe(INFO, lambda _: None)
            states = _expect(port, STATE)
            port.spin(2)
            port.spin(2)
            assert states[0].sensors["cam"] == (_expected_rgb(*SMALL, 0),)
            soon(lambda: _pending_sends(sim._pool) == 0)
            assert len(port._groups) == 1
        left.close()
        soon(lambda: not wire.connected and len(sim._pool) == 0)


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_random_special_camera_state_through_the_service_matches_the_old_byte_path():
    rng = np.random.RandomState(11)
    width, height = LARGE
    rgb = rng.randint(0, 256, size=width * height * 3, dtype=np.uint8)
    depth = rng.randint(0, 65536, size=width * height, dtype=np.uint16)
    special = np.array([
        np.nan, np.inf, -np.inf, -0.0, 0.0, 1.0,
    ], dtype="<f4").tobytes()
    state = replace(INITIAL, sensors={
        "cam": (
            {"kind": "rgb8", "width": width, "height": height, "data": rgb, "channel": 0},
            {"kind": "depth16", "width": width, "height": height, "data": depth, "channel": 1},
        ),
        "scan": (special,),
    })
    page_frames = omob.load()
    old_link = omob.OmobLink(page_frames)
    arrived = []
    for frame in omob.OmobLink(page_frames).encode(STATE, state):
        old_link.receive(bytearray(frame), arrived)
    [old_state] = [message for topic, message, _ in arrived if topic == STATE]
    expected = old_state.sensors
    assert type(expected["cam"][0]) is bytes and type(expected["cam"][1]) is bytes

    with _chain() as (sim, publish, wire, left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, state)
        soon(lambda: sim.state is not None and sim.state.sensors)
        with _controller(sim) as port:
            port.subscribe(INFO, lambda _: None)
            states = _expect(port, STATE)
            port.spin(2)
            port.spin(2)
            assert len(states) == 1
            assert states[0].sensors == expected
            soon(lambda: _pending_sends(sim._pool) == 0)
            assert states[0].sensors["scan"] == (special,)
        left.close()
        soon(lambda: not wire.connected and len(sim._pool) == 0)


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_duplicate_heartbeat_is_suppressed_but_a_fault_is_still_sent():
    with _chain() as (sim, publish, wire, left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        with _controller(sim) as port:
            port.subscribe(INFO, lambda _: None)
            states = _expect(port, STATE)
            port.spin(2)
            port.spin(2)
            assert states and states[0].sensors["cam"] == (_expected_rgb(*LARGE, 0),)
            soon(lambda: _pending_sends(sim._pool) == 0)

            publish(STATE, INITIAL)
            publish(STATE, replace(INITIAL, qpos=(1.0,)))
            states.clear()
            port.spin(2)
            assert len(states) == 1
            assert not states[0].inputs[-1].valid
            assert states[0].sensors["cam"] == (_expected_rgb(*LARGE, 0),)
            soon(lambda: _pending_sends(sim._pool) == 0)
            assert len(sim._pool) == 1
        left.close()
        soon(lambda: not wire.connected and len(sim._pool) == 0)


# -- pool ownership and untrusted inputs --------------------------------------


def test_multiple_camera_channels_share_one_memfd_arena(monkeypatch):
    calls = []
    original = shared._memfd_create

    def counted(name):
        calls.append(name)
        return original(name)

    monkeypatch.setattr(shared, "_memfd_create", counted)
    pool = SharedImagePool()
    try:
        first = pool.write_array(("cam", 0), np.zeros(16, dtype="<f4"))
        second = pool.write_array(("cam", 1), np.zeros(32, dtype="<f4"))
        other = pool.write_array(("scan", 0), np.zeros(16, dtype="<f4"))
        assert len(pool) == 3 and len(calls) == 1
        gid1, size1, offset1, fds1 = pool.group_fds(first.slot // SLOTS_PER_CHANNEL)
        gid2, size2, offset2, fds2 = pool.group_fds(second.slot // SLOTS_PER_CHANNEL)
        gid3, size3, offset3, fds3 = pool.group_fds(other.slot // SLOTS_PER_CHANNEL)
        try:
            assert (gid1, size1) == (1, 64)
            assert (gid2, size2) == (2, 128)
            assert (gid3, size3) == (3, 64)
            assert offset1 == 0 and offset2 > offset1 and offset3 > offset2
            assert all(offset % shared.mmap.PAGESIZE == 0 for offset in (offset1, offset2, offset3))
            inodes = {os.fstat(fd).st_ino for fd in (fds1[0], fds2[0], fds3[0])}
            assert len(inodes) == 1
        finally:
            for fd in (*fds1, *fds2, *fds3):
                os.close(fd)
        for image in (first, second, other):
            pool.release_service(image)
        assert len(pool) == 0
    finally:
        pool.close()


def test_slot_exhaustion_is_an_error_and_never_overwrites_a_live_image():
    pool = SharedImagePool()
    try:
        key = ("cam", 0)
        values = [np.full(64, index, dtype="<f4") for index in range(SLOTS_PER_CHANNEL)]
        images = [pool.write_array(key, value) for value in values]
        before = [_slot_bytes(pool, image) for image in images]
        with pytest.raises(SharedImageError, match="no free shared image slot"):
            pool.write_array(key, np.full(64, 99, dtype="<f4"))
        assert [_slot_bytes(pool, image) for image in images] == before
        assert len(pool) == 1
        # A stale release is refused before a slot is consumed or written.
        stale = replace(images[0], seq=images[0].seq + 1)
        with pytest.raises(SharedImageError, match="stale"):
            pool.write_array(key, np.full(64, 55, dtype="<f4"), release=stale)
        assert all(_slot_bytes(pool, item) == old for item, old in zip(images, before))

        # A sent reference keeps the slot busy after the service releases it.
        pool.retain_send([images[0]])
        pool.release_service(images[0])
        with pytest.raises(SharedImageError, match="no free shared image slot"):
            pool.write_array(key, np.full(64, 99, dtype="<f4"))
        # The controller's acknowledgement lives in the shared header.
        _set_ack(pool, images[0], 1)
        later = pool.write_array(key, np.full(64, 99, dtype="<f4"))
        assert later.slot == images[0].slot
        assert later.seq != images[0].seq
        with pytest.raises(SharedImageError, match="stale"):
            pool.release_service(images[0])
        for image in images[1:]:
            pool.release_service(image)
        pool.release_service(later)
        assert len(pool) == 0
    finally:
        pool.close()


def test_tampered_acknowledgements_never_overwrite_or_crash_the_service():
    pool = SharedImagePool()
    try:
        key = ("cam", 0)
        values = [np.full(64, index, dtype="<f4") for index in range(SLOTS_PER_CHANNEL)]
        images = [pool.write_array(key, value) for value in values]
        before = [_slot_bytes(pool, image) for image in images]
        for image in images:
            pool.retain_send([image])
        # An oversized count cannot make a still-unread slot reusable.
        _set_ack(pool, images[0], 2)
        pool.release_service(images[0])
        with pytest.raises(SharedImageError, match="no free shared image slot"):
            pool.write_array(key, np.full(64, 99, dtype="<f4"))
        assert [_slot_bytes(pool, image) for image in images] == before
        assert pool._groups[1].slots[0].bad

        # A valid copy count followed by a backwards write is refused too.
        _set_ack(pool, images[1], 1)
        group = pool._groups[1]
        with pool._lock:
            assert pool._pending(group, 1, group.slots[1]) == 0
        _set_ack(pool, images[1], 0)
        pool.release_service(images[1])
        with pytest.raises(SharedImageError, match="no free shared image slot"):
            pool.write_array(key, np.full(64, 99, dtype="<f4"))
        assert [_slot_bytes(pool, image) for image in images] == before
        assert group.slots[1].bad

        # Controller detach clears the untrusted acknowledgement state and releases.
        for image in images[2:]:
            pool.release_service(image)
        assert len(pool) == 1
        pool.detach_controller()
        assert len(pool) == 0
    finally:
        pool.close()


def test_untrusted_descriptors_groups_requests_and_closed_are_validated():
    for bad in (
        None,
        SimpleNamespace(slot=SLOTS_PER_CHANNEL, seq=1, nbytes=4),
        SharedImage(0, 1, 4),
        SharedImage(1, 1, 4),
        SharedImage(SLOTS_PER_CHANNEL, 0, 4),
        SharedImage(SLOTS_PER_CHANNEL, -1, 4),
        SharedImage(True, 1, 4),
        SharedImage(SLOTS_PER_CHANNEL, True, 4),
        SharedImage(SLOTS_PER_CHANNEL, 1, 0),
        SharedImage(SLOTS_PER_CHANNEL, 1, 3),
        SharedImage(SLOTS_PER_CHANNEL, 1, True),
        SharedImage(SLOTS_PER_CHANNEL, 1, MAX_SLOT_BYTES + 4),
        SharedImage(SLOTS_PER_CHANNEL, 0xFFFFFFFFFFFFFFFF + 1, 4),
        SharedImage(SLOTS_PER_CHANNEL, 1, 0xFFFFFFFFFFFFFFFF + 1),
        SharedImage(0xFFFFFFFFFFFFFFFF + 1, 1, 4),
    ):
        with pytest.raises(ValueError):
            checked_image(bad)
    assert checked_image(SharedImage(SLOTS_PER_CHANNEL, 1, 8)) == SharedImage(SLOTS_PER_CHANNEL, 1, 8)

    good_group = encode_group(1, 8, 0)
    assert decode_group(good_group) == (1, 8, 0)
    for bad in (
        b"",
        good_group + b"x",
        GROUP_STRUCT.pack(0, 8, 0),
        GROUP_STRUCT.pack(1, 0, 0),
        GROUP_STRUCT.pack(1, 3, 0),
        GROUP_STRUCT.pack(1, MAX_SLOT_BYTES + 4, 0),
        GROUP_STRUCT.pack(1, 8, 1),
        GROUP_STRUCT.pack(1, 8, MAX_GROUP_OFFSET + shared.mmap.PAGESIZE),
    ):
        with pytest.raises(ValueError):
            decode_group(bad)
    for bad in ((1, 8, 1), (0, 8, 0), (1, 3, 0)):
        with pytest.raises(ValueError):
            encode_group(*bad)
    for bad in (0, -1, True, 1 << 64):
        with pytest.raises(ValueError):
            encode_group_request(bad)
    assert decode_group_request(encode_group_request(7)) == 7
    for bad in (b"", b"x", struct.pack("<Q", 0)):
        with pytest.raises(ValueError):
            decode_group_request(bad)
    assert decode_closed(encode_closed(3)) == 3
    for bad in (b"", b"x" * 9):
        with pytest.raises(ValueError):
            decode_closed(bad)
    for bad in (0, -1, 1 << 64):
        with pytest.raises(ValueError):
            encode_closed(bad)

    pool = SharedImagePool()
    try:
        image = pool.write_array(("cam", 0), np.array([0.0, 1.0], dtype="<f4"))
        pool.retain_send([image])
        with pytest.raises(SharedImageError):
            pool.retain_send([replace(image, seq=image.seq + 1)])
        with pytest.raises(SharedImageError):
            pool.release_service(replace(image, slot=image.slot + SLOTS_PER_CHANNEL))
        pool.release_service(image)
        with pytest.raises(SharedImageError):
            pool.group_fds(999)
        with pytest.raises(ValueError):
            pool.group_fds(0)
    finally:
        pool.close()


def test_generation_clear_and_link_close_release_every_slot():
    pool = SharedImagePool()
    page = omob.OmobLink(omob.load(), pool)
    frames = omob.load()
    page_link = omob.OmobLink(frames)
    try:
        def deliver(state):
            arrived = []
            for frame in page_link.encode(STATE, state):
                page.receive(bytearray(frame), arrived)
            states = [message for topic, message, _ in arrived if topic == STATE]
            assert len(states) == 1
            return states[0]

        first = deliver(replace(INITIAL, sensors=_camera(*LARGE, 0)))
        first_image = first.sensors["cam"][0]
        assert type(first_image) is SharedImage
        assert len(pool) == 1
        page.release_message(STATE, first)
        assert len(pool) == 1  # still the cached latest sample
        with pytest.raises(SharedImageError):
            pool.retain_service(replace(first_image, seq=first_image.seq + 1))

        second = deliver(replace(INITIAL, generation=2, sensors=_camera(*LARGE, 1)))
        second_image = second.sensors["cam"][0]
        assert type(second_image) is SharedImage
        assert len(pool) == 1
        with pytest.raises(SharedImageError):
            pool.retain_service(first_image)
        page.release_message(STATE, second)
        assert len(pool) == 1
        page.close()
        assert len(pool) == 0
    finally:
        pool.close()


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_the_first_image_maps_even_when_the_spin_has_no_time_left():
    with _chain() as (sim, publish, _wire, _left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(*SMALL, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        with _controller(sim) as port:
            infos, states = _expect(port, INFO), _expect(port, STATE)
            port.spin(2)
            assert infos
            soon(lambda: port.spin(0) or states)
            assert states[0].sensors["cam"] == (_expected_rgb(*SMALL, 0),)


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_the_controller_cannot_shrink_the_shared_file_under_the_service():
    pool = SharedImagePool()
    try:
        image = pool.write_array("cam", np.ones(64, dtype=np.float32))
        _, _, _, [fd] = pool.group_fds(image.slot // SLOTS_PER_CHANNEL)
        try:
            with pytest.raises(PermissionError):
                os.ftruncate(fd, 0)
        finally:
            os.close(fd)
        # Another channel still grows it.
        pool.write_array("other", np.ones(100_000, dtype=np.float32))
        assert _slot_bytes(pool, image) == np.ones(64, dtype="<f4").tobytes()
    finally:
        pool.close()


def test_every_disconnect_is_told_not_only_the_first():
    bus = WireBus.__new__(WireBus)
    bus._stream = bus._link = bus._listener = None
    bus._frames, bus._buffer, bus._drop_listeners, bus._gone = deque(), bytearray(), [], None
    told = []
    bus.on_disconnect(lambda: told.append(1))
    for _ in range(3):
        bus._notify(bus._drop("gone"))
    assert len(told) == 3


# -- non-Linux and memfd failure ----------------------------------------------


@pytest.mark.skipif(sys.platform != "linux", reason="this tests the non-Linux fallback switch")
def test_non_linux_keeps_the_existing_byte_sensor_path(monkeypatch):
    monkeypatch.setattr(sys, "platform", "darwin")
    with _chain() as (sim, publish, _wire, _left):
        assert sim._pool is None
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(*LARGE, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        assert type(sim.state.sensors["cam"][0]) is bytes
        assert sim.state.sensors["cam"][0] == _expected_rgb(*LARGE, 0)
        with _controller(sim) as port:
            states = _expect(port, STATE)
            port.subscribe(INFO, lambda _: None)
            port.spin(2)
            port.spin(2)
            assert states[0].sensors["cam"] == (_expected_rgb(*LARGE, 0),)


@pytest.mark.skipif(sys.platform != "linux", reason="memfd is Linux-only")
def test_memfd_failure_is_explicit_for_every_image(monkeypatch):
    def fail(*_args, **_kwargs):
        raise SharedImageError("memfd unavailable")

    pool = SharedImagePool()
    monkeypatch.setattr(shared, "_memfd_create", fail)
    try:
        for size in (SMALL, LARGE):
            with pytest.raises(SharedImageError, match="memfd unavailable"):
                omob._image(_entry("rgb8", *size, _rgb(*size, 0)), pool)
        assert len(pool) == 0
        with _chain() as (sim, publish, wire, _left):
            publish(INFO, transport.encode_info(BROWSER), keep=True)
            publish(STATE, replace(INITIAL, sensors=_camera(*SMALL, 0)))
            soon(lambda: wire.gone is not None)
            assert "memfd unavailable" in wire.gone
            assert sim.state is None
            assert len(sim._pool) == 0
    finally:
        pool.close()


@pytest.mark.skipif(sys.platform != "linux", reason="memfd is Linux-only")
def test_memfd_creation_works_without_os_memfd_create(monkeypatch):
    monkeypatch.delattr(os, "memfd_create", raising=False)
    fd = _memfd_create("omo-test")
    try:
        os.ftruncate(fd, 8)
        os.lseek(fd, 0, os.SEEK_SET)
        assert os.write(fd, b"shared!!") == 8
        os.lseek(fd, 0, os.SEEK_SET)
        assert os.read(fd, 8) == b"shared!!"
    finally:
        os.close(fd)


@pytest.mark.skipif(sys.platform != "linux", reason="memfd is Linux-only")
def test_memfd_os_failure_is_reported_as_a_shared_image_error(monkeypatch):
    def fail(*_args, **_kwargs):
        raise OSError(24, "Too many open files")

    monkeypatch.setattr(os, "memfd_create", fail, raising=False)
    with pytest.raises(SharedImageError, match="cannot create a memfd"):
        _memfd_create("omo-test")


# -- controller-side validation and inbox ordering ----------------------------


def test_inbox_default_path_keeps_order_and_fds_are_only_for_descriptor_wait(monkeypatch):
    left, right = socket.socketpair()
    with left, right:
        read_end, write_end = os.pipe()
        try:
            local._send(left, b"first")
            local._send_fds(left, b"S" + encode_group(1, 8, 0), [read_end])
            local._send(left, b"last")
            inbox = local._Inbox(right)
            reads = []
            original_read = os.read

            def counted(fd, size):
                reads.append(size)
                return original_read(fd, size)

            monkeypatch.setattr(os, "read", counted)
            assert inbox.receive(1) == b"first"
            packet = inbox.receive(1)
            assert packet[:1] == b"S"
            assert decode_group(packet[1:]) == (1, 8, 0)
            assert inbox._fds == []
            # Steady-state frames keep the original os.read(8192) path.
            assert reads and set(reads) == {8192}
            # Reading a descriptor packet without recvmsg loses its fds; that
            # is why HostPort only switches to recvmsg while waiting for one.
            assert inbox.receive(1) == b"last"
        finally:
            os.close(read_end)
            os.close(write_end)

    left, right = socket.socketpair()
    with left, right:
        read_end, write_end = os.pipe()
        try:
            local._send_fds(left, b"S" + encode_group(1, 8, 0), [read_end])
            inbox = local._Inbox(right)
            packet = inbox.receive(1, fds=True)
            assert decode_group(packet[1:]) == (1, 8, 0)
            [fd] = inbox.take_fds(1)
            try:
                os.write(write_end, b"ok")
                assert os.read(fd, 2) == b"ok"
            finally:
                os.close(fd)
        finally:
            os.close(read_end)
            os.close(write_end)

    left, right = socket.socketpair()
    with left, right:
        read_end, write_end = os.pipe()
        try:
            local._send_fds(left, b"S" + encode_group(1, 8, 0), [read_end])
            inbox = local._Inbox(right)
            with pytest.raises(ValueError, match="did not arrive"):
                inbox.receive(1, fds=True)
                inbox.take_fds(2)
            inbox.discard_fds()
        finally:
            os.close(read_end)
            os.close(write_end)


def test_unsolicited_or_extra_descriptors_are_refused_and_fds_closed():
    baseline = _open_fds()
    parent, child = socket.socketpair()
    fd = _memfd_create("omo-extra")
    with parent, child:
        try:
            os.ftruncate(fd, 8)
            port = local.HostPort(child.detach(), 2)
            with closing(port):
                assert local._Inbox(parent).receive(2) == b"H"
                local._send_fds(parent, b"S" + encode_group(1, 8, 0), [fd])
                with pytest.raises(AdapterError, match="invalid sample"):
                    port.spin(2)
        finally:
            os.close(fd)
    assert _open_fds() == baseline


def test_controller_requests_a_group_once_and_refuses_wrong_group_or_missing_fds():
    baseline = _open_fds()
    parent, child = socket.socketpair()
    fd = _memfd_create("omo-group")
    state = replace(INITIAL, sensors={"cam": (SharedImage(SLOTS_PER_CHANNEL, 1, 8),)})
    with parent, child:
        try:
            os.ftruncate(fd, HEADER_BYTES + 8 * SLOTS_PER_CHANNEL)
            os.lseek(fd, HEADER_BYTES, os.SEEK_SET)
            os.write(fd, b"12345678")
            port = local.HostPort(child.detach(), 2)
            with closing(port):
                assert local._Inbox(parent).receive(2) == b"H"
                result = []

                def spin():
                    try:
                        result.append(port.spin(2))
                    except Exception as error:  # noqa: BLE001
                        result.append(error)

                worker = threading.Thread(target=spin)
                worker.start()
                local._send(parent, local._pack(state))
                request = local._Inbox(parent).receive(2)
                assert request == b"Q" + encode_group_request(1)
                # Wrong group id for the requested group is a hard failure.
                local._send_fds(parent, b"S" + encode_group(2, 8, 0), [fd])
                worker.join(2)
                assert isinstance(result[0], AdapterError)
        finally:
            os.close(fd)
    assert _open_fds() == baseline

    # Missing fds for a correctly named group are also refused and cleaned up.
    baseline = _open_fds()
    parent, child = socket.socketpair()
    with parent, child:
        port = local.HostPort(child.detach(), 2)
        with closing(port):
            assert local._Inbox(parent).receive(2) == b"H"
            result = []

            def spin2():
                try:
                    result.append(port.spin(2))
                except Exception as error:  # noqa: BLE001
                    result.append(error)

            worker = threading.Thread(target=spin2)
            worker.start()
            local._send(parent, local._pack(state))
            request = local._Inbox(parent).receive(2)
            assert request == b"Q" + encode_group_request(1)
            local._send(parent, b"S" + encode_group(1, 8, 0))
            worker.join(2)
            assert isinstance(result[0], AdapterError)
    assert _open_fds() == baseline


def test_duplicate_descriptors_must_agree_and_group_slots_are_bounds_checked():
    parent, child = socket.socketpair()
    fd = _memfd_create("omo-size")
    state = replace(INITIAL, sensors={
        "a": (SharedImage(SLOTS_PER_CHANNEL, 1, 8),),
        "b": (SharedImage(SLOTS_PER_CHANNEL, 2, 8),),
    })
    with parent, child:
        try:
            os.ftruncate(fd, HEADER_BYTES + 8 * SLOTS_PER_CHANNEL)
            port = local.HostPort(child.detach(), 2)
            with closing(port):
                assert local._Inbox(parent).receive(2) == b"H"
                result = []

                def spin():
                    try:
                        result.append(port.spin(2))
                    except Exception as error:  # noqa: BLE001
                        result.append(error)

                worker = threading.Thread(target=spin)
                worker.start()
                local._send(parent, local._pack(state))
                request = local._Inbox(parent).receive(2)
                assert request == b"Q" + encode_group_request(1)
                local._send_fds(parent, b"S" + encode_group(1, 8, 0), [fd])
                worker.join(2)
                assert isinstance(result[0], AdapterError)
        finally:
            os.close(fd)
