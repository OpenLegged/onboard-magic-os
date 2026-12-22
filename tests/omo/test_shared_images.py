"""Local HIL camera images in shared memory: values and lifetimes."""
from __future__ import annotations

import io
import os
import socket
import struct
import sys
import threading
from contextlib import closing, contextmanager, suppress
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from omo import local, transport
from omo._errors import AdapterError
from omo._shared_images import (
    COUNT_STRUCT,
    PAIR_STRUCT,
    SharedImage,
    SharedImageError,
    SharedImagePool,
    _memfd_create,
    checked_image,
    decode_fd_entries,
    encode_fd_entries,
    encode_return,
)
from omo.bus import INFO, STATE
from omo.wire import WireBus, omob
from tests.omo.test_web_sim import BROWSER, INITIAL
from tests.omo.test_wire import soon

if omob.load() is None:
    pytest.fail(f"the OMOB v1 codec cannot be loaded: {omob.missing()}", pytrace=False)


def _rgb(w, h, seed=0):
    rng = np.random.RandomState(seed)
    return rng.randint(0, 256, size=w * h * 3, dtype=np.uint8)


def _depth(w, h, seed=0):
    rng = np.random.RandomState(seed)
    return rng.randint(0, 65536, size=w * h, dtype=np.uint16)


def _slot_bytes(pool, image):
    with pool._lock:
        slot = pool._slots[image.slot]
        assert slot.token == image.token
        return bytes(slot.mapping[:image.nbytes])


def _entry(kind, width, height, data):
    return SimpleNamespace(kind=kind, width=width, height=height, data=data)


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
        port = local.HostPort(os.dup(fd), 2)
    with closing(port):
        yield port


def _camera(w, h, seed=0):
    return {
        "cam": ({"kind": "rgb8", "width": w, "height": h,
                 "data": _rgb(w, h, seed), "channel": 0},)
    }


def _expected_rgb(w, h, seed=0):
    return (_rgb(w, h, seed).astype("<f4") / np.float32(255)).tobytes()


def _pending_sends(pool):
    with pool._lock:
        return sum(slot.sent_refs for slot in pool._slots.values())


def _open_fds():
    return set(os.listdir("/proc/self/fd"))


# -- values: the shared write is the old bytes, bit for bit -------------------


def test_shared_image_values_match_the_byte_path_for_random_and_special_inputs():
    pool = SharedImagePool()
    try:
        cases = []
        for w, h, seed in ((1, 1, 0), (2, 1, 1), (3, 4, 2), (16, 9, 3)):
            cases.append(_entry("rgb8", w, h, _rgb(w, h, seed)))
            cases.append(_entry("depth16", w, h, _depth(w, h, seed)))
            values = np.arange(w * h, dtype=np.float32) / np.float32(7)
            values[-1] = -0.0
            cases.append(_entry("float", w, h, values))
        # Every byte and depth value normalizes exactly as before.
        cases.append(_entry("rgb8", 16, 16, np.arange(256 * 3, dtype=np.uint8)))
        cases.append(_entry("depth16", 256, 256, np.arange(65536, dtype=np.uint16)))
        # Float camera images carry raw bits, including non-finite values and signed zero.
        bits32 = b"".join(struct.pack("<I", value) for value in (
            0x00000000, 0x80000000, 0x7F800000, 0xFF800000,
            0x7FC12345, 0xFFC54321, 0x00000001, 0x7F7FFFFF, 0x3F800000,
        ))
        raw32 = np.frombuffer(bits32 * 2, dtype="<f4").copy()
        raw64 = np.frombuffer(
            b"".join(struct.pack("<Q", value) for value in (
                0x0000000000000000, 0x8000000000000000, 0x7FF0000000000000,
                0xFFF0000000000000, 0x7FF8000000001234, 0xFFF8000000004321,
                0x0000000000000001, 0x7FEFFFFFFFFFFFFF, 0x3FF0000000000000,
            )) * 2, dtype="<f8").copy()
        cases.append(_entry("float", 6, 3, raw32))
        cases.append(_entry("float", 6, 3, raw64))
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
            assert _slot_bytes(pool, image) == old
            pool.release_service(image)
        assert len(pool) == 0
    finally:
        pool.close()


def test_wrong_shapes_are_refused_the_same_way_and_allocate_nothing():
    pool = SharedImagePool()
    try:
        bad = [
            _entry("rgb8", 2, 2, np.zeros(11, dtype=np.uint8)),
            _entry("depth16", 2, 2, np.zeros(3, dtype=np.uint16)),
            _entry("float", 2, 2, np.zeros(3, dtype=np.float32)),
        ]
        for entry in bad:
            with pytest.raises(ValueError) as before:
                omob._image(entry)
            with pytest.raises(ValueError) as after:
                omob._image(entry, pool)
            assert str(after.value) == str(before.value)
            assert len(pool) == 0
    finally:
        pool.close()


# -- the private service -> controller link -----------------------------------


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_shared_state_round_trip_returns_slots_and_handles_size_changes():
    baseline = _open_fds()
    with _chain() as (sim, publish, wire, _left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(2, 1, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        assert type(sim.state.sensors["cam"][0]) is SharedImage
        assert len(sim._pool) == 1
        with _controller(sim) as port:
            infos, states = [], []
            port.subscribe(INFO, infos.append)
            port.subscribe(STATE, states.append)
            port.spin(2)
            port.spin(2)
            assert infos and len(states) == 1
            assert states[0].sensors["cam"] == (_expected_rgb(2, 1, 0),)
            first_bytes = states[0].sensors["cam"][0]
            soon(lambda: _pending_sends(sim._pool) == 0)
            assert len(sim._pool) == 1

            # A different frame shape gets a new slot, and the old one is freed.
            publish(STATE, replace(INITIAL, sensors=_camera(3, 2, 1)))
            states.clear()
            port.spin(2)
            assert len(states) == 1
            assert states[0].sensors["cam"] == (_expected_rgb(3, 2, 1),)
            # What the controller kept is an owned copy, not a live mapping.
            assert first_bytes == _expected_rgb(2, 1, 0)
            soon(lambda: _pending_sends(sim._pool) == 0)
            assert len(sim._pool) == 1
        _left.close()
        soon(lambda: not wire.connected and len(sim._pool) == 0)
    assert _open_fds() == baseline


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_controller_restart_reuses_cached_image_and_controller_close_releases_fds():
    with _chain() as (sim, publish, _wire, left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(2, 1, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        for _ in range(2):
            with _controller(sim) as port:
                infos, states = [], []
                port.subscribe(INFO, infos.append)
                port.subscribe(STATE, states.append)
                port.spin(2)
                port.spin(2)
                assert states[0].sensors["cam"] == (_expected_rgb(2, 1, 0),)
                soon(lambda: _pending_sends(sim._pool) == 0)
            soon(lambda: sim._host is None)
            assert len(sim._pool) == 1
        left.close()
        soon(lambda: not _wire.connected and len(sim._pool) == 0)


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_invalid_return_from_controller_disconnects_it_and_releases_slots():
    with _chain() as (sim, publish, _wire, left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(2, 1, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        with _controller(sim) as port:
            port.subscribe(INFO, lambda _: None)
            port.subscribe(STATE, lambda _: None)
            port.spin(2)
            port.spin(2)
            local._send(port._socket, b"T" + COUNT_STRUCT.pack(0))
            soon(lambda: sim._host is None)
            with pytest.raises(AdapterError, match="disconnected"):
                port.spin(2)
        left.close()
        soon(lambda: not _wire.connected and len(sim._pool) == 0)


def test_slot_exhaustion_is_an_error_and_never_overwrites_a_live_image():
    pool = SharedImagePool(max_slots=1)
    try:
        entry = _entry("rgb8", 2, 1, _rgb(2, 1, 0))
        image = omob._image(entry, pool)
        before = _slot_bytes(pool, image)
        with pytest.raises(SharedImageError, match="no free shared image slot"):
            omob._image(_entry("rgb8", 2, 1, _rgb(2, 1, 1)), pool)
        assert _slot_bytes(pool, image) == before
        assert len(pool) == 1

        # A sent state pins the slot after the cache releases its own reference.
        pool.retain_send([image])
        pool.release_service(image)
        assert len(pool) == 1
        with pytest.raises(SharedImageError, match="no free shared image slot"):
            pool.write_array(np.zeros(2, dtype="<f4"))
        pool.return_sent(encode_return([image]))
        assert len(pool) == 0
        later = omob._image(_entry("rgb8", 2, 1, _rgb(2, 1, 2)), pool)
        assert (later.slot, later.token) != (image.slot, image.token)
        pool.release_service(later)
        assert len(pool) == 0
    finally:
        pool.close()


def test_untrusted_descriptors_and_returns_are_validated():
    pool = SharedImagePool()
    try:
        image = pool.write_array(np.array([0.0, 1.0], dtype="<f4"))
        pool.retain_send([image])
        invalid_pairs = [
            b"",
            COUNT_STRUCT.pack(0),
            COUNT_STRUCT.pack(1),
            COUNT_STRUCT.pack(1) + PAIR_STRUCT.pack(999, image.token),
            COUNT_STRUCT.pack(1) + PAIR_STRUCT.pack(image.slot, image.token + 1),
            COUNT_STRUCT.pack(2) + PAIR_STRUCT.pack(image.slot, image.token) * 2,
            COUNT_STRUCT.pack(1) + PAIR_STRUCT.pack(image.slot, image.token) + b"x",
        ]
        for payload in invalid_pairs:
            with pytest.raises(ValueError):
                pool.return_sent(payload)
        # None of the bad returns unpinned the slot.
        assert pool._slots[image.slot].sent_refs == 1
        pool.return_sent(encode_return([image]))
        pool.release_service(image)
        assert len(pool) == 0
    finally:
        pool.close()

    for bad in (
        None,
        SimpleNamespace(slot=0, token=1, nbytes=4),
        SharedImage(-1, 1, 4),
        SharedImage(0, 0, 4),
        SharedImage(0, 1, 0),
        SharedImage(0, 1, 3),
        SharedImage(0, 1, 4 * 1024 * 1024 * 1024),
        SharedImage(True, 1, 4),
        SharedImage(0, True, 4),
    ):
        with pytest.raises(ValueError):
            checked_image(bad)

    fd = _memfd_create("omo-test")
    try:
        good = encode_fd_entries([(1, 2, 8, fd)])
        assert decode_fd_entries(good) == [(1, 2, 8)]
        for bad in (
            b"",
            COUNT_STRUCT.pack(0),
            COUNT_STRUCT.pack(1),
            COUNT_STRUCT.pack(1) + struct.pack("<QQQ", 0, 0, 8),
            COUNT_STRUCT.pack(1) + struct.pack("<QQQ", 0, 1, 3),
            COUNT_STRUCT.pack(1) + struct.pack("<QQQ", 0, 1, 8) + b"x",
        ):
            with pytest.raises(ValueError):
                decode_fd_entries(bad)
    finally:
        os.close(fd)


def test_state_with_a_shared_descriptor_without_its_fd_is_refused():
    parent, child = socket.socketpair()
    state = replace(INITIAL, sensors={"cam": (SharedImage(0, 1, 4),)})
    with parent, closing(local.HostPort(child.detach(), 1)) as port:
        assert local._Inbox(parent).receive() == b"H"
        local._send(parent, local._pack(state))
        with pytest.raises(AdapterError, match="invalid sample"):
            port.spin(1)


def test_inbox_keeps_frame_order_and_fds_when_they_arrive_coalesced():
    left, right = socket.socketpair()
    with left, right:
        read_end, write_end = os.pipe()
        try:
            local._send(left, b"first")
            local._send_fds(left, b"S" + encode_fd_entries([(0, 1, 4, read_end)]), [read_end])
            local._send(left, b"last")
            inbox = local._Inbox(right, allow_fds=True)
            assert inbox.receive(1) == b"first"
            packet = inbox.receive(1)
            assert packet[:1] == b"S"
            assert decode_fd_entries(packet[1:]) == [(0, 1, 4)]
            [received_fd] = inbox.take_fds(1)
            try:
                os.write(write_end, b"ok")
                assert os.read(received_fd, 2) == b"ok"
            finally:
                os.close(received_fd)
            assert inbox.receive(1) == b"last"
        finally:
            os.close(read_end)
            os.close(write_end)


def test_unexpected_fds_on_a_channel_that_does_not_accept_them_are_refused():
    left, right = socket.socketpair()
    with left, right:
        read_end, write_end = os.pipe()
        try:
            local._send_fds(left, b"S" + encode_fd_entries([(0, 1, 4, write_end)]), [write_end])
            with pytest.raises(ValueError, match="unexpected shared descriptors"):
                local._Inbox(right, allow_fds=False).receive(1)
        finally:
            os.close(read_end)
            os.close(write_end)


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

        first = deliver(replace(INITIAL, sensors=_camera(2, 1, 0)))
        first_image = first.sensors["cam"][0]
        assert type(first_image) is SharedImage
        assert len(pool) == 1
        page.release_message(STATE, first)
        assert len(pool) == 1  # still the cached latest sample

        second = deliver(replace(INITIAL, generation=2, sensors=_camera(2, 1, 1)))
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


def test_non_linux_keeps_the_existing_byte_sensor_path(monkeypatch):
    monkeypatch.setattr(sys, "platform", "darwin")
    with _chain() as (sim, publish, _wire, _left):
        assert sim._pool is None
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(2, 1, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        assert type(sim.state.sensors["cam"][0]) is bytes
        assert sim.state.sensors["cam"][0] == _expected_rgb(2, 1, 0)
        with _controller(sim) as port:
            infos, states = [], []
            port.subscribe(INFO, infos.append)
            port.subscribe(STATE, states.append)
            port.spin(2)
            port.spin(2)
            assert states[0].sensors["cam"] == (_expected_rgb(2, 1, 0),)


@pytest.mark.skipif(sys.platform != "linux", reason="memfd is Linux-only")
def test_memfd_failure_is_explicit_and_never_falls_back_to_bytes(monkeypatch):
    import omo._shared_images as shared_images

    def fail(*_args, **_kwargs):
        raise SharedImageError("memfd unavailable")

    pool = SharedImagePool()
    monkeypatch.setattr(shared_images, "_memfd_create", fail)
    try:
        with pytest.raises(SharedImageError, match="memfd unavailable"):
            omob._image(_entry("rgb8", 2, 1, _rgb(2, 1, 0)), pool)
        assert len(pool) == 0
        with _chain() as (sim, publish, wire, _left):
            publish(INFO, transport.encode_info(BROWSER), keep=True)
            publish(STATE, replace(INITIAL, sensors=_camera(2, 1, 0)))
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


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_random_special_camera_state_through_the_service_matches_the_old_byte_path():
    rng = np.random.RandomState(11)
    width, height = 4, 3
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
    frames = omob.load()
    encoded = omob.OmobLink(frames).encode(STATE, state)
    old = omob.OmobLink(frames)
    arrived = []
    old.receive(bytearray(b"".join(encoded)), arrived)
    [old_state] = [message for topic, message, _ in arrived if topic == STATE]
    expected = old_state.sensors
    assert type(expected["cam"][0]) is bytes and type(expected["cam"][1]) is bytes

    with _chain() as (sim, publish, _wire, _left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, state)
        soon(lambda: sim.state is not None and sim.state.sensors)
        with _controller(sim) as port:
            port.subscribe(INFO, lambda _: None)
            states = []
            port.subscribe(STATE, states.append)
            port.spin(2)
            port.spin(2)
            assert len(states) == 1
            assert states[0].sensors == expected
            soon(lambda: _pending_sends(sim._pool) == 0)
            # Byte payloads of non-image and image sensors stayed in their original order.
            assert states[0].sensors["scan"] == (special,)
        _left.close()
        soon(lambda: not _wire.connected and len(sim._pool) == 0)


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_duplicate_heartbeat_is_suppressed_but_a_fault_is_still_sent_with_bytes():
    with _chain() as (sim, publish, _wire, _left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(2, 1, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        with _controller(sim) as port:
            port.subscribe(INFO, lambda _: None)
            states = []
            port.subscribe(STATE, states.append)
            port.spin(2)
            port.spin(2)
            assert len(states) == 1 and states[0].sensors["cam"] == (_expected_rgb(2, 1, 0),)
            soon(lambda: _pending_sends(sim._pool) == 0)

            # The same moment, even with its cached camera image, is not sent again.
            publish(STATE, INITIAL)
            # Changing physics without a step is a fault and must reach the host.
            publish(STATE, replace(INITIAL, qpos=(1.0,)))
            states.clear()
            port.spin(2)
            assert len(states) == 1
            assert not states[0].inputs[-1].valid
            assert states[0].sensors["cam"] == (_expected_rgb(2, 1, 0),)
            soon(lambda: _pending_sends(sim._pool) == 0)
            assert len(sim._pool) == 1
        _left.close()
        soon(lambda: not _wire.connected and len(sim._pool) == 0)


@pytest.mark.skipif(sys.platform != "linux", reason="shared image slots require Linux memfd")
def test_controller_that_disconnects_before_returning_releases_its_send_reference():
    with _chain() as (sim, publish, wire, left):
        publish(INFO, transport.encode_info(BROWSER), keep=True)
        publish(STATE, replace(INITIAL, sensors=_camera(2, 1, 0)))
        soon(lambda: sim.state is not None and sim.state.sensors)
        with sim.attach(sim.page.connection) as fd:
            sock = socket.socket(fileno=os.dup(fd))
            sock.settimeout(2)
            inbox = local._Inbox(sock, allow_fds=True)
            try:
                local._send(sock, b"H")
                assert inbox.receive(2) is not None  # INFO
                started = False
                while not started:
                    packet = inbox.receive(2)
                    assert packet is not None
                    started = packet[:1] != b"S"
                # No materialize and no return: the controller process vanished
                # while the service still pinned the state's shared slot.
            finally:
                inbox.discard_fds()
                sock.close()
        soon(lambda: sim._host is None)
        soon(lambda: _pending_sends(sim._pool) == 0)
        assert len(sim._pool) == 1  # the cached camera still owns its slot
        left.close()
        soon(lambda: not wire.connected and len(sim._pool) == 0)


def test_extra_descriptor_that_the_state_does_not_name_is_refused_and_closed():
    baseline = _open_fds()
    parent, child = socket.socketpair()
    fd = _memfd_create("omo-extra")
    with parent, child:
        try:
            os.ftruncate(fd, 4)
            port = local.HostPort(child.detach(), 2)
            with closing(port):
                assert local._Inbox(parent).receive() == b"H"
                local._send_fds(
                    parent, b"S" + encode_fd_entries([(7, 1, 4, fd)]), [fd])
                local._send(parent, local._pack(INITIAL))
                with pytest.raises(AdapterError, match="invalid sample"):
                    port.spin(2)
        finally:
            os.close(fd)
    assert _open_fds() == baseline


def test_two_descriptors_for_one_slot_must_agree_on_their_size():
    parent, child = socket.socketpair()
    fd = _memfd_create("omo-size")
    state = replace(INITIAL, sensors={
        "a": (SharedImage(0, 1, 4),),
        "b": (SharedImage(0, 1, 8),),
    })
    with parent, child:
        try:
            os.ftruncate(fd, 8)
            port = local.HostPort(child.detach(), 2)
            with closing(port):
                assert local._Inbox(parent).receive() == b"H"
                local._send_fds(
                    parent, b"S" + encode_fd_entries([(0, 1, 8, fd)]), [fd])
                local._send(parent, local._pack(state))
                with pytest.raises(AdapterError, match="invalid sample"):
                    port.spin(2)
        finally:
            os.close(fd)


@pytest.mark.skipif(sys.platform != "linux", reason="memfd is Linux-only")
def test_memfd_os_failure_is_reported_as_a_shared_image_error(monkeypatch):
    def fail(*_args, **_kwargs):
        raise OSError(24, "Too many open files")

    monkeypatch.setattr(os, "memfd_create", fail, raising=False)
    with pytest.raises(SharedImageError, match="cannot create a memfd"):
        _memfd_create("omo-test")
