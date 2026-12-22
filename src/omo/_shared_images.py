"""Shared image slots between the local simulation service and its controller.

On Linux the service decodes camera frames straight into a memfd-backed slot.
The state sent over the private socket only describes the slot; its descriptor
is passed with ``SCM_RIGHTS`` and the controller reads the pixels through a
read-only mapping. The controller copies each slot into ordinary bytes at the
receiving boundary, then returns the slot: no mapping survives into a control
step or into an observation buffer.

A slot is reused only after neither the service nor the controller references
it.  The service keeps a reference while the slot holds a channel's latest
image (and while its current state still names it); a state sent to the
controller holds another until the controller returns it.  Running out of
slots is an error, never an overwrite or a dropped frame.
"""

from __future__ import annotations

import ctypes
import ctypes.util
import mmap
import os
import struct
import sys
import threading
from dataclasses import dataclass

import numpy as np

from ._errors import OmoError

#: A slot entry in the service -> controller descriptor packet: slot id, token,
#: and the capacity of the mapping in bytes.
SLOT_STRUCT = struct.Struct("<QQQ")
#: A return entry: slot id and token.
PAIR_STRUCT = struct.Struct("<QQ")
COUNT_STRUCT = struct.Struct("!I")
#: A return packet lists at most this many slots.
MAX_RETURN_SLOTS = 256
#: A single image slot cannot be larger than this; the OMOB frame limit is 48 MiB
#: and an image is carried as float32, with decoded JPEGs perhaps larger still.
MAX_SLOT_BYTES = 512 * 1024 * 1024
#: Slots are four-byte float cells.
_ALIGN = 4


class SharedImageError(OmoError):
    """A shared image slot could not be allocated, written or used safely."""


@dataclass(frozen=True)
class SharedImage:
    """A reference to one image in shared memory.

    ``nbytes`` is the exact image payload length; the slot's mapping may be
    larger after a camera sends a smaller frame into a slot it already owns.
    """

    slot: int
    token: int
    nbytes: int


def _is_uint(value) -> bool:
    return type(value) is int and value >= 0


def checked_image(value) -> SharedImage:
    """Validate an untrusted descriptor read from the local channel."""
    if type(value) is not SharedImage:
        raise ValueError("shared image descriptor has the wrong type")
    if not (_is_uint(value.slot) and _is_uint(value.token) and _is_uint(value.nbytes)):
        raise ValueError("shared image descriptor has invalid fields")
    if value.token == 0 or value.nbytes <= 0 or value.nbytes % _ALIGN:
        raise ValueError("shared image descriptor has an invalid size or token")
    if value.nbytes > MAX_SLOT_BYTES or value.slot > 0xFFFFFFFFFFFFFFFF:
        raise ValueError("shared image descriptor is out of range")
    return value


_libc = None
_libc_checked = False


def _memfd_create(name: str) -> int:
    """Create a close-on-exec memfd on Linux, without requiring os.memfd_create.

    Some statically-built Python interpreters (including the board's) expose
    socket.sendmsg but not os.memfd_create; libc still provides the syscall.
    Any failure is an error: the caller must not silently fall back to copying
    image bytes on Linux.
    """
    global _libc, _libc_checked
    if sys.platform != "linux":
        raise SharedImageError("shared image slots require Linux memfd")
    create = getattr(os, "memfd_create", None)
    if create is not None:
        flags = getattr(os, "MFD_CLOEXEC", 1)
        try:
            try:
                return create(name, flags)
            except TypeError:  # very old signature without flags
                return create(name)
        except OSError as error:
            raise SharedImageError(f"cannot create a memfd: {error}") from error
    if not _libc_checked:
        _libc_checked = True
        try:
            libc_name = ctypes.util.find_library("c")
            candidate = ctypes.CDLL(libc_name, use_errno=True) if libc_name else ctypes.CDLL(None, use_errno=True)
            function = candidate.memfd_create
            function.argtypes = [ctypes.c_char_p, ctypes.c_uint]
            function.restype = ctypes.c_int
            _libc = function
        except (OSError, AttributeError):
            _libc = None
    if _libc is None:
        raise SharedImageError("this Linux Python cannot create a memfd")
    fd = _libc(name.encode("ascii", "replace"), 1)  # MFD_CLOEXEC
    if fd < 0:
        error = ctypes.get_errno()
        raise SharedImageError(f"cannot create a memfd: {os.strerror(error)}")
    os.set_inheritable(fd, False)
    return fd


class _Slot:
    __slots__ = ("slot", "token", "fd", "size", "mapping", "service_refs", "sent_refs")

    def __init__(self, slot, token, fd, size):
        self.slot = slot
        self.token = token
        self.fd = fd
        self.size = size
        self.mapping = mmap.mmap(fd, size, access=mmap.ACCESS_WRITE)
        self.service_refs = 0
        self.sent_refs = 0

    def close(self):
        mapping, self.mapping = self.mapping, None
        fd, self.fd = self.fd, -1
        error = None
        try:
            if mapping is not None:
                mapping.close()
        except BufferError as caught:
            # A numpy view still alive would pin the mapping; dropping it is a
            # bug, so let it fail rather than hide a stale reference, but the
            # descriptor is always released.
            error = caught
        finally:
            if fd >= 0:
                os.close(fd)
        if error is not None:
            raise error


class SharedImagePool:
    """The service-side owner of shared image slots and their lifetimes."""

    def __init__(self, *, max_slots: int = 16):
        if type(max_slots) is not int or max_slots <= 0:
            raise ValueError(f"max_slots must be a positive integer, not {max_slots!r}")
        self.max_slots = max_slots
        self._lock = threading.RLock()
        self._slots = {}
        self._next_token = 0

    def __len__(self):
        with self._lock:
            return len(self._slots)

    def _free_slot_id(self):
        slot = 0
        while slot in self._slots:
            slot += 1
        return slot

    def _new_slot(self, nbytes):
        if len(self._slots) >= self.max_slots:
            raise SharedImageError(
                f"no free shared image slot ({len(self._slots)} of {self.max_slots} are in use)"
            )
        fd = _memfd_create("omo-image")
        try:
            os.ftruncate(fd, nbytes)
            self._next_token += 1
            slot = _Slot(self._free_slot_id(), self._next_token, fd, nbytes)
        except BaseException:
            try:
                os.close(fd)
            except OSError:
                pass
            raise
        self._slots[slot.slot] = slot
        return slot

    def _maybe_free(self, slot):
        if slot.service_refs == 0 and slot.sent_refs == 0:
            del self._slots[slot.slot]
            slot.close()

    def write_array(self, values, divisor=None) -> SharedImage:
        """Normalize ``values`` into a new slot, exactly as the bytes path did.

        ``divisor`` is 255 for rgb8/jpeg and 65535 for depth16; ``None`` copies
        float values directly.  The write happens into the shared mapping, not
        into an intermediate bytes object.
        """
        source = np.asarray(values)
        count = int(source.size)
        if count <= 0:
            raise ValueError("shared image has no values")
        nbytes = count * _ALIGN
        if nbytes > MAX_SLOT_BYTES:
            raise SharedImageError("shared image exceeds the slot size limit")
        with self._lock:
            slot = self._new_slot(nbytes)
            slot.service_refs += 1
            target = flat = None
            try:
                target = np.ndarray((count,), dtype="<f4", buffer=slot.mapping)
                flat = source.reshape(-1)
                if divisor is None:
                    np.copyto(target, flat, casting="unsafe")
                else:
                    np.divide(flat, np.float32(divisor), out=target, casting="unsafe")
            except BaseException:
                target = flat = None
                slot.service_refs -= 1
                self._maybe_free(slot)
                raise
            target = flat = None
            return SharedImage(slot.slot, slot.token, nbytes)

    def retain_service(self, image) -> None:
        image = checked_image(image)
        with self._lock:
            slot = self._slots.get(image.slot)
            if slot is None or slot.token != image.token:
                raise SharedImageError("stale shared image slot")
            if image.nbytes > slot.size:
                raise SharedImageError("shared image descriptor exceeds its slot")
            slot.service_refs += 1

    def release_service(self, image) -> None:
        image = checked_image(image)
        with self._lock:
            slot = self._slots.get(image.slot)
            if slot is None or slot.token != image.token or slot.service_refs <= 0:
                raise SharedImageError("releasing an unknown shared image slot")
            slot.service_refs -= 1
            self._maybe_free(slot)

    def retain_send(self, images) -> list:
        """Pin unique descriptors in one state and return their fd entries.

        Entries are ``(slot, token, capacity, fd)``; the send ref keeps each
        slot and its fd alive until the controller returns it (or detaches).
        """
        unique = []
        seen = set()
        with self._lock:
            parsed = []
            for raw in images:
                image = checked_image(raw)
                key = (image.slot, image.token)
                if key in seen:
                    continue
                seen.add(key)
                slot = self._slots.get(image.slot)
                if slot is None or slot.token != image.token:
                    raise SharedImageError("stale shared image slot")
                if image.nbytes > slot.size:
                    raise SharedImageError("shared image descriptor exceeds its slot")
                parsed.append((slot, image))
            for slot, _image in parsed:
                slot.sent_refs += 1
            for slot, _image in parsed:
                unique.append((slot.slot, slot.token, slot.size, slot.fd))
        return unique

    def undo_sent(self, entries) -> None:
        """Undo :meth:`retain_send` when the state never left this process."""
        with self._lock:
            for slot_id, token, _capacity, _fd in entries:
                slot = self._slots.get(slot_id)
                if slot is None or slot.token != token or slot.sent_refs <= 0:
                    raise SharedImageError("undoing an unknown shared image send")
                slot.sent_refs -= 1
                self._maybe_free(slot)

    def return_sent(self, payload: bytes) -> None:
        """Validate and apply the controller's return message for one state."""
        if not isinstance(payload, (bytes, bytearray, memoryview)):
            raise ValueError("invalid shared image return")
        payload = bytes(payload)
        if len(payload) < COUNT_STRUCT.size:
            raise ValueError("invalid shared image return")
        (count,) = COUNT_STRUCT.unpack_from(payload, 0)
        if count == 0 or count > MAX_RETURN_SLOTS or count > self.max_slots:
            raise ValueError("invalid shared image return")
        expected = COUNT_STRUCT.size + count * PAIR_STRUCT.size
        if len(payload) != expected:
            raise ValueError("invalid shared image return")
        pairs = []
        seen = set()
        offset = COUNT_STRUCT.size
        for _ in range(count):
            slot_id, token = PAIR_STRUCT.unpack_from(payload, offset)
            offset += PAIR_STRUCT.size
            key = (slot_id, token)
            if key in seen:
                raise ValueError("duplicate shared image return")
            seen.add(key)
            slot = self._slots.get(slot_id)
            if slot is None or slot.token != token or slot.sent_refs <= 0:
                raise ValueError("shared image return names an unknown slot")
            pairs.append(slot)
        for slot in pairs:
            slot.sent_refs -= 1
            self._maybe_free(slot)

    def detach_controller(self) -> None:
        """Forget every state reference held by a gone controller."""
        with self._lock:
            for slot in list(self._slots.values()):
                slot.sent_refs = 0
                self._maybe_free(slot)

    def close(self) -> None:
        with self._lock:
            slots = list(self._slots.values())
            self._slots.clear()
            for slot in slots:
                slot.close()


def encode_fd_entries(entries) -> bytes:
    """Encode ``(slot, token, capacity, fd)`` entries; fds travel out of band."""
    if not entries or len(entries) > MAX_RETURN_SLOTS:
        raise ValueError("invalid shared image descriptor count")
    parts = [COUNT_STRUCT.pack(len(entries))]
    for slot, token, capacity, _ in entries:
        if (not _is_uint(slot) or not _is_uint(token) or token == 0
                or not _is_uint(capacity) or capacity <= 0 or capacity % _ALIGN
                or capacity > MAX_SLOT_BYTES):
            raise ValueError("invalid shared image descriptor")
        parts.append(SLOT_STRUCT.pack(slot, token, capacity))
    return b"".join(parts)


def decode_fd_entries(payload: bytes) -> list:
    """Parse and validate a descriptor packet (without its leading type byte)."""
    if not isinstance(payload, (bytes, bytearray, memoryview)):
        raise ValueError("invalid shared image descriptor packet")
    payload = bytes(payload)
    if len(payload) < COUNT_STRUCT.size:
        raise ValueError("invalid shared image descriptor packet")
    (count,) = COUNT_STRUCT.unpack_from(payload, 0)
    if count == 0 or count > MAX_RETURN_SLOTS:
        raise ValueError("invalid shared image descriptor count")
    if len(payload) != COUNT_STRUCT.size + count * SLOT_STRUCT.size:
        raise ValueError("invalid shared image descriptor packet")
    entries = []
    seen = set()
    offset = COUNT_STRUCT.size
    for _ in range(count):
        slot, token, capacity = SLOT_STRUCT.unpack_from(payload, offset)
        offset += SLOT_STRUCT.size
        if (token == 0 or capacity <= 0 or capacity % _ALIGN
                or capacity > MAX_SLOT_BYTES or (slot, token) in seen
                or slot > 0xFFFFFFFFFFFFFFFF):
            raise ValueError("invalid shared image descriptor")
        seen.add((slot, token))
        entries.append((slot, token, capacity))
    return entries


def encode_return(images) -> bytes:
    pairs = []
    seen = set()
    for image in images:
        image = checked_image(image)
        key = (image.slot, image.token)
        if key not in seen:
            seen.add(key)
            pairs.append(key)
    if not pairs or len(pairs) > MAX_RETURN_SLOTS:
        raise ValueError("invalid shared image return")
    return COUNT_STRUCT.pack(len(pairs)) + b"".join(PAIR_STRUCT.pack(*pair) for pair in pairs)


def descriptors(sensors) -> list:
    """Every distinct shared descriptor named by a state's sensor mapping, in order."""
    found = []
    seen = set()
    if not sensors:
        return found
    for slots in sensors.values():
        for raw in slots:
            if type(raw) is SharedImage:
                image = checked_image(raw)
                key = (image.slot, image.token)
                if key not in seen:
                    seen.add(key)
                    found.append(image)
    return found
