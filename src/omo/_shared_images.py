"""Fixed shared-image slots in one memfd arena, acknowledged in the page header."""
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

#: One slot for each live role plus one free for writing the next image:
#: the latest sample kept by the page link, the latest pending state awaiting
#: delivery, the delivered state held by the service, the image the controller
#: is reading until it acknowledges, and the free slot a new frame is written to.
SLOTS_PER_CHANNEL = 5
_ALIGN = 4
_MFD_FLAGS = 1 | 2  # MFD_CLOEXEC | MFD_ALLOW_SEALING
_F_ADD_SEALS, _F_SEAL_SHRINK = 1033, 2  # linux/fcntl.h; Python names them from 3.9
_MAX_U64 = (1 << 64) - 1
MAX_SLOT_BYTES = 512 * 1024 * 1024  # OMOB's 48 MiB limit is bytes on the wire
MAX_GROUP_OFFSET = 1 << 40
ACK_STRUCT = struct.Struct("<Q")
_ACK_UNPACK, _ACK_PACK = ACK_STRUCT.unpack_from, ACK_STRUCT.pack_into
_SCALE_255, _SCALE_65535 = np.float32(255), np.float32(65535)
HEADER_BYTES = ACK_STRUCT.size * SLOTS_PER_CHANNEL
GROUP_STRUCT = struct.Struct("<QQQ")  # group id, slot byte capacity, arena offset
ID_STRUCT = struct.Struct("<Q")       # group id: request / retirement
_BAD_IMAGE = "invalid shared image descriptor"
_BAD_GROUP = "invalid shared image group descriptor"
_BAD_ID = "invalid shared image group id"
class SharedImageError(OmoError):
    pass
@dataclass(frozen=True)
class SharedImage:
    slot: int
    seq: int
    nbytes: int
def _is_uint(value) -> bool:
    return type(value) is int and 0 <= value <= _MAX_U64
def checked_image(value) -> SharedImage:
    """Validate an untrusted slot descriptor from the local channel."""
    if type(value) is not SharedImage:
        raise ValueError(_BAD_IMAGE)
    slot, seq, nbytes = value.slot, value.seq, value.nbytes
    if (type(slot) is not int or type(seq) is not int or type(nbytes) is not int
            or slot < SLOTS_PER_CHANNEL or slot > _MAX_U64
            or seq <= 0 or seq > _MAX_U64
            or nbytes <= 0 or nbytes > MAX_SLOT_BYTES or nbytes % _ALIGN):
        raise ValueError(_BAD_IMAGE)
    return value
def _memfd_create(name: str) -> int:
    """Create a close-on-exec Linux memfd, with a libc fallback."""
    if sys.platform != "linux":
        raise SharedImageError("shared image slots require Linux memfd")
    create = getattr(os, "memfd_create", None)
    if create is not None:
        try:
            fd = create(name, _MFD_FLAGS)
        except OSError as error:
            raise SharedImageError(f"cannot create a memfd: {error}") from error
    else:
        try:
            call = ctypes.CDLL(ctypes.util.find_library("c") or None, use_errno=True).memfd_create
            call.argtypes, call.restype = [ctypes.c_char_p, ctypes.c_uint], ctypes.c_int
            fd = call(name.encode("ascii", "replace"), _MFD_FLAGS)
        except (OSError, AttributeError) as error:
            raise SharedImageError("this Linux Python cannot create a memfd") from error
        if fd < 0:
            raise SharedImageError(f"cannot create a memfd: {os.strerror(ctypes.get_errno())}")
    os.set_inheritable(fd, False)
    import fcntl  # POSIX only, like the memfd

    try:
        # The controller gets this fd: were it to shrink the file, the service would die of SIGBUS.
        fcntl.fcntl(fd, _F_ADD_SEALS, _F_SEAL_SHRINK)
    except OSError as error:
        os.close(fd)
        raise SharedImageError(f"cannot seal a memfd: {error}") from error
    return fd
class _Slot:
    __slots__ = ("seq", "service", "sends", "acked", "bad")
    def __init__(self):
        self.seq = self.service = self.sends = self.acked = 0
        self.bad = False
class _Group:
    def __init__(self, ident, key, size, offset, mapping, views):
        self.id, self.key, self.size = ident, key, size
        self.offset, self.mapping, self.views = offset, mapping, views
        self.slots = [_Slot() for _ in range(SLOTS_PER_CHANNEL)]
        self.next_seq = self.services = self.cursor = 0
class SharedImagePool:
    def __init__(self):
        self._lock = threading.Lock()
        self._groups, self._channels = {}, {}
        self._next_id = self._next_offset = 0
        self._closed, self._fd = [], None
        self._sensor_cache = (None, [])
    def __len__(self):
        with self._lock:
            return len(self._groups)
    def descriptors_for(self, sensors) -> list:
        """Descriptors of a state's sensor mapping, reused across its readers."""
        cached, images = self._sensor_cache
        if sensors is cached:
            return images
        images = descriptors(sensors) if sensors else []
        self._sensor_cache = (sensors, images)
        return images
    def clear_descriptors(self) -> None:
        self._sensor_cache = (None, [])
    def _close(self, group):
        if self._groups.get(group.id) is not group:
            return
        del self._groups[group.id]
        if self._channels.get(group.key) is group:
            del self._channels[group.key]
        self._closed.append(group.id)
        group.views, mapping, group.mapping = [], group.mapping, None
        if mapping is not None:
            mapping.close()
        if not self._groups and self._fd is not None:
            fd, self._fd = self._fd, None
            self._next_offset = 0
            os.close(fd)
    def _ack(self, group, index, slot):
        raw = _ACK_UNPACK(group.mapping, index * ACK_STRUCT.size)[0]
        if raw > slot.sends or raw < slot.acked:
            slot.bad = True
            raise SharedImageError("invalid shared image acknowledgement")
        slot.acked = raw
        return raw
    def _pending(self, group, index, slot):
        return slot.sends - self._ack(group, index, slot)
    def _maybe_free(self, group):
        if group.services:
            return
        for index, slot in enumerate(group.slots):
            if slot.service or slot.bad:
                return
            try:
                if self._pending(group, index, slot):
                    return
            except SharedImageError:
                return
        self._close(group)
    def _new_group(self, key, size):
        created = self._fd is None
        if created:
            self._fd = _memfd_create("omo-images")
        fd, offset = self._fd, self._next_offset
        length = HEADER_BYTES + size * SLOTS_PER_CHANNEL
        end = (offset + length + mmap.PAGESIZE - 1) // mmap.PAGESIZE * mmap.PAGESIZE
        mapping = None
        try:
            os.ftruncate(fd, end)
            mapping = mmap.mmap(fd, length, access=mmap.ACCESS_WRITE, offset=offset)
            np.frombuffer(mapping, dtype=np.uint8)[::mmap.PAGESIZE] = 0
            views = [np.ndarray((size // _ALIGN,), dtype="<f4", buffer=mapping,
                                offset=HEADER_BYTES + i * size)
                     for i in range(SLOTS_PER_CHANNEL)]
        except BaseException:
            if mapping is not None:
                mapping.close()
            if created:
                self._fd, self._next_offset = None, 0
                os.close(fd)
            raise
        self._next_offset, self._next_id = end, self._next_id + 1
        group = _Group(self._next_id, key, size, offset, mapping, views)
        old = self._channels.get(key)
        self._groups[group.id] = self._channels[key] = group
        if old is not None:
            self._maybe_free(old)
        return group
    def write_array(self, key, values, divisor=None, release=None) -> SharedImage:
        """Normalize values into a free slot of key's group and return its descriptor."""
        source = values
        if type(source) is not np.ndarray:
            source = np.asarray(source)
        if source.ndim != 1:
            source = source.reshape(-1)
        nbytes = int(source.size) * _ALIGN
        if not nbytes:
            raise ValueError("shared image has no values")
        if nbytes > MAX_SLOT_BYTES:
            raise SharedImageError("shared image exceeds the slot size limit")
        with self._lock:
            old = self._live(release) if release is not None else None
            if old is not None and old[1].service <= 0:
                raise SharedImageError("releasing an unknown shared image slot")
            group = self._channels.get(key)
            if group is None or group.size != nbytes:
                group = self._new_group(key, nbytes)
            slots, mapping = group.slots, group.mapping
            index = group.cursor
            for _ in range(SLOTS_PER_CHANNEL):
                slot = slots[index]
                if not slot.service and not slot.bad:
                    raw = _ACK_UNPACK(mapping, index * ACK_STRUCT.size)[0]
                    if raw > slot.sends or raw < slot.acked:
                        slot.bad = True
                    else:
                        slot.acked = raw
                        if raw == slot.sends:
                            break
                index = (index + 1) % SLOTS_PER_CHANNEL
            else:
                raise SharedImageError("no free shared image slot")
            target = group.views[index]
            try:
                if divisor is None:
                    np.copyto(target, source, casting="unsafe")
                else:
                    scale = (_SCALE_255 if divisor == 255 else
                             _SCALE_65535 if divisor == 65535 else np.float32(divisor))
                    np.divide(source, scale, out=target)
            except BaseException:
                self._maybe_free(group)
                raise
            seq = group.next_seq + 1
            group.next_seq = seq
            slot.seq, slot.service = seq, 1
            group.services += 1
            group.cursor = (index + 1) % SLOTS_PER_CHANNEL
            result = SharedImage(group.id * SLOTS_PER_CHANNEL + index, seq, nbytes)
            if old is not None:
                old_group, old_slot = old
                old_slot.service -= 1
                old_group.services -= 1
                if not old_group.services:
                    self._maybe_free(old_group)
            return result
    def _live(self, image):
        if type(image) is not SharedImage:
            checked_image(image)
        slot_id, seq, nbytes = image.slot, image.seq, image.nbytes
        if (type(slot_id) is not int or type(seq) is not int or type(nbytes) is not int
                or slot_id < SLOTS_PER_CHANNEL or slot_id > _MAX_U64
                or seq <= 0 or seq > _MAX_U64
                or nbytes <= 0 or nbytes > MAX_SLOT_BYTES or nbytes % _ALIGN):
            checked_image(image)
        group_id, index = divmod(slot_id, SLOTS_PER_CHANNEL)
        group = self._groups.get(group_id)
        slot = group.slots[index] if group is not None else None
        if slot is None or nbytes != group.size or slot.seq != seq or slot.bad:
            raise SharedImageError("stale shared image slot")
        if not slot.service:
            try:
                pending = self._pending(group, index, slot)
            except SharedImageError as error:
                raise SharedImageError("stale shared image slot") from error
            if not pending:
                raise SharedImageError("stale shared image slot")
        return group, slot
    def retain_service(self, image) -> None:
        with self._lock:
            group, slot = self._live(image)
            slot.service += 1
            group.services += 1
    def release_service(self, image) -> None:
        with self._lock:
            group, slot = self._live(image)
            if slot.service <= 0:
                raise SharedImageError("releasing an unknown shared image slot")
            slot.service -= 1
            group.services -= 1
            if not group.services:
                self._maybe_free(group)
    def retain_send(self, images) -> list:
        with self._lock:
            if len(images) == 1:
                _, slot = self._live(images[0])
                slot.sends += 1
                return [images[0]]
            images = list(dict.fromkeys(images))
            live = [self._live(image) for image in images]
            for _, slot in live:
                slot.sends += 1
            return images
    def undo_send(self, images) -> None:
        with self._lock:
            for group, slot in [self._live(image) for image in images]:
                if slot.sends <= slot.acked:
                    raise SharedImageError("undoing an unsent shared image slot")
                slot.sends -= 1
                self._maybe_free(group)
    def group_fds(self, group_id):
        with self._lock:
            group = self._groups.get(_check_id(group_id))
            if group is None or self._fd is None:
                raise SharedImageError("unknown shared image group")
            return group.id, group.size, group.offset, [os.dup(self._fd)]
    def retire_channels(self) -> None:
        with self._lock:
            self._sensor_cache = (None, [])
            self._channels.clear()
            for group in list(self._groups.values()):
                self._maybe_free(group)
    def drain_closed(self) -> list:
        with self._lock:
            for group in list(self._groups.values()):
                if self._groups.get(group.id) is group:
                    self._maybe_free(group)
            closed, self._closed = self._closed, []
            return closed
    def detach_controller(self) -> None:
        with self._lock:
            for group in list(self._groups.values()):
                for index, slot in enumerate(group.slots):
                    slot.sends = slot.acked = 0
                    slot.bad = False
                    _ACK_PACK(group.mapping, index * ACK_STRUCT.size, 0)
                self._maybe_free(group)
    def close(self) -> None:
        with self._lock:
            self._sensor_cache = (None, [])
            groups, self._groups, self._channels, self._closed = (
                list(self._groups.values()), {}, {}, [])
            for group in groups:
                group.views, mapping, group.mapping = [], group.mapping, None
                if mapping is not None:
                    mapping.close()
            fd, self._fd = self._fd, None
            self._next_offset = 0
            if fd is not None:
                os.close(fd)
def _check_group(group_id, nbytes, offset):
    if not (_is_uint(group_id) and group_id and _is_uint(nbytes)
            and 0 < nbytes <= MAX_SLOT_BYTES and not nbytes % _ALIGN
            and _is_uint(offset) and offset <= MAX_GROUP_OFFSET
            and not offset % mmap.PAGESIZE):
        raise ValueError(_BAD_GROUP)
def encode_group(group_id, nbytes, offset) -> bytes:
    _check_group(group_id, nbytes, offset)
    return GROUP_STRUCT.pack(group_id, nbytes, offset)
def decode_group(payload) -> tuple:
    if not isinstance(payload, (bytes, bytearray, memoryview)) or len(payload) != GROUP_STRUCT.size:
        raise ValueError(_BAD_GROUP)
    fields = GROUP_STRUCT.unpack(payload)
    _check_group(*fields)
    return fields
def _check_id(group_id):
    if not _is_uint(group_id) or not group_id:
        raise ValueError(_BAD_ID)
    return group_id
def encode_closed(group_id) -> bytes:
    return ID_STRUCT.pack(_check_id(group_id))
def decode_closed(payload) -> int:
    if not isinstance(payload, (bytes, bytearray, memoryview)) or len(payload) != ID_STRUCT.size:
        raise ValueError(_BAD_ID)
    (group_id,) = ID_STRUCT.unpack(payload)
    return _check_id(group_id)
encode_group_request, decode_group_request = encode_closed, decode_closed
def descriptors(sensors) -> list:
    """Every distinct shared descriptor named by a state's sensors, in order."""
    if not sensors:
        return []
    if len(sensors) == 1:
        slots = next(iter(sensors.values()))
        if len(slots) == 1 and type(slots[0]) is SharedImage:
            return [checked_image(slots[0])]
    found = {}
    for slots in sensors.values():
        for raw in slots:
            if type(raw) is SharedImage:
                checked_image(raw)
                found.setdefault((raw.slot, raw.seq), raw)
    return list(found.values())
