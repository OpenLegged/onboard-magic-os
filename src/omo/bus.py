"""What a node needs from its middleware, and the simplest bus there is.

A bus carries text between named topics. The nodes in this package are
written against :class:`Bus` and nothing else, so they run unchanged on
:class:`MemoryBus` — one process, a clock that moves only when someone
spins — and on ROS 2, where ``omo.ros.bus`` is the same interface over
``rclpy``.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from typing import Protocol

#: The topics, and which way each one goes.
INFO = "info"  # adapter -> host: what the adapter is; kept for a host that joins late
STATE = "state"  # adapter -> host: once per control period
COMMAND = "command"  # host -> adapter: one frame
RECEIPT = "receipt"  # adapter -> host: one per command
RESET = "reset"  # host -> adapter
TOPICS = (INFO, STATE, COMMAND, RECEIPT, RESET)
#: Beside the chain, a page manages the device it is connected to: it asks,
#: and the device answers and then tells what happened.
MANAGE_REQUEST = "omo/manage/request"  # page -> device
MANAGE_REPLY = "omo/manage/reply"  # device -> page: one per request
MANAGE_EVENT = "omo/manage/event"  # device -> page
#: The page's robot is gone: its model unloaded, or the OMO switch turned off.
DETACH = "omo/sim/detach"  # page -> device


class Bus(Protocol):
    """``now`` is the clock every wait is measured on. ``keep`` asks a
    publisher that a subscriber joining later still get the message, and a
    subscriber that it get the last kept one. Nothing is delivered where it
    is published: a callback runs inside ``spin`` and must not spin itself.
    ``spin`` runs for at most ``seconds``; it may end sooner, once a callback
    ran. A message is text — unless the link it came over decodes, as the
    BotLab page's does (:mod:`omo.wire.omob`): a state and a receipt then
    arrive as the contract's own objects."""

    @property
    def now(self) -> float: ...

    def publish(self, topic: str, text: str, *, keep: bool = False) -> None: ...

    def subscribe(self, topic: str, callback: Callable[..., None], *, keep: bool = False) -> None: ...

    def every(self, period: float, callback: Callable[[], None]) -> None: ...

    def spin(self, seconds: float) -> None: ...


class MemoryBus:
    """A bus inside one process. Every message waits in one queue until a
    ``spin``, and time moves only when someone spins — so a node that waits
    is what makes the other side run, as with two nodes on ROS 2.
    :meth:`cut` models a peer that is gone."""

    def __init__(self) -> None:
        self._now = 0.0
        self._kept: dict[str, str] = {}
        self._subscribers: dict[str, list[Callable[[str], None]]] = {}
        self._queue: deque[tuple[Callable[[str], None], str]] = deque()
        self._timers: list[list] = []  # [period, callback, due]
        self._cut = False

    @property
    def now(self) -> float:
        return self._now

    def publish(self, topic: str, text: str, *, keep: bool = False) -> None:
        if self._cut:
            return
        if keep:
            self._kept[topic] = text
        for callback in self._subscribers.get(topic, ()):
            self._queue.append((callback, text))

    def subscribe(self, topic: str, callback: Callable[[str], None], *, keep: bool = False) -> None:
        self._subscribers.setdefault(topic, []).append(callback)
        if keep and topic in self._kept:
            callback(self._kept[topic])

    def every(self, period: float, callback: Callable[[], None]) -> None:
        if not period > 0:
            raise ValueError(f"the period must be positive, not {period!r}")
        self._timers.append([period, callback, self._now + period])

    def spin(self, seconds: float) -> None:
        """Hand over what is queued — and what handing it over queues — and
        run every timer due within ``seconds``."""
        if not seconds > 0:
            raise ValueError(f"seconds must be positive, not {seconds!r}")
        target = self._now + seconds
        while self._deliver() or self._fire(target):
            pass
        self._now = target

    def cut(self) -> None:
        """The peer is gone from here on: nothing published from now on is
        delivered and no timer fires. What was published before is still
        handed over, and time still passes for whoever is waiting on it."""
        self._cut = True
        self._timers.clear()

    def _deliver(self) -> bool:
        delivered = False
        while self._queue:
            callback, text = self._queue.popleft()
            callback(text)
            delivered = True
        return delivered

    def _fire(self, target: float) -> bool:
        timer = min(self._timers, key=lambda item: item[2], default=None)
        if timer is None or timer[2] > target:
            return False
        self._now = timer[2]
        timer[2] += timer[0]
        timer[1]()
        return True
