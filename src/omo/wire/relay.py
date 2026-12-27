"""Between two buses: the host on one, the adapter on the other. On a board
that is ROS 2 on the host's side and a byte stream to the simulated robot on
the user's computer on the adapter's."""

from __future__ import annotations

import threading

from .. import transport
from ..bus import COMMAND, INFO, RECEIPT, RESET, STATE, Bus

#: How long a side gets to end after the other one did.
_ENDING = 5.0


class Relay:
    """It carries each message as it was and decides nothing: what the
    adapter says goes to the host, what the host says goes to the adapter.
    The adapter's description is kept on the host's side, as it was on the
    adapter's, so a host that joins late is told what it is driving."""

    def __init__(self, local: Bus, remote: Bus):
        self._sides = (local, remote)
        self._failure: Exception | None = None
        for topic in (COMMAND, RESET):
            local.subscribe(topic, _carry(remote, topic))
        for topic in (INFO, STATE, RECEIPT):
            remote.subscribe(topic, _carry(local, topic, keep=topic == INFO))

    def spin_forever(self) -> None:
        """Spin both buses, each in its own thread, until one of them ends.
        The other is closed and this returns — with the error the first one
        ended in, if it ended in one."""
        ended = threading.Event()
        threads = [
            threading.Thread(target=self._spin, args=(bus, ended), daemon=True)
            for bus in self._sides
        ]
        for thread in threads:
            thread.start()
        try:
            ended.wait()
        finally:
            # An interrupt while waiting must still stop both buses and wait
            # for their threads to leave before the caller tears a node down:
            # destroying an rclpy node while its executor is still spinning in
            # the other thread aborts the process on Humble (2026-12-12).
            for bus in self._sides:
                close = getattr(bus, "close", None)
                if close is not None:
                    close()
            for thread in threads:
                thread.join(_ENDING)
        if self._failure is not None:
            raise self._failure

    def _spin(self, bus: Bus, ended: threading.Event) -> None:
        try:
            bus.spin_forever()
        except Exception as error:
            self._failure = error
        finally:
            ended.set()


def _carry(to: Bus, topic: str, *, keep: bool = False):
    return lambda message: to.publish(topic, _text(topic, message), keep=keep)


def _text(topic: str, message) -> str:
    """A message as the bus it goes to carries it. On the page's wire the
    data plane arrives decoded, as the contract's own object; the host's ROS
    bus wants the JSON wire's text of it."""
    if isinstance(message, str):
        return message
    if topic == STATE:
        return transport.encode_state(message)
    if topic == INFO:
        return transport.encode_info(message)
    return transport.encode_receipt(message)
