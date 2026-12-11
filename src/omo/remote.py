"""The adapter on the other side of a bus.

:class:`RemoteAdapter` is what :class:`omo.host.ControlHost` drives when the
adapter is not in its process — the MuJoCo adapter on another machine, or a
device adapter on a robot. It offers what :class:`omo.sim.SimAdapter` offers,
so the host does not change. Everything it knows about the adapter came over
the bus: the adapter's description once, then a state every control period
and a receipt for each command it sent.
"""

from __future__ import annotations

import dataclasses
from collections.abc import Callable, Mapping

from . import transport
from ._errors import AdapterError
from .bus import COMMAND, INFO, RECEIPT, RESET, STATE, Bus
from .contract import (
    CONTROL,
    FAULT,
    Actuation,
    AdapterInfo,
    CommandFrame,
    PeriodReport,
    Receipt,
    RobotState,
)

#: How far a wait looks ahead at a time, on the bus clock.
_STEP = 0.01


class RemoteAdapter:
    #: The project's physics is only a mirror of the state this adapter reports.
    remote = True

    def __init__(self, bus: Bus, *, timeout_s: float = 1.0):
        self._bus = bus
        self._timeout = float(timeout_s)
        if not self._timeout > 0:
            raise AdapterError(f"timeout_s must be positive, not {timeout_s!r}")
        self._info: AdapterInfo | None = None
        self._joint_of: dict[int, str] = {}
        self._state: RobotState | None = None
        self._receipt: Receipt | None = None
        self._in_flight: int | None = None  # the sequence of the command waiting for its receipt
        self._stray: Receipt | None = None  # the last receipt meanwhile that answered another command
        self._session: str | None = None
        self._arrivals = 0  # states received, readable or not
        self._seen = 0  # the ones the host already has
        self._last: RobotState  # the last state the host went by: what the next one must be after
        self._garbled = False  # one of them could not be read since the last tick
        bus.subscribe(INFO, self._on_info, keep=True)
        bus.subscribe(STATE, self._on_state)
        bus.subscribe(RECEIPT, self._on_receipt)
        self._await(
            lambda: self._info is not None and self._state is not None,
            "description and first state from the adapter",
        )
        self._last = self._state

    # -- what the adapter is ------------------------------------------------

    @property
    def target_id(self) -> str:
        return self._info.target_id

    @property
    def generation(self) -> int:
        """The generation of the latest state, as far as it could be read."""
        return self._state.generation

    @property
    def joints(self) -> tuple[str, ...]:
        return self._info.joints

    @property
    def actuation(self) -> Mapping[str, Actuation]:
        return self._info.actuation

    @property
    def session(self) -> str | None:
        """The session this host bound, as far as it knows."""
        return self._session

    @property
    def time(self) -> float:
        return self._state.stamp

    @property
    def status(self) -> str:
        return self._state.status

    @property
    def reason(self) -> str | None:
        return self._state.reason

    def joint_of(self, actuator: int) -> str | None:
        return self._joint_of.get(actuator)

    # -- state, commands, periods -------------------------------------------

    def state(self) -> RobotState:
        """The latest state as it arrived. Nothing is read again."""
        if self._state is None:
            raise AdapterError("no state from the adapter yet")
        return self._state

    def command(self, frame: CommandFrame) -> Receipt:
        """Send one frame and wait for its receipt. An adapter that does not
        answer in time is reported as one that refused: the host stops
        either way. A receipt is the answer only when it names this frame's
        sequence: one that names another command — a frame the transport
        delivered twice, refused the second time — is set aside, and the wait
        goes on."""
        if not isinstance(frame, CommandFrame):
            return Receipt(False, None, "frame: not a CommandFrame", self.time)
        self._seen = self._arrivals
        self._last = self._state
        self._receipt = None
        self._stray = None
        self._in_flight = frame.sequence
        self._bus.publish(COMMAND, transport.encode_frame(frame))
        answered = self._await(
            lambda: self._receipt is not None, f"a receipt for command {frame.sequence}", required=False
        )
        self._in_flight = None
        if not answered:
            said = "" if self._stray is None else f"; the last one answered command {self._stray.sequence}"
            self._receipt = Receipt(
                False, frame.sequence,
                f"no receipt from the adapter within {self._timeout:g} s{said}", self.time,
            )
        if self._receipt.accepted and frame.kind == CONTROL:
            self._session = frame.session
        return self._receipt

    def advance(self) -> PeriodReport | None:
        """Wait for the state after the last one — after it by the adapter's
        own count, not merely the next to arrive: an adapter that waits for
        its first frame sends the same state again every period
        (:class:`omo.sim.node.SimNode`), and over a transport nothing orders
        such a state against the receipt, so it can be the next to arrive.
        ``None`` when none came in time: to the host, a silent adapter. A
        state since the last call that could not be read is reported as a
        fault on the adapter's side: nothing is computed from it and nothing
        waits for a better one."""
        last = self._last
        if not self._await(
            lambda: self._arrivals > self._seen
            and (self._garbled or not _same_moment(last, self._state)),
            "the next state from the adapter",
            required=False,
        ):
            return None
        self._seen = self._arrivals
        self._last = state = self._state
        if self._garbled:
            self._garbled = False
            return PeriodReport(state.sequence, state.stamp, FAULT, "a state it sent is not readable")
        return PeriodReport(state.sequence, state.stamp, state.status, state.reason)

    def release(self) -> None:
        """Forget the session here. The stop frame sent before it ended the
        command on the adapter; the session stays bound there until the next
        reset, which is how every run opens."""
        self._session = None

    def reset(self) -> int:
        """Start a new generation on the adapter and follow it there. The
        physics is the adapter's to restore."""
        before = self.generation
        self._bus.publish(RESET, transport.encode_reset(before))
        self._await(
            lambda: self._state.generation > before,
            f"generation {before + 1} from the adapter after the reset",
        )
        self._session = None
        self._seen = self._arrivals
        self._last = self._state
        self._garbled = False
        return self._state.generation

    # -- internals ----------------------------------------------------------

    def _await(self, done: Callable[[], bool], what: str, *, required: bool = True) -> bool:
        """Spin until ``done`` holds or the timeout passes. A required wait
        raises; an optional one returns ``False``."""
        limit = self._bus.now + self._timeout
        while not done():
            if self._bus.now >= limit:
                if required:
                    raise AdapterError(f"no {what} within {self._timeout:g} s")
                return False
            self._bus.spin(_STEP)
        return True

    def _on_info(self, text: str) -> None:
        info = transport.decode_info(text)
        self._info = info
        self._joint_of = {entry.actuator: name for name, entry in info.actuation.items()}

    def _on_state(self, text: str) -> None:
        state = transport.decode_state(text)
        if _unreadable(state):
            self._garbled = True
            if self._state is not None:
                # what could not be read does not replace what was known: a
                # stop frame sent next must still name the adapter's generation
                state = dataclasses.replace(
                    state, generation=self._state.generation, stamp=self._state.stamp
                )
        self._state = state
        self._arrivals += 1

    def _on_receipt(self, text: str) -> None:
        receipt = transport.decode_receipt(text)
        receipt = receipt or Receipt(
            False, None, "the receipt from the adapter is not understood", self.time
        )
        if (
            self._in_flight is not None
            and receipt.sequence is not None
            and receipt.sequence != self._in_flight
        ):
            self._stray = receipt
            return
        self._receipt = receipt


def _same_moment(last: RobotState, now: RobotState) -> bool:
    """Whether two states tell of one control period on the adapter: a state
    is after another when its generation, its period or its clock moved."""
    return (now.generation, now.sequence, now.stamp) == (
        last.generation, last.sequence, last.stamp,
    )


def _unreadable(state: RobotState) -> bool:
    return any(item.name == transport.UNREADABLE and not item.valid for item in state.inputs)
