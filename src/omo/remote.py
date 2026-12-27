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
import math
from collections.abc import Callable, Mapping

from . import transport
from ._errors import AdapterError
from .bus import COMMAND, INFO, RECEIPT, RESET, STATE, Bus
from .contract import (
    ACTIVE,
    CONTROL,
    FAULT,
    IDLE,
    PROTOCOL,
    SIMULATION_INPUTS,
    STOP,
    Actuation,
    AdapterInfo,
    CommandFrame,
    InputStatus,
    PeriodReport,
    Receipt,
    RobotState,
)

#: How far a wait looks ahead at a time, on the bus clock.
_STEP = 0.01
_MIN_WAIT = 0.0002

#: Realtime: how often the target in effect goes out, as a robot's motors are sent theirs.
COMMAND_HZ = 200


class ResetRequested(Exception):
    """A managed HIL host can discard the pending physics step and reset."""

    def __init__(self, confirm: Callable[[], None]):
        self.confirm = confirm


class RemoteAdapter:
    #: The host consumes the received state without advancing its local physics.
    remote = True

    def __init__(self, bus: Bus, *, timeout_s: float = 1.0):
        self._bus = bus
        self._timeout = float(timeout_s)
        if not math.isfinite(self._timeout) or not self._timeout > 0:
            raise AdapterError(f"timeout_s must be positive, not {timeout_s!r}")
        self._info: AdapterInfo | None = None
        self._joint_of: dict[int, str] = {}
        self._state: RobotState | None = None
        self._receipt: Receipt | None = None
        self._in_flight: CommandFrame | None = None
        self._step: CommandFrame | None = None  # the single web control awaiting physics
        self._paused_at: float | None = None
        self._sent_at = 0.0
        self.receipt_ms: float | None = None
        self._interrupted = False
        self._stray: Receipt | None = None  # the last receipt meanwhile that answered another command
        self._session: str | None = None
        self._reset_to: int | None = None
        self._error: str | None = None
        self._received_at = bus.now
        self._arrivals = 0  # states received, readable or not
        self._seen = 0  # the ones the host already has
        self._last: RobotState  # the last state the host went by: what the next one must be after
        self._realtime = False
        self._unanswered: dict[tuple, tuple[CommandFrame, float]] = {}
        self._repeats = 0  # how often one control is sent again until the next
        self._repeat: tuple[CommandFrame, float, int] | None = None  # the control, when it is due, how often still
        self.sequence = 0  # realtime: the last control sequence sent, repeats included
        # A bus to an endpoint in this process carries a command as it is (omo.local).
        self._encode_command = getattr(bus, "encode_command", transport.encode_frame)
        bus.subscribe(INFO, self._on_info, keep=True)
        bus.subscribe(STATE, self._on_state)
        bus.subscribe(RECEIPT, self._on_receipt)
        self._await(
            lambda: self._info is not None and self._state is not None,
            "description and first state from the adapter",
        )
        self._last = self._state
        if self._info.target_id != self._state.target_id:
            raise AdapterError("the description and first state name different targets")
        self._realtime = self._info.offers_realtime

    @property
    def info(self) -> AdapterInfo:
        return self._info

    @property
    def realtime(self) -> bool:
        """Whether the adapter and this host run on the realtime clock."""
        return self._realtime

    def repeat(self, control_hz: float) -> None:
        """Realtime: send each control again every ``1 / COMMAND_HZ`` until the next one.

        Only while this host waits for a state, on its own thread: a controller that hangs
        repeats nothing. A repeat keeps its control's expiry, so it cannot outlive it either."""
        self._repeats = max(0, math.ceil(COMMAND_HZ / control_hz) - 1) if self._realtime else 0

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
        error = self._error
        if not error and self._bus.now - self._received_at > self._timeout:
            error = "the state expired"
        if error:
            return dataclasses.replace(
                self._state, status=FAULT, reason=error,
                inputs=(*self._state.inputs, InputStatus(transport.UNREADABLE, False)),
            )
        return self._state

    def request_interrupt(self) -> None:
        """Defer SIGINT until outside a bus callback or transport critical section."""
        self._interrupted = True

    def _checkpoint(self) -> None:
        if self._interrupted and not (self._in_flight and self._in_flight.kind == STOP):
            self._interrupted = False
            raise KeyboardInterrupt

    def command(self, frame: CommandFrame, *, telemetry=None) -> Receipt:
        """Send one frame and wait for its receipt. An adapter that does not
        answer in time is reported as one that refused: the host stops
        either way. Only a receipt for this target, generation, session,
        operation and sequence can acknowledge the frame."""
        if not isinstance(frame, CommandFrame):
            return Receipt(False, None, "frame: not a CommandFrame", self.time)
        if self._realtime and frame.kind != STOP:
            return self._command_realtime(frame, telemetry)
        self._repeat = None
        if (self._in_flight or self._step) and frame.kind != STOP:
            raise AdapterError("previous command still pending")
        self._seen = self._arrivals
        self._last = self._state
        self._receipt = None
        self._stray = None
        if frame.kind == CONTROL and (
            self._error or self._bus.now - self._received_at > self._timeout
        ):
            return Receipt(False, frame.sequence, self._error or "the state expired", self.time)
        if frame.kind == CONTROL and self.info.web_hil:
            if frame.sequence != self._last.sequence + 1:
                return Receipt(False, frame.sequence, "expected the next simulation control", self.time)
            self._step = frame
        else:
            self._step = None
        self._in_flight = frame
        try:
            text = self._encode_command(frame, telemetry=telemetry)
            self._checkpoint()
            self._sent_at = self._bus.now
            self._bus.publish(COMMAND, text)
            answered = self._await(
                lambda: self._receipt is not None, f"a receipt for command {frame.sequence}",
                required=False, deadline=self._sent_at + self._timeout,
            )
        finally:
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

    def _command_realtime(self, frame: CommandFrame, telemetry=None) -> Receipt:
        """Publish a realtime control and return as sent. Its receipt is checked
        when it arrives; a refusal is the error the next wait stops the run for."""
        if frame.kind == CONTROL and (
            self._error or self._bus.now - self._received_at > self._timeout
        ):
            return Receipt(False, frame.sequence, self._error or "the state expired", self.time)
        self._seen = self._arrivals
        self._last = self._state
        self._stray = None
        self._send_realtime(frame, telemetry)
        self._repeat = (frame, self._bus.now + 1 / COMMAND_HZ, self._repeats) if self._repeats else None
        return Receipt(True, frame.sequence, None, self.time, frame.target_id,
                       frame.generation, frame.session, frame.kind)

    def _send_realtime(self, frame: CommandFrame, telemetry=None) -> None:
        sent_at = self._bus.now
        key = (frame.session, frame.generation, frame.sequence)
        self._unanswered[key] = (frame, sent_at)
        if frame.kind == CONTROL:
            self._session = frame.session
        try:
            text = self._encode_command(frame, telemetry=telemetry)
            self._checkpoint()
            self._bus.publish(COMMAND, text)
        except BaseException:
            self._unanswered.pop(key, None)
            raise
        self.sequence = frame.sequence

    def _until_repeat(self) -> float:
        """Send the control in effect again when it is due. Returns how long until the next time."""
        if self._repeat is None:
            return _STEP
        frame, due, left = self._repeat
        wait = due - self._bus.now
        if wait > 0:
            return wait
        again = dataclasses.replace(frame, sequence=self.sequence + 1)
        # The grid stays the first send's: a late repeat does not push the ones after it.
        due += 1 / COMMAND_HZ
        self._repeat = (frame, due, left - 1) if left > 1 else None
        self._send_realtime(again)
        return max(0.0, due - self._bus.now) or _MIN_WAIT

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
        self._paused_at = None
        if not self._await(
            lambda: self._error is not None or (
                self._arrivals > self._seen and not _same_moment(last, self._state)
            ),
            "the next state from the adapter",
            required=False, allow_pause=self._step is not None or self._realtime,
        ):
            return None
        self._step = None
        self._seen = self._arrivals
        self._last = state = self._state
        if self._error:
            return PeriodReport(state.sequence, state.stamp, FAULT, self._error)
        return PeriodReport(state.sequence, state.stamp, state.status, state.reason)

    def release(self) -> None:
        """Forget the session here. The stop frame sent before it ended the
        command on the adapter; the session stays bound there until the next
        reset, which is how every run opens."""
        self._session = None

    def reset(self, *, project=None) -> int:
        """Start a new generation on the adapter and follow it there. The
        physics is the adapter's to restore."""
        before = self.generation
        self._reset_to = before + 1
        self._repeat = None
        self.sequence = 0
        self._step = None
        self._error = None
        self._unanswered.clear()
        self._paused_at = None
        self._receipt = None
        self._stray = None
        try:
            self._bus.publish(RESET, transport.encode_reset(before, project=project))
            self._await(
                lambda: self._error is not None or self._state.generation == before + 1,
                f"generation {before + 1} from the adapter after the reset",
            )
            if self._error:
                raise AdapterError(self._error)
        finally:
            self._reset_to = None
        self._session = None
        self.receipt_ms = None
        self._seen = self._arrivals
        self._last = self._state
        return self._state.generation

    # -- internals ----------------------------------------------------------

    def _await(self, done: Callable[[], bool], what: str, *, required: bool = True,
               deadline: float | None = None, allow_pause: bool = False) -> bool:
        """Spin until ``done`` holds or the timeout passes. A required wait
        raises; an optional one returns ``False``."""
        limit = self._bus.now + self._timeout if deadline is None else deadline
        while not done():
            self._checkpoint()
            # Only interrupt a web physics wait, after the CONTROL receipt.
            # Never interrupt a STOP, a project reset or a real adapter.
            if allow_pause and (confirm := getattr(self._bus, "reset_requested", None)):
                raise ResetRequested(confirm)
            # A pause renews only the pending web physics wait. Receipts, STOP,
            # real devices and the age of the measured state keep their deadlines.
            if allow_pause and self._paused_at is not None and self._paused_at <= limit:
                limit = self._paused_at + self._timeout
                self._paused_at = None
            remaining = limit - self._bus.now
            if remaining <= 0:
                if required:
                    raise AdapterError(f"no {what} within {self._timeout:g} s")
                return False
            repeat = self._until_repeat() if self._realtime and allow_pause and not self._error else _STEP
            self._bus.spin(min(remaining, _STEP, repeat))
        return True

    def _on_info(self, text: str | AdapterInfo) -> None:
        try:
            info = text if isinstance(text, AdapterInfo) else transport.decode_info(text)
            if not info.web_hil and info.protocol != PROTOCOL:
                raise AdapterError("adapter protocol v2 required for session-bound receipts")
        except AdapterError as error:
            if self._info is None:
                raise
            self._error = str(error)
            return
        if self._info is not None and self._info != info:
            self._error = "the adapter description changed during this session"
            return
        self._info = info
        self._joint_of = {entry.actuator: name for name, entry in info.actuation.items()}

    def _on_state(self, text: str | RobotState) -> None:
        state = text if isinstance(text, RobotState) else transport.decode_state(text)
        if self._error:
            return
        if _unreadable(state):
            self._error = "a state it sent is not readable"
        elif self._info is not None and state.target_id != self.target_id:
            self._error = "the state names a different target"
        elif self._reset_to is not None:
            if state.generation < self._reset_to:
                return  # queued before the reset took effect
            if (state.generation != self._reset_to or state.session is not None
                    or state.status != IDLE or state.sequence != 0):
                self._error = "the adapter did not enter the requested idle generation"
        elif self._state is not None:
            before = self._state
            # In lockstep, the new state may precede its receipt.
            session = self._in_flight.session if self._in_flight else self._session
            idle_before_command = (
                self._realtime and state.session is None and state.status == IDLE
                and before.session is None
            )
            if state.generation != before.generation:
                self._error = "unexpected generation change without a reset"
            elif session is None and before.session is None and state.session is not None:
                self._error = "unexpected session before the first command"
            elif session and state.session != session and not idle_before_command and not (
                state.session is None and state.status == IDLE and (
                    self._session is None or (self._step and before.session is None and _same_moment(before, state))
                )
            ):
                self._error = "state belongs to another session"
            elif state.sequence == before.sequence and state.stamp == before.stamp:
                # Heartbeats may repeat a sample. Never replace its measurements
                # or refresh its age with another copy of that period.
                if any(not item.valid for item in state.inputs):
                    self._error = "invalid input on a repeated state"
                elif state.status == FAULT:
                    self._error = state.reason or "adapter reported a fault"
                elif self._realtime and (
                        state.paused and state.status == ACTIVE and state.session is not None
                        and (state.session == self._session
                             or any(frame.session == state.session for frame, _ in self._unanswered.values()))):
                    self._paused_at = self._bus.now
                elif (state.paused and self._step is not None and state.status == ACTIVE
                      and state.session == self._step.session
                      and state.sequence + 1 == self._step.sequence):
                    self._paused_at = self._bus.now
                return
            elif state.sequence <= before.sequence or state.stamp <= before.stamp:
                self._error = "state sequence or timestamp did not advance"
            elif (not self._realtime and self._info is not None and self.info.web_hil
                  and not self.info.matches_step(before, state, self._step)):
                self._error = state.reason or "simulation did not advance one period for the control"
        if self._error:
            if self._state is None:
                raise AdapterError(self._error)
            return
        if self._state is None or not _same_moment(self._state, state):
            self._received_at = self._bus.now
        self._state = state
        self._arrivals += 1
        if (self._realtime and state.last_applied_command_seq is not None
                and state.session is not None and self._unanswered):
            self._acknowledge_through(state.session, state.generation, state.last_applied_command_seq)

    def _acknowledge_through(self, session: str, generation: int, sequence: int) -> None:
        """Clear unanswered realtime controls already applied in a STATE frame and update RTT."""
        acked = [
            (key, entry) for key, entry in self._unanswered.items()
            if key[0] == session and key[1] == generation and key[2] <= sequence
        ]
        if not acked:
            return
        latest_seq = -1
        latest_sent = 0.0
        for key, (frame, sent_at) in acked:
            del self._unanswered[key]
            if frame.kind == CONTROL:
                self._session = frame.session
            if key[2] > latest_seq:
                latest_seq = key[2]
                latest_sent = sent_at
        if latest_seq >= 0:
            self.receipt_ms = (self._bus.now - latest_sent) * 1000

    def _on_receipt(self, text: str | Receipt) -> None:
        if self._realtime:
            self._on_realtime_receipt(text)
            return
        if self._in_flight is None or self._receipt is not None:
            return
        receipt = text if isinstance(text, Receipt) else transport.decode_receipt(text)
        if receipt is None:
            return
        if (not receipt.answers(self._in_flight) or receipt.stamp < self._last.stamp
                or (self._step is not None and receipt.stamp != self._last.stamp)):
            self._stray = receipt
            return
        self._receipt = receipt
        self.receipt_ms = (self._bus.now - self._sent_at) * 1000

    def _on_realtime_receipt(self, text: str | Receipt) -> None:
        receipt = text if isinstance(text, Receipt) else transport.decode_receipt(text)
        if receipt is None:
            return
        flight = self._in_flight
        if (flight is not None and self._receipt is None and receipt.answers(flight)
                and receipt.stamp >= self._last.stamp):
            self._receipt = receipt
            self.receipt_ms = (self._bus.now - self._sent_at) * 1000
            return
        key = (receipt.session, receipt.generation, receipt.sequence)
        entry = self._unanswered.get(key)
        if entry is None:
            self._stray = receipt
            return
        frame, sent_at = entry
        if not receipt.answers(frame):
            self._stray = receipt
            return
        del self._unanswered[key]
        self.receipt_ms = (self._bus.now - sent_at) * 1000
        if receipt.accepted:
            if frame.kind == CONTROL:
                self._session = frame.session
        elif not self._error:
            self._error = f"command {frame.sequence} was refused: {receipt.reason}"


def _same_moment(last: RobotState, now: RobotState) -> bool:
    """Whether two states tell of one control period on the adapter: a state
    is after another when its generation, its period or its clock moved."""
    return (now.sequence == last.sequence and now.generation == last.generation
            and now.stamp == last.stamp)


def _unreadable(state: RobotState) -> bool:
    if state.inputs is SIMULATION_INPUTS:
        return False
    return any(item.name == transport.UNREADABLE and not item.valid for item in state.inputs)
