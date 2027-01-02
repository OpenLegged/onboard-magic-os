"""Generic BotLab simulation endpoint, shared by the PC and ROS 2 services.

The browser owns the model and its physics clock. Only the five OMO topics
cross this boundary. Neither transport needs a hardware profile.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, replace

from . import transport
from ._errors import AdapterError
from .bus import COMMAND, DETACH, INFO, RECEIPT, RESET, STATE
from .contract import (
    ACTIVE,
    FAULT,
    IDLE,
    SIMULATION_INPUTS,
    STOP,
    CommandFrame,
    Gate,
    InputStatus,
    Receipt,
    RobotState,
)
from .contract import check_frame as validate
from .manage import Refused
from .wire.bus import FrameTooLarge
from .wire.omob import PendingState

#: Most controls that may wait for their receipts at once in realtime.
MAX_UNANSWERED_COMMANDS = 16


@dataclass(frozen=True)
class _Meta:
    """The fixed fields of the latest state seen this round, kept after its
    frame and images are released so the next state can be checked against it."""

    target_id: str
    generation: int  # as the page counts it, before offset translation
    sequence: int
    stamp: float
    status: str
    paused: bool
    reason: str | None
    session: str | None
    last_applied: int | None
    grid: int  # index on the round's t0 + k*T grid


class WebSimulation:
    def __init__(self, bus, page, *, timeout: float = 5.0):
        self.bus, self.page = bus, page
        self._lock = threading.RLock()
        self.timeout = timeout
        self._defer_delivery = False
        self._link = -1
        self._epoch = 0
        self._offset = 0
        self._command_count = 0  # Survives resets within a page connection.
        self._latest = None
        self._timing = None
        self._clear("waiting for a simulation model")
        page.subscribe(INFO, self._describe)
        page.subscribe(STATE, self._observe)
        page.subscribe(RECEIPT, self._receipt)
        page.subscribe(DETACH, self._detach)
        if bus is not None:
            bus.subscribe(COMMAND, self._command)
            bus.subscribe(RESET, self._reset)

    def _emit(self, topic, value, *, original=None):
        """ROS subscribers can skip samples. Publish self-contained values."""
        if topic == STATE:
            text = original if original is not None else transport.encode_state(value)
        elif topic == INFO:
            text = transport.encode_info(value)
        else:
            text = transport.encode_receipt(value)
        self.bus.publish(topic, text, keep=topic == INFO)

    def _set_page_realtime(self, enabled: bool) -> None:
        setter = getattr(self.page, "set_realtime", None)
        if setter is not None:
            setter(enabled)

    def set_timing(self, timing):
        with self._lock:
            self._timing = timing

    def _step_record(self):
        """The host's numbers for a control that carries no telemetry: where the
        host is in this process and tells the page only now and then; nothing
        where the telemetry is all there is."""
        return None

    def timing_snapshot(self):
        # A slow publication must not hold up a stop request for diagnostics.
        if not self._lock.acquire(blocking=False):
            return None
        try:
            if self._timing is not None:
                return self._timing.snapshot(time.monotonic())
        finally:
            self._lock.release()

    def _clear(self, reason):
        if self._timing is not None:
            self._timing.interrupt("detached" if reason else "reset")
        self._drop_latest()
        self.info = self.state = self._pending = None
        self._session = None
        self._stop = None
        self._confirmed = False
        self._last: CommandFrame | None = None
        self._seen = 0.0
        self._sent_at = 0.0
        self._reason = reason
        # Realtime round: the clock only ever comes from a reset and takes
        # effect on the page's new description or first state.
        self._clock = None
        self._pending_clock = None
        self._pending_sensors: frozenset[str] = frozenset()
        self._pending_reset = False
        self._pending_generation = None
        self._latest = None  # latest state read at its fixed meta, waiting for delivery
        self._latest_immediate = False  # latest is a pause, heartbeat or content fault
        self._meta = None  # fixed fields of the latest state seen this round
        self._trusted_stamp = None
        self._origin = None  # the initial state's stamp
        self._due_k = 0  # grid index of the next state to deliver
        self._skipped = 0
        self._busy = False
        self._max_applied = None
        self._max_sent = None
        self._unanswered = {}
        self._set_page_realtime(False)

    @property
    def skipped_states(self) -> int:
        """Control periods skipped because the controller was slow in realtime."""
        return self._skipped

    def _drop_latest(self) -> None:
        self._latest = None
        self._latest_immediate = False

    def _forget_disconnected_clock(self) -> None:
        if (self._clock is not None or self._pending_reset) and (
                not self.page.connected or self._link != self.page.connection):
            self._drop_latest()
            self._meta = None
            self._clock = None
            self._pending_clock = None
            self._pending_reset = False
            self._pending_generation = None
            self._set_page_realtime(False)

    def export(self) -> dict:
        """What another process needs to stand in for this endpoint as it is:
        the page's description and last state, the clock's offset, and the
        gate's bookkeeping. ``_seen`` is the reader's own clock and is not
        carried: :meth:`restore` stamps it again."""
        with self._lock:
            latest = self._latest
            if isinstance(latest, PendingState):
                try:
                    latest = latest.decode()  # a lazy state cannot enter the hand-back pickle
                except (AdapterError, ValueError):
                    latest = None  # it was never delivered; its content is checked on delivery
            meta = self._meta
            if meta is not None:
                meta = {"target_id": meta.target_id, "generation": meta.generation,
                        "sequence": meta.sequence, "stamp": meta.stamp, "status": meta.status,
                        "paused": meta.paused, "reason": meta.reason, "session": meta.session,
                        "last_applied": meta.last_applied, "grid": meta.grid}
            return {
                "info": self.info, "state": self.state, "link": self._link, "epoch": self._epoch,
                "offset": self._offset, "commands": self._command_count, "session": self._session,
                "stop": self._stop, "confirmed": self._confirmed, "last": self._last, "reason": self._reason,
                "pending": self._pending, "sent_at": self._sent_at,
                "clock": self._clock, "pending_clock": self._pending_clock,
                "pending_reset": self._pending_reset, "pending_generation": self._pending_generation,
                "latest": latest, "latest_immediate": self._latest_immediate,
                "meta": meta, "trusted_stamp": self._trusted_stamp,
                "origin": self._origin, "due_k": self._due_k, "skipped": self._skipped,
                "busy": self._busy, "max_applied": self._max_applied, "max_sent": self._max_sent,
                "unanswered": self._unanswered,
            }

    def restore(self, record: dict) -> None:
        """Take over from the process that exported ``record``, as it stood."""
        with self._lock:
            self.info, self.state = record["info"], record["state"]
            self._link, self._epoch, self._offset = record["link"], record["epoch"], record["offset"]
            self._command_count = record["commands"]
            self._session, self._stop, self._confirmed = record["session"], record["stop"], record["confirmed"]
            self._last, self._reason, self._pending, self._sent_at = (
                record["last"], record["reason"], record["pending"], record["sent_at"])
            self._clock = record["clock"]
            self._pending_clock = record["pending_clock"]
            self._pending_reset = record["pending_reset"]
            self._pending_generation = record["pending_generation"]
            self._latest = record["latest"]
            self._latest_immediate = record["latest_immediate"]
            meta = record["meta"]
            self._meta = _Meta(**meta) if meta is not None else None
            self._trusted_stamp = record["trusted_stamp"]
            self._origin = record["origin"]
            self._due_k = record["due_k"]
            self._skipped = record["skipped"]
            self._busy = record["busy"]
            self._max_applied = record["max_applied"]
            self._max_sent = record["max_sent"]
            self._unanswered = dict(record["unanswered"])
            self._set_page_realtime(self._clock is not None)
            self._seen = time.monotonic()

    def announce(self) -> None:
        """Tell a host that joins now what the adapter is and where it is, as
        the page's own frames would have."""
        with self._lock:
            info, state = self.info, self.state
        if info is not None:
            self._emit(INFO, info)
        if state is not None:
            self._publish_state()

    def _detach(self, _):
        with self._lock:
            self._clear("the page unloaded its model")

    def _connected(self):
        return self.page.connected and self._link == self.page.connection

    def _issue(self):
        """Check readiness under the simulation lock without building a UI report."""
        self._forget_disconnected_clock()
        if not self._connected():
            return "waiting for the simulation connection"
        if self._stop and not self._confirmed:
            return "simulation stop unconfirmed"
        if self.state is None:
            return self._reason or "waiting for the initial state"
        if time.monotonic() - self._seen > self.timeout:
            return "simulation samples have expired"
        return self._reason

    def status(self):
        with self._lock:
            issue = self._issue()
            info = self.info
            return {
                "ready": issue is None, "reason": issue,
                "target": info.target_id if info else None,
                "joints": list(info.joints) if info else [],
                "modes": list(info.modes) if info else [],
                "control_period": info.control_period if info else None,
                "timestep": info.timestep if info else None,
                "generation": self.state.generation if self.state else None,
            }

    def check_ready(self):
        status = self.status()
        if not status["ready"]:
            raise Refused(status["reason"])

    def idle_marker(self):
        """Compare before launch and after exit to prove no command reached the page."""
        with self._lock:
            if (self._issue() is None and self.state.status == IDLE
                    and self._session is None and self._pending is None
                    and not self._unanswered):
                return self._link, self._command_count
            return None

    def _describe(self, text):
        with self._lock:
            if self._connected() and self._stop and not self._confirmed:
                return
            pending_reset, pending_clock, pending_sensors = (
                self._pending_reset, self._pending_clock, self._pending_sensors,
            )
            self._link = self.page.connection
            self._clear(None)
            try:
                info = transport.decode_info(text)
                if not info.web_hil:
                    raise AdapterError("web simulation requires protocol 3, update the BotLab page")
            except AdapterError as error:
                self._reason = str(error)
                return
            self.info = info
            if pending_reset and pending_sensors:
                self._pending_sensors = pending_sensors
            if (pending_reset and isinstance(pending_clock, dict)
                    and pending_clock.get("mode") == "realtime" and info.offers_realtime):
                self._clock = dict(pending_clock)
                self._set_page_realtime(True)
            self._emit(INFO, info)

    def _observe(self, text):
        """A state off the page link: its JSON text, or — on BotLab's wire —
        the state itself (or a lazily read PendingState in realtime)."""
        with self._lock:
            info = self.info
            if info is None or not self._connected():
                return
            if self._pending_reset and type(text) not in (RobotState, PendingState):
                if isinstance(text, str):
                    try:
                        text = transport.decode_state(text)
                    except (AdapterError, ValueError):
                        pass
                else:
                    return
            if self._pending_reset:
                self._maybe_start_pending_round(text)
            if self._pending_reset:
                # A state queued before the reset took effect belongs to the
                # old generation; never let it start or fault the new round.
                return
            if self._clock is None:
                if isinstance(text, PendingState):
                    text = text.decode()
                elif not isinstance(text, (str, RobotState)):
                    # A realtime link closed before its round took effect: read it whole.
                    text = text.decode()
                self._observe_lockstep(text)
                return
            self._observe_realtime(text)

    def _maybe_start_pending_round(self, text) -> None:
        """A page that follows a reset with a state and no new description."""
        if not self._pending_reset or type(text) not in (RobotState, PendingState):
            return
        if text.status != IDLE or text.sequence != 0 or text.session is not None:
            return
        if self._pending_generation is not None and text.generation <= self._pending_generation:
            return
        info, clock = self.info, self._pending_clock
        if info is None:
            return
        self._clear(None)
        self.info = info
        if (isinstance(clock, dict) and clock.get("mode") == "realtime"
                and info.offers_realtime):
            self._clock = dict(clock)
            self._set_page_realtime(True)

    @staticmethod
    def _state_meta(value):
        return _Meta(value.target_id, value.generation, value.sequence, value.stamp,
                     value.status, value.paused, value.reason, value.session,
                     value.last_applied_command_seq, 0)

    def _grid(self, stamp: float) -> int:
        """The control-period grid point ``t0 + k*T`` a state stamp belongs to."""
        if self._origin is None:
            return 0
        period = self.info.control_period
        ratio = (stamp - self._origin) / period
        nearest = round(ratio)
        if math.isclose(ratio, nearest, rel_tol=1e-6, abs_tol=1e-9):
            return int(nearest)
        return math.floor(ratio)

    def _observe_realtime(self, text):
        info = self.info
        if type(text) is str:
            try:
                text = transport.decode_state(text)
            except (AdapterError, ValueError):
                return
        if type(text) not in (RobotState, PendingState):
            return
        meta = self._state_meta(text)
        if meta.target_id != info.target_id:
            return
        if self._meta is None:
            if meta.status != IDLE or meta.sequence != 0 or meta.session is not None:
                self._reason = "expected an idle initial simulation state"
                return
            self._offset = max(0, self._epoch + 1 - meta.generation)
            self._origin = meta.stamp
            grid = 0
        else:
            previous = self._meta
            problem = self._realtime_meta_problem(previous, meta)
            if problem is not None:
                self._fail_realtime(problem)
                return
            if meta.sequence == previous.sequence and meta.stamp == previous.stamp:
                grid = previous.grid
            else:
                grid = self._grid(meta.stamp)
        meta = replace(meta, grid=grid)
        if meta.last_applied is not None:
            if self._max_sent is None or meta.last_applied > self._max_sent:
                self._fail_realtime("simulation applied a command that was not sent")
                return
            if self._max_applied is not None and meta.last_applied < self._max_applied:
                self._fail_realtime(
                    "simulation last applied command sequence went backwards")
                return
        if self._meta is not None:
            previous = self._meta
            if meta.generation != previous.generation:
                self._fail_realtime("unexpected generation change without a reset")
                return
            if ((previous.session is not None and meta.session != previous.session)
                    or (meta.session is not None and self._session is not None
                        and meta.session != self._session)):
                self._fail_realtime("state belongs to another session")
                return
        if meta.last_applied is not None and (
                self._max_applied is None or meta.last_applied > self._max_applied):
            self._max_applied = meta.last_applied
            if self._unanswered:
                now = time.monotonic()
                acked = [
                    (key, frame) for key, frame in self._unanswered.items()
                    if key[2] <= meta.last_applied
                ]
                for key, frame in acked:
                    del self._unanswered[key]
                    if self._timing is not None:
                        self._timing.receipt(True, now, sequence=frame.sequence)
        self._meta = meta
        self._seen = time.monotonic()
        self._trusted_stamp = meta.stamp
        self._reason = None
        immediate = meta.status != ACTIVE or meta.paused
        if type(text) is RobotState and self._content_reason(text, self.state) is not None:
            immediate = True
        self._drop_latest()
        self._latest = text
        self._latest_immediate = immediate
        self._deliver_if_due()

    def _realtime_meta_problem(self, previous, meta):
        if meta.generation != previous.generation:
            return "unexpected generation change without a reset"
        if previous.session is not None and meta.session != previous.session:
            return "state belongs to another session"
        if meta.sequence == previous.sequence and meta.stamp == previous.stamp:
            return None  # a heartbeat or a status transition at the same sample
        if meta.sequence != previous.sequence + 1:
            return "simulation state sequence did not advance by one"
        clock = self._clock or {}
        rate = clock.get("state_rate_hz")
        if not isinstance(rate, (int, float)) or isinstance(rate, bool) or not rate > 0:
            return "the realtime state rate is not positive"
        period = 1.0 / rate
        if not math.isclose(meta.stamp - previous.stamp, period, rel_tol=1e-6):
            return "simulation did not advance one period for the control"
        return None

    def _fail_realtime(self, reason):
        self._drop_latest()
        self._reason = reason
        if self._timing is not None:
            self._timing.interrupt("fault")
        previous = self.state
        if previous is None:
            return
        self.state = replace(previous, inputs=(InputStatus(transport.UNREADABLE, False),))
        self._publish_state()

    def _content_reason(self, state, previous):
        reason = None
        complete = state.inputs is SIMULATION_INPUTS
        if not complete:
            names = [item.name for item in state.inputs]
            complete = ("simulation" in names and len(set(names)) == len(names)
                        and all(item.valid for item in state.inputs))
        if (state.joints or state.imu is not None or not complete
                or state.qpos is None or state.qvel is None):
            reason = "incomplete simulation sample"
        elif len(state.qpos) > self.info.dimensions["nq"] or len(state.qvel) > self.info.dimensions["nv"]:
            reason = "simulation coordinates exceed scene dimensions"
        elif state.sim_data and any(
                len(state.sim_data[name]) != self.info.dimensions["nu"]
                for name in ("ctrl", "actuator_force", "actuator_length", "actuator_velocity")
                if name in state.sim_data):
            reason = "simulation actuator buffers do not match the adapter"
        elif (previous is not None and state.sequence == previous.sequence
              and state.stamp == previous.stamp and state.status == ACTIVE and not state.paused
              and previous.status == ACTIVE and not previous.paused
              and (state.qpos, state.qvel, state.joints, state.imu, state.sim_data, state.sensors)
              != (previous.qpos, previous.qvel, previous.joints, previous.imu,
                  previous.sim_data, previous.sensors)):
            reason = "simulation sample changed without a step"
        return reason

    def _deliver_realtime(self, value, meta):
        expected_sensors = self._pending_sensors
        if expected_sensors:
            self._pending_sensors = frozenset()
            if isinstance(value, PendingState):
                value.await_sensors(expected_sensors)
        if isinstance(value, PendingState):
            try:
                state = value.decode()
            except (AdapterError, ValueError) as error:
                self._fail_realtime(str(error))
                return
        else:
            state = value
        previous = self.state
        reason = self._content_reason(state, previous)
        if reason is not None:
            state = replace(state, inputs=(*state.inputs, InputStatus(transport.UNREADABLE, False)))
        generation = meta.generation + self._offset
        self._epoch = generation
        if state.generation != generation:
            state = replace(state, generation=generation)
        self._reason = reason
        self.state = state
        if self._origin is None:
            self._origin = meta.stamp
        if meta.grid >= self._due_k:
            self._skipped += meta.grid - self._due_k
            self._due_k = meta.grid + 1
        # The controller answers a new sample with a command, and only that. A pause or a
        # heartbeat repeats the last sample: waiting for its answer would never end.
        if previous is None or (previous.sequence, previous.stamp) != (state.sequence, state.stamp):
            self._busy = True
        self._publish_state()
        if self._timing is not None:
            if self._reason or self.state.status == FAULT:
                self._timing.interrupt("fault")
            else:
                advanced = previous is None or (previous.sequence, previous.stamp) != (state.sequence, state.stamp)
                # ``_seen`` is when the page's state arrived, not when it was delivered.
                self._timing.observe(self.state, self._seen, advanced=advanced, realtime=True)

    def _deliver_if_due(self):
        if (self._defer_delivery or self._clock is None
                or self._latest is None or self._meta is None):
            return
        if not self._latest_immediate and (
                self._busy or self._meta.grid < self._due_k):
            return
        value, self._latest = self._latest, None
        self._latest_immediate = False
        self._deliver_realtime(value, self._meta)

    def _observe_lockstep(self, text):
        with self._lock:
            info = self.info
            if info is None or not self._connected():
                return
            previous = self.state
            base = previous
            if previous and self._offset:
                base = replace(previous, generation=previous.generation - self._offset)
            state = text if isinstance(text, RobotState) else transport.decode_state(text, previous=base)
            if state.target_id != info.target_id:
                return
            if previous is None:
                if state.session is not None or state.status != IDLE or state.sequence != 0:
                    self._reason = "expected an idle initial simulation state"
                    return
                # A fresh browser may start counting again from generation 1.
                self._offset = max(0, self._epoch + 1 - state.generation)
            elif (state.generation + self._offset != previous.generation
                  or (state.session != self._session and state.session is not None)
                  or (previous.session is not None and state.session is None)):
                return
            elif ((state.sequence, state.stamp) != (previous.sequence, previous.stamp)
                  and not info.matches_step(previous, state, self._last)):
                # Report the fault without advancing the trusted clock used for STOP.
                self._reason = state.reason or "simulation did not advance one period for the control"
                self.state = replace(previous, inputs=(InputStatus(transport.UNREADABLE, False),))
                if self._timing is not None:
                    self._timing.interrupt("fault")
                self._publish_state()
                return
            # An invalid input must reach a running host, never masquerade as
            # the previous good sample. Block new starts until it is valid.
            self._reason = None
            complete = state.inputs is SIMULATION_INPUTS
            if not complete:
                names = [item.name for item in state.inputs]
                complete = ("simulation" in names and len(set(names)) == len(names)
                            and all(item.valid for item in state.inputs))
            if (state.joints or state.imu is not None
                    or not complete
                    or state.qpos is None or state.qvel is None):
                self._reason = "incomplete simulation sample"
            elif len(state.qpos) > info.dimensions["nq"] or len(state.qvel) > info.dimensions["nv"]:
                self._reason = "simulation coordinates exceed scene dimensions"
            elif state.sim_data and any(
                    len(state.sim_data[name]) != info.dimensions["nu"]
                    for name in ("ctrl", "actuator_force", "actuator_length", "actuator_velocity")
                    if name in state.sim_data):
                self._reason = "simulation actuator buffers do not match the adapter"
            elif previous is not None and state.sequence == previous.sequence:
                # A heartbeat can report a stop, but cannot rewrite physics.
                if (state.qpos, state.qvel, state.joints, state.imu, state.sim_data, state.sensors) != (
                        previous.qpos, previous.qvel, previous.joints, previous.imu, previous.sim_data,
                        previous.sensors):
                    self._reason = "simulation sample changed without a step"
                elif any(not item.valid for item in previous.inputs):
                    self._reason = "a fresh simulation sample is required"
            if self._reason:
                state = replace(state, inputs=(*state.inputs, InputStatus(transport.UNREADABLE, False)))
            generation = state.generation + self._offset
            self._epoch = generation
            self.state = replace(state, generation=generation) if self._offset else state
            self._seen = time.monotonic()
            # Resolve references here, ahead of any lossy ROS publication. A state that came as
            # text can go on as it came when nothing in it was resolved.
            rewrite = self._offset or self._reason or state.sensors or state.parameters
            self._publish_state(text if isinstance(text, str) and not rewrite else None)
            if self._timing is not None:
                if self._reason or self.state.status == FAULT:
                    self._timing.interrupt("fault")
                else:
                    advanced = previous is None or previous.sequence != state.sequence
                    self._timing.observe(self.state, self._seen, advanced=advanced)

    def _publish_state(self, original=None):
        try:
            self._emit(STATE, self.state, original=original)
        except FrameTooLarge as error:
            # Resolved slots can exceed the limit even when the page frame fits.
            # Replace the cached sample with a fault, keeping the clock for STOP.
            state = self.state
            self._reason = f"simulation state too large: {error}"
            self.state = RobotState(
                state.target_id, state.generation, state.sequence, state.stamp, FAULT,
                (), (InputStatus(transport.UNREADABLE, False),),
                reason=self._reason, session=state.session,
            )
            self._emit(STATE, self.state)

    def _command(self, text):
        with self._lock:
            state, info = self.state, self.info
            realtime = self._clock is not None
            direct = isinstance(text, transport.RelayCommand)  # from a host in this process
            frame, telemetry, reusable = ((text.frame, text.telemetry, True) if direct
                                          else transport.decode_relay_command(text))
            if not isinstance(frame, CommandFrame) or state is None or not self._connected():
                return
            last_sequence = self._last.sequence if self._last else (0 if realtime else -1)
            now = (self._trusted_stamp if self._trusted_stamp is not None else state.stamp
                   ) if realtime else state.stamp
            gate = Gate(info.target_id, state.generation, info.modes, {},
                        self._session, last_sequence, info.dimensions)
            reason = validate(frame, gate, now=now)
            if frame.kind != STOP:
                reason = reason or self._issue()
                if self._stop:
                    reason = reason or "reset required after stop"
                elif realtime:
                    if len(self._unanswered) >= MAX_UNANSWERED_COMMANDS:
                        reason = reason or "too many unanswered commands"
                    elif frame.sequence != last_sequence + 1:
                        reason = reason or "expected the next simulation control"
                elif self._pending:
                    reason = reason or "previous command still pending"
                elif frame.sequence != state.sequence + 1:
                    reason = reason or "expected the next simulation control"
            elif self._stop and frame != self._stop:
                reason = reason or "another stop is already bound to this generation"
            if reason:
                denied = Receipt(False, frame.sequence, reason, now, frame.target_id,
                                 frame.generation, frame.session, frame.kind)
                self._emit(RECEIPT, denied)
                return
            outgoing = replace(frame, generation=frame.generation - self._offset) if self._offset else frame
            if not direct and (self._offset or not reusable):
                text = transport.encode_frame(outgoing, telemetry=telemetry)
            if reusable:
                text = transport.RelayCommand(text, outgoing, telemetry)
            self._command_count += 1
            # Sent again, not computed: the state the controller has now is still the one it answered.
            repeated = realtime and self._last is not None and frame.output is self._last.output
            recorded_timing = False  # raised only where a row is open and self._timing is not None
            if realtime and frame.kind != STOP:
                self._session = frame.session
                self._last = frame
                self._max_sent = (frame.sequence if self._max_sent is None
                                  else max(self._max_sent, frame.sequence))
                self._unanswered[(frame.session, frame.generation, frame.sequence)] = frame
                if self._timing is not None and not repeated:
                    # A row per computed control: a repeat sends the same target again, it is no step.
                    self._timing.command(frame, state, info.control_period, telemetry or self._step_record(),
                                         time.monotonic())
                    recorded_timing = True
            else:
                self._pending = frame
                self._sent_at = state.stamp if not realtime else now
                self._session = frame.session
                if frame.kind == STOP:
                    self._stop = frame
                    if self._timing is not None:
                        self._timing.interrupt("stopped")
                else:
                    self._last = frame
                    if self._timing is not None:
                        self._timing.command(frame, state, info.control_period, telemetry or self._step_record(),
                                             time.monotonic())
                        recorded_timing = True
            self.page.publish(COMMAND, text, expected_connection=self._link)
            if recorded_timing:
                # What the publish cost the board is the row's send_ms, and its waits count from here.
                self._timing.sent(time.monotonic())
            if realtime and frame.kind != STOP and not repeated:
                self._busy = False
                self._deliver_if_due()

    def _receipt(self, text):
        with self._lock:
            response = text if isinstance(text, Receipt) else transport.decode_receipt(text)
            if (response is None or response.generation is None
                    or not self._connected()):
                return
            if self._offset:
                response = replace(response, generation=response.generation + self._offset)
            if self._clock is not None:
                pending = self._pending
                if pending is not None and response.answers(pending) and (
                        response.stamp >= self._sent_at
                        and (pending.kind == STOP or response.stamp == self._sent_at)):
                    if pending.kind == STOP:
                        self._confirmed = response.accepted
                    self._pending = None
                    self._emit(RECEIPT, response)
                    return
                key = (response.session, response.generation, response.sequence)
                frame = self._unanswered.get(key)
                if frame is None or not response.answers(frame):
                    return
                del self._unanswered[key]
                self._emit(RECEIPT, response)
                # Only the receipt of the control itself, not of its repeats, is its row's.
                if self._timing is not None:
                    self._timing.receipt(response.accepted, time.monotonic(), sequence=frame.sequence)
                return
            if self._pending is None:
                return
            if (response.answers(self._pending) and response.stamp >= self._sent_at
                    and (self._pending.kind == STOP or response.stamp == self._sent_at)):
                if self._pending.kind == STOP:
                    self._confirmed = response.accepted
                elif self._timing is not None:
                    self._timing.receipt(response.accepted, time.monotonic())
                self._pending = None
                self._emit(RECEIPT, response)

    def _reset(self, text):
        with self._lock:
            request = transport.decode_web_reset(text)
            if request is None:
                return
            requested, project = request
            if (self._connected() and self.state is not None and requested == self.state.generation
                    and (not self._stop or self._confirmed)):
                if self._timing is not None:
                    self._timing.interrupt("reset")
                clock = project.get("clock") if isinstance(project, dict) else None
                sensors = project.get("sensors") if isinstance(project, dict) else None
                self._pending_reset = True
                self._pending_clock = dict(clock) if isinstance(clock, dict) else None
                self._pending_sensors = frozenset(
                    s["id"] for s in sensors if isinstance(s, dict) and isinstance(s.get("id"), str)
                ) if isinstance(sensors, list) else frozenset()
                self._pending_generation = self.state.generation - self._offset
                self._drop_latest()
                self.page.publish(RESET, transport.encode_reset(requested - self._offset, project=project),
                                  expected_connection=self._link)
