"""Generic BotLab simulation endpoint, shared by the PC and ROS 2 services.

The browser owns the model and its physics clock. Only the five OMO topics
cross this boundary. Neither transport needs a hardware profile.
"""

from __future__ import annotations

import threading
import time
from dataclasses import replace

from . import transport
from ._errors import AdapterError
from .bus import COMMAND, DETACH, INFO, RECEIPT, RESET, STATE
from .contract import (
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

#: Most controls that may wait for their receipts at once in realtime.
MAX_UNANSWERED_COMMANDS = 16


class WebSimulation:
    def __init__(self, bus, page, *, timeout: float = 5.0):
        self.bus, self.page = bus, page
        self._lock = threading.RLock()
        self.timeout = timeout
        self._link = -1
        self._epoch = 0
        self._offset = 0
        self._command_count = 0  # Survives resets within a page connection.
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

    def _clear(self, reason):
        self.info = self.state = self._pending = None
        self._session = None
        self._stop = None
        self._confirmed = False
        self._last: CommandFrame | None = None
        self._seen = 0.0
        self._reason = reason
        # Realtime round: the clock only ever comes from a reset and takes
        # effect on the page's new description or first state.
        self._clock = None
        self._pending_clock = None
        self._pending_reset = False
        self._latest = None  # latest state read at its fixed meta this round
        self._last_fast = None  # the previous one, for sequence and clock checks
        self._trusted_stamp = None
        self._origin = None  # the initial state's stamp
        self._due_k = 0  # grid index of the next state to deliver
        self._skipped = 0
        self._busy = False
        self._last_applied = None
        self._unanswered = {}
        self._set_page_realtime(False)

    @property
    def skipped_states(self) -> int:
        """Control periods skipped because the controller was slow in realtime."""
        return self._skipped

    def _forget_disconnected_clock(self) -> None:
        if (self._clock is not None or self._pending_reset) and (
                not self.page.connected or self._link != self.page.connection):
            self._clock = None
            self._pending_clock = None
            self._pending_reset = False
            self._set_page_realtime(False)

    def _detach(self, _):
        with self._lock:
            self._clear("the page unloaded its model")

    def _connected(self):
        return self.page.connected and self._link == self.page.connection

    def _page_wire(self) -> bool:
        """Whether the page speaks BotLab's wire: then a control the service
        holds as frames goes to it as frames; a page on OMO's JSON envelope
        takes it as that text."""
        return getattr(self.page, "page_wire", False)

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
            pending_reset, pending_clock = self._pending_reset, self._pending_clock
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
            if (pending_reset and isinstance(pending_clock, dict)
                    and pending_clock.get("mode") == "realtime" and info.offers_realtime):
                self._clock = dict(pending_clock)
                self._set_page_realtime(True)
            self._emit(INFO, info)

    def _observe(self, text):
        """A state off the page link: its JSON text, or — on BotLab's wire —
        the state itself, with the sensors read for it."""
        with self._lock:
            info = self.info
            if info is None or not self._connected():
                return
            self._maybe_start_pending_round(text)
            if self._clock is None:
                if not isinstance(text, (str, RobotState)):
                    # A realtime link closed before its round took effect: read it whole.
                    text = text.decode()
                self._observe_lockstep(text)
                return
            self._observe_realtime(text)

    def _maybe_start_pending_round(self, text) -> None:
        """A page that follows a reset with a state and no new description."""
        if not self._pending_reset or not isinstance(self._pending_clock, dict):
            return
        if getattr(self, "_state", None) is None and self.state is None:
            return
        if getattr(text, "status", None) != IDLE or getattr(text, "sequence", None) != 0:
            return
        if getattr(text, "session", None) is not None:
            return
        previous = self._last_fast if self._last_fast is not None else self.state
        if previous is None:
            previous_generation = None
        else:
            previous_generation = previous.generation
            if previous is not self._last_fast and self._offset:
                previous_generation -= self._offset
        if previous_generation is not None and text.generation == previous_generation:
            return
        info, clock = self.info, self._pending_clock
        self._clear(None)
        self.info = info
        if clock.get("mode") == "realtime" and info.offers_realtime:
            self._clock = dict(clock)
            self._set_page_realtime(True)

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

    def _command(self, text, *, command=None):
        """A frame off the host link: its JSON text, or — on the local HIL
        link — a BotLab control already on BotLab's wire, read once
        (:func:`omo.wire.omob.read_command`). Both meet the same gate, in the
        same order; a control on the wire is forwarded as it came."""
        with self._lock:
            state, info = self.state, self.info
            if command is None:
                frame, telemetry, reusable = transport.decode_relay_command(text)
            else:
                frame, telemetry = command.frame, command.telemetry
            if not isinstance(frame, CommandFrame) or state is None or not self._connected():
                return
            gate = Gate(info.target_id, state.generation, info.modes, {},
                        self._session, self._last.sequence if self._last else -1, info.dimensions)
            reason = (command.problem(gate, now=state.stamp) if command is not None
                      else validate(frame, gate, now=state.stamp))
            if frame.kind != STOP:
                reason = reason or self._issue()
                if self._stop:
                    reason = reason or "reset required after stop"
                elif self._pending:
                    reason = reason or "previous command still pending"
                elif frame.sequence != state.sequence + 1:
                    reason = reason or "expected the next simulation control"
            elif self._stop and frame != self._stop:
                reason = reason or "another stop is already bound to this generation"
            if reason:
                denied = Receipt(False, frame.sequence, reason, state.stamp, frame.target_id,
                                 frame.generation, frame.session, frame.kind)
                self._emit(RECEIPT, denied)
                return
            if command is not None:
                text = command.send(frame.generation - self._offset, page_wire=self._page_wire())
            else:
                outgoing = replace(frame, generation=frame.generation - self._offset) if self._offset else frame
                if self._offset or not reusable:
                    text = transport.encode_frame(outgoing, telemetry=telemetry)
                if reusable:
                    text = transport.RelayCommand(text, outgoing, telemetry)
            self._command_count += 1
            self._pending = frame
            self._sent_at = state.stamp
            self._session = frame.session
            if frame.kind == STOP:
                self._stop = frame
            else:
                self._last = frame
            self.page.publish(COMMAND, text, expected_connection=self._link)

    def _receipt(self, text):
        with self._lock:
            response = text if isinstance(text, Receipt) else transport.decode_receipt(text)
            if (response is None or response.generation is None
                    or self._pending is None or not self._connected()):
                return
            if self._offset:
                response = replace(response, generation=response.generation + self._offset)
            if (response.answers(self._pending) and response.stamp >= self._sent_at
                    and (self._pending.kind == STOP or response.stamp == self._sent_at)):
                if self._pending.kind == STOP:
                    self._confirmed = response.accepted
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
                self.page.publish(RESET, transport.encode_reset(requested - self._offset, project=project),
                                  expected_connection=self._link)
