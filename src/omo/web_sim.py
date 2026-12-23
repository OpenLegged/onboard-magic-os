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


class WebSimulation:
    def __init__(self, bus, page, *, timeout: float = 5.0):
        self.bus, self.page = bus, page
        self._lock = threading.RLock()
        self.timeout = timeout
        self._link = -1
        self._epoch = 0
        self._offset = 0
        self._command_count = 0  # Survives resets within a page connection.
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

    def set_timing(self, timing):
        with self._lock:
            self._timing = timing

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
        self.info = self.state = self._pending = None
        self._session = None
        self._stop = None
        self._confirmed = False
        self._last: CommandFrame | None = None
        self._seen = 0.0
        self._sent_at = 0.0
        self._reason = reason

    def export(self) -> dict:
        """What another process needs to stand in for this endpoint as it is:
        the page's description and last state, the clock's offset, and the
        gate's bookkeeping. ``_seen`` is the reader's own clock and is not
        carried: :meth:`restore` stamps it again."""
        with self._lock:
            return {
                "info": self.info, "state": self.state, "link": self._link, "epoch": self._epoch,
                "offset": self._offset, "commands": self._command_count, "session": self._session,
                "stop": self._stop, "confirmed": self._confirmed, "last": self._last, "reason": self._reason,
                "pending": self._pending, "sent_at": self._sent_at,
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
                    and self._session is None and self._pending is None):
                return self._link, self._command_count
            return None

    def _describe(self, text):
        with self._lock:
            if self._connected() and self._stop and not self._confirmed:
                return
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
            self._emit(INFO, info)

    def _observe(self, text):
        """A state off the page link: its JSON text, or — on BotLab's wire —
        the state itself, with the sensors read for it."""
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
            direct = isinstance(text, transport.RelayCommand)  # from a host in this process
            frame, telemetry, reusable = ((text.frame, text.telemetry, True) if direct
                                          else transport.decode_relay_command(text))
            if not isinstance(frame, CommandFrame) or state is None or not self._connected():
                return
            gate = Gate(info.target_id, state.generation, info.modes, {},
                        self._session, self._last.sequence if self._last else -1, info.dimensions)
            reason = validate(frame, gate, now=state.stamp)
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
            outgoing = replace(frame, generation=frame.generation - self._offset) if self._offset else frame
            if not direct and (self._offset or not reusable):
                text = transport.encode_frame(outgoing, telemetry=telemetry)
            if reusable:
                text = transport.RelayCommand(text, outgoing, telemetry)
            self._command_count += 1
            self._pending = frame
            self._sent_at = state.stamp
            self._session = frame.session
            if frame.kind == STOP:
                self._stop = frame
                if self._timing is not None:
                    self._timing.interrupt("stopped")
            else:
                self._last = frame
                if self._timing is not None:
                    self._timing.command(frame, state, info.control_period, telemetry, time.monotonic())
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
                self.page.publish(RESET, transport.encode_reset(requested - self._offset, project=project),
                                  expected_connection=self._link)
