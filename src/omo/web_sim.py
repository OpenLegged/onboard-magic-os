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
from .bus import COMMAND, INFO, RECEIPT, RESET, STATE
from .contract import (
    IDLE,
    PROJECT_MODES,
    STOP,
    CommandFrame,
    Gate,
    InputStatus,
    JointLimits,
    Receipt,
)
from .contract import check_frame as validate
from .manage import Refused


class WebSimulation:
    def __init__(self, bus, page, *, timeout: float = 5.0):
        self.bus, self.page = bus, page
        self._lock = threading.RLock()
        self.timeout = timeout
        self._link = -1
        self._epoch = 0
        self._offset = 0
        self._clear("waiting for a simulation model")
        page.subscribe(INFO, self._describe)
        page.subscribe(STATE, self._observe)
        page.subscribe(RECEIPT, self._receipt)
        page.subscribe("omo/sim/detach", self._detach)
        bus.subscribe(COMMAND, self._command)
        bus.subscribe(RESET, self._reset)

    def _clear(self, reason):
        self.info = self.state = self._pending = None
        self._session = None
        self._stop = None
        self._confirmed = False
        self._last = -1
        self._seen = 0.0
        self._reason = reason

    def _detach(self, _):
        with self._lock:
            self._clear("the page unloaded its model")

    def _connected(self):
        return self.page.connected and self._link == self.page.connection

    def status(self):
        with self._lock:
            issue = self._reason
            if not self._connected():
                issue = "waiting for the simulation connection"
            elif self._stop and not self._confirmed:
                issue = "simulation stop unconfirmed"
            elif self.state is None:
                issue = issue or "waiting for the initial state"
            elif time.monotonic() - self._seen > self.timeout:
                issue = "simulation samples have expired"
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

    def _describe(self, text):
        with self._lock:
            if self._connected() and self._stop and not self._confirmed:
                return
            self._link = self.page.connection
            self._clear(None)
            try:
                info = transport.decode_info(text)
                if info.protocol != 2:
                    raise AdapterError("web simulation requires protocol 2")
                if set(info.modes) != set(PROJECT_MODES):
                    raise AdapterError("web HIL requires BotLab project outputs, update the BotLab page")
                if info.target_id != "sim":
                    raise AdapterError("expected the web simulation target")
            except AdapterError as error:
                self._reason = str(error)
                return
            self.info = info
            self._limits = info.limits or dict.fromkeys(info.joints, JointLimits())
            self.bus.publish(INFO, transport.encode_info(info), keep=True)

    def _observe(self, text):
        with self._lock:
            info = self.info
            if info is None or not self._connected():
                return
            previous = self.state
            base = previous
            if previous and self._offset:
                base = replace(previous, generation=previous.generation - self._offset)
            state = transport.decode_state(text, previous=base)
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
                  and (state.sequence <= previous.sequence or state.stamp <= previous.stamp)):
                return
            # An invalid input must reach a running host, never masquerade as
            # the previous good sample. Block new starts until it is valid.
            self._reason = None
            names = [item.name for item in state.inputs]
            if (tuple(j.name for j in state.joints) != info.joints
                    or "joint_state" not in names or len(set(names)) != len(names)
                    or not all(item.valid for item in state.inputs)
                    or state.qpos is None or state.qvel is None):
                self._reason = "incomplete simulation sample"
            elif state.sim_data and any(
                    len(state.sim_data[name]) != len(info.actuation)
                    for name in ("ctrl", "actuator_force", "actuator_length", "actuator_velocity")
                    if name in state.sim_data):
                self._reason = "simulation actuator buffers do not match the adapter"
            elif any(a.qpos >= len(state.qpos) or a.dof >= len(state.qvel)
                     for a in info.actuation.values()):
                self._reason = "joint mapping exceeds state dimensions"
            elif any(j.position != state.qpos[info.actuation[j.name].qpos]
                     or j.velocity != state.qvel[info.actuation[j.name].dof]
                     for j in state.joints):
                self._reason = "joint sample disagrees with model coordinates"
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
            # Resolve references here, ahead of any lossy ROS publication.
            rewrite = self._offset or self._reason or state.sensors or state.parameters
            self.bus.publish(STATE, transport.encode_state(self.state) if rewrite else text)

    def _command(self, text):
        with self._lock:
            state, info = self.state, self.info
            frame, telemetry = transport.decode_web_command(text)
            if not isinstance(frame, CommandFrame) or state is None or not self._connected():
                return
            gate = Gate(info.target_id, state.generation, info.modes, self._limits,
                        self._session, self._last)
            reason = validate(frame, gate, now=None)
            if frame.kind != STOP:
                reason = reason or self.status()["reason"]
                if self._stop:
                    reason = reason or "reset required after stop"
                elif self._pending:
                    reason = reason or "previous command still pending"
            elif self._stop and frame != self._stop:
                reason = reason or "another stop is already bound to this generation"
            if reason:
                denied = Receipt(False, frame.sequence, reason, state.stamp, frame.target_id,
                                 frame.generation, frame.session, frame.kind)
                self.bus.publish(RECEIPT, transport.encode_receipt(denied))
                return
            self._pending = frame
            self._sent_at = state.stamp
            self._session = frame.session
            if frame.kind == STOP:
                self._stop = frame
            else:
                self._last = frame.sequence
            outgoing = replace(frame, generation=frame.generation - self._offset)
            self.page.publish(COMMAND, transport.encode_frame(outgoing, telemetry=telemetry))

    def _receipt(self, text):
        with self._lock:
            response = transport.decode_receipt(text)
            if (response is None or response.generation is None
                    or self._pending is None or not self._connected()):
                return
            response = replace(response, generation=response.generation + self._offset)
            if response.answers(self._pending) and response.stamp >= self._sent_at:
                if self._pending.kind == STOP:
                    self._confirmed = response.accepted
                self._pending = None
                self.bus.publish(RECEIPT, transport.encode_receipt(response))

    def _reset(self, text):
        with self._lock:
            request = transport.decode_web_reset(text)
            if request is None:
                return
            requested, project = request
            if (self._connected() and self.state is not None and requested == self.state.generation
                    and (not self._stop or self._confirmed)):
                self.page.publish(RESET, transport.encode_reset(requested - self._offset, project=project))
