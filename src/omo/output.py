"""Forward BotLab buffers to a browser or map them for a joint-based backend."""

from __future__ import annotations

import math
from ctypes import c_float
from dataclasses import replace

from botlab.compat import zip

from ._errors import AdapterError
from .contract import (
    BOTLAB,
    CONTROL,
    EFFORT,
    MODES,
    MUJOCO_CTRL,
    POSITION_PD,
    CommandFrame,
    Effort,
    Gate,
    MujocoCtrl,
    PositionPd,
    RobotState,
    check_frame,
    check_output,
)


def _index_key(values):
    # BotLab hands out fresh index arrays and processors may change them in-place.
    if hasattr(values, "dtype") and values.dtype.kind in "iu":
        return values.dtype, values.shape, values.tobytes()
    return tuple(map(int, values))


class BrowserOutput:
    """The web scene can include passive coordinates after the project robots."""

    mode = BOTLAB

    def __init__(self, model, info):
        dims = info.dimensions
        if dims["nu"] != model.nu or dims["nq"] < model.nq or dims["nv"] < model.nv:
            raise AdapterError("the simulation dimensions do not match the project")
        self.dimensions = {"nq": model.nq, "nv": model.nv, "nu": model.nu}

    def frame(self, state, result, *, session, sequence, validity_s,
              controller="omo", task="run") -> CommandFrame:
        if not math.isfinite(validity_s) or validity_s <= 0:
            raise AdapterError("command validity must be positive and finite")
        output = result.action_buffers()
        if problem := check_output(output, self.dimensions):
            raise AdapterError(problem)
        return CommandFrame(
            state.target_id, state.generation, session, controller, task, sequence,
            state.stamp + validity_s, CONTROL, BOTLAB, output=output,
        )


class OutputLayout:
    """Actuator indices belong to the project, never to a remote authority."""

    def __init__(self, model, payload, info=None, *, limit_pd_target_to_joint_range=True):
        import mujoco

        from .sim.mujoco_adapter import read_joints

        entries, modes = read_joints(mujoco, model)
        self.actuation = {name: pair[0] for name, pair in entries.items()}
        self.limits = {name: pair[1] for name, pair in entries.items()}
        if len(entries) != model.nu:
            raise AdapterError("the project needs one joint actuator per commanded joint")
        if info and (info.actuation != self.actuation or info.joints != tuple(entries)):
            raise AdapterError("the backend joint order or actuator indices differ from the project")
        control, pd = payload
        if modes == (MUJOCO_CTRL,):
            if pd is not None:
                raise AdapterError("software position PD requires direct torque actuators; "
                                   "use control= for native MuJoCo actuators")
            self.mode = MUJOCO_CTRL
        else:
            self.mode = POSITION_PD if pd is not None else EFFORT
        if info and self.mode not in info.modes:
            raise AdapterError(f"backend does not support {self.mode}")
        self._pd_indices = None
        self.clipped_joints: list[str] = []
        model_limits = self.limits if limit_pd_target_to_joint_range else None
        self.bind_pd_limits(info.limits if info else model_limits)
        targets = self.targets(control, pd)  # check addressing before computing any commands
        if self.mode == POSITION_PD:
            self.clipped_joints.clear()
            # The target buffer is not initialized until the graph has run.
            # Validate only the static constraints, including PD torque bounds.
            probe = CommandFrame("check", 0, "check", "omo", "check", 0, 1.0, CONTROL,
                                 self.mode, targets)
            for source in (self.limits, info.limits if info else None):
                if source is None:
                    continue
                limits = {name: replace(limit, position=None) for name, limit in source.items()}
                problem = check_frame(probe, Gate("check", 0, MODES, limits), now=0.0)
                if problem:
                    raise AdapterError(problem)

    def bind_pd_limits(self, limits, *, clamp=True):
        if self.mode != POSITION_PD:
            return
        self._clamp_pd = clamp
        # Leave empty intersections to the final gate. No target can satisfy both ranges.
        self._pd_limits = {
            name: span for name, limit in (limits or {}).items()
            if (span := limit.position) is not None and span.low <= span.high
        }

    def _pd_position(self, name, value):
        q = float(value)
        span = self._pd_limits.get(name)
        if span is None or span.low <= q <= span.high or not math.isfinite(q):
            return q
        bound = span.low if q < span.low else span.high
        # Legacy reject profiles allow only the graph's exact float32 endpoint rounding.
        if not self._clamp_pd and q != c_float(bound).value:
            return q
        self.clipped_joints.append(name)
        return float(bound)

    def targets(self, control, pd):
        self.clipped_joints.clear()
        if self.mode in (EFFORT, MUJOCO_CTRL):
            if control is None or len(control) != len(self.actuation) or pd is not None:
                raise AdapterError("raw control must provide one value per actuator")
            target = MujocoCtrl if self.mode == MUJOCO_CTRL else Effort
            return tuple(
                (name, target(float(control[entry.actuator])))
                for name, entry in self.actuation.items()
            )
        if pd is None or control is not None or len(pd["target"]) != len(self.actuation):
            raise AdapterError("position PD must provide one target per actuator")
        indices = (_index_key(pd["ctrl_indices"]), _index_key(pd["qpos_indices"]), _index_key(pd["qvel_indices"]))
        if indices != self._pd_indices:
            self._pd_names = self._resolve_pd(pd)
            self._pd_indices = indices
        return tuple(
            (name, PositionPd(self._pd_position(name, q), 0.0, float(kp), float(kd), 0.0, float(low), float(high)))
            for name, q, kp, kd, low, high in zip(
                self._pd_names, pd["target"], pd["kps"], pd["kds"], pd["effort_min"], pd["effort_max"], strict=True,
            )
        )

    def _resolve_pd(self, pd):
        by_index = {entry.actuator: name for name, entry in self.actuation.items()}
        names = []
        for slot in range(len(pd["target"])):
            actuator = int(pd["ctrl_indices"][slot])
            name = by_index.pop(actuator, None)
            if name is None:
                raise AdapterError(f"unknown or duplicate PD actuator {actuator}")
            entry = self.actuation[name]
            if (int(pd["qpos_indices"][slot]), int(pd["qvel_indices"][slot])) != (entry.qpos, entry.dof):
                raise AdapterError(f"the plan reads joint {name!r} at the wrong model indices")
            names.append(name)
        return tuple(names)

    def frame(self, state: RobotState, result, *, session, sequence, validity_s,
              controller="omo", task="run") -> CommandFrame:
        if not math.isfinite(validity_s) or validity_s <= 0:
            raise AdapterError("command validity must be positive and finite")
        return CommandFrame(
            state.target_id, state.generation, session, controller, task, sequence,
            state.stamp + validity_s, CONTROL, self.mode, self.targets(result.control, result.substep_pd),
        )
