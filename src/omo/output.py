"""Forward BotLab buffers to a browser or map them for a joint-based backend."""

from __future__ import annotations

import math
from dataclasses import replace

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

    def __init__(self, model, payload, info=None):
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
        targets = self.targets(control, pd)  # check addressing before computing any commands
        if self.mode == POSITION_PD:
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

    def targets(self, control, pd):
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
        by_index = {entry.actuator: name for name, entry in self.actuation.items()}
        targets = []
        for slot in range(len(pd["target"])):
            actuator = int(pd["ctrl_indices"][slot])
            name = by_index.pop(actuator, None)
            if name is None:
                raise AdapterError(f"unknown or duplicate PD actuator {actuator}")
            entry = self.actuation[name]
            if (int(pd["qpos_indices"][slot]), int(pd["qvel_indices"][slot])) != (entry.qpos, entry.dof):
                raise AdapterError(f"the plan reads joint {name!r} at the wrong model indices")
            target, kp, kd, low, high = (
                float(pd[field][slot]) for field in ("target", "kps", "kds", "effort_min", "effort_max")
            )
            value = PositionPd(target, 0.0, kp, kd, 0.0, low, high)
            targets.append((name, value))
        return tuple(targets)

    def frame(self, state: RobotState, result, *, session, sequence, validity_s,
              controller="omo", task="run") -> CommandFrame:
        if not math.isfinite(validity_s) or validity_s <= 0:
            raise AdapterError("command validity must be positive and finite")
        return CommandFrame(
            state.target_id, state.generation, session, controller, task, sequence,
            state.stamp + validity_s, CONTROL, self.mode, self.targets(result.control, result.substep_pd),
        )
