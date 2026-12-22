"""Forward BotLab buffers to a browser or map them for a joint-based backend."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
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
)

#: The columns of a step's substep-PD payload (``ControllerOutput.substep_pd``): the values
#: ``check_output`` reads as "effortMin" and its peers, and where each index column may point.
PD_COLUMNS = ("target", "kps", "kds", "effort_min", "effort_max")
PD_INDICES = {"ctrl_indices": "nu", "qpos_indices": "nq", "qvel_indices": "nv"}
PD_KEYS = {*PD_COLUMNS, *PD_INDICES}


def _index_key(values):
    # BotLab hands out fresh index arrays and processors may change them in-place.
    if hasattr(values, "dtype") and values.dtype.kind in "iu":
        return values.dtype, values.shape, values.tobytes()
    return tuple(map(int, values))


class BrowserOutput:
    """The web scene can include passive coordinates after the project robots.

    What the step's arrays are checked against — the keys, the lengths, where each PD index
    column may point — is the plan's, so it is settled once (again when an index array is
    replaced or after a reset). Each step checks the action's columns once, in compiled code,
    before anything is turned into the lists the wire carries.
    """

    mode = BOTLAB

    def __init__(self, model, info):
        from botlab._runtime._checks import first_greater, nonfinite

        dims = info.dimensions
        if dims["nu"] != model.nu or dims["nq"] < model.nq or dims["nv"] < model.nv:
            raise AdapterError("the simulation dimensions do not match the project")
        self.dimensions = {"nq": model.nq, "nv": model.nv, "nu": model.nu}
        self._nu = model.nu
        self._nonfinite, self._greater = nonfinite(), first_greater()
        self._nonfinite64, self._greater64 = nonfinite(np.float64), first_greater(np.float64)
        self._indices = None  # the index columns a frame was last checked against

    def reset(self):
        """The plan starts over: its index columns are looked at again."""
        self._indices = None

    def check(self, result):
        """Refuse a step whose action is not whole and finite, naming the column and place."""
        control, pd = result.control, result.substep_pd
        nu = self._nu
        if control is not None and type(control) is not np.ndarray:
            control = np.asarray(control, dtype=np.float64)  # a custom controller's list
        if pd is not None and type(pd["target"]) is not np.ndarray:
            pd = {key: np.asarray(value) for key, value in pd.items()}
        if control is not None:
            if control.size != nu:
                raise AdapterError(f"expected finite ctrl[{nu}]")
            bad = (self._nonfinite64 if control.dtype == np.float64 else self._nonfinite)(control)
            if bad >= 0:
                raise AdapterError(f"expected finite ctrl[{nu}]: value {bad} is not finite")
        if pd is None or not len(pd["target"]):
            if control is None:
                raise AdapterError(f"expected finite ctrl[{nu}]")
            return
        if pd.keys() != PD_KEYS:
            raise AdapterError("incomplete substepPd buffers")
        width = len(pd["target"])
        if not width or any(len(column) != width for column in pd.values()):
            raise AdapterError("incomplete substepPd buffers")  # a group's PD covers its own joints
        for key in PD_COLUMNS:
            column = pd[key]
            bad = (self._nonfinite64 if column.dtype == np.float64 else self._nonfinite)(column)
            if bad >= 0:
                raise AdapterError(f"non-finite substepPd value in {key} at index {bad}")
        greater = self._greater64 if pd["effort_min"].dtype == np.float64 else self._greater
        if (bad := greater(pd["effort_min"], pd["effort_max"])) >= 0:
            raise AdapterError(f"substepPd effortMin exceeds effortMax at index {bad}")
        indices = tuple(pd[key] for key in PD_INDICES)
        known = self._indices
        if known is None or any(a is not b for a, b in zip(indices, known)):
            dimensions = self.dimensions
            for key, values in zip(PD_INDICES, indices):
                length = dimensions[PD_INDICES[key]]
                if int(values.min()) < 0 or int(values.max()) >= length:
                    raise AdapterError(f"invalid substepPd.{key} index")
            if len(set(pd["ctrl_indices"].tolist())) != len(pd["ctrl_indices"]):
                raise AdapterError("duplicate substepPd actuator")
            self._indices = indices

    def frame(self, state, result, *, session, sequence, validity_s,
              controller="omo", task="run") -> CommandFrame:
        if not math.isfinite(validity_s) or validity_s <= 0:
            raise AdapterError("command validity must be positive and finite")
        self.check(result)
        output = result.action_buffers()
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
        self._pd_indices = None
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
        indices = (_index_key(pd["ctrl_indices"]), _index_key(pd["qpos_indices"]), _index_key(pd["qvel_indices"]))
        if indices != self._pd_indices:
            self._pd_names = self._resolve_pd(pd)
            self._pd_indices = indices
        return tuple(
            (name, PositionPd(float(q), 0.0, float(kp), float(kd), 0.0, float(low), float(high)))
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
