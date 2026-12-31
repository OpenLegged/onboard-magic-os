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
    _outside,
    check_frame,
)
from .sim.commands import Slew, endpoint

#: The columns of a step's substep-PD payload (``ControllerOutput.substep_pd``): the values
#: ``check_output`` reads as "effortMin" and its peers, and where each index column may point.
PD_COLUMNS = ("target", "kps", "kds", "effort_min", "effort_max")
PD_WITH_FF = (*PD_COLUMNS, "tau_ff")
PD_INDICES = {"ctrl_indices": "nu", "qpos_indices": "nq", "qvel_indices": "nv"}
PD_KEYS = {*PD_COLUMNS, *PD_INDICES}
PD_KEY_SETS = (PD_KEYS, PD_KEYS | {"tau_ff"})
#: The index columns in the order ``pd_check`` reports them, by the name the wire carries.
PD_INDEX_NAMES = ("ctrlIndices", "qposIndices", "qvelIndices")


def _index_key(values):
    # BotLab hands out fresh index arrays and processors may change them in-place.
    if hasattr(values, "dtype") and values.dtype.kind in "iu":
        return values.dtype, values.shape, values.tobytes()
    return tuple(map(int, values))


def _preset_position(name, value, limits):
    """Check the requested angle before any clamping to a mechanical stop."""
    if not math.isfinite(value):
        raise AdapterError(f"joint {name!r}: q_des must be a finite number")
    value = endpoint(value, limits.position)
    if problem := _outside(name, "q_des", value, limits.position):
        raise AdapterError(problem)
    return value


def _pd_budget(name, target, preset, physical):
    """A valid preset budget may be wider than this model's motor capability."""
    declared = preset.joints.get(name) if preset else None
    if physical is None or declared is None or declared.effort is None:
        return target
    span = declared.effort
    low, high = endpoint(target.tau_min, span), endpoint(target.tau_max, span)
    if not span.low <= low <= high <= span.high:
        raise AdapterError(f"joint {name!r}: invalid torque range [{low:g}, {high:g}] for preset effort range")
    low, high = max(low, physical.low), min(high, physical.high)
    if low > high:
        raise AdapterError(f"joint {name!r}: empty PD and motor effort intersection")
    if (low, high) == (target.tau_min, target.tau_max):
        return target
    return replace(target, tau_min=low, tau_max=high)


class BrowserOutput:
    """The web scene can include passive coordinates after the project robots.

    Every step's action is checked in compiled code before anything is turned into the lists the
    wire carries: the control vector's values, and a substep-PD payload's five columns (finite,
    effortMin never above effortMax) and three index columns (in range, no actuator twice) in one
    call, whatever the plan does to its index arrays between steps.
    """

    mode = BOTLAB

    def __init__(self, model, info, *, preset_limits=None, limit_pd_target_to_joint_range=True):
        # Here, not at import: botlab-python's runtime loads MuJoCo, and a process that only
        # handles frames (never a controller) must not pull that in.
        from botlab._runtime._checks import (
            PD_BOUNDS,
            PD_CTRL_INDEX,
            PD_DUPLICATE,
            PD_NONFINITE,
            PD_QPOS_INDEX,
            PD_QVEL_INDEX,
            nonfinite,
            pd_check,
        )

        dims = info.dimensions
        if dims["nu"] != model.nu or dims["nq"] < model.nq or dims["nv"] < model.nv:
            raise AdapterError("the simulation dimensions do not match the project")
        self.dimensions = {"nq": model.nq, "nv": model.nv, "nu": model.nu}
        self._nu = model.nu
        self._preset = preset_limits
        self._slew = Slew(preset_limits)
        if preset_limits:
            import mujoco

            from .sim.mujoco_adapter import read_joints

            joints, _ = read_joints(mujoco, model, names=preset_limits.joints)
            if preset_limits.joints.keys() != joints.keys():
                raise AdapterError("preset jointNames must match the actuator joints")
            self._drives = {
                entry.actuator: (name, entry, model_limits.position if limit_pd_target_to_joint_range else None,
                                 model_limits.effort)
                for name, (entry, model_limits) in joints.items()
            }
        self._nonfinite, self._nonfinite64, self._pd_check = nonfinite(), nonfinite(np.float64), pd_check()
        #: What ``pd_check`` answers, by code: the message's column or kind.
        self._codes = {PD_NONFINITE: "value", PD_BOUNDS: "bounds", PD_DUPLICATE: "duplicate",
                       PD_CTRL_INDEX: PD_INDEX_NAMES[0], PD_QPOS_INDEX: PD_INDEX_NAMES[1],
                       PD_QVEL_INDEX: PD_INDEX_NAMES[2]}

    def reset(self):
        self._slew.reset()

    def _check_commands(self, output, stamp):
        """The page executes PD in preference to raw ctrl at each mapped slot.

        Check only the effective requests. Keep the static torque budgets so
        the remote physics can re-evaluate its motor curve on every substep.
        """
        ctrl, pd = output.get("ctrl"), output.get("substepPd")
        slots = {index: i for i, index in enumerate(pd["ctrlIndices"])} if pd else {}
        targets = []
        for index, (name, entry, stop, effort) in self._drives.items():
            direct = self._preset.units[name] == ("effort", 1.)
            if index in slots:
                if not direct:
                    raise AdapterError(f"joint {name!r}: substep PD requires a direct unit torque motor")
                i = slots[index]
                if (pd["qposIndices"][i], pd["qvelIndices"][i]) != (entry.qpos, entry.dof):
                    raise AdapterError(f"the plan reads joint {name!r} at the wrong model indices")
                q = _preset_position(name, pd["target"][i], self._preset.joints[name])
                if stop is not None:
                    q = min(max(q, stop.low), stop.high)
                target = PositionPd(q, 0., pd["kps"][i], pd["kds"][i],
                                    pd["tauFf"][i] if "tauFf" in pd else 0., pd["effortMin"][i], pd["effortMax"][i])
                target = self._preset.checked(name, target)
                target = _pd_budget(name, target, self._preset, effort)
                # Write only to the wire copy, never the controller's live buffers.
                pd["target"][i], pd["kps"][i], pd["kds"][i] = target.q_des, target.kp, target.kd
                pd["effortMin"][i], pd["effortMax"][i] = target.tau_min, target.tau_max
            elif ctrl is not None:
                if direct:
                    target = self._preset.checked(name, Effort(ctrl[index]))
                    ctrl[index] = target.tau
                else:
                    target = self._preset.checked(name, MujocoCtrl(ctrl[index]))
            else:
                continue
            targets.append((name, target))
        self._slew.accept(targets, stamp)

    def check(self, result):
        """Refuse a step whose action is not whole and finite, naming the column and place."""
        control, pd = result.control, result.substep_pd
        nu = self._nu
        if control is not None and type(control) is not np.ndarray:
            control = np.asarray(control, dtype=np.float64)  # a custom controller's list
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
        width = len(pd["target"])
        if (pd.keys() not in PD_KEY_SETS
                or any(len(column) != width or getattr(column, "ndim", 1) != 1 for column in pd.values())):
            raise AdapterError("incomplete substepPd buffers")  # a group's PD covers its own joints
        # Reuse the SDK's frame, including the optional sixth feedforward row.
        columns = [pd[key] for key in (PD_WITH_FF if "tau_ff" in pd else PD_COLUMNS)]
        frame = getattr(columns[0], "base", None)
        if (not isinstance(frame, np.ndarray) or frame.dtype != np.float64 or frame.shape != (len(columns), width)
                or any(getattr(column, "base", None) is not frame for column in columns)):
            frame = np.stack([np.asarray(column, dtype=np.float64) for column in columns])
        indices = [pd[key] if type(pd[key]) is np.ndarray and pd[key].dtype == np.int64 else
                   np.asarray(pd[key], dtype=np.int64) for key in PD_INDICES]
        dimensions = self.dimensions
        problem = self._pd_check(frame, *indices, nu, dimensions["nq"], dimensions["nv"])
        if problem:
            raise AdapterError(self._problem(problem))

    def _problem(self, problem):
        code, column, index = problem >> 56, (problem >> 48) & 0xFF, problem & 0xFFFFFFFFFFFF
        kind = self._codes[code]
        if kind == "value":
            return f"non-finite substepPd value in {PD_WITH_FF[column]} at index {index}"
        if kind == "bounds":
            return f"substepPd effortMin exceeds effortMax at index {index}"
        if kind == "duplicate":
            return f"duplicate substepPd actuator at index {index}"
        return f"invalid substepPd.{kind} index at {index}"

    def frame(self, state, result, *, session, sequence, validity_s,
              controller="omo", task="run") -> CommandFrame:
        if not math.isfinite(validity_s) or validity_s <= 0:
            raise AdapterError("command validity must be positive and finite")
        self.check(result)
        output = result.action_buffers()
        if self._preset:
            self._check_commands(output, state.stamp)
        return CommandFrame(
            state.target_id, state.generation, session, controller, task, sequence,
            state.stamp + validity_s, CONTROL, BOTLAB, output=output,
        )


class OutputLayout:
    """Actuator indices belong to the project, never to a remote authority."""

    def __init__(self, model, payload, info=None, *, preset_limits=None, limit_pd_target_to_joint_range=True):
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
        self._preset = None  # The initial plan buffers are not a controller step.
        self._slew = Slew(preset_limits)
        self.clipped_joints: list[str] = []
        model_limits = self.limits if limit_pd_target_to_joint_range else None
        self.bind_pd_limits(info.limits if info else model_limits)
        targets = self.targets(control, pd)  # check addressing before computing any commands
        if self.mode == POSITION_PD:
            targets = tuple((name, _pd_budget(name, target, preset_limits, self.limits[name].effort))
                            for name, target in targets)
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
        if preset_limits and not preset_limits.joints.keys() <= entries.keys():
            raise AdapterError("preset jointNames must match the actuator joints")
        self._preset = preset_limits

    def reset(self):
        self._slew.reset()
        self.clipped_joints.clear()

    def bind_pd_limits(self, limits):
        if self.mode != POSITION_PD:
            return
        # Leave empty intersections to the final gate. No target can satisfy both ranges.
        self._pd_limits = {
            name: span for name, limit in (limits or {}).items()
            if (span := limit.position) is not None and span.low <= span.high
        }

    def _pd_position(self, name, value):
        original = q = float(value)
        if self._preset and name in self._preset.joints:
            q = _preset_position(name, q, self._preset.joints[name])
        span = self._pd_limits.get(name)
        if span is not None and math.isfinite(q):
            q = min(max(q, span.low), span.high)
        if q != original and math.isfinite(original):
            self.clipped_joints.append(name)
        return q

    def targets(self, control, pd):
        self.clipped_joints.clear()
        targets = self._targets(control, pd)
        if self._preset:
            targets = tuple((name, self._preset.checked(name, target)) for name, target in targets)
            if self.mode == POSITION_PD:
                targets = tuple((name, _pd_budget(name, target, self._preset, self.limits[name].effort))
                                for name, target in targets)
        return targets

    def _targets(self, control, pd):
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
        ff = pd.get("tau_ff")
        if "tau_ff" in pd and np.shape(ff) != (len(self._pd_names),):
            raise AdapterError("expected one tau_ff per PD actuator")
        return tuple(
            (name, PositionPd(self._pd_position(name, q), 0.0, float(kp), float(kd), float(tau), float(low), float(high)))
            for name, q, kp, kd, low, high, tau in zip(
                self._pd_names, pd["target"], pd["kps"], pd["kds"], pd["effort_min"], pd["effort_max"],
                ff if ff is not None else (0.,) * len(self._pd_names), strict=True,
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
              controller="omo", task="run", slew_time=None, transition=None) -> CommandFrame:
        if not math.isfinite(validity_s) or validity_s <= 0:
            raise AdapterError("command validity must be positive and finite")
        targets = self.targets(result.control, result.substep_pd)
        if transition is not None:
            targets = transition.checked_targets(targets)
        self._slew.accept(targets, state.stamp if slew_time is None else slew_time)
        return CommandFrame(
            state.target_id, state.generation, session, controller, task, sequence,
            state.stamp + validity_s, CONTROL, self.mode, targets,
        )
