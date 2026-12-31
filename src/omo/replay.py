"""Run the same compiled graph on recorded measurements, with no bus or sender."""

from __future__ import annotations

import hashlib
import secrets
from dataclasses import replace
from pathlib import Path

from botlab.compat import is_relative_to

from ._errors import AdapterError
from .adapter import MANIFEST_PATH
from .botlab_project import CompiledProject
from .contract import (
    ACTIVE,
    EFFORT,
    IDLE,
    MODES,
    MUJOCO_CTRL,
    CommandFrame,
    Gate,
    RobotState,
    check_frame,
)
from .real.conditioning import limit_drive_effort
from .real.proposals import output_gate


def _bind_profile(directory, manifest):
    """Resolve project-relative assets before the BotLab runtime changes cwd."""
    if manifest.control is None or "conditioning" in manifest.document:
        raise AdapterError("device replay requires a project preset with shared limits")
    root = Path(directory).resolve()
    if manifest.path is not None:
        profile = Path(manifest.path).resolve()
        if profile != root / MANIFEST_PATH:
            raise AdapterError("Sim2Real profile must belong to the controller project")
        manifest = replace(manifest, path=profile)
    asset = manifest.document["robot"]["model_asset"]
    if asset is not None:
        name = asset.get("path")
        if not isinstance(name, str) or not name or Path(name).is_absolute():
            raise AdapterError("robot.model_asset.path must be project-relative")
        path = (root / name).resolve()
        if not is_relative_to(path, root) or not path.is_file():
            raise AdapterError("robot.model_asset.path must be a file within the project")
        if hashlib.sha256(path.read_bytes()).hexdigest() != asset.get("sha256"):
            raise AdapterError("robot.model_asset.sha256 differs from the project model")
    return manifest


def _without_position(gate):
    return replace(gate, joints={name: replace(limit, position=None)
                                 for name, limit in gate.joints.items()})


def _combined_gate(device, model):
    # Both gates require exactly their own joint set. Different sets have no
    # compatible mode. Keep the originals for reporting the actual mismatch.
    if device.joints.keys() != model.joints.keys():
        return replace(device, modes=())
    return replace(device,
                   modes=tuple(mode for mode in device.modes if mode in model.modes),
                   joints={name: limits.intersect(model.joints[name]) for name, limits in device.joints.items()})


def _check(frame, gate, now, *, sources=()):
    if problem := check_frame(frame, gate, now=now):
        # Report the original bound and first failing joint, even if model
        # and device ranges only partially overlap.
        for source in sources:
            bound = replace(source, session=gate.session, last_sequence=gate.last_sequence)
            if reason := check_frame(frame, bound, now=now):
                raise AdapterError(reason)
        raise AdapterError(problem)


def _check_preset(project, manifest):
    """Bind the read-only profile to the actual controller and model by name."""
    robots = project.robot_resources
    if len(robots) != 1 or robots[0].get("preset") != manifest.preset:
        raise AdapterError("robot.preset is not the controller's robot preset")
    config = robots[0]["config"]
    doc = manifest.document
    names = doc["joints"]["canonical_order"]
    indices = project.output.actuation
    native = sorted(indices, key=lambda name: indices[name].qpos)
    if native != names or config.get("jointNames") != names:
        raise AdapterError("preset jointNames must match the model's native joint order")
    if project.torque_speed != manifest.control.torque_speed:
        raise AdapterError("robot torqueSpeed differs from the loaded device profile")
    if project.limit_pd_target_to_joint_range != manifest.control.limit_pd_target_to_joint_range:
        raise AdapterError("PD target range setting differs from the loaded device profile")
    limits = project.session.preset_resolution(robots[0]["id"]).effective.get("limits", {})
    for field in ("position", "velocity", "effort", "gains", "slew"):
        expected = doc["limits"].get(field)
        if field == "gains" and expected:
            expected = {k: v for k, v in expected.items() if k != "safe_damping"} or None
        if limits.get(field) != expected:
            raise AdapterError(f"preset limits.{field} differs from the loaded device profile")


class ReplayController:
    """One recording per reset. Simulation recordings include complete coordinates."""

    def __init__(self, directory, *, manifest=None, prepared=None):
        self.manifest = _bind_profile(directory, manifest) if manifest is not None else None
        # The warm worker owns its opened project even if profile checks fail here.
        self.transition = None
        self._owns_project = prepared is None
        if prepared is not None and Path(prepared._directory).resolve() != Path(directory).resolve():
            raise AdapterError("prepared project does not match the device profile directory")
        self.project = CompiledProject(directory) if prepared is None else prepared
        try:
            self.project.prepare()
            self.control_hz = self.project.control_hz
            if manifest is not None:
                doc = manifest.document
                hz = (doc["io"]["rates"] or {}).get("control_hz")
                if self.control_hz != hz:
                    raise AdapterError(f"project needs {self.control_hz} Hz, profile declares {hz} Hz")
                if set(doc["joints"]["canonical_order"] or ()) != self.project.output.limits.keys():
                    raise AdapterError("project joints differ from joints.canonical_order")
                asset = doc["robot"]["model_asset"]
                if asset is not None and self.project.robot_sources != (asset["path"],):
                    raise AdapterError("robot.model_asset is not the project's robot")
                _check_preset(self.project, manifest)
            self.reset()
        except BaseException:
            self.close()
            raise

    def reset(self) -> None:
        self.project.reset()
        self._last: RobotState | None = None
        self._session = secrets.token_hex(8)
        self._sequence = 0
        self._sources = ()
        self._derate_effort = False
        self._rejected = False

    def _prepare_gates(self, state):
        layout = self.project.output
        modes = (MUJOCO_CTRL,) if state.qpos is not None and layout.mode == MUJOCO_CTRL else MODES
        model = Gate(state.target_id, state.generation, modes, layout.limits)
        shared = state.qpos is not None or self.manifest is not None
        skip_range = shared and not self.project.limit_pd_target_to_joint_range
        self._gate = _without_position(model) if skip_range else model
        # Only a mechanical stop may clamp an angle. A preset violation must
        # be reported on the original reference, including on measured replay.
        layout.bind_pd_limits(self._gate.joints)
        if self.manifest is None:
            return
        device = output_gate(self.manifest, state)
        self._derate_effort = layout.mode == EFFORT and bool(self.project.torque_speed)
        self._sources = (model, device) if layout.mode == EFFORT else (device, self._gate)
        self._gate = _combined_gate(device, self._gate)

    def compute(self, state: RobotState, *, parameters=None, commands=None, dt=None) -> CommandFrame:
        previous = self._last
        live = self.manifest is not None and self.manifest.live_mode == "policy"
        if self._rejected:
            raise AdapterError("previous device command failed validation: reset required")
        if self.manifest is not None:
            if any(x is not None for x in (state.qpos, state.qvel, state.sim_data, state.sensors)):
                raise AdapterError("device replay accepts measured state only, without simulation coordinates")
        if previous is not None:
            binding = (previous.status == IDLE and previous.session is None
                       and state.status == ACTIVE and state.session is not None)
            if ((state.target_id, state.generation) != (previous.target_id, previous.generation)
                    or (state.session != previous.session and not binding)):
                raise AdapterError("recording changed target, generation or session: reset required")
            # An independent live control tick can reuse a coherent sensor
            # pair. Its sequence advances but its sensor timestamp does not.
            if (state.sequence <= previous.sequence or state.stamp < previous.stamp
                    or (not live and state.stamp == previous.stamp)):
                raise AdapterError("recording contains a duplicate or stale state")
            if (state.qpos is None) != (previous.qpos is None):
                raise AdapterError("recording changed its source of coordinates")
        if (state.qpos is None) != (state.qvel is None):
            raise AdapterError("recording must provide qpos and qvel together")
        layout = self.project.output
        if previous is None:
            self._prepare_gates(state)
        result = self.project.compute(
            state, simulation=state.qpos is not None, parameters=parameters, commands=commands, dt=dt,
        )
        # Once the policy has advanced, even a failure building its frame
        # must not silently skip a device command.
        self._rejected = self.manifest is not None
        frame = layout.frame(
            state, result, session=self._session, sequence=self._sequence + 1,
            validity_s=2 / self.control_hz,
            # Live control can reuse a sensor pair. The sender separately
            # verifies the spacing of actual writes on its own clock.
            **({"transition": self.transition} if self.transition is not None else {}),
            slew_time=self._sequence / self.control_hz if live else None,
        )
        _check(frame, self._gate, state.stamp, sources=self._sources)
        if self._derate_effort:
            frame = limit_drive_effort(self.manifest, frame, state)
            _check(frame, self._gate, state.stamp, sources=self._sources)
        if self.manifest is not None:
            self._gate = replace(self._gate, session=frame.session, last_sequence=frame.sequence)
        self._rejected = False
        self._sequence += 1
        self._last = state
        return frame

    def close(self):
        if self._owns_project:
            self.project.close()

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.close()
