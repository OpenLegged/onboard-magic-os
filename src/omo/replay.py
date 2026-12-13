"""Run the same compiled graph on recorded measurements, with no bus or sender."""

from __future__ import annotations

import hashlib
import secrets
from dataclasses import replace
from pathlib import Path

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
from .real.conditioning import Conditioner, limit_drive_effort
from .real.proposals import output_gate


def _bind_profile(directory, manifest):
    """Resolve project-relative assets before the BotLab runtime changes cwd."""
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
        if not path.is_relative_to(root) or not path.is_file():
            raise AdapterError("robot.model_asset.path must be a file within the project")
        if hashlib.sha256(path.read_bytes()).hexdigest() != asset.get("sha256"):
            raise AdapterError("robot.model_asset.sha256 differs from the project model")
    return manifest


def _check(frame, gate, now, *, check_position=True):
    if not check_position:
        gate = replace(gate, joints={name: replace(limit, position=None)
                                     for name, limit in gate.joints.items()})
    if problem := check_frame(frame, gate, now=now):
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
    if project.physics.torque_speed != manifest.control.torque_speed:
        raise AdapterError("robot torqueSpeed differs from the loaded device profile")
    if project.physics.limit_pd_target_to_joint_range != manifest.control.limit_pd_target_to_joint_range:
        raise AdapterError("PD target range setting differs from the loaded device profile")


class ReplayController:
    """One recording per reset. Simulation recordings include complete coordinates."""

    def __init__(self, directory, *, manifest=None):
        self.manifest = _bind_profile(directory, manifest) if manifest is not None else None
        self.project = CompiledProject(directory)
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
                if manifest.preset is not None:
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
        # Only legacy standalone profiles can define device-side transformations.
        self._conditioner = (Conditioner(self.manifest) if self.manifest is not None
                             and "conditioning" in self.manifest.document else None)
        self._device_gate = None
        self._rejected = False

    def compute(self, state: RobotState, *, parameters=None, commands=None, dt=None) -> CommandFrame:
        previous = self._last
        if self._rejected:
            raise AdapterError("previous device command failed validation: reset required")
        if self.manifest is not None:
            if any(x is not None for x in (state.qpos, state.qvel, state.sim_data, state.sensors)):
                raise AdapterError("device replay accepts measured state only, without simulation coordinates")
            if self._device_gate is None:
                self._device_gate = output_gate(self.manifest, state)
        if previous is not None:
            binding = (previous.status == IDLE and previous.session is None
                       and state.status == ACTIVE and state.session is not None)
            if ((state.target_id, state.generation) != (previous.target_id, previous.generation)
                    or (state.session != previous.session and not binding)):
                raise AdapterError("recording changed target, generation or session: reset required")
            if state.sequence <= previous.sequence or state.stamp <= previous.stamp:
                raise AdapterError("recording contains a duplicate or stale state")
            if (state.qpos is None) != (previous.qpos is None):
                raise AdapterError("recording changed its source of coordinates")
        if (state.qpos is None) != (state.qvel is None):
            raise AdapterError("recording must provide qpos and qvel together")
        result = self.project.compute(
            state, simulation=state.qpos is not None, parameters=parameters, commands=commands, dt=dt,
        )
        layout = self.project.output
        frame = layout.frame(
            state, result, session=self._session, sequence=self._sequence + 1,
            validity_s=2 / self.control_hz,
        )
        modes = (MUJOCO_CTRL,) if state.qpos is not None and layout.mode == MUJOCO_CTRL else MODES
        model_gate = Gate(state.target_id, state.generation, modes, layout.limits)
        if self.manifest is not None:
            # Once the policy has advanced, a failed gate must not silently skip a frame.
            self._rejected = True
            if self._conditioner is not None:
                allow_projection = self.manifest.document["conditioning"].get("position_policy") == "clamp"
                for gate in (model_gate, self._device_gate):
                    _check(frame, gate, state.stamp, check_position=not allow_projection)
                frame = self._conditioner.apply(frame, state)
            elif frame.mode == EFFORT:
                # A speed limit cannot legitimize an invalid direct effort.
                _check(frame, model_gate, state.stamp)
                _check(frame, self._device_gate, state.stamp)
                frame = limit_drive_effort(self.manifest, frame, state)
            _check(frame, self._device_gate, state.stamp)
            self._device_gate = replace(self._device_gate, session=frame.session, last_sequence=frame.sequence)
        # A bound device and simulation run the same graph and reference checks.
        shared = state.qpos is not None or (self.manifest is not None and self.manifest.control is not None)
        check_position = not shared or self.project.physics.limit_pd_target_to_joint_range
        _check(frame, model_gate, state.stamp, check_position=check_position)
        self._rejected = False
        self._sequence += 1
        self._last = state
        return frame

    def close(self):
        self.project.close()

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.close()
