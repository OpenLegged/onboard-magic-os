"""Run a trusted local controller on recorded states. Never connect to a live endpoint."""

from __future__ import annotations

import math
from dataclasses import asdict

from botlab.compat import ulp

from .._errors import AdapterError
from ..contract import POSITION_PD, Gate, JointLimits, Range
from .commands import encode_command


def _limit(values, key, name):
    if not isinstance(values, dict) or name not in values:
        raise AdapterError(f"missing limits.{key}.{name}")
    pair = values[name]
    if (not isinstance(pair, list) or len(pair) != 2
            or not all(type(x) in (float, int) and math.isfinite(x) for x in pair)
            or pair[0] > pair[1]):
        raise AdapterError(f"limits.{key}.{name}: expected finite [minimum, maximum]")
    return Range(*pair)


def _position_limit(manifest, name, *, calibration):
    """A preset's angle range assumes a known zero. Device limits remain binding."""
    control = manifest.control
    if control and not control.explicit_position_limits and (calibration or not control.limit_pd_target_to_joint_range):
        return None
    values = manifest.document["limits"]["position"]
    if isinstance(values, dict) and name in values and values[name] is None:
        return None
    return _limit(values, "position", name)


def _velocity_limit(manifest, name):
    values = manifest.document["limits"].get("velocity")
    return None if values is None else _limit(values, "velocity", name)


def _gain_limits(manifest):
    """Check explicitly configured gains, including ones absent from the wire."""
    gains = manifest.document["limits"].get("gains") or {}
    fields = manifest.joint_output_fields
    limits = {}
    for name, selected in fields.items():
        required = {"kp", "kd"} & selected
        limits[name] = {}
        for key in ("kp", "kd"):
            if key not in gains:
                continue
            values = gains[key]
            if key in required or not isinstance(values, dict) or name in values:
                limits[name][key] = _limit(values, f"gains.{key}", name)
    return limits


def output_gate(manifest, state):
    doc = manifest.document
    modes = manifest.controller_modes
    if not modes or doc["joints"]["command_space"] != "joint":
        raise AdapterError("missing command fields or unsupported command space")
    limits = doc["limits"]
    gains = _gain_limits(manifest) if POSITION_PD in modes else {}
    joints = {}
    for sample in state.joints:
        joints[sample.name] = JointLimits(
            position=_position_limit(manifest, sample.name, calibration=manifest.live_mode == "calibration"),
            velocity=_velocity_limit(manifest, sample.name),
            effort=_limit(limits["effort"], "effort", sample.name),
            **gains.get(sample.name, {}),
        )
    return Gate(state.target_id, state.generation, tuple(modes), joints,
                feedforward_joints=frozenset(manifest.feedforward_joints) if POSITION_PD in modes else frozenset())


def compute_proposals(manifest, states, project, *, recording=None):
    """Compute validated proposals and optionally preview the device field mapping."""
    from ..replay import ReplayController

    doc = manifest.document
    if not states:
        raise AdapterError("empty device replay")
    hz = (doc["io"]["rates"] or {}).get("control_hz")
    if type(hz) not in (float, int) or not math.isfinite(hz) or hz <= 0:
        raise AdapterError("io.rates.control_hz must be positive and finite")
    proposals = []
    with ReplayController(project, manifest=manifest) as controller:
        for state in states:
            if state.qpos is not None or state.qvel is not None:
                raise AdapterError("device replay accepts measured state only, without simulation coordinates")
            # A device may sample much faster than the project's trained step.
            # Use the first sample at or after each deadline, never reuse one.
            deadline = states[0].stamp + len(proposals) / hz
            epsilon = 2 * ulp(deadline)
            if state.stamp + epsilon < deadline:
                continue
            if state.stamp + epsilon >= deadline + 1 / hz:
                raise AdapterError(f"sample {state.sequence}: recording missed a control period")
            try:
                frame = controller.compute(state)
            except AdapterError as exc:
                raise AdapterError(f"sample {state.sequence}: {exc}") from exc
            # A comparison record, deliberately missing command/session data.
            action = controller.project.action
            proposals.append({
                "sample": state.sequence, "mode": frame.mode,
                "observations": controller.project.observations.values(),
                "action": None if action is None else action.tolist(),
                "targets": {name: asdict(target) for name, target in frame.targets},
            })
            if recording is not None and (doc["io"]["joint_command"] or {}).get("fields"):
                sample = recording["samples"][state.sequence - 1]
                # This is an offline preview. The only available clock is the
                # recorded receive time, never a claim of actual transmission.
                sec, ns = divmod(round(sample["received_s"] * 1_000_000_000), 1_000_000_000)
                proposals[-1]["command_preview"] = encode_command(
                    manifest, frame, joint_state=sample["joint_state"],
                    stamp={"sec": sec, "nanosec": ns}, sequence=frame.sequence,
                )
    return proposals


def compare(reference, actual, tolerance: float, path: str):
    """Locate the first mismatch, including its stage, sample and field."""
    if isinstance(reference, dict) and isinstance(actual, dict) and reference.keys() == actual.keys():
        for key, value in reference.items():
            compare(value, actual[key], tolerance, f"{path}.{key}")
    elif isinstance(reference, list) and isinstance(actual, (list, tuple)) and len(reference) == len(actual):
        for index, value in enumerate(reference):
            compare(value, actual[index], tolerance, f"{path}[{index}]")
    elif type(reference) in (float, int) and type(actual) in (float, int):
        if not math.isclose(reference, actual, abs_tol=tolerance, rel_tol=0):
            raise AdapterError(f"{path}: expected {reference}, got {actual}")
    elif type(actual) is not type(reference) or actual != reference:
        raise AdapterError(f"{path}: reference mismatch")
