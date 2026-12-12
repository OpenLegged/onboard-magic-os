"""Run a trusted local controller on recorded states. Never connect to a live endpoint."""

from __future__ import annotations

import math
from dataclasses import asdict, replace

from .._errors import AdapterError
from ..contract import Gate, JointLimits, Range, check_frame


def _limit(values, key, name):
    if not isinstance(values, dict) or name not in values:
        raise AdapterError(f"missing limits.{key}.{name}")
    pair = values[name]
    if (not isinstance(pair, list) or len(pair) != 2
            or not all(type(x) in (float, int) and math.isfinite(x) for x in pair)
            or pair[0] > pair[1]):
        raise AdapterError(f"limits.{key}.{name}: expected finite [minimum, maximum]")
    return Range(*pair)


def output_gate(doc, state):
    modes = doc["capabilities"]["command_modes"]
    if not modes or doc["joints"]["command_space"] != "joint":
        raise AdapterError("missing command modes or unsupported command space")
    limits = doc["limits"]
    gains = limits["gains"] or {}
    joints = {}
    for sample in state.joints:
        joints[sample.name] = JointLimits(
            **{key: _limit(limits[key], key, sample.name)
               for key in ("position", "velocity", "effort")},
            **{key: _limit(gains.get(key), f"gains.{key}", sample.name)
               for key in ("kp", "kd") if "position_pd" in modes},
        )
    return Gate(state.target_id, state.generation, tuple(modes), joints)


def compute_proposals(manifest, states, project):
    """Validate the proposed frames against this machine's declared static bounds."""
    from ..replay import ReplayController

    doc = manifest.document
    gate = output_gate(doc, states[0])
    hz = (doc["io"]["rates"] or {}).get("control_hz")
    if type(hz) not in (float, int) or not math.isfinite(hz) or hz <= 0:
        raise AdapterError("io.rates.control_hz must be positive and finite")
    proposals = []
    with ReplayController(project) as controller:
        if controller.control_hz != hz:
            raise AdapterError(f"project needs {controller.control_hz} Hz, profile declares {hz} Hz")
        for state in states:
            if state.qpos is not None or state.qvel is not None:
                raise AdapterError("device replay accepts measured state only, without simulation coordinates")
            # A device may sample much faster than the project's trained step.
            # Use the first sample at or after each deadline, never reuse one.
            deadline = states[0].stamp + len(proposals) / hz
            epsilon = 2 * math.ulp(deadline)
            if state.stamp + epsilon < deadline:
                continue
            if state.stamp + epsilon >= deadline + 1 / hz:
                raise AdapterError(f"sample {state.sequence}: recording missed a control period")
            frame = controller.compute(state)
            problem = check_frame(frame, gate, now=state.stamp)
            if problem:
                raise AdapterError(f"sample {state.sequence}: {problem}")
            gate = replace(gate, session=frame.session, last_sequence=frame.sequence)
            # A comparison record, deliberately missing command/session data.
            action = controller.project.action
            proposals.append({
                "sample": state.sequence, "mode": frame.mode,
                "observations": controller.project.observations.values(),
                "action": None if action is None else action.tolist(),
                "targets": {name: asdict(target) for name, target in frame.targets},
            })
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
