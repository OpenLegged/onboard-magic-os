"""Joint torque limits shared by the simulator and calibrated device replay."""

from __future__ import annotations

import math
import warnings
from collections.abc import Mapping
from dataclasses import dataclass
from numbers import Real
from pathlib import Path

from botlab.compat import SLOTS, is_relative_to

from ._errors import AdapterError


def _finite(value, name):
    if type(value) is float and math.isfinite(value):
        return value
    if isinstance(value, Real) and not isinstance(value, bool):
        try:
            number = float(value)
        except OverflowError:
            pass
        else:
            if math.isfinite(number):
                return number
    raise AdapterError(f"{name}: expected a finite number")


@dataclass(frozen=True, **SLOTS)
class TorqueSpeed:
    """Linear derating in the direction of motion, with full braking torque."""

    max_effort: float
    rated_speed: float
    no_load_speed: float

    def __post_init__(self):
        for field in ("max_effort", "rated_speed", "no_load_speed"):
            value = _finite(getattr(self, field), field)
            if value <= 0:
                raise AdapterError(f"{field}: expected a positive number")
            object.__setattr__(self, field, value)
        if self.rated_speed >= self.no_load_speed:
            raise AdapterError("rated_speed must be below no_load_speed")

    def bounds(self, velocity, tau_min=None, tau_max=None) -> tuple[float, float]:
        """Intersect the signed velocity envelope with the supplied static limits."""
        speed = _finite(velocity, "velocity")
        low, high = -self.max_effort, self.max_effort
        if abs(speed) > self.rated_speed:
            span = self.no_load_speed - self.rated_speed
            remaining = max(0.0, self.no_load_speed - abs(speed))
            motoring = self.max_effort * (remaining / span)
            if speed > 0:
                high = motoring
            else:
                low = -motoring
        if tau_min is not None:
            low = max(low, _finite(tau_min, "tau_min"))
        if tau_max is not None:
            high = min(high, _finite(tau_max, "tau_max"))
        if low > high:
            raise AdapterError("incompatible torque limits: empty static and speed intersection")
        return low, high

    def clip(self, effort, velocity, tau_min=None, tau_max=None) -> float:
        """Limit one joint effort at its measured velocity in joint coordinates."""
        effort = _finite(effort, "effort")
        low, high = self.bounds(velocity, tau_min, tau_max)
        return min(max(effort, low), high)


def parse_torque_speed(document: dict) -> dict[str, TorqueSpeed] | None:
    """Compile optional curves from the normalized device contract."""
    if not isinstance(document, dict):
        raise AdapterError("config/sim2real.yaml: expected a mapping")
    spec = document.get("conditioning")
    if spec is None:
        return None
    if not isinstance(spec, dict):
        raise AdapterError("conditioning: expected a mapping")
    if "torque_speed" not in spec:
        return None
    layout = document.get("joints")
    names = layout.get("canonical_order") if isinstance(layout, dict) else None
    return _curves(names, spec["torque_speed"], "conditioning.torque_speed", "joints.canonical_order")


def _curves(names, curves, field, order):
    """Keep the declared joint order even if mappings are serialized in another order."""
    if (not isinstance(names, list) or not names
            or not all(isinstance(name, str) and name.strip() for name in names)
            or len(set(names)) != len(names)):
        raise AdapterError(f"{field} requires distinct {order} names")
    if not isinstance(curves, dict) or curves.keys() != set(names):
        raise AdapterError(f"{field} must cover exactly the joints in {order}")
    result = {}
    for name in names:
        curve = curves[name]
        if not isinstance(curve, dict) or curve.keys() != {"max_effort", "rated_speed", "no_load_speed"}:
            raise AdapterError(
                f"{field}.{name}: expected max_effort, rated_speed, no_load_speed"
            )
        try:
            result[name] = TorqueSpeed(**curve)
        except AdapterError as exc:
            raise AdapterError(f"{field}.{name}: {exc}") from exc
    return result


def runtime_with_field(project: str | Path | None, field: str) -> dict:
    """Read optional runtime declarations with the project's read_config scalar rules."""
    if project is None:
        return {}
    root = Path(project).resolve()
    path = root / "config/runtime.yaml"
    try:
        if not path.exists() and not path.is_symlink():
            return {}
        if not is_relative_to(path.resolve(strict=True), root):
            raise AdapterError("config/runtime.yaml must be within the project")
        text = path.read_text(encoding="utf-8")
        if field not in text:
            return {}  # Unrelated projects may use a different runtime file format.
        from botlab import parse_restricted_yaml

        runtime = parse_restricted_yaml("config/runtime.yaml", text)
    except (OSError, ValueError) as exc:
        raise AdapterError(f"Cannot read config/runtime.yaml: {exc}") from exc
    return runtime if isinstance(runtime, dict) and field in runtime else {}


def _runtime_range_override(project: str | Path | None) -> bool | None:
    field = "limit_pd_target_to_joint_range"
    runtime = runtime_with_field(project, field)
    if not runtime:
        return None
    if type(runtime[field]) is not bool:
        raise AdapterError(f"config/runtime.yaml {field}: expected true or false")
    warnings.warn(f"config/runtime.yaml {field} is deprecated, use preset limitPdTargetToJointRange", stacklevel=3)
    return runtime[field]


def preset_limits(config: dict) -> dict:
    """Use the SDK's expansion rules without rewriting the robot resource."""
    if "limits" not in config:
        return {}
    from botlab.sdk._limits import resolve_limits

    try:
        return resolve_limits(config)
    except ValueError as exc:
        raise AdapterError(str(exc)) from exc


def load_simulation_limits(
    project: str | Path | None, presets: Mapping[str, dict],
) -> tuple[dict[str, TorqueSpeed] | None, bool]:
    """Resolve active robot configs by scene namespace, independent of device files."""
    if not presets:
        return None, False
    legacy_check = _runtime_range_override(project)
    defaults = set()
    curves = {}
    for prefix, config in presets.items():
        legacy = config.get("presetVersion", 1) == 1
        default = config.get("limitPdTargetToJointRange", legacy and (
            legacy_check if legacy_check is not None else "position" in (config.get("limits") or {})
        ))
        if type(default) is not bool:
            raise AdapterError("limitPdTargetToJointRange: expected true or false")
        if config.get("actionDimension") != 0:
            defaults.add(default)
        limits = preset_limits(config)
        if "torqueSpeed" in limits or (legacy and "torqueSpeed" in config):
            source, field = ((limits, "limits.torqueSpeed") if "torqueSpeed" in limits
                             else (config, "torqueSpeed"))
            local = _curves(config.get("jointNames"), source["torqueSpeed"], field, "jointNames")
            if "actionDimension" in config and config["actionDimension"] != len(local):
                raise AdapterError("jointNames must contain one name per actionDimension")
            for name, curve in local.items():
                if prefix + name in curves:
                    raise AdapterError(f"torqueSpeed: duplicate simulated joint {prefix + name!r}")
                curves[prefix + name] = curve
    if len(defaults) > 1:
        raise AdapterError("conflicting preset flags: the OMO wire needs a common limitPdTargetToJointRange")
    return curves or None, defaults.pop() if defaults else False
