"""The approved first on_stop step. No controller or project Python is loaded."""

from __future__ import annotations

import math
import subprocess
import sys

from .. import _clock as time
from .._errors import AdapterError, AuthorityError
from ..adapter import load_manifest
from .commands import _check_paths, _command_mapping, _header, _names, _pack_rows
from .graph import describe, require_named_inputs
from .mapped_outputs import OutputMap
from .proposals import _limit
from .samples import _joints, _number, _timestamp
from .timing import DAMPING_TIMEOUT_S


def require_damping(manifest, device):
    """A HIL exit may only issue zero-stiffness damping in sensor coordinates."""
    doc = manifest.document
    require_named_inputs(doc["io"])
    if not manifest.lifecycle or not manifest.lifecycle.damping:
        raise AdapterError("no approved damping action")
    bound = (doc.get("calibration") or {}).get("device_id")
    if not device or (bound and bound != device):
        raise AdapterError("damping: profile does not match the paired device")
    io, layout = doc["io"], doc["joints"]
    issues = describe(manifest, joints_only=True)["differences"]
    if issues:
        raise AdapterError("; ".join(issues))
    if (layout["command_space"] != "joint" or layout["state_space"] != "joint"
            or layout["transmission_plugin"] != "identity"):
        raise AdapterError("damping requires a joint-space identity transmission")
    names = layout["canonical_order"]
    vendor = layout["vendor_map"] or {}
    if (not names or set(names) != vendor.keys() or len(names) != len(set(vendor.values()))
            or not all(isinstance(n, str) and n.strip() for n in vendor.values())):
        raise AdapterError("damping requires an unambiguous joint map")
    if io["qos"]["joint_command"]["durability"] != "volatile":
        raise AdapterError("damping requires volatile joint commands")
    source = io["joint_state"].get("fields") or {}
    if not {"name", "position", "velocity", "effort", "stamp"} <= source.keys():
        raise AdapterError("damping: incomplete joint_state fields")
    _check_paths(source[key] for key in ("device_ok", "manual_takeover") if key in source)
    try:
        _command_mapping(doc)
        validate_damping(manifest)
    except (KeyError, TypeError, AttributeError) as exc:
        raise AdapterError(f"incomplete damping profile: {exc}") from exc


def _timing_limits(manifest):
    # Damping is an independent, bounded shutdown action. Never apply it
    # from an indefinitely held sample, even when normal driving is untimed.
    watchdog = manifest.document["protection"].get("sender_watchdog") or {}
    health = watchdog.get("health_s", DAMPING_TIMEOUT_S)
    if _number(health) <= 0:
        raise AdapterError("damping requires positive health_s")
    return health


def validate_damping(manifest):
    step = manifest.lifecycle.damping
    limits = manifest.document["limits"]
    rate = _number(manifest.document["io"]["rates"]["command_hz"])
    _timing_limits(manifest)
    # Damping is separately approved with the immutable lifecycle, including
    # the device profile, kd and duration. Never widen the policy's gain gate.
    if not manifest.lifecycle.damping_profile_sha256:
        raise AdapterError("on_stop[0]: damping requires a bound device profile")
    gains = limits.get("gains") or {}
    # A legacy approval can still constrain the selected damping gain.
    dedicated = gains.get("safe_damping")
    if "safe_damping" in gains and (type(dedicated) not in (int, float)
                                    or not math.isfinite(dedicated) or dedicated != step.kd):
        raise AdapterError("on_stop[0]: kd must match limits.gains.safe_damping")
    if step.duration_s * rate < 2:
        raise AdapterError("on_stop[0]: damping must span at least two command periods")
    for name in manifest.document["joints"]["canonical_order"]:
        if "kp" in gains:
            bound = _limit(gains["kp"], "gains.kp", name)
            if not bound.low <= 0 <= bound.high:
                raise AdapterError(f"on_stop[0]: {name} damping outside limits.gains.kp")
        effort = _limit(limits["effort"], "effort", name)
        if not effort.low <= 0 <= effort.high:
            raise AdapterError(f"on_stop[0]: {name} cannot use zero feedforward")


def _values(manifest, state, stamp, sequence, kd, *, outputs=None):
    # A passive damper needs neither a model pose nor an IMU calibration.
    # Both state and command are expressed in the same vendor joint frame.
    doc = manifest.document
    io, layout = doc["io"], doc["joints"]
    joints = _joints(state, io["joint_state"], layout, None, raw=True)
    positions = {}
    for joint in joints:
        bounds = _limit(doc["limits"]["effort"], "effort", joint.name)
        torque = -kd * joint.velocity
        # The damping frame is sign invariant. Without a calibrated direction
        # use the intersection of positive and negative torque allowances.
        if abs(torque) > min(-bounds.low, bounds.high):
            raise AuthorityError(f"damping: {joint.name} exceeds effort limit")
        positions[joint.name] = joint.position

    def row(key, factors, columns=None, effort_mode=None):
        return dict(name=layout["vendor_map"][key], position=_number(positions[key] / factors.get("position", 1.)),
                    velocity=0., effort=0., kp=0., kd=_number(kd * factors.get("kd", 1.)))

    if "outputs" in io:
        plan = outputs or OutputMap(doc)
        return plan.encode(state, stamp, sequence, row)
    source = io["joint_state"]["fields"]
    fields, columns, factors = _command_mapping(doc)
    result = _header(fields, source, state, stamp, sequence)
    by_vendor = {layout["vendor_map"][key]: row(key, factors) for key in positions}
    return _pack_rows(fields, columns, result, [by_vendor[n] for n in _names(source, state)])


def publish_damping(port, step):
    """Use the same measured joint order, encoder and exclusive writer as live control."""
    manifest = port.manifest
    if (not port.output or not port._inspected or port._publisher is None
            or not manifest.lifecycle or step != manifest.lifecycle.damping):
        raise AuthorityError("no inspected output for this damping step")
    guard = port._guard
    if (guard is None and not port.damping_only) or (guard and guard.phase != "damping"):
        raise AuthorityError("sender is not ending control")
    period = 1 / port.io["rates"]["command_hz"]
    outputs = OutputMap(manifest.document) if "outputs" in port.io else None
    health = _timing_limits(manifest)
    source_clock = (port.io["clocks"] or {}).get("joint_state")
    previous = None
    sequence = (guard.sent_sequence or 0) if guard else 0
    if guard:
        sequence = max(sequence, getattr(port, "last_stream_sequence", 0))
    sent = 0
    due = time.monotonic()
    end = due + step.duration_s
    while time.monotonic() < end:
        latest, raw = port._snapshot(joints_only=True)
        joint = raw["joint_state"]
        ok, takeover = port._hardware(joint)
        if ok is False or takeover is True:
            raise AuthorityError("damping: manual takeover or unavailable device")
        now_ns = port._now_ns()
        sec, ns = divmod(now_ns, 10**9)
        stamp = dict(sec=sec, nanosec=ns)
        if manifest.receipt_clock or (source_clock is None and "publish_stamp" in port.io["joint_state"]["fields"]):
            latest["joint_state"], joint = port._receipt("joint_state", latest["joint_state"], joint)
        measured = (latest["joint_state"][0] if manifest.receipt_clock
                    else _timestamp(joint, port.io["joint_state"]["fields"]))
        if source_clock == "ros" and (measured <= 0 or not 0 <= sec + ns * 1e-9 - measured <= health):
            raise AuthorityError("damping: stale or future measurement")
        if previous is not None and measured < previous:
            raise AuthorityError("damping: out-of-order measurement")
        previous = measured
        sequence += 1
        values = _values(manifest, joint, stamp, sequence, step.kd, outputs=outputs)
        message = port._build_command(values)
        port._check_writer()
        now = time.monotonic()
        age = now - latest["joint_state"][0]
        if not 0 <= age < health or now - due >= health:
            raise AuthorityError(f"damping: missed sender health deadline after {sent} frames "
                                 f"(state age {age * 1000:.1f} ms, lateness {(now - due) * 1000:.1f} ms, "
                                 f"limit {health * 1000:g} ms)")
        if now >= end:
            break
        if outputs is None:
            port._transport.publish(port._publisher, message)
        else:
            expires = min(end, due + health, latest["joint_state"][0] + health)

            def recheck(expires=expires, measured=measured):
                if time.monotonic() >= expires:
                    raise AuthorityError("damping: missed sender health deadline")
                if source_clock == "ros" and not 0 <= port._now_ns() * 1e-9 - measured <= health:
                    raise AuthorityError("damping: stale or future measurement")

            port._publisher.publish(message, recheck)
        sent += 1
        due = max(due + period, time.monotonic())
        time.sleep(max(0, min(end, due) - time.monotonic()))
    if sent < 2 or time.monotonic() - due >= health:
        raise AuthorityError("damping: insufficient timely publications")
    return True


def run_hil_damping(folder, device, plan, env):
    """Run the installed ROS helper under the keeper's lock, outside the project."""
    from .ros_port import ros_command
    args = [sys.executable, "-u", "-m", "omo.real.damping", str(folder), device, plan.damping_profile_sha256]
    try:
        done = subprocess.run(ros_command(args), cwd=folder.parent, env=env, stdin=subprocess.DEVNULL,
                              capture_output=True, text=True, errors="replace", timeout=plan.command_timeout_s)
    except subprocess.TimeoutExpired:
        raise AuthorityError("damping timed out") from None
    if done.returncode or done.stdout.strip().splitlines()[-1:] != ["omo-damping-sent"]:
        raise AuthorityError(f"damping failed: {done.stderr[-512:].strip() or done.returncode}")
    return True


def _finish_hil(folder, device, digest):
    from .ros_port import RosPort
    # The simulation ran in a writable copy. Only use the validated in-memory
    # profile if the resolved inputs still match the one approved before start.
    profile = load_manifest(folder)
    if not profile.lifecycle or profile.lifecycle.damping_profile_sha256 != digest or not digest:
        raise AuthorityError("Damping profile changed since approval")
    with RosPort(profile, device, damping_only=True) as port:
        port.inspect_health()
        port.damp(profile.lifecycle.damping)
        port.detach_writer()


if __name__ == "__main__":
    try:
        _finish_hil(*sys.argv[1:])
    except Exception as exc:
        sys.exit(str(exc))
    print("omo-damping-sent")
