"""Fixed-width numeric steps over one private, session-bound policy socket.

The two endpoints agree on joint order, inputs and mode before arming.
Names and session identity live there, not in per-step messages. The
sender still validates every decoded command before it can be used.
"""

from __future__ import annotations

import math
import struct
from operator import attrgetter, itemgetter

from botlab.compat import zip

from .._errors import AuthorityError
from ..contract import (
    CONTROL,
    EFFORT,
    IDLE,
    MODES,
    CommandFrame,
    Effort,
    ImuSample,
    InputStatus,
    JointSample,
    PositionPd,
    RobotState,
    _finite_column,
)

_joint_name = attrgetter("name")
_target_name = itemgetter(0)


def _unpack(layout, payload, header=0):
    try:
        values = layout.unpack(payload)
    except (struct.error, TypeError, BufferError) as exc:
        raise AuthorityError(f"invalid policy payload, expected {layout.size} bytes") from exc
    # Only the reply counters and clip flags precede the binary64 fields.
    if not all(map(math.isfinite, values[header:])):
        raise AuthorityError("non-finite policy payload")
    return values


class StepWire:
    """One measured state per request and one actuator target per joint per reply."""

    def __init__(self, names, roles, mode, measurements=()):
        if isinstance(names, str) or mode not in MODES:
            raise AuthorityError("invalid policy layout")
        self.names, self.roles, self.mode = tuple(names), tuple(roles), mode
        if (not self.names or not all(isinstance(n, str) and n.strip() for n in self.names)
                or len(set(self.names)) != len(self.names)
                or self.roles not in (("joint_state",), ("joint_state", "imu"))):
            raise AuthorityError("invalid policy joint or sensor layout")
        self._keys = frozenset(self.names)
        self._inputs = tuple(InputStatus(role, True) for role in self.roles)
        self._imu = "imu" in self.roles
        # Request time, age, source stamps, joint triples, optional IMU, then named vectors.
        self._offset = 2 + len(self.roles)
        count = self._offset + 3 * len(self.names) + (10 if self._imu else 0)
        self._imu_end = count
        self._measurements = {}
        for spec in measurements:
            if not isinstance(spec, (list, tuple)) or len(spec) != 2:
                raise AuthorityError("invalid policy measurement layout")
            name, size = spec
            if (not isinstance(name, str) or not name.strip() or name in self._measurements
                    or type(size) is not int or size <= 0):
                raise AuthorityError("invalid policy measurement layout")
            self._measurements[name] = slice(count, count + size)
            count += size
        self._request = struct.Struct(f"<{count}d")
        self._joints = tuple((name, self._offset + 3 * i) for i, name in enumerate(self.names))
        # One flag per PD joint, sequence, calls, expiry, worker start, compute, inference, CPU, measurement setup, targets.
        width = 1 if mode == EFFORT else 7
        self._no_clips = bytes(0 if mode == EFFORT else len(self.names))
        self._reply = struct.Struct(f"<{len(self._no_clips)}sQQ{6 + width * len(self.names)}d")
        self._targets = tuple((name, 9 + width * i) for i, name in enumerate(self.names))
        self.request_size = self._request.size
        self.reply_size = self._reply.size

    def _ordered(self, rows, key, label):
        """Both endpoints normally supply the negotiated order, including on the first frame."""
        if tuple(map(key, rows)) == self.names:
            return rows
        by_name = {key(row): row for row in rows}
        if len(rows) != len(self.names) or by_name.keys() != self._keys:
            raise AuthorityError(f"policy {label} layout mismatch")
        return (by_name[name] for name in self.names)

    def pack_request(self, requested_at, state, stamps, age):
        try:
            if (state.status != IDLE or state.inputs != self._inputs or len(stamps) != len(self.roles)
                    or state.stamp != stamps[0] or (state.imu is not None) != self._imu):
                raise AuthorityError("policy input layout mismatch")
            values = [requested_at, age, *stamps]
            for joint in self._ordered(state.joints, _joint_name, "joint"):
                values.extend((joint.position, joint.velocity, joint.effort))
            if self._imu:
                imu = state.imu
                if (len(imu.orientation), len(imu.angular_velocity), len(imu.linear_acceleration)) != (4, 3, 3):
                    raise AuthorityError("invalid policy IMU shape")
                values.extend(imu.orientation)
                values.extend(imu.angular_velocity)
                values.extend(imu.linear_acceleration)
            if self._measurements or state.measurements is not None:
                vectors = state.measurements
                if not isinstance(vectors, dict) or vectors.keys() != self._measurements.keys():
                    raise AuthorityError("policy measurement layout mismatch")
                for name, span in self._measurements.items():
                    vector = vectors[name]
                    if not isinstance(vector, tuple) or len(vector) != span.stop - span.start:
                        raise AuthorityError(f"invalid policy measurement shape for {name!r}")
                    values.extend(vector)
            if not _finite_column(values) or age < 0 or min(stamps) <= 0:
                raise AuthorityError("invalid policy observation")
            return self._request.pack(*values)
        except (AttributeError, TypeError, ValueError, KeyError, struct.error) as exc:
            raise AuthorityError("malformed policy observation") from exc

    def unpack_request(self, payload, session):
        data = _unpack(self._request, payload)
        requested_at, age = data[:2]
        stamps = data[2:self._offset]
        if age < 0 or min(stamps) <= 0:
            raise AuthorityError("invalid policy observation time")
        joints = tuple(JointSample(name, data[i], data[i + 1], data[i + 2]) for name, i in self._joints)
        end = self._imu_end
        imu = ImuSample(data[end-10:end-6], data[end-6:end-3], data[end-3:end]) if self._imu else None
        measurements = ({name: data[span] for name, span in self._measurements.items()}
                        if self._measurements else None)
        state = RobotState(session.target, session.generation, 1, stamps[0], IDLE, joints, self._inputs, imu,
                           measurements=measurements)
        return requested_at, state, stamps, age

    def pack_reply(self, frame, stats):
        try:
            if (frame.kind != CONTROL or frame.mode != self.mode or frame.output is not None
                    or frame.controller != "omo" or frame.task != "run"):
                raise AuthorityError("invalid policy command layout")
            targets = self._ordered(frame.targets, _target_name, "target")
            values = [frame.sequence, stats["calls"], frame.expires_at, stats["_worker_start"],
                      stats["compute_ms"], stats["inference_ms"], stats["cpu_ms"], stats["measurement_setup_ms"]]
            if self.mode == EFFORT:
                values.extend(target.tau for _, target in targets)
            else:
                for _, t in targets:
                    values.extend((t.q_des, t.dq_des, t.kp, t.kd, t.tau_ff, t.tau_min, t.tau_max))
            if type(frame.sequence) is not int or type(stats["calls"]) is not int or not _finite_column(values):
                raise AuthorityError("invalid numeric policy reply")
            flags = self._no_clips
            if clipped := stats.get("clipped_joints"):
                names = set(clipped)
                if self.mode == EFFORT or not names <= self._keys or len(names) != len(clipped):
                    raise AuthorityError("invalid clipped joints")
                flags = bytes(name in names for name in self.names)
            return self._reply.pack(flags, *values)
        except (AttributeError, TypeError, ValueError, KeyError, IndexError, struct.error) as exc:
            raise AuthorityError("malformed policy reply") from exc

    def unpack_reply(self, payload, session):
        data = _unpack(self._reply, payload, header=3)
        flags, sequence, calls, expires_at, start, compute, inference, cpu, setup = data[:9]
        stats = dict(_worker_start=start, compute_ms=compute, inference_ms=inference, calls=calls, cpu_ms=cpu,
                     measurement_setup_ms=setup)
        if flags != self._no_clips:
            if max(flags) > 1:
                raise AuthorityError("invalid policy clip flags")
            stats["clipped_joints"] = tuple(name for name, flag in zip(self.names, flags, strict=True) if flag)
        if self.mode == EFFORT:
            targets = tuple((name, Effort(tau)) for name, tau in zip(self.names, data[9:], strict=True))
        else:
            targets = tuple((name, PositionPd(*data[i:i + 7])) for name, i in self._targets)
        frame = CommandFrame(session.target, session.generation, session.session, "omo", "run",
                             sequence, expires_at, CONTROL, self.mode, targets)
        return frame, stats
