"""Fixed-width numeric steps over one private, session-bound policy socket.

The two endpoints agree on joint order, inputs and mode before arming.
Names and session identity live there, not in per-step messages. The
sender still validates every decoded command before it can be used.
"""

from __future__ import annotations

import math
import struct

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
    _number,
)


def _unpack(layout, payload):
    try:
        values = layout.unpack(payload)
    except (struct.error, TypeError, BufferError) as exc:
        raise AuthorityError(f"invalid policy payload, expected {layout.size} bytes") from exc
    if not all(map(math.isfinite, values)):
        raise AuthorityError("non-finite policy payload")
    return values


class StepWire:
    """One measured state per request and one actuator target per joint per reply."""

    def __init__(self, names, roles, mode):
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
        # Request time, age, source stamps, joint triples, optional IMU (4 + 3 + 3).
        count = 2 + len(self.roles) + 3 * len(self.names) + (10 if self._imu else 0)
        self._request = struct.Struct(f"<{count}d")
        # Sequence, calls, expiry, worker start, compute, inference, CPU, targets.
        width = 1 if mode == EFFORT else 7
        self._reply = struct.Struct(f"<QQ{5 + width * len(self.names)}d")
        self.request_size = self._request.size
        self.reply_size = self._reply.size

    def pack_request(self, requested_at, state, stamps, age):
        try:
            if (state.status != IDLE or state.inputs != self._inputs or len(stamps) != len(self.roles)
                    or state.stamp != stamps[0] or (state.imu is not None) != self._imu):
                raise AuthorityError("policy input layout mismatch")
            by_name = {j.name: j for j in state.joints}
            if len(state.joints) != len(self.names) or by_name.keys() != self._keys:
                raise AuthorityError("policy joint layout mismatch")
            values = [requested_at, age, *stamps]
            for name in self.names:
                joint = by_name[name]
                values.extend((joint.position, joint.velocity, joint.effort))
            if self._imu:
                imu = state.imu
                if (len(imu.orientation), len(imu.angular_velocity), len(imu.linear_acceleration)) != (4, 3, 3):
                    raise AuthorityError("invalid policy IMU shape")
                values.extend(imu.orientation)
                values.extend(imu.angular_velocity)
                values.extend(imu.linear_acceleration)
            if not all(map(_number, values)) or age < 0 or min(stamps) <= 0:
                raise AuthorityError("invalid policy observation")
            return self._request.pack(*values)
        except (AttributeError, TypeError, ValueError, KeyError, struct.error) as exc:
            raise AuthorityError("malformed policy observation") from exc

    def unpack_request(self, payload, session):
        data = _unpack(self._request, payload)
        requested_at, age = data[:2]
        offset = 2 + len(self.roles)
        stamps = data[2:offset]
        if age < 0 or min(stamps) <= 0:
            raise AuthorityError("invalid policy observation time")
        joints = tuple(JointSample(name, *data[i:i + 3]) for name, i in
                       zip(self.names, range(offset, offset + 3 * len(self.names), 3), strict=True))
        imu = ImuSample(data[-10:-6], data[-6:-3], data[-3:]) if self._imu else None
        state = RobotState(session.target, session.generation, 1, stamps[0], IDLE, joints, self._inputs, imu)
        return requested_at, state, stamps, age

    def pack_reply(self, frame, stats):
        try:
            if (frame.kind != CONTROL or frame.mode != self.mode or frame.output is not None
                    or frame.controller != "omo" or frame.task != "run"):
                raise AuthorityError("invalid policy command layout")
            targets = dict(frame.targets)
            if len(frame.targets) != len(self.names) or targets.keys() != self._keys:
                raise AuthorityError("policy target layout mismatch")
            values = [frame.expires_at, stats["_worker_start"], stats["compute_ms"],
                      stats["inference_ms"], stats["cpu_ms"]]
            if self.mode == EFFORT:
                values.extend(targets[name].tau for name in self.names)
            else:
                for name in self.names:
                    t = targets[name]
                    values.extend((t.q_des, t.dq_des, t.kp, t.kd, t.tau_ff, t.tau_min, t.tau_max))
            if type(frame.sequence) is not int or type(stats["calls"]) is not int or not all(map(_number, values)):
                raise AuthorityError("invalid numeric policy reply")
            return self._reply.pack(frame.sequence, stats["calls"], *values)
        except (AttributeError, TypeError, ValueError, KeyError, struct.error) as exc:
            raise AuthorityError("malformed policy reply") from exc

    def unpack_reply(self, payload, session):
        data = _unpack(self._reply, payload)
        sequence, calls, expires_at, start, compute, inference, cpu = data[:7]
        if self.mode == EFFORT:
            targets = tuple((name, Effort(tau)) for name, tau in zip(self.names, data[7:], strict=True))
        else:
            targets = tuple((name, PositionPd(*data[i:i + 7])) for name, i in
                            zip(self.names, range(7, len(data), 7), strict=True))
        frame = CommandFrame(session.target, session.generation, session.session, "omo", "run",
                             sequence, expires_at, CONTROL, self.mode, targets)
        return frame, dict(_worker_start=start, compute_ms=compute, inference_ms=inference, calls=calls, cpu_ms=cpu)
