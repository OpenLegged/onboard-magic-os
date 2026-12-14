"""Ownership of a single native periodic writer within one live policy session."""

from __future__ import annotations

from .._errors import AuthorityError
from .commands import _names
from .samples import _field


class CommandStream:
    """The port stages one ROS image per decision. Only C++ publishes it."""

    def __init__(self, port, guard, lease, log):
        self.port, self.lease, self.log = port, lease, log
        self.api, self.handle = port._node.api, port._node.handle
        self.index = port._publisher.index
        self.source = port.io["joint_state"]["fields"]
        self.fields = port.io["joint_command"]["fields"]
        self.order = _names(self.source, port._source).copy()
        self.frame_id = self._frame_id(port._source)
        self.first = 1
        self.before = self.after = self.error = None
        self.closed = False
        config = dict(io=port.io, health_s=guard.health_s, order=self.order, frame_id=self.frame_id,
                      background_receive=True,
                      joint_index=port._subscriptions["joint_state"], imu_index=port._subscriptions.get("imu"))
        self.api.stream_start(self.handle, self.index, config, port.io["rates"]["command_hz"],
                              guard.target_timeout, lease.deadline)

    def _frame_id(self, raw):
        if "frame_id" in self.fields:
            return _field(raw, self.source.get("frame_id", self.fields["frame_id"]))
        return None

    def heartbeat(self):
        # A scheduling delay cannot extend a browser's original pulse.
        self.api.stream_heartbeat(self.handle, self.lease.deadline)

    def _finish_row(self, last, longest, gap):
        row = self.log.active if self.log is not None else None
        if row is not None and last >= self.first:
            row.last_write, row.writes = last, last - self.first + 1
            row.max_send_ms = longest * 1000
            row.max_write_gap_ms = gap * 1000

    def submit(self, token, frame):
        raw = self.port._source
        if _names(self.source, raw) != self.order or self._frame_id(raw) != self.frame_id:
            raise AuthorityError("feedback joint order or frame changed")
        last, longest, gap, self.before, self.after = self.api.stream_submit(
            self.handle, self.index, token, self.fields, frame.expires_at,
        )
        self._finish_row(last, longest, gap)
        self.first = last + 1
        self.port.publish_attempted = True

    def close(self):
        if not self.closed:
            last, longest, gap, attempted, self.error = self.api.stream_stop(self.handle)
            self.closed = True
            self.port.publish_attempted |= attempted
            self.port.last_stream_sequence = last
            self._finish_row(last, longest, gap)
            self.port._stream = None
        return self.error
