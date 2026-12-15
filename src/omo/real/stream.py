"""Ownership of a single native periodic writer within one live policy session."""

from __future__ import annotations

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
        self.guard, self.pending, self.error = guard, None, None
        self.on_written = None
        self.closed = False
        config = dict(io=port.io, health_s=guard.health_s, order=self.order, frame_id=self.frame_id,
                      background_receive=True,
                      joint_index=port._subscriptions["joint_state"], imu_index=port._subscriptions.get("imu"))
        if port._paired:
            config["inspection"] = port._paired[0]
        elif port._accepted:
            config["inspection"] = {role: values[0] for role, values in port._accepted.items()}
        self.api.stream_start(self.handle, self.index, config, port.io["rates"]["command_hz"],
                              guard.target_timeout, lease.deadline)
        port._paired = None  # only the native cache tracks pairs until close
        guard._periodic = True

    def _frame_id(self, raw):
        if "frame_id" in self.fields:
            return _field(raw, self.source.get("frame_id", self.fields["frame_id"]))
        return None

    def heartbeat(self):
        # A scheduling delay cannot extend a browser's original pulse.
        self.api.stream_heartbeat(self.handle, self.lease.deadline)

    def _finish_row(self, summary):
        last, longest, gap, late, prepare, publish = summary
        row = self.log.active if self.log is not None else None
        if row is not None and last >= self.first:
            row.last_write, row.writes = last, last - self.first + 1
            row.max_send_ms = longest * 1000
            row.max_write_gap_ms = gap * 1000
            if gap:
                row.gap_late_ms = late * 1000
                row.gap_prepare_ms = prepare * 1000
                row.gap_publish_ms = publish * 1000

    def submit(self, token, frame):
        # The native receiver owns order, frame ID and live header updates.
        queued = self.guard.clock()
        self.api.stream_submit(self.handle, self.index, token, self.fields, frame.expires_at)
        row = self.log.ready if self.log is not None else None
        if row is not None:
            row.state = "submitted"
            row.max_prepare_ms = (queued - row.requested_at) * 1000 - row.reply_ms
        self.pending = frame, row, queued

    def collect(self, *, wait=False):
        if self.pending is not None:
            self._confirm(self.api.stream_ack(self.handle, wait))

    def _confirm(self, receipt):
        if receipt is None:
            return
        summary, before, after = receipt
        frame, row, queued = self.pending
        self.pending = None
        self._finish_row(summary)
        self.first = summary[0] + 1
        self.port.publish_attempted = True
        self.guard.confirm_sent(frame, published_at=after)
        if row is not None:
            self.log.active = row
            row.slot_wait_ms = (before - queued) * 1000
            row.wrote(self.first, before, after, self.guard.output_deadline)
        if self.on_written is not None:
            self.on_written(frame, after)

    def close(self):
        if not self.closed:
            summary, attempted, self.error, receipt, feedback = self.api.stream_stop(self.handle)
            self.closed = True
            self.port.publish_attempted |= attempted
            self.port.last_stream_sequence = summary[0]
            self.port._stream = None
            self.guard._periodic = False
            # Join first. A publish in flight can succeed during cancellation.
            self._confirm(receipt)
            if self.pending is not None:
                _, row, _ = self.pending
                if row is not None:
                    row.state = "failed" if self.error else "cancelled"
                self.pending = None
                self.guard.pending = None
            self._finish_row(summary)
            if feedback is not None:
                self.port._adopt_feedback(feedback)
        return self.error
