"""One native feedback cache per live session, with an optional periodic writer."""

from __future__ import annotations

from .._errors import AdapterError
from .commands import _names
from .samples import _field


def _feedback_config(port):
    routed = any("selectors" in spec for group in ("inputs", "outputs")
                 for spec in port.io.get(group, {}).values())
    if routed or (port._mapped and port._mapped.imu_source is not None):
        if getattr(port._node.api, "VENDOR_ROUTES", None) != 1:
            raise AdapterError("rebuild the native ROS extension for vendor_map paths and shared IMU")
    if any("unused" in spec for spec in port.io.get("inputs", {}).values()):
        if getattr(port._node.api, "UNUSED_INPUTS", None) != 1:
            raise AdapterError("rebuild the native ROS extension for unused input slots")
    config = dict(io=port.io, imu_index=port._subscriptions.get("imu"),
                  receipt_clock=port.manifest.receipt_clock, background_receive=True)
    if port._mapped:
        config["sources"] = [
            (port._subscriptions[key], dict(port._inputs[key], topic=port._inputs[key]["name"]))
            for key in port._mapped.sources
        ]
        config["vendor_map"] = port.manifest.document["joints"]["vendor_map"]
        config["order"] = port._mapped.names
    else:
        config["joint_index"] = port._subscriptions["joint_state"]
    return config


class FeedbackStream:
    """Bind the live receiver alone. Observation never creates or borrows a writer."""

    def __init__(self, port):
        self.port = port
        self.api, self.handle = port._node.api, port._node.handle
        config = _feedback_config(port)
        self.api.feedback_start(self.handle, config)

    def close(self):
        self.api.feedback_stop(self.handle)
        self.port._stream = None


class CommandStream:
    """Stage a set of ROS messages per decision. Only C++ publishes it."""

    def __init__(self, port, guard, lease, log, *, mode=None, duration_s=None, repeat=True):
        self.port, self.lease, self.log = port, lease, log
        self.api, self.handle = port._node.api, port._node.handle
        self.source = port.io["joint_state"]["fields"]
        self.fields = port.io["joint_command"]["fields"]
        self.mode = mode
        config = _feedback_config(port)
        if port.dds_peers:
            config["dds_peers"] = port.dds_peers
        config.update(health_s=guard.health_s, repeat=repeat)
        if duration_s is not None:
            config["duration_s"] = duration_s
        if "outputs" in port.io:
            from .mapped_outputs import output_endpoints

            packets = output_endpoints(port.io)
            writers = port._publisher.publishers
            config["writers"] = [(writers[key].index, spec) for key, spec in packets.items()]
            self.index = config["writers"][0][0]
            # A device can use different destinations for the same measured
            # metadata. The receiver must validate it once, at its source.
            self.fields = {}
            for spec in packets.values():
                for key in ("frame_id", "meas_stamp"):
                    if key in spec["fields"]:
                        path = self.source.get(key, spec["fields"][key])
                        if self.fields.setdefault(key, path) != path:
                            raise AdapterError(f"multiple sources for command {key}")
            config["io"] = dict(port.io, joint_command={"fields": self.fields})
            layout = port._encode_command.native_outputs(port.device_id, mode, port._source, packets)
        else:
            self.index = port._publisher.index
            layout = None
        self.order = _names(self.source, port._source).copy()
        self.frame_id = self._frame_id(port._source)
        self.first = 1
        self.guard, self.pending, self.error = guard, None, None
        self.on_written = None
        self.closed = False
        config.update(order=self.order, frame_id=self.frame_id)
        if port._mapped and port._physical:
            config["inspection"] = port._physical
        elif not port._mapped and port._paired:
            config["inspection"] = port._paired[0]
        elif not port._mapped and port._accepted:
            config["inspection"] = {role: values[0] for role, values in port._accepted.items()}
        self.api.stream_start(self.handle, self.index, config, port.io["rates"]["command_hz"],
                              guard.target_timeout, lease.deadline)
        self.plan = None
        if "outputs" in port.io:
            self.fields = None  # each writer owns its prebound header paths
        if layout is not None:
            try:
                self.plan = self.api.bind_outputs(self.handle, *layout)
            except BaseException:
                self.api.stream_stop(self.handle)
                raise
        port._physical = None
        port._paired = None  # only the native cache tracks pairs until close
        guard._periodic = True

    def prepare_outputs(self, frame):
        if frame.mode != self.mode or len(frame.targets) != len(self.order):
            raise AdapterError("mapped target layout changed during streaming")
        if self.plan is None:
            port = self.port
            packets = port._encode_command.encode_checked(
                frame, joint_state=port._source, stamp=port._stamp, sequence=frame.sequence)
            return tuple(token for _, token in port._publisher.prepare(packets))
        return self.api.prepare_outputs(self.handle, self.plan, dict(frame.targets))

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
        earliest = self.guard.pending_after
        self.api.stream_submit(self.handle, self.index, token, self.fields, frame.expires_at,
                               *((earliest,) if earliest else ()))
        row = self.log.ready if self.log is not None else None
        if row is not None:
            row.state = "submitted"
            row.max_prepare_ms = (queued - row.requested_at) * 1000 - row.reply_ms
        self.pending = frame, row, queued

    def collect(self, *, wait=False):
        if self.pending is None:
            return
        if wait and callable(self.lease):
            # A low command rate or a deferred slew slot must not mask a stop
            # request. The native worker owns the slot and both deadlines.
            while (receipt := self.api.stream_ack(self.handle, True, True)) is False:
                if not self.lease():
                    return
                self.heartbeat()
        else:
            receipt = self.api.stream_ack(self.handle, wait)
        self._confirm(receipt)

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
            if self.error and attempted and "outputs" in self.port.io:
                # A partial batch may have exposed the following sequence.
                self.port.last_stream_sequence += 1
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
