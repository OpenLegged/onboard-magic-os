"""Run joint calibration against a fictional native receiver and periodic writer."""

import math
from dataclasses import replace
from unittest.mock import Mock

import pytest

from omo._errors import AuthorityError
from omo.adapter import load_manifest
from omo.adapter.manifest import _validate_profile
from omo.real import describe, inspect_graph, live
from omo.real.commands import CommandEncoder
from omo.real.ros_port import _Publishers
from omo.real.sine import Sine
from omo.torque_speed import TorqueSpeed
from tests.omo.conftest import EXAMPLE
from tests.omo.test_real_graph import Graph, peer
from tests.omo.test_real_sine import SETTINGS
from tests.omo.test_real_supervisor import managed as managed
from tests.omo.test_real_supervisor import rig as rig


def _split_samples(port, report):
    """Rebuild the inspection from two one-joint messages per sample."""
    report["vendor_map"] = port.manifest.document["joints"]["vendor_map"]
    for sample in report["samples"]:
        raw, messages = sample["joint_state"], {}
        for key, name in report["vendor_map"].items():
            i = raw["name"].index(name)
            messages[f"inputs.{key}"] = {k: [v[i]] if isinstance(v, list) else v for k, v in raw.items()}
        received = dict.fromkeys(messages, sample["received_s"])
        sample.update(port._mapped.snapshot(messages, received, receipt=False)[0])


def _arm(managed, mapped, *, control=None):
    guard, clock = managed.guard, managed.clock
    doc = guard.manifest.document
    doc["behaviors"]["hold"] = {
        "mode": "position_pd", "kp": {"joint0": 10, "joint1": 20}, "kd": {"joint0": .5, "joint1": .8},
    }
    doc["protection"]["sender_watchdog"].update(ttl_s=.04, health_s=.5)
    graph = Graph()
    if mapped:
        joint = doc["io"].pop("joint_state")
        command = doc["io"].pop("joint_command")
        kind = "sensor_msgs/msg/JointState"
        inputs = doc["io"]["inputs"] = {}
        outputs = doc["io"]["outputs"] = {}
        for name in ("joint1", "joint0"):
            inputs[name] = dict(joint, topic=f"/bench/{name}/state", joints=[name])
            outputs[name] = dict(node=command["node"], topic=f"/bench/{name}", type=kind,
                                 fields={"name": "name", "position": "position"}, joints=[name])
            graph.publishers[f"/bench/{name}/state"] = [peer("driver", kind)]
            graph.publishers[f"/bench/{name}"] = []
        graph.get_subscriptions_info_by_topic = lambda _: [peer("driver", kind, "RELIABLE")]
    guard.manifest = _validate_profile(doc, control=control).for_live("demo", calibration=True)
    guard.ttl = .04
    report = describe(guard.manifest)
    inspect_graph(graph, report)
    managed.report["endpoints"] = report["endpoints"]
    port = live.RosPort(guard.manifest, guard.target, output=True)
    if mapped:
        _split_samples(port, managed.report)
    guard.acquire_and_arm(managed.inspect, managed.consent, sleep=clock.sleep)

    api = Mock()
    port._inspected = True
    port._node = Mock(api=api, handle="node")
    if mapped:
        port._publisher = _Publishers({f"outputs.{key}": Mock(index=i) for i, key in enumerate(outputs)}, {})
    else:
        port._publisher = Mock(index=0)
    port._inputs = {key: ep for key, ep in port.endpoints.items() if ep["direction"] == "read"}
    port._subscriptions = {key: i for i, key in enumerate(port._inputs)}
    port._transport, port._check_writer = Mock(native=True), Mock()
    port._source = managed.report["samples"][-1]["joint_state"]
    port._now_ns = lambda: 100_024_000_000 + round(clock() * 1e9)
    port._encode_command = CommandEncoder(guard.manifest)
    port._build_command = Mock(side_effect=lambda values: values["sequence"])
    api.prepare_outputs.side_effect = lambda *_: api.prepare_outputs.call_count

    def sample(handle):
        seq = api.stream_sample.call_count
        raw = dict(port._source, position=[.201 + seq * .001, -.3])
        if mapped:
            raw.update(stamp=100.020 + clock(), latest_stamp=100.020 + clock())
        else:
            raw["header"] = {"stamp": {"sec": 100, "nanosec": 20_000_000 + round(clock() * 1e9)}}
        return (clock(), port._now_ns(), raw, seq), None

    api.stream_sample.side_effect = sample
    return port, api


@pytest.mark.parametrize("mapped", [False, True])
@pytest.mark.parametrize("end", ["completed", "cancelled", "waiting", "inflight", "fault"])
def test_calibration_uses_native_receipts_for_pacing_and_display(managed, monkeypatch, mapped, end):
    port, api = _arm(managed, mapped)
    guard, clock = managed.guard, managed.clock
    sine = Sine(guard.manifest, {**SETTINGS, "duration": .017})
    views, earliest_writes, log = [], [], live.ControlLog()
    writes = interrupts = 0

    def summary():
        return writes, .0002, .005, .0001, .0002, .0001

    def submit(handle, index, token, fields, expires, earliest=0.):
        assert (handle, index) == ("node", 0) and expires > clock()
        assert token == api.stream_submit.call_count < 10
        assert earliest < expires
        earliest_writes.append(earliest)

    def acknowledge(handle, wait, interruptible=False):
        nonlocal writes, interrupts
        if not wait:
            return None
        if writes and end == "fault":
            raise AuthorityError("native feedback lost")
        if writes and end == "waiting":
            # The first short wait renews the lease. The next one observes cancellation.
            interrupts += 1
            assert interruptible and interrupts <= 2
            clock.sleep(.002)
            return False
        if writes and guard.first_control_at + sine.duration_s <= clock() + .005:
            # The configured end wins over the next slot. No receipt exists for that target.
            clock.sleep(max(0., guard.first_control_at + sine.duration_s - clock()) + .0001)
            return None
        previous = summary()
        clock.sleep(.005)
        writes += 1
        published = clock()
        assert published - .0001 >= earliest_writes[-1]
        if writes == 1:
            # The native writer repeats the target before Python gets its first receipt.
            clock.sleep(.005)
            writes += 1
        return previous, published - .0001, published

    def display(view):
        if isinstance(view, live._Display):
            assert guard.sent_sequence == view.sent.sequence
            views.append(view)

    error = "native feedback lost" if end == "fault" else None

    def stop(handle):
        receipt = acknowledge(handle, True) if end == "inflight" else None
        return summary(), bool(writes), error, receipt, None

    api.stream_submit.side_effect = submit
    api.stream_ack.side_effect = acknowledge
    api.stream_stop.side_effect = stop
    cancel = end in ("cancelled", "inflight")
    alive = Mock(deadline=1., user_stop=False,
                 side_effect=lambda: interrupts < 2 and (not cancel or api.stream_submit.call_count < 2))
    monkeypatch.setattr(live.time, "sleep", lambda _: pytest.fail("native writer owns calibration timing"))
    recorder = Mock()
    if error:
        with pytest.raises(AuthorityError, match=error):
            live._send_loop(guard, port, alive, display, sine=sine, log=log, recorder=recorder)
    else:
        live._send_loop(guard, port, alive, display, sine=sine, log=log, recorder=recorder)
        assert guard.reason == ("completed" if end == "completed" else "requested")

    # Only confirmed targets, including the final in-flight receipt at cancellation.
    entries = recorder.append.call_args_list
    assert [call.args[1] for call in entries] == [view.sent for view in views]
    assert [call.kwargs["write_sequence"] for call in entries] == [1, 3, 4][:len(views)]
    assert [call.kwargs["step"] for call in entries] == list(range(1, len(views) + 1))
    api.stream_start.assert_called_once()
    assert api.stream_start.call_args.args[2]["duration_s"] == sine.duration_s
    assert api.stream_start.call_args.args[2]["imu_index"] is None
    assert api.stream_start.call_args.args[3] == 200
    api.stream_stop.assert_called_once_with("node")
    port._transport.publish.assert_not_called()
    assert port._stream is None
    # A mapped writer may have exposed a partial batch before reporting its fault.
    assert port.last_stream_sequence == writes + int(mapped and error is not None)
    assert guard.released and managed.lock.closed
    if mapped:
        assert len(api.stream_start.call_args.args[2]["writers"]) == 2
        assert len(api.stream_start.call_args.args[2]["sources"]) == 2
        api.bind_outputs.assert_called_once()
        assert api.prepare_outputs.call_count == api.stream_submit.call_count
        port._build_command.assert_not_called()
    if cancel:
        assert sum(call.args[1] for call in api.stream_ack.call_args_list) == 1
    if end == "waiting":
        assert interrupts == 2 and api.stream_heartbeat.call_count == 3
    if end in ("cancelled", "waiting", "fault"):
        assert len(views) == 1 and api.stream_submit.call_count == 2
        assert log.rows[-1].state == ("failed" if error else "cancelled")
        return
    if end == "inflight":
        assert [row.writes for row in log.rows] == [2, 1]
        assert [v.elapsed for v in views] == pytest.approx([0., .005])
    else:
        assert [row.writes for row in log.rows] == [2, 1, 1, 0]
        assert log.rows[-1].state == "cancelled"
        assert [v.elapsed for v in views] == pytest.approx([0., .005, .010])
        # The next command is ready at the second ACK but must respect the previous write's slew limit.
        delta = .1 * (math.sin(math.tau * .010) - math.sin(math.tau * .005))
        assert earliest_writes[2] == pytest.approx(.015 + delta)
    for i, view in enumerate(views):
        assert view.sequence == 0 and view.stats is None
        sample = view.render(guard.manifest, None)
        assert sample["imu"] is None
        assert sample["joints"]["joint0"]["position"] == pytest.approx(.102 + i * .001)
        targets = sample["command"]["targets"]
        assert targets["joint0"]["position"] == targets["joint0"]["reference"] == pytest.approx(.102)
        expected = .3 + .1 * math.sin(math.tau * view.elapsed)
        assert targets["joint1"]["reference"] == targets["joint1"]["position"] == pytest.approx(expected)


@pytest.mark.parametrize("curves", [False, True])
def test_native_calibration_repeats_pd_references_even_with_torque_speed_curves(managed, curves):
    control = load_manifest(EXAMPLE).control
    if curves:
        limits = dict.fromkeys(("joint0", "joint1"), TorqueSpeed(5, 2, 4))
        control = replace(control, torque_speed=limits)
    port, api = _arm(managed, mapped=False, control=control)
    guard = managed.guard
    port.enable(guard)
    sender = live.Sender(guard, send_checked=port.send, stop=port.stop)
    lease = Mock(deadline=1.)
    stream = sender.delegate(port, "position_pd", lease, None, per_write=True, duration_s=.1)
    assert stream is not None and api.stream_start.call_args.args[2]["repeat"] is True
    api.stream_stop.return_value = ((0, 0, 0, 0, 0, 0), False, None, None, None)
    stream.close()


def exercise_calibration(port, expected):
    """Shared assertions for the ROS 1 and ROS 2 loopback drivers."""
    from io import BytesIO
    from unittest.mock import patch

    from omo.real.supervisor import MotionConsent, Supervisor
    from tests.omo.support import START, STOP, Board

    board = Board()
    guard = Supervisor(port.manifest, "demo", 1, "s1", ttl_s=.3, health_s=.3, confirmation_s=.1)
    with patch("omo.authority.device_lock", return_value=BytesIO()):
        guard.acquire_and_arm(port.inspect_health, MotionConsent("demo", 1), runner=board.runner)
    sine = Sine(port.manifest, dict(joint="joint1", frequency=1., amplitude=.03, duration=.2))
    views, log = [], live.ControlLog()
    lease = Mock(deadline=guard.clock() + 5., return_value=True)
    live._send_loop(guard, port, lease, views.append, sine=sine, log=log)

    assert guard.released and guard.reason == "completed" and board.calls == START + STOP
    assert port._stream is None and port._publisher is None and port._watch is None
    assert port.last_stream_sequence == sum(row.writes for row in log.rows) >= 3
    frames = [v for v in views if isinstance(v, live._Display)]
    assert len(frames) == sum(row.writes > 0 for row in log.rows) >= 3
    if len(frames) < len(log.rows):
        assert len(log.rows) == len(frames) + 1 and log.rows[-1].state == "cancelled"
    assert frames[0].elapsed == 0 and .1 < frames[-1].elapsed < sine.duration_s
    for view in frames:
        assert view.state.imu is None and not view.state.measurements
        assert [j.position for j in view.state.joints] == pytest.approx(expected)
        assert view.reference.targets == view.sent.targets
