"""Paired HIL over generic ROS topics. No ROS installation or hardware."""
import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace

import pytest

from omo import transport
from omo.bus import COMMAND, INFO, RECEIPT, STATE
from omo.contract import ACTIVE, CONTROL, Receipt
from omo.hil.timing import HilTiming
from omo.manage import Refused
from omo.remote import RemoteAdapter
from omo.ros.managed import RosSimulation, controller_bus
from tests.omo.test_local import Browser
from tests.omo.test_ros import Graph, Node, Publisher, stand_in
from tests.omo.test_web_sim import BROWSER, FRAME, INITIAL
from tests.omo.test_wire import soon


@pytest.fixture
def paired(monkeypatch):
    stand_in(monkeypatch)
    page = Browser()
    web = RosSimulation(page, "/omo", timeout=1.)
    page.handshake()
    host = Node("omo_host")
    polls = []

    def receiver(publisher):
        topic = publisher.args[1]
        polls.append(topic)
        return sum(topic in node.subscriptions for node in publisher.node.graph.nodes)

    def simulation_node(name, **options):
        assert name == "omo_web_sim" and options["namespace"].startswith("/omo/sim/run_")
        node = Node(name)
        Graph(node, host)
        return node

    monkeypatch.setattr(Publisher, "get_subscription_count", receiver, raising=False)
    monkeypatch.setattr(sys.modules["rclpy.node"], "Node", simulation_node)
    with web.attach(page.connection) as namespace:
        pass
    bus = controller_bus(host, namespace, 1.)
    try:
        yield web, bus, page, polls
    finally:
        web.disconnect()
        bus.dispose()


def test_managed_ros_late_join_all_steps_generations_and_telemetry(paired):
    web, bus, page, polls = paired
    timing = HilTiming()
    web.set_timing(timing)
    adapter = RemoteAdapter(bus, timeout_s=1.)
    assert (adapter.info, adapter.state()) == (BROWSER, INITIAL)
    for topic in (INFO, STATE):
        policy = web._node.publishers[bus.name(topic)].args[2]
        assert policy["durability"] == "transient local" and policy["reliability"] == "reliable"
    received = []
    page.subscribe(COMMAND, received.append)
    telemetry = {"metrics": {"policy": 2}, "calls": 7, "compute_ms": 2., "inference_ms": .4,
                 "readback": {}, "receipt_ms": None}
    with ThreadPoolExecutor(max_workers=1) as worker:
        for seq in (1, 2):
            frame = replace(FRAME, sequence=seq, expires_at=seq * .02 + .02)
            future = worker.submit(adapter.command, frame, telemetry=telemetry)
            soon(lambda expected=frame: web._pending == expected)
            page.spin(.01)
            assert transport.decode_web_command(received.pop()) == (frame, telemetry)
            state = replace(INITIAL, sequence=seq, status=ACTIVE, session=FRAME.session,
                            stamp=seq * .02, qpos=(float(seq),))
            receipt = Receipt(True, seq, None, (seq - 1) * .02, "sim", 1, FRAME.session, CONTROL)
            page.publish(RECEIPT, transport.encode_receipt(receipt))
            page.publish(STATE, transport.encode_state(state))
            page.spin(.01)
            assert future.result().accepted
            assert adapter.advance() is not None and adapter.state() == state
    assert polls.count(bus.name(COMMAND)) == polls.count(bus.name(RECEIPT)) == 1
    assert [(row.sequence, row.status, row.calls) for row in timing.rows] == [
        (1, "completed", 7), (2, "completed", 7)]
    assert all(row.receipt_ms is not None for row in timing.rows)


def test_managed_ros_reset_waits_for_host_and_discards_stale_callbacks(paired):
    web, bus, page, _ = paired
    bus.publish(COMMAND, transport.encode_frame(FRAME))
    soon(lambda: web._pending == FRAME)
    with ThreadPoolExecutor(max_workers=1) as worker:
        reset = worker.submit(web.request_reset, page.connection)
        bus.spin(.5)
        assert bus.reset_requested and not reset.done()
        web._confirm("old-ticket")
        assert not reset.done()
        bus.reset_requested()
        reset.result(timeout=1.)
        assert bus.reset_requested is None
    old = web.bus.name(COMMAND)
    node = web._node
    web.disconnect()
    assert node.destroyed
    page.connection += 1
    page.handshake()
    with web.attach(page.connection):
        assert web.bus.name(COMMAND) != old
    with pytest.raises(Refused):
        web.request_reset(page.connection - 1)


def test_managed_ros_lost_connection_does_not_forward_or_retain_reset(paired):
    web, bus, page, _ = paired
    bus.publish(COMMAND, transport.encode_frame(FRAME))
    soon(lambda: web._pending == FRAME)
    with ThreadPoolExecutor(max_workers=1) as worker:
        reset = worker.submit(web.request_reset, page.connection)
        bus.spin(.5)
        assert bus.reset_requested
        web.disconnect()
        with pytest.raises(Refused, match="disconnected"):
            reset.result(timeout=1.)
    page.revoked = True
    with pytest.raises(Refused, match="disconnected"), web.attach(page.connection):
        pytest.fail("revoked page cannot attach")
