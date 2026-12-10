"""The in-memory bus: what the node logic is tested against, and what it
promises about ROS 2 — nothing is delivered where it is published, a kept
message reaches a late subscriber, and time moves only when someone spins."""
import pytest

from omo.bus import MemoryBus


def test_a_message_waits_for_a_spin_and_time_waits_too():
    bus = MemoryBus()
    got = []
    bus.subscribe("state", got.append)
    bus.publish("state", "one")
    bus.publish("state", "two")
    assert (got, bus.now) == ([], 0.0)
    bus.spin(0.5)
    assert (got, bus.now) == (["one", "two"], 0.5)


def test_what_a_delivery_publishes_is_delivered_in_the_same_spin():
    bus = MemoryBus()
    bus.subscribe("ping", lambda text: bus.publish("pong", text + "!"))
    got = []
    bus.subscribe("pong", got.append)
    bus.publish("ping", "ping")
    bus.spin(0.1)
    assert got == ["ping!"]


def test_a_kept_message_reaches_a_subscriber_that_joins_late_and_others_do_not():
    bus = MemoryBus()
    bus.publish("info", "kept", keep=True)
    bus.publish("state", "missed")
    late, kept = [], []
    bus.subscribe("state", late.append)
    bus.subscribe("info", kept.append, keep=True)
    assert (late, kept) == ([], ["kept"])


def test_a_timer_runs_when_its_time_comes_within_a_spin():
    bus = MemoryBus()
    fired = []
    bus.every(0.02, lambda: fired.append(bus.now))
    bus.spin(0.01)
    assert (fired, bus.now) == ([], 0.01)
    bus.spin(0.045)
    assert fired == [0.02, 0.04]
    assert bus.now == pytest.approx(0.055)


def test_a_cut_bus_still_hands_over_what_was_published_before_the_cut():
    bus = MemoryBus()
    got, fired = [], []
    bus.subscribe("state", got.append)
    bus.every(0.01, lambda: fired.append(1))
    bus.publish("state", "already on the wire")
    bus.cut()
    bus.publish("state", "too late")
    bus.spin(1.0)
    assert (got, fired, bus.now) == (["already on the wire"], [], 1.0)


@pytest.mark.parametrize("call", [lambda bus: bus.spin(0), lambda bus: bus.spin(-1.0), lambda bus: bus.every(0, print)])
def test_time_and_periods_must_be_positive(call):
    with pytest.raises(ValueError):
        call(MemoryBus())
