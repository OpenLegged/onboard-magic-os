"""The Q1 scripts without ROS 2: a frame carries damping only, and a start needs a clear entry."""
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

Q1 = Path(__file__).resolve().parents[2] / "adapters" / "q1"


def load(name):
    """A standalone script under adapters/q1, imported without ROS 2."""
    spec = importlib.util.spec_from_file_location(f"q1_{name}", Q1 / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def sender():
    return load("sender")


@pytest.fixture(scope="module")
def probe():
    return load("probe")


class Header:
    def __init__(self):
        self.stamp = None
        self.frame_id = ""
        self.sequence = 0
        self.meas_stamp = None


class Joint:
    def __init__(self):
        self.name = ""
        self.position = 0.0
        self.velocity = 0.0
        self.effort = 0.0
        self.stiffness = 0.0
        self.damping = 0.0


class Array:
    def __init__(self):
        self.header = Header()
        self.joints = []


def test_frame_keeps_the_state_order_and_carries_damping_only(sender):
    frame = sender.Frame(Array, Joint, ["arm", "knee", "hip"], "state-frame")
    assert [joint.name for joint in frame.message.joints] == ["arm", "knee", "hip"]
    for positions in ([0.1, -0.2, 0.3], [-1.0, 0.0, 1.5]):
        frame.fill(positions, 5.0, "now", "measured", 12)
        joints = frame.message.joints
        assert [joint.position for joint in joints] == positions
        assert [joint.damping for joint in joints] == [5.0, 5.0, 5.0]
        assert [joint.stiffness for joint in joints] == [0.0, 0.0, 0.0]
        assert [joint.velocity for joint in joints] == [0.0, 0.0, 0.0]
        assert [joint.effort for joint in joints] == [0.0, 0.0, 0.0]
    assert frame.message.header.frame_id == "state-frame"
    assert (frame.message.header.stamp, frame.message.header.meas_stamp) == ("now", "measured")
    assert frame.message.header.sequence == 12


def test_frame_refuses_a_state_with_another_number_of_joints(sender):
    frame = sender.Frame(Array, Joint, ["arm", "knee"], "state-frame")
    with pytest.raises(ValueError):
        frame.fill([0.1], 5.0, None, None, 1)


def test_only_frames_numbered_inside_its_own_range_are_the_senders(sender):
    first = sender.FIRST_SEQUENCE
    assert sender.is_own_frame(first, first + 3)
    assert sender.is_own_frame(first + 2, first + 3)
    assert not sender.is_own_frame(first - 1, first + 3)
    assert not sender.is_own_frame(first + 3, first + 3)
    assert not sender.is_own_frame(0, first + 3)


def test_a_quiet_topic_with_a_flowing_state_is_clear(sender):
    assert (
        sender.settle_problem(
            foreign_frames=0, foreign_writers=[], state_rate=700.0, min_state_rate=50.0
        )
        is None
    )


@pytest.mark.parametrize(
    ("problem", "text"),
    [
        (dict(foreign_frames=440, foreign_writers=["runtime"], state_rate=700.0, min_state_rate=50.0),
         "another writer is on the command topic: runtime"),
        (dict(foreign_frames=440, foreign_writers=[], state_rate=700.0, min_state_rate=50.0),
         "received 440 command frame(s)"),
        (dict(foreign_frames=0, foreign_writers=["runtime"], state_rate=12.0, min_state_rate=50.0),
         "12.0 Hz"),
    ],
)
def test_a_start_is_refused_when_the_topic_is_not_proven_clear(sender, problem, text):
    reason = sender.settle_problem(**problem)
    assert reason is not None and text in reason


def test_the_default_damping_is_the_standby_value(sender):
    args = sender.parse_args([])
    assert sender.STANDBY_DAMPING == 5.0
    assert args.damping == 5.0
    assert not args.check and not args.dry_run


@pytest.mark.parametrize(
    "argv",
    [
        ["--damping", "-1"],
        ["--damping", "nan"],
        ["--damping", "inf"],
        ["--rate", "0"],
        ["--rate", "4000"],
        ["--duration", "-1"],
        ["--settle", "0"],
        ["--max-state-age", "0"],
        ["--check", "--dry-run"],
    ],
)
def test_values_that_would_make_the_run_unsafe_or_unclear_are_refused(sender, argv):
    with pytest.raises(SystemExit):
        sender.parse_args(argv)


def test_probe_counts_every_node_but_the_caller(probe):
    publishers = [
        SimpleNamespace(node_name="runtime"),
        SimpleNamespace(node_name="runtime"),
        SimpleNamespace(node_name="omo_q1_sender"),
    ]
    assert probe.other_nodes(publishers, None) == ["omo_q1_sender", "runtime"]
    assert probe.other_nodes(publishers, "omo_q1_sender") == ["runtime"]
    assert probe.other_nodes([], None) == []


class Clock:
    """A clock the test moves: sleeping advances it, nothing really waits."""

    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class Graph:
    """A node whose writer list and node count change at scripted times, in seconds."""

    def __init__(self, clock, changes):
        self.clock, self.changes = clock, changes

    def _state(self):
        elapsed, writers, nodes = self.clock.now - 100.0, [], 1
        for at, writers_then, nodes_then in self.changes:
            if elapsed < at:
                break
            writers, nodes = writers_then, nodes_then
        return writers, nodes

    def get_publishers_info_by_topic(self, topic):
        return [SimpleNamespace(node_name=name) for name in self._state()[0]]

    def get_node_names_and_namespaces(self):
        return [("me", "/")] + [(f"node{i}", "/") for i in range(self._state()[1] - 1)]

    def destroy_node(self):
        pass


class Rclpy:
    """Just enough of ROS 2 for the probe's main."""

    def __init__(self, node):
        self.node = node

    def init(self):
        pass

    def create_node(self, name):
        return self.node

    def ok(self):
        return True

    def shutdown(self):
        pass


def settle(probe, changes):
    """What the probe decides on a scripted graph, and the clock: how long it took."""
    clock = Clock()
    return clock, probe._settle(
        Graph(clock, changes), probe.parse_args([]), clock.monotonic, clock.sleep
    )


def test_a_writer_that_takes_seconds_to_appear_is_counted(probe):
    # Measured on the board: the list starts empty, and the writer appears after 2.3 s.
    clock, (writers, seen) = settle(
        probe, [(0, [], 10), (1.5, [], 14), (2.3, ["runtime"], 22), (2.8, ["runtime"], 24)]
    )
    assert (writers, seen) == (["runtime"], True)
    assert 3.2 <= clock.now - 100.0 <= 3.7  # once its list is stable, not after the whole wait


def test_a_writer_that_comes_and_goes_before_the_wait_ends_is_zero(probe):
    clock, verdict = settle(probe, [(0, [], 10), (2.3, ["runtime"], 22), (2.9, [], 24)])
    assert verdict == ([], True)
    assert clock.now - 100.0 >= probe.parse_args([]).max_wait


def test_zero_is_only_given_after_the_whole_wait(probe):
    clock, verdict = settle(probe, [(0, [], 10), (1.0, [], 24)])
    assert verdict == ([], True)
    assert clock.now - 100.0 >= probe.parse_args([]).max_wait


def test_a_node_list_still_changing_at_the_end_gives_no_verdict(probe):
    clock, verdict = settle(probe, [(0, [], 10), (5.5, [], 12), (5.9, [], 13)])
    assert verdict == (None, True)


def test_a_writer_list_still_changing_at_the_end_gives_no_verdict(probe):
    clock, verdict = settle(probe, [(0, [], 24), (5.0, ["runtime"], 24), (5.6, [], 24)])
    assert verdict == (None, True)


def test_the_probe_prints_a_count_or_nothing(probe, monkeypatch, capsys):
    for changes, out, code in (
        ([(0, [], 24)], "0\n", 0),
        ([(0, [], 10), (5.9, [], 13)], "", probe.EXIT_UNREADABLE),
        ([(0, [], 1)], "", probe.EXIT_UNREADABLE),  # alone in the graph: nothing to read
    ):
        clock = Clock()
        monkeypatch.setitem(sys.modules, "rclpy", Rclpy(Graph(clock, changes)))
        assert probe.main([], clock=clock.monotonic, sleep=clock.sleep) == code
        assert capsys.readouterr().out == out
