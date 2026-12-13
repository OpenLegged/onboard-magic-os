"""Read-only probes with fake systemd, procfs and ROS discovery."""
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from omo import ownership_probe as probe


@pytest.mark.parametrize(("load", "state", "pid", "expected"), [
    ("loaded", "active", "42", 0),
    ("loaded", "inactive", "0", 3),
    ("loaded", "failed", "0", 2),
    ("loaded", "active", "0", 2),
    ("loaded", "inactive", "42", 2),
    ("loaded", "deactivating", "42", 2),
    ("loaded", "activating", "0", 2),
    ("loaded", "active", "?", 2),
    ("loaded", "inactive", "-0", 2),
    ("not-found", "inactive", "0", 2),
])
def test_systemd(monkeypatch, load, state, pid, expected):
    calls = []

    def status(argv, **kwargs):
        calls.append(argv)
        return f"MainPID={pid}\nLoadState={load}\nActiveState={state}\n"

    monkeypatch.setattr(subprocess, "check_output", status)
    assert probe.main(["systemd", "controller.service"]) == expected
    assert calls == [["/usr/bin/systemctl", "show", "--property=LoadState,ActiveState,MainPID",
                      "--", "controller.service"]]


def test_inconclusive_on_command_error(monkeypatch):
    def fail(*args, **kwargs):
        raise subprocess.CalledProcessError(3, "systemctl")

    monkeypatch.setattr(subprocess, "check_output", fail)
    assert probe.main(["systemd", "controller.service"]) == 2


def test_isolated_script_rejects_unsafe_name():
    result = subprocess.run([sys.executable, "-I", "-B", probe.__file__, "systemd", "*.service"],
                            capture_output=True)
    assert result.returncode == 2 and not result.stdout


@pytest.fixture
def managed(tmp_path, monkeypatch):
    proc = tmp_path / "proc"
    proc.mkdir()
    state = tmp_path / "controller.state"
    binary = tmp_path / "controller"
    binary.touch()
    monkeypatch.setattr(probe, "_PROC", proc)
    monkeypatch.setattr(probe, "_systemd", lambda name: 0 if name == "manager.service" else 2)

    def process(pid, parent=1, executable=binary, status="S"):
        d = proc / str(pid)
        d.mkdir()
        (d / "stat").write_text(f"{pid} (some ) name) {status} {parent} 212\n")
        (d / "exe").symlink_to(executable)
        return d

    args = ["process", str(state), str(binary), "manager.service"]
    return SimpleNamespace(state=state, proc=proc, process=process, args=args)


def test_process_checks_executable_and_manager_lineage(managed):
    m = managed
    assert probe.main(m.args) == 3
    assert probe.main([*m.args[:-1], "missing.service"]) == 2
    m.state.write_text("controller\ndate\nstamp\n45\n")
    assert probe.main(m.args) == 2  # Stale launcher entry.
    m.process(45, executable="/usr/bin/launcher")
    m.process(49, 45, "/usr/bin/wrapper")
    m.process(50, 49)
    assert probe.main(m.args) == 0
    m.state.write_text("controller\ndate\nstamp\n50\n")
    assert probe.main(m.args) == 0
    m.state.write_text("controller\ndate\nstamp\n78\n")
    assert probe.main(m.args) == 2
    m.state.unlink()
    assert probe.main(m.args) == 2  # A running binary despite missing manager state.


def test_unreadable_or_malformed_state_never_means_inactive(managed, monkeypatch):
    m = managed
    assert probe.main(["process", "relative", *m.args[2:]]) == 2
    assert probe.main(["process", str(m.proc / "missing" / "entry"), *m.args[2:]]) == 2
    m.state.symlink_to(m.proc / "missing")
    assert probe.main(m.args) == 2
    m.state.unlink()
    m.state.write_text("invalid\n")
    assert probe.main(m.args) == 2
    m.state.unlink()

    def deny(self):
        raise PermissionError

    m.process(50)
    monkeypatch.setattr(Path, "readlink", deny)
    assert probe.main(m.args) == 2


def test_manager_or_state_changed_during_scan(managed, monkeypatch):
    manager = iter([0, 2])
    monkeypatch.setattr(probe, "_systemd", lambda _: next(manager))
    assert probe.main(managed.args) == 2
    monkeypatch.setattr(probe, "_systemd", lambda _: 0)
    records = iter([None, 17])
    monkeypatch.setattr(probe, "_state_pid", lambda _: next(records))
    assert probe.main(managed.args) == 2


@pytest.mark.parametrize("status", ["S", "T", "Z"])
def test_extra_process_or_stale_pid(managed, status):
    managed.state.write_text("controller\ndate\nstamp\n50\n")
    managed.process(50, status=status)
    if status == "S":
        managed.process(51)
    assert probe.main(managed.args) == 2


ROS = ["ros-writers", "/arm/setpoint", "/arm/driver", "example/msg/Setpoint", "6"]


@pytest.fixture
def graph(monkeypatch):
    clock = SimpleNamespace(now=0)
    monkeypatch.setattr(probe, "time", SimpleNamespace(
        monotonic=lambda: clock.now,
        sleep=lambda s: setattr(clock, "now", clock.now + s),
    ))
    peer = SimpleNamespace(node_namespace="/arm", node_name="driver",
                           topic_type=ROS[3], endpoint_gid=[0])
    node = SimpleNamespace(
        get_subscriptions_info_by_topic=lambda topic: [peer],
        get_publishers_info_by_topic=lambda topic: [],
        destroy_node=lambda: setattr(clock, "destroyed", True),
    )

    def create_node(name, **options):
        assert not options["enable_rosout"] and not options["start_parameter_services"]
        return node

    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace(
        init=lambda args: None, create_node=create_node,
        shutdown=lambda: setattr(clock, "shutdown", True),
    ))
    return node, clock


@pytest.mark.parametrize(("delay", "status", "text"), [
    (20, 0, "0\n"), (2.7, 0, "1\n"), (5.7, 2, ""),
])
def test_discovery_waits_for_writers_and_stability(graph, capsys, delay, status, text):
    node, clock = graph
    writer = SimpleNamespace(node_namespace="/", node_name="host", topic_type=ROS[3], endpoint_gid=[1])
    node.get_publishers_info_by_topic = lambda topic: [writer] if clock.now >= delay else []
    assert probe.main(ROS) == status
    assert capsys.readouterr().out == text
    assert clock.destroyed and clock.shutdown and clock.now == 6


@pytest.mark.parametrize(("index", "value"), [(2, "/wrong"), (3, "example/msg/Other"),
                                               (4, "nan"), (4, "inf"), (4, "-1")])
def test_unknown_graph_does_not_return_zero(graph, capsys, index, value):
    args = ROS.copy()
    args[index] = value
    assert probe.main(args) == 2
    assert not capsys.readouterr().out


def test_missing_receiver_and_ros_errors(graph, capsys, monkeypatch):
    graph[0].get_subscriptions_info_by_topic = lambda topic: []
    assert probe.main(ROS) == 2
    monkeypatch.setitem(sys.modules, "rclpy", None)
    assert probe.main(ROS) == 2
    assert not capsys.readouterr().out


@pytest.mark.parametrize(("name", "cmd", "expected"), [
    ("other", b"/opt/other", 3), ("other", b"/opt/controller", 2), ("controller", b"other", 2),
])
def test_hidden_executable_requires_two_unrelated_names(managed, monkeypatch, name, cmd, expected):
    entry = managed.process(50)
    (entry / "comm").write_text(name + "\n")
    (entry / "cmdline").write_bytes(cmd + b"\0--arg")

    def hidden(_):
        raise PermissionError

    monkeypatch.setattr(Path, "readlink", hidden)
    assert probe.main(managed.args) == expected
