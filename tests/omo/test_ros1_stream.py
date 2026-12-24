"""Native ROS 1 live port and periodic sender against an isolated rospy driver."""

import importlib.util
import logging
import subprocess
import sys
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from botlab.compat import zip

from omo import _clock as time
from tests.omo.test_ros1_loopback import _device, _driver_profile, _end_output, _environment

_RUN = [sys.executable, "-m", "tests.omo.test_ros1_stream"]


def test_native_ros1_stream(tmp_path):
    if importlib.util.find_spec("omo._ros1_native") is None:
        pytest.skip("native ROS 1 extension is not built")
    subprocess.run(_RUN, env=_environment(tmp_path), check=True, timeout=45)


def _driver():
    with _device() as driver:
        for case in ("normal", "order", "takeover", "graph", "slow_graph", "stale", "target", "lease", "disconnect"):
            commands = driver.commands
            commands.clear()
            driver.stops.clear()
            driver.names = ["B", "A"]
            driver.manual = driver.paused = False
            competing = None
            with subprocess.Popen([*_RUN, case], stdout=subprocess.PIPE, text=True) as child:
                try:
                    assert child.stdout.readline().strip() == "armed", case
                    if case == "order":
                        driver.names = ["A", "B"]
                    elif case == "takeover":
                        driver.manual = True
                    elif case == "graph":
                        competing = driver.rospy.Publisher("targets", driver.msg.JointCommand, queue_size=1)
                    elif case == "stale":
                        driver.paused = True
                    elif case == "disconnect":
                        driver.sink.unregister()
                    if case not in ("normal", "slow_graph"):
                        # Verify silence on the wire while the controller sleeps.
                        time.sleep(.25)
                        count = len(commands)
                        time.sleep(.07)
                        assert len(commands) == count, case
                    assert child.wait(timeout=6) == 0, case
                finally:
                    if child.poll() is None:
                        child.kill()
                    if competing is not None:
                        competing.unregister()
            assert len(commands) > 1, case
            assert not driver.stops, case
            measured = {c.measured.to_nsec() for c in commands}
            assert measured <= driver.stamps, case
            if case in ("normal", "slow_graph"):
                assert len(measured) > 2  # The stamp advances between the two policy offers.
            assert all(list(c.position) == pytest.approx([0., .1]) for c in commands)
            assert all(b.sequence > a.sequence and b.stamp > a.stamp for a, b in zip(commands, commands[1:], strict=False))


def _controller(case):
    from omo.real.ros_port import RosPort
    from omo.ros.ros1 import shutdown_ros1
    from tests.omo.conftest import control
    from tests.omo.test_ros_port import _arm

    profile = _driver_profile()
    profile.document["io"]["rates"]["command_hz"] = 500
    profile.document["io"]["joint_state"]["fields"]["meas_stamp"] = "stamp"
    profile.document["io"]["joint_command"]["fields"]["meas_stamp"] = "measured"
    profile.document["protection"]["sender_watchdog"]["target_timeout_s"] = .15 if case == "target" else 2.
    try:
        with RosPort(profile, "demo", output=True) as port:
            sender = _arm(port)
            if case == "stale":
                sender.guard.health_s = .1
            elif case in ("normal", "slow_graph", "lease", "target"):
                sender.guard.health_s = None
            assert port._transport.native and port._transport.ros1
            # A sender tick, including first-stage authority checks, must never
            # initiate Master discovery after the port has been armed.
            refresh = port._node.refresh_graph
            port._node.refresh_graph = Mock(side_effect=AssertionError("synchronous graph lookup"))
            lease = SimpleNamespace(deadline=time.monotonic() + (.15 if case == "lease" else 3.))
            stream = sender.delegate(port, "position_pd", lease, None)
            assert stream is not None

            def offer(index):
                health, _, _ = port.sample()
                sender.guard.tick(health)
                frame = control(sequence=index, target_id="demo", expires_at=time.monotonic() + .2)
                sender.guard.submit(frame)
                assert port.send(frame)
                assert sender.guard.pending is frame
                stream.collect(wait=True)
                assert sender.guard.pending is None
                return sender.guard.first_control_at

            first = offer(1)
            time.sleep(.05)
            assert port.stream_health().inputs_fresh
            print("armed", flush=True)
            if case in ("normal", "slow_graph"):
                if case == "slow_graph":
                    # Block a background check for longer than the former
                    # graph deadline while the real TCPROS links stay healthy.
                    started, resume = threading.Event(), threading.Event()

                    def delayed_check():
                        started.set()
                        resume.wait(2)

                    port._watch._verify = delayed_check
                    assert started.wait(.5)
                # No Python publication between decisions. Both headers and
                # feedback keep advancing while the policy is sleeping.
                time.sleep(.95)
                offer(2)
                if case == "slow_graph":
                    resume.set()
                elapsed = sender.guard._sent_at - first
                writes = stream.first - 1
                print(f"ROS 1 periodic sender: {writes} intervals, {writes / elapsed:.2f} Hz", file=sys.stderr)
                assert writes > 200 and not stream.closed
                _end_output(port, sender)
                assert stream.closed and not stream.error
            else:
                time.sleep(.4)
                expected = {
                    "order": "joint order", "takeover": "manual takeover", "stale": "stale",
                    "target": "command expired since first publish", "lease": "control link lost",
                }.get(case, "writer revoked")
                assert expected in stream.close(), (case, stream.error)
            port._node.refresh_graph.assert_not_called()
            port._node.refresh_graph = refresh
            if case not in ("normal", "slow_graph"):
                port.detach_writer()
    finally:
        shutdown_ros1()


if __name__ == "__main__":
    if sys.argv[1:]:
        _controller(sys.argv[1])
    else:
        logging.getLogger("rosout")
        _driver()
