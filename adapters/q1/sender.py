"""Damping-only sender for the Q1 joint-command entry.

This is OMO's first output on the robot. It takes the seat of the on-board
runtime and keeps sending the standby frames that runtime sends, so the path
from an OMO process to the motors is proven while nothing new is commanded.
It never sets a stiffness, a velocity or an effort: every frame carries, for
each joint in the order the joint state reports them, the joint's own measured
position, zero stiffness and one damping value.

What it insists on:

- The joint state flows, and nobody else is on the command topic: no other
  writer in the ROS graph and no command frame received during a settle
  window. The window opens with the first joint-state frame, because data
  starts seconds after the ROS graph already lists the publishers. Otherwise
  it exits with status 2, having published nothing.
- While it runs it watches for a second writer, in the graph and on the wire
  (a frame it did not send). Seeing one, it stops at once.
- When the joint state goes stale it stops and sends nothing more.
- On Ctrl-C, SIGTERM or a closed terminal it keeps sending damping frames for
  a moment first, so the last frame the entry saw is a damping frame.

Taking the seat is not done here: stop the on-board runtime by hand, or let
``omo.authority`` stop it and poll ``probe.py``.

    python3 sender.py --check           # report what is on the topics; publish nothing
    python3 sender.py --dry-run         # the whole run, without a publisher
    python3 sender.py                   # damping 5.0 at 500 Hz until Ctrl-C
    python3 sender.py --duration 10

Exit status: 0 when it stopped as it was asked, 2 when it refused to start,
4 when a guard stopped it, 3 on an error.

A frame goes out as soon as it is due, built from the latest joint state; the
loop never waits for a new state first. The rate it reaches is printed every
second: it is what the board's ROS 2 carries, which can be below the rate asked.
"""

from __future__ import annotations

import argparse
import math
import os
import signal
import sys
import time
from collections.abc import Callable, Sequence
from typing import Any

STATE_TOPIC = "/aima/hal/joint/state"
COMMAND_TOPIC = "/aima/hal/joint/command"
NODE_NAME = "omo_q1_sender"

# The standby damping of the on-board runtime: every joint at its own measured
# position, stiffness zero. This sender never sends anything stiffer.
STANDBY_DAMPING = 5.0

# Frames are numbered from here. A writer that counts from zero stays below it,
# so a frame inside the range is one this sender sent.
FIRST_SEQUENCE = 1 << 30

EXIT_OK = 0
EXIT_REFUSED = 2
EXIT_ERROR = 3
EXIT_GUARD = 4


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Send damping frames to the Q1 joint-command entry, and nothing else."
    )
    add = parser.add_argument
    add(
        "--damping",
        type=float,
        default=STANDBY_DAMPING,
        help="damping of every joint; the default is the on-board runtime's standby value, "
        "0 leaves the joints free",
    )
    add("--rate", type=float, default=500.0, help="frames per second (default: 500)")
    add("--duration", type=float, default=0.0, help="seconds to run; 0 runs until Ctrl-C or SIGTERM")
    add("--exit-seconds", type=float, default=0.5, help="seconds of damping frames after the stop")
    add(
        "--settle",
        type=float,
        default=3.0,
        help="seconds of quiet command topic required before the first frame, "
        "counted from the first joint-state frame",
    )
    add("--state-timeout", type=float, default=5.0, help="seconds to wait for the first joint state")
    add(
        "--min-state-rate",
        type=float,
        default=50.0,
        help="lowest joint-state rate in Hz that still proves reception works",
    )
    add("--max-state-age", type=float, default=1.0, help="stop when the joint state is older; in seconds")
    add(
        "--guard-interval",
        type=float,
        default=0.05,
        help="seconds between the cheap outside checks: state age, frames from others",
    )
    add(
        "--graph-interval",
        type=float,
        default=0.5,
        help="seconds between looks at the ROS graph for a writer that sends nothing yet",
    )
    add("--state-topic", default=STATE_TOPIC, help="joint state topic")
    add("--command-topic", default=COMMAND_TOPIC, help="joint command topic")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--check", action="store_true", help="report what is on the topics and exit; publish nothing"
    )
    mode.add_argument(
        "--dry-run",
        action="store_true",
        help="the whole run without a publisher; nothing leaves this process",
    )
    args = parser.parse_args(argv)
    if not math.isfinite(args.damping) or args.damping < 0:
        parser.error("--damping must be a finite number >= 0")
    if not math.isfinite(args.rate) or not 0 < args.rate <= 2000:
        parser.error("--rate must be above 0 and at most 2000")
    for name in ("duration", "exit_seconds"):
        _require(parser, getattr(args, name), name, zero_ok=True)
    for name in (
        "settle",
        "state_timeout",
        "min_state_rate",
        "max_state_age",
        "guard_interval",
        "graph_interval",
    ):
        _require(parser, getattr(args, name), name, zero_ok=False)
    return args


def _require(parser: argparse.ArgumentParser, value: float, name: str, *, zero_ok: bool) -> None:
    if not math.isfinite(value) or value < 0 or (value == 0 and not zero_ok):
        parser.error(f"--{name.replace('_', '-')} must be a finite number {'>=' if zero_ok else '>'} 0")


def is_own_frame(sequence: int, next_sequence: int) -> bool:
    """Whether a received frame is one this sender sent."""
    return FIRST_SEQUENCE <= sequence < next_sequence


def settle_problem(
    *, foreign_frames: int, foreign_writers: Sequence[str], state_rate: float, min_state_rate: float
) -> str | None:
    """Why the entry is not clear for a first frame, or None when it is clear."""
    if state_rate < min_state_rate:
        return f"joint state flows at {state_rate:.1f} Hz, below {min_state_rate:g} Hz; reception is not proven"
    if foreign_writers:
        return f"another writer is on the command topic: {', '.join(foreign_writers)}"
    if foreign_frames:
        return f"received {foreign_frames} command frame(s) from another writer"
    return None


class Frame:
    """One command message, reused: the state's joints in the state's order.

    Velocity, effort and stiffness are zeroed once, here; no later code path
    touches them again.
    """

    def __init__(
        self, array: Callable[[], Any], joint: Callable[[], Any], names: Sequence[str], frame_id: str
    ) -> None:
        self.names = list(names)
        self.message = array()
        for name in names:
            item = joint()
            item.name = name
            item.velocity = 0.0
            item.effort = 0.0
            item.stiffness = 0.0
            self.message.joints.append(item)
        self.message.header.frame_id = frame_id

    def fill(
        self,
        positions: Sequence[float],
        damping: float,
        stamp: Any,
        meas_stamp: Any,
        sequence: int,
    ) -> None:
        """A damping frame: every joint at its own measured position."""
        for item, position in zip(self.message.joints, positions, strict=True):
            item.position = position
            item.damping = damping
        header = self.message.header
        header.stamp = stamp
        header.meas_stamp = meas_stamp
        header.sequence = sequence


class Sender:
    """One run: settle, send damping frames, watch, leave with damping frames."""

    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.rclpy: Any = None
        self.node: Any = None
        self.executor: Any = None
        self.publisher: Any = None
        self.frame: Frame | None = None
        self.state: Any = None
        self.state_count = 0
        self.state_time = 0.0
        self.received = 0
        self.foreign_frames = 0
        self.sent = 0
        self.next_sequence = FIRST_SEQUENCE
        self.stop_reason: str | None = None
        self.opened = 0.0
        self.started = 0.0
        self._array: Any = None
        self._joint: Any = None
        self._qos: Any = None
        self._writers: list[str] = []
        self._state_rate = 0.0
        self._command_rate = 0.0
        self._seen_problem: str | None = None
        self._settled = False
        self._report_time = 0.0
        self._report_sent = 0
        self._report_state = 0

    def open(self) -> None:
        """Import ROS 2 and the vendor messages, then join the graph as a reader."""
        try:
            import rclpy
            from aimdk_msgs.msg import JointCommand, JointCommandArray, JointStateArray
        except ImportError as exc:
            raise RuntimeError(f"ROS 2 with the vendor messages is required ({exc})") from exc
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

        self.rclpy = rclpy
        self._array = JointCommandArray
        self._joint = JointCommand
        rclpy.init()
        self.node = rclpy.create_node(NODE_NAME)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.node.create_subscription(JointStateArray, self.args.state_topic, self._on_state, self._qos)
        self.node.create_subscription(
            JointCommandArray, self.args.command_topic, self._on_command, self._qos
        )
        self.opened = time.monotonic()
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, self._on_signal)

    # --- what comes in -----------------------------------------------------

    def _on_state(self, msg: Any) -> None:
        self.state = msg
        self.state_count += 1
        self.state_time = time.monotonic()

    def _on_command(self, msg: Any) -> None:
        self.received += 1
        if self.publisher is None or not is_own_frame(msg.header.sequence, self.next_sequence):
            self.foreign_frames += 1

    def _on_signal(self, signum: int, _frame: Any) -> None:
        if self.stop_reason is not None:  # asked twice: leave now
            signal.signal(signum, signal.SIG_DFL)
            os.kill(os.getpid(), signum)
            return
        self.stop_reason = signal.Signals(signum).name

    def foreign_writers(self) -> list[str]:
        """Nodes publishing on the command topic other than this one."""
        publishers = self.node.get_publishers_info_by_topic(self.args.command_topic)
        me = self.node.get_name()
        return sorted({info.node_name for info in publishers if info.node_name != me})

    # --- the run -----------------------------------------------------------

    def run(self) -> int:
        problem = self._settle()
        self._describe()
        if self.args.check:
            return EXIT_OK if problem is None else EXIT_REFUSED
        if problem is not None:
            self._say(f"not starting: {problem}")
            return EXIT_OK if self.stop_reason is not None else EXIT_REFUSED
        if not self.args.dry_run:
            self.publisher = self.node.create_publisher(
                self._array, self.args.command_topic, self._qos
            )
            self._say(f"publisher created on {self.args.command_topic}")
        self._say(f"started: damping {self.args.damping:g} at {self.args.rate:g} Hz")
        guard = None
        code = EXIT_OK
        try:
            guard = self._loop()
        except Exception as exc:
            self._say(f"error: {exc!r}")
            code = EXIT_ERROR
        finally:
            if guard is None or guard[0] != "writer":
                try:
                    self._exit_frames()
                except Exception as exc:
                    self._say(f"could not send the exit frames: {exc!r}")
            self._say(f"stopped ({guard[1] if guard else self.stop_reason or 'error'}); sent {self.sent}")
        return EXIT_GUARD if guard is not None else code

    def _settle(self) -> str | None:
        """Wait for a flowing joint state and a quiet command topic; the problem, or None."""
        args = self.args
        while self.state is None:
            if self.stop_reason is not None:
                return f"stopped before the joint state arrived ({self.stop_reason})"
            if time.monotonic() - self.opened >= args.state_timeout:
                return f"no joint state on {args.state_topic} within {args.state_timeout:g} s"
            self.executor.spin_once(timeout_sec=0.01)
        first_state, count_then = self.state_time, self.state_count
        # The window opens with the first joint-state frame, not with the node:
        # that frame is the moment this node's own reception is proven, and data
        # on one topic starts seconds after the graph shows its publisher.
        while time.monotonic() - first_state < args.settle:
            if self.stop_reason is not None:
                return f"stopped during the settle window ({self.stop_reason})"
            self.executor.spin_once(timeout_sec=0.01)
        self._settled = True
        settled = time.monotonic()
        state_elapsed = settled - first_state
        self._state_rate = (self.state_count - count_then) / state_elapsed if state_elapsed > 0 else 0.0
        self._command_rate = self.received / (settled - self.opened)
        self._writers = self.foreign_writers()
        self._seen_problem = settle_problem(
            foreign_frames=self.received,
            foreign_writers=self._writers,
            state_rate=self._state_rate,
            min_state_rate=args.min_state_rate,
        )
        problem = self._seen_problem
        if problem is not None and args.dry_run:
            self._say(f"dry-run, would not start: {problem}")
            problem = None
        if problem is None:
            names = [joint.name for joint in self.state.joints]
            if not names:
                return "the joint state reports no joints"
            if len(set(names)) != len(names):
                return "the joint state repeats a joint name"
            self.frame = Frame(self._array, self._joint, names, self.state.header.frame_id)
        return problem

    def _describe(self) -> None:
        """What a completed settle window saw, and whether a start would be allowed."""
        if self.state is None or not self._settled:
            return
        joints = self.state.joints
        self._say(
            f"joint state: {len(joints)} joints at {self._state_rate:.0f} Hz on "
            f"{self.args.state_topic}, frame_id {self.state.header.frame_id!r}"
        )
        self._say("order: " + ", ".join(joint.name for joint in joints))
        self._say(
            f"command topic {self.args.command_topic}: {self._command_rate:.1f} frames/s from others "
            f"in {self.args.settle:g} s; other writers now: {', '.join(self._writers) or 'none'}"
        )
        if self._seen_problem is None:
            self._say(
                f"clear: a start would send damping {self.args.damping:g} to {len(joints)} joints"
            )
        else:
            self._say(f"not clear: {self._seen_problem}")

    def _loop(self) -> tuple[str, str] | None:
        """Send at the asked rate until asked to stop; the guard that stopped it, or None."""
        args = self.args
        period = 1.0 / args.rate
        self.started = time.monotonic()
        next_tick = last_report = self.started
        last_graph = self.started - args.graph_interval
        last_guard = self.started - args.guard_interval  # the first tick looks before it sends
        self._report_time, self._report_sent, self._report_state = self.started, 0, self.state_count
        warned = False
        while self.stop_reason is None:
            now = time.monotonic()
            if now < next_tick:  # not due yet: take what arrives until it is, never wait once it is
                self.executor.spin_once(timeout_sec=next_tick - now)
                continue
            if args.duration and now - self.started >= args.duration:
                self.stop_reason = "duration reached"
                break
            if now - last_guard >= args.guard_interval:
                last_guard = now
                at_graph = now - last_graph >= args.graph_interval
                if at_graph:
                    last_graph = now
                problem = self._guards(now, at_graph=at_graph)
                if problem is not None:
                    kind, text = problem
                    if args.dry_run and kind == "writer":
                        if not warned:
                            warned = True
                            self._say(f"dry-run, would stop: {text}")
                    else:
                        return kind, text
            self._send()
            next_tick += period
            if next_tick <= now:  # late by more than a period: skip ahead, never catch up in a burst
                next_tick = now + period
            if now - last_report >= 1.0:
                last_report = now
                self._report(now)
        return None

    def _send(self) -> None:
        """Build one damping frame from the latest state and publish it."""
        state = self.state
        if [joint.name for joint in state.joints] != self.frame.names:
            self._say("the joint state changed its joints; following it")
            self.frame = Frame(
                self._array, self._joint, [joint.name for joint in state.joints], state.header.frame_id
            )
        self.frame.fill(
            [joint.position for joint in state.joints],
            self.args.damping,
            self.node.get_clock().now().to_msg(),
            state.header.meas_stamp,
            self.next_sequence,
        )
        self.next_sequence += 1
        if self.publisher is not None:
            self.publisher.publish(self.frame.message)
        self.sent += 1

    def _guards(self, now: float, *, at_graph: bool) -> tuple[str, str] | None:
        """What is wrong outside this process: (kind, text), or None.

        Cheap on every call; the ROS graph only when ``at_graph`` is set.
        """
        age = now - self.state_time
        if age > self.args.max_state_age:
            return "state", f"joint state is {age:.2f} s old"
        if self.foreign_frames:
            return "writer", f"received {self.foreign_frames} command frame(s) not sent here"
        writers = self.foreign_writers() if at_graph else []
        if writers:
            return "writer", f"another writer on the command topic: {', '.join(writers)}"
        return None

    def _report(self, now: float) -> None:
        elapsed = now - self._report_time
        sent_hz = (self.sent - self._report_sent) / elapsed
        state_hz = (self.state_count - self._report_state) / elapsed
        dry = "  [dry-run: nothing leaves this process]" if self.args.dry_run else ""
        self._say(
            f"{now - self.started:6.1f} s  sent {self.sent} ({sent_hz:.0f} Hz of "
            f"{self.args.rate:g} asked)  "
            f"state {state_hz:.0f} Hz, age {(now - self.state_time) * 1000:.0f} ms{dry}"
        )
        self._report_time, self._report_sent, self._report_state = now, self.sent, self.state_count

    def _exit_frames(self) -> None:
        """Keep sending damping frames for a moment, then leave the entry."""
        if self.frame is None:
            return
        if time.monotonic() - self.state_time > self.args.max_state_age:
            self._say("joint state is stale; sending no exit frames")
            return
        period = 1.0 / self.args.rate
        end = time.monotonic() + self.args.exit_seconds
        first = self.sent
        next_tick = time.monotonic()
        while time.monotonic() < end:
            now = time.monotonic()
            if now < next_tick:
                self.executor.spin_once(timeout_sec=next_tick - now)
                continue
            self._send()
            next_tick = now + period
        self._say(f"exit: {self.sent - first} more damping frames in {self.args.exit_seconds:g} s")

    # --- leaving -----------------------------------------------------------

    def close(self) -> None:
        """Leave the graph: publisher down, node down, ROS 2 down."""
        if self.node is None:
            return
        try:
            if self.publisher is not None:
                self.node.destroy_publisher(self.publisher)
                self.publisher = None
                deadline = time.monotonic() + 2.0
                while self._own_endpoints() and time.monotonic() < deadline:
                    time.sleep(0.05)
            self.executor.remove_node(self.node)
            self.node.destroy_node()
            self.executor.shutdown()
            if self.rclpy.ok():
                self.rclpy.shutdown()
        except Exception as exc:
            self._say(f"while leaving: {exc!r}")

    def _own_endpoints(self) -> bool:
        me = self.node.get_name()
        publishers = self.node.get_publishers_info_by_topic(self.args.command_topic)
        return any(info.node_name == me for info in publishers)

    def _say(self, text: str) -> None:
        print(f"[sender] {text}", file=sys.stderr, flush=True)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    sender = Sender(args)
    try:
        sender.open()
    except Exception as exc:
        print(f"[sender] cannot start: {exc}", file=sys.stderr, flush=True)
        return EXIT_ERROR
    try:
        return sender.run()
    finally:
        sender.close()


if __name__ == "__main__":
    raise SystemExit(main())
