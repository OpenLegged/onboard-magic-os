"""Count the other writers on the Q1 joint-command entry.

``omo.authority`` polls this probe while it takes the single-writer seat, and
again while a sender holds it. The probe prints one number on stdout: the
publishers on the command topic whose node is not the caller. It reads the ROS
graph only. It creates no publisher and needs no vendor message definition.

A writer that takes no part in ROS 2 discovery is invisible here; the sender's
own check covers what actually reaches the topic.

A writer that is there can still take seconds to be discovered, and until then
the list is empty and not changing. So a writer seen is printed once its list
has stopped changing, while zero is printed only at the end of the whole
--max-wait, on a graph that has stopped changing.

    python3 probe.py                         # every writer
    python3 probe.py --self omo_q1_sender    # every writer but the sender

Exit status is 0 with a count, or 3 when the graph could not be read: no ROS 2,
no other node discovered, or a graph still changing when the wait ran out. A
probe that failed never passes for zero.
"""

from __future__ import annotations

import argparse
import sys
import time
from collections.abc import Callable, Sequence

COMMAND_TOPIC = "/aima/hal/joint/command"
NODE_NAME = "omo_q1_probe"
EXIT_UNREADABLE = 3


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Count the writers of the Q1 joint-command entry.")
    parser.add_argument("--topic", default=COMMAND_TOPIC, help="command topic to inspect")
    parser.add_argument(
        "--self", dest="self_name", default=None, help="node name of the caller; left out of the count"
    )
    parser.add_argument(
        "--min-settle", type=float, default=2.0, help="seconds to wait before a writer that was seen is trusted"
    )
    parser.add_argument(
        "--stable", type=float, default=1.0, help="seconds a list must stay unchanged to be trusted"
    )
    parser.add_argument(
        "--max-wait", type=float, default=6.0, help="seconds to wait at most; zero always takes all of them"
    )
    args = parser.parse_args(argv)
    if args.stable < 0 or not 0 <= args.min_settle <= args.max_wait:
        parser.error("need 0 <= stable and 0 <= min-settle <= max-wait")
    return args


def other_nodes(publishers: Sequence, self_name: str | None) -> list[str]:
    """Node names behind the given publishers, without the caller's own."""
    return sorted({info.node_name for info in publishers if info.node_name != self_name})


def main(
    argv: Sequence[str] | None = None,
    *,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> int:
    args = parse_args(argv)
    try:
        import rclpy
    except ImportError:
        print("[probe] ROS 2 (rclpy) is not available", file=sys.stderr)
        return EXIT_UNREADABLE

    rclpy.init()
    node = rclpy.create_node(NODE_NAME)
    try:
        writers, seen_other_node = _settle(node, args, clock, sleep)
        if not seen_other_node:
            print("[probe] no other node discovered; the graph cannot be read", file=sys.stderr)
            return EXIT_UNREADABLE
        if writers is None:
            print(f"[probe] no verdict: the graph was still changing after {args.max_wait:g} s", file=sys.stderr)
            return EXIT_UNREADABLE
        print(len(writers))
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _settle(
    node,
    args: argparse.Namespace,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> tuple[list[str] | None, bool]:
    """Wait for the writer list to stop changing; whether any other node was seen.

    The other writers on the topic, or None when there is no verdict: nobody is
    on the list, and it or the node list was still changing when the wait ran out.
    """
    start = clock()
    writers: list[str] = []
    last_change = start
    nodes: set[tuple[str, str]] = set()
    last_nodes_change = start
    seen_other_node = False
    while True:
        now = clock()
        current = other_nodes(node.get_publishers_info_by_topic(args.topic), args.self_name)
        if current != writers:
            writers, last_change = current, now
        known = set(node.get_node_names_and_namespaces())
        seen_other_node = seen_other_node or len(known) > 1
        if known != nodes:
            nodes, last_nodes_change = known, now
        settled = now - start >= args.min_settle and now - last_change >= args.stable
        waited = now - start >= args.max_wait
        if writers:
            # A writer seen is a fact. It is reported once its list stopped changing,
            # and at the end of the wait whatever that list looks like by then.
            if settled or waited:
                return writers, seen_other_node
        elif waited:
            # Nobody seen is not a fact until the wait is over and both lists have
            # stopped changing: a writer that is there takes seconds to appear.
            if now - last_change >= args.stable and now - last_nodes_change >= args.stable:
                return [], seen_other_node
            return None, seen_other_node
        sleep(0.2)


if __name__ == "__main__":
    raise SystemExit(main())
