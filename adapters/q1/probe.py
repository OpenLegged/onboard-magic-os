"""Count the other writers on the Q1 joint-command entry.

``omo.authority`` polls this probe while it takes the single-writer seat, and
again while a sender holds it. The probe prints one number on stdout: the
publishers on the command topic whose node is not the caller. It reads the ROS
graph only. It creates no publisher and needs no vendor message definition.

A writer that takes no part in ROS 2 discovery is invisible here; the sender's
own check covers what actually reaches the topic.

    python3 probe.py                         # every writer
    python3 probe.py --self omo_q1_sender    # every writer but the sender

Exit status is 0 with a count, or 3 when the graph could not be read: no ROS 2,
or no other node discovered. A probe that failed never passes for zero.
"""

from __future__ import annotations

import argparse
import sys
import time
from collections.abc import Sequence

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
        "--min-settle", type=float, default=2.0, help="seconds to wait before the graph is trusted"
    )
    parser.add_argument(
        "--stable", type=float, default=1.0, help="seconds the writer list must stay unchanged"
    )
    parser.add_argument(
        "--max-wait", type=float, default=6.0, help="seconds to wait for a stable list at most"
    )
    args = parser.parse_args(argv)
    if args.stable < 0 or not 0 <= args.min_settle <= args.max_wait:
        parser.error("need 0 <= stable and 0 <= min-settle <= max-wait")
    return args


def other_nodes(publishers: Sequence, self_name: str | None) -> list[str]:
    """Node names behind the given publishers, without the caller's own."""
    return sorted({info.node_name for info in publishers if info.node_name != self_name})


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        import rclpy
    except ImportError:
        print("[probe] ROS 2 (rclpy) is not available", file=sys.stderr)
        return EXIT_UNREADABLE

    rclpy.init()
    node = rclpy.create_node(NODE_NAME)
    try:
        writers, seen_other_node = _settle(node, args)
        if not seen_other_node:
            print("[probe] no other node discovered; the graph cannot be read", file=sys.stderr)
            return EXIT_UNREADABLE
        print(len(writers))
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _settle(node, args: argparse.Namespace) -> tuple[list[str], bool]:
    """Wait for the writer list to stop changing; whether any other node was seen."""
    start = time.monotonic()
    writers: list[str] = []
    last_change = start
    seen_other_node = False
    while True:
        now = time.monotonic()
        current = other_nodes(node.get_publishers_info_by_topic(args.topic), args.self_name)
        if current != writers:
            writers, last_change = current, now
        seen_other_node = seen_other_node or len(node.get_node_names_and_namespaces()) > 1
        settled = now - start >= args.min_settle and now - last_change >= args.stable
        if settled or now - start >= args.max_wait:
            return writers, seen_other_node
        time.sleep(0.2)


if __name__ == "__main__":
    raise SystemExit(main())
