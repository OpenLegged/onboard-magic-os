"""Deadline diagnostics, with all times in seconds on the same clock."""
from __future__ import annotations


def deadline_error(reason: str, started: float | None, now: float, deadline: float) -> str:
    overdue = f"overdue {(now - deadline) * 1000:.3f} ms"
    if started is None:
        return f"{reason} ({overdue})"
    return (f"{reason} (elapsed {(now - started) * 1000:.3f} ms, "
            f"limit {(deadline - started) * 1000:.3f} ms, {overdue})")


def topic_timeout(receipts, now, limit, reason="sender health stale"):
    """Physical subscriptions advance independently of the chosen observation."""
    for topic, received in receipts:
        if not 0 < received <= now:
            return f"{topic}: missing or future ROS feedback"
        if now >= received + limit:
            return deadline_error(f"{reason} on {topic}", received, now, received + limit)
    return None
