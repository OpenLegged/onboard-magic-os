"""Board clock shared by the keeper, ROS nodes, policy worker and native sender."""
import sys
from time import sleep, thread_time, time, time_ns

__all__ = ["monotonic", "monotonic_ns", "sleep", "thread_time", "time", "time_ns"]

if sys.platform == "darwin" and sys.version_info < (3, 10):
    # Older CPython subtracts a process-local origin from mach_absolute_time().
    # Deadlines and receive times must share the native steady_clock epoch.
    from functools import partial
    from time import CLOCK_UPTIME_RAW, clock_gettime, clock_gettime_ns

    monotonic = partial(clock_gettime, CLOCK_UPTIME_RAW)
    monotonic_ns = partial(clock_gettime_ns, CLOCK_UPTIME_RAW)
else:
    from time import monotonic, monotonic_ns
