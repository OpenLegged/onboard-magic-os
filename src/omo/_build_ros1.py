"""Build the ROS 1 transport against one installed roscpp SDK, offline."""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

from ._build_ros import _build, _candidates

PACKAGE = Path(__file__).resolve().parent
ROS_ROOT = Path("/opt/ros")
LIBRARIES = (
    "roscpp", "roscpp_serialization", "rostime", "rosconsole", "xmlrpcpp",
    "cpp_common", "boost_thread", "boost_system",
)


def _prefixes() -> list[Path]:
    """Skip catkin overlays without roscpp. Reject ambiguous SDKs."""
    paths = os.environ.get("CMAKE_PREFIX_PATH", "").split(os.pathsep)
    roots = {Path(p).resolve() for p in paths
             if Path(p).is_absolute() and (Path(p) / "include/ros/ros.h").is_file()}
    if not roots:
        roots = {p.resolve() for p in _candidates(ROS_ROOT) if (p / "include/ros/ros.h").is_file()}
    return list(roots) if len(roots) == 1 else []


def build(*, optional=False) -> Path | None:
    return _build(PACKAGE, _prefixes(), LIBRARIES, ros1=True, optional=optional)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--if-available", action="store_true", help="skip if no ROS SDK or build tools")
    built = build(optional=parser.parse_args().if_available)
    if built:
        print(f"Built {built}", file=sys.stderr)
