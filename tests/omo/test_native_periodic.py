"""Exercise the actual C++ writer with an in-memory sink and no ROS environment."""

import shutil
import subprocess
from pathlib import Path

import pytest


@pytest.fixture(scope="module")
def periodic_probe(tmp_path_factory):
    compiler = shutil.which("c++")
    if compiler is None:
        pytest.skip("C++17 compiler required for the native writer tests")
    source = Path(__file__).with_name("periodic_fixture.cpp")
    executable = tmp_path_factory.mktemp("periodic") / "probe"
    subprocess.run([
        compiler, "-std=c++17", "-pthread", "-Wall", "-Wextra",
        "-I", str(source.parents[2] / "src/omo/native"), str(source), "-o", str(executable),
    ], check=True, timeout=60)
    return executable


@pytest.mark.parametrize("scenario", [
    "handoff", "async", "gap", "lease", "target", "delivery", "in_flight", "prepare", "publish", "repeat", "stop", "invalid",
    "batch", "batch_stop", "batch_expired", "batch_lease", "slew", "duration", "duration_pending", "fresh_only",
])
def test_periodic_writer(periodic_probe, scenario):
    # A stalled submission or a missing notification must fail a test, never hang pytest.
    subprocess.run([str(periodic_probe), scenario], check=True, timeout=10)
