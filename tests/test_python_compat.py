"""Compatibility contracts shared with older board interpreters."""
import math
import subprocess
import sys

import pytest
from botlab._compat import is_relative_to, ulp, zip

from omo._clock import monotonic


def test_strict_zip_validates_lazily_with_shared_iterators():
    shared = iter(range(5))
    pairs = zip(shared, shared, strict=True)
    assert next(pairs) == (0, 1)
    assert next(pairs) == (2, 3)
    with pytest.raises(ValueError, match="argument 2 is shorter"):
        next(pairs)
    with pytest.raises(ValueError, match="argument 3 is longer"):
        list(zip([], [], [1], strict=True))
    assert list(zip(strict=True)) == []
    assert list(zip([1], [2, 3], strict=False)) == [(1, 2)]


def test_relative_paths_respect_directory_boundaries(tmp_path):
    root = tmp_path / "assets"
    assert is_relative_to(root, root)
    assert is_relative_to(root / "robot.xml", root)
    assert not is_relative_to(tmp_path / "assets2", root)


def test_ulp_at_float_boundaries():
    assert ulp(0) == ulp(sys.float_info.min) == 2.0 ** -1074
    assert ulp(-1.0) == sys.float_info.epsilon
    assert ulp(sys.float_info.max) == 2.0 ** 971
    assert ulp(-math.inf) == math.inf
    assert math.isnan(ulp(math.nan))


def test_omo_deadlines_share_a_clock_between_processes():
    before = monotonic()
    child = subprocess.check_output([
        sys.executable, "-c", "from omo._clock import monotonic; print(monotonic())",
    ])
    assert before <= float(child) <= monotonic()
