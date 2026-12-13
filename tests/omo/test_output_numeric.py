"""The same numeric contract applies to short and long BotLab output buffers."""

import math

import pytest

from omo.contract import check_output


def _pd(n):
    return {
        "target": [0.0] * n,
        "kps": [10] * n,
        "kds": [0.5] * n,
        "effortMin": [-1.0] * n,
        "effortMax": [1.0] * n,
        "ctrlIndices": list(range(n)),
        "qposIndices": list(range(7, 7 + n)),
        "qvelIndices": list(range(6, 6 + n)),
    }


def _dims(n):
    return {"nu": n, "nq": n + 7, "nv": n + 6}


def test_zero_actuators_accept_an_empty_control_but_not_an_empty_pd_group():
    assert check_output({"ctrl": []}, _dims(0)) is None
    assert check_output({"substepPd": _pd(0)}, _dims(0)) == "incomplete substepPd buffers"


@pytest.mark.parametrize("n", [1, 7, 8, 22])
def test_mixed_numbers_shared_coordinates_and_equal_effort_limits(n):
    pd = _pd(n)
    pd["target"][-1] = 10**300
    pd["effortMin"][-1] = 1
    pd["qposIndices"] = [0] * n
    pd["qvelIndices"] = [0] * n
    output = {"ctrl": [0.5] * (n - 1) + [0], "substepPd": pd}
    assert check_output(output, _dims(n)) is None
    pd["effortMin"][-1] = 2
    assert check_output(output, _dims(n)) == "substepPd effortMin exceeds effortMax"
    pd["kds"].pop()
    assert check_output(output, _dims(n)) == "incomplete substepPd buffers"


@pytest.mark.parametrize("n", [2, 8, 22])
@pytest.mark.parametrize("bad", [True, False, math.inf, -math.inf, math.nan, 10**400, "1", None])
def test_invalid_values_in_control_and_every_pd_column(n, bad):
    ctrl = [0.0] * n
    ctrl[-1] = bad
    assert check_output({"ctrl": ctrl}, _dims(n)) == f"expected finite ctrl[{n}]"
    for name in ("target", "kps", "kds", "effortMin", "effortMax"):
        pd = _pd(n)
        pd[name][-1] = bad
        assert check_output({"substepPd": pd}, _dims(n)) == "non-finite substepPd value"


@pytest.mark.parametrize("n", [2, 8, 22])
def test_indices_require_integers_in_their_own_range_and_distinct_actuators(n):
    dims = _dims(n)
    for key, limit in (("ctrlIndices", n), ("qposIndices", n + 7), ("qvelIndices", n + 6)):
        for bad in (True, False, 0.0, -1, limit, 10**400):
            pd = _pd(n)
            pd[key][-1] = bad
            assert check_output({"substepPd": pd}, dims) == f"invalid substepPd.{key} index"
    pd = _pd(n)
    pd["ctrlIndices"][-1] = 0
    assert check_output({"substepPd": pd}, dims) == "duplicate substepPd actuator"


def test_numeric_subclasses_keep_the_scalar_rules():
    class Index(int):
        pass

    class Meta(type):
        __hash__ = None

    class Reading(float, metaclass=Meta):
        pass

    pd = _pd(22)
    pd["ctrlIndices"][0] = Index(0)
    pd["target"][0] = Reading(1.5)
    assert check_output({"substepPd": pd}, _dims(22)) is None
    pd["target"][0] = Reading(math.inf)
    assert check_output({"substepPd": pd}, _dims(22)) == "non-finite substepPd value"
