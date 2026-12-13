"""The native column kernels and their Python fallback share one contract."""

import json
import math

import pytest

from omo import contract, transport
from omo._kernel import native


@pytest.fixture(params=[None, native] if native is not None else [None])
def columns(monkeypatch, request):
    monkeypatch.setattr(contract, "native", request.param)
    return contract


def test_state_vector_preserves_double_rounding_and_signed_zero(columns):
    row = [-1, 0, -0.0, 2**53 + 1, 10**300, -0.25]
    result = columns._float_column(row)
    assert result == tuple(map(float, row))
    assert all(type(number) is float for number in result)
    assert math.copysign(1, result[2]) == -1
    assert columns._float_column([]) == ()


@pytest.mark.parametrize("bad", [True, False, math.nan, math.inf, -math.inf, 10**400,
                                 -10**400, None, "1", [], {}])
def test_invalid_tail_rejects_the_entire_column(columns, bad):
    row = [1, -1.0] * 16 + [bad]
    assert columns._float_column(row) is None
    assert columns._finite_column(row) is False
    assert columns._valid_indices([0, bad], 2) is False


def test_indices_use_exact_integer_comparison(columns):
    bound = 10**400
    assert columns._valid_indices([bound - 1], bound)
    assert not columns._valid_indices([bound], bound)
    assert not columns._valid_indices([1.0], 2)
    assert not columns._valid_indices([-1], 2)


def test_subclass_overrides_keep_python_semantics(columns):
    class Row(list):
        def __iter__(self):
            yield False

    class Reading(int):
        def __float__(self):
            return 1.5

    assert columns._float_column(Row([1])) is None
    assert not columns._valid_indices(Row([1]), 2)
    assert columns._float_column([Reading(1)]) == (1.5,)
    assert columns._valid_indices([Reading(1)], 2)


@pytest.mark.usefixtures("columns")
@pytest.mark.parametrize("broken", ["qpos", "qvel", "ctrl", "unknown"])
def test_state_never_publishes_partial_coordinates_or_simulation_data(broken):
    state = dict(target_id="sim", generation=1, sequence=3, stamp=0.2, status="active",
                 inputs=[], qpos=[1], qvel=[2], sim_data={"sensordata": [0], "ctrl": [1]})
    coords = broken in ("qpos", "qvel")
    if coords:
        state[broken] = None
    else:
        state["sim_data"][broken] = [True] if broken == "ctrl" else [0]
    result = transport.decode_state(json.dumps(state))
    assert result.inputs == (contract.InputStatus(transport.UNREADABLE, False),)
    assert result.sequence == 3
    assert (result.qpos, result.qvel) == ((None, None) if coords else ((1.0,), (2.0,)))
    assert result.sim_data is None


@pytest.mark.skipif(native is None, reason="optional C++ extension")
def test_native_handles_builtin_columns_without_falling_back():
    assert native.finite_column([0, -1.0]) is True
    assert native.float_column([0, -1.0]) == (0.0, -1.0)
    assert native.valid_indices([0, 1], 2) is True
    for bad in (True, 10**400, math.inf):
        assert native.finite_column([0, bad]) is False
        assert native.float_column([0, bad]) is None
    assert native.valid_indices([True], 2) is False
    assert native.valid_indices([10**400], 2) is False


@pytest.mark.skipif(native is None, reason="optional C++ extension")
def test_native_functions_decline_non_lists_and_wrong_argument_counts():
    for value in (None, 42, {}, (1, 2)):
        assert native.float_column(value) is NotImplemented
        assert native.finite_column(value) is NotImplemented
        assert native.valid_indices(value, 3) is NotImplemented
    with pytest.raises(TypeError):
        native.float_column()
    with pytest.raises(TypeError):
        native.finite_column([], [])
    with pytest.raises(TypeError):
        native.valid_indices([])


@pytest.mark.parametrize("key,value", [
    (None, None), ("kps", [1, True]), ("effortMax", [0, -2]),
    ("effortMin", [0, 2**53 + 1]), ("effortMax", [0, 10**400]),
    ("qposIndices", [2, 5]), ("qvelIndices", [0, -1]), ("ctrlIndices", [1, 1]),
    ("ctrlIndices", [0, 64]), ("target", []), ("target", [0, math.inf]),
    ("kds", [0, -0.0]), ("kds", [1]), ("kds", (0, 1)),
])
def test_batched_output_checks_have_the_same_verdict_and_diagnostics(key, value, monkeypatch):
    pd = {"target": [.5, 1.0], "kps": [1, 2], "kds": [.25, .1],
          "effortMin": [-1., -1], "effortMax": [1, 2**53],
          "ctrlIndices": [0, 1], "qposIndices": [1, 2], "qvelIndices": [2, 1]}
    if key is not None:
        pd[key] = value
    dimensions = {"nu": 65, "nq": 5, "nv": 4}
    with monkeypatch.context() as patch:
        patch.setattr(contract, "native", None)
        expected = contract.check_output({"substepPd": pd}, dimensions)
    assert contract.check_output({"substepPd": pd}, dimensions) == expected
    if native is not None:
        ok = native.pd_columns(contract._pd_columns(pd), (65, 5, 4))
        if key is None:
            assert ok
        if expected:
            assert not ok
