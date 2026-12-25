"""State and output columns: exact numeric validation, no partial reads."""

import json
import math

import pytest

from omo import contract, transport


@pytest.fixture
def columns():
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


@pytest.mark.parametrize("key,value,verdict", [
    (None, None, None), ("kps", [1, True], "non-finite substepPd value"),
    ("effortMax", [0, -2], "substepPd effortMin exceeds effortMax"),
    ("effortMin", [0, 2**53 + 1], "substepPd effortMin exceeds effortMax"),
    ("effortMax", [0, 10**400], "non-finite substepPd value"),
    ("qposIndices", [2, 5], "invalid substepPd.qposIndices index"),
    ("qvelIndices", [0, -1], "invalid substepPd.qvelIndices index"),
    ("ctrlIndices", [1, 1], "duplicate substepPd actuator"), ("ctrlIndices", [0, 64], None),
    ("target", [], "incomplete substepPd buffers"), ("target", [0, math.inf], "non-finite substepPd value"),
    ("kds", [0, -0.0], None), ("kds", [1], "incomplete substepPd buffers"),
    ("kds", (0, 1), "incomplete substepPd buffers"),
    ("tauFf", [.1, -.25], None), ("tauFf", [1], "incomplete substepPd buffers"),
    ("tauFf", [0, math.inf], "non-finite substepPd value"),
    ("tauFf", [False, 0], "non-finite substepPd value"),
])
def test_output_checks_give_the_verdict_and_diagnostic(key, value, verdict):
    pd = {"target": [.5, 1.0], "kps": [1, 2], "kds": [.25, .1],
          "effortMin": [-1., -1], "effortMax": [1, 2**53],
          "ctrlIndices": [0, 1], "qposIndices": [1, 2], "qvelIndices": [2, 1]}
    if key is not None:
        pd[key] = value
    dimensions = {"nu": 65, "nq": 5, "nv": 4}
    assert contract.check_output({"substepPd": pd}, dimensions) == verdict
