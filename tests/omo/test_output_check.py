"""The action is checked once, before it is sent: every column finite, the effort bounds ordered,
the index columns in range — refused with the column and the place, for NaN, +inf and -inf."""

from types import SimpleNamespace

import numpy as np
import pytest

from omo._errors import AdapterError
from omo.contract import AdapterInfo
from omo.output import BrowserOutput


class Model:
    nq, nv, nu = 3, 2, 2


@pytest.fixture
def output():
    info = AdapterInfo.browser(nq=3, nv=2, nu=2, control_period=0.02, timestep=0.004)
    return BrowserOutput(Model(), info)


def pd_payload(**changes):
    columns = {
        "target": [1.0, -2.0], "kps": [10.0, 10.0], "kds": [0.5, 0.5], "effort_min": [-5.0, -5.0],
        "effort_max": [5.0, 5.0], "ctrl_indices": [0, 1], "qpos_indices": [0, 1], "qvel_indices": [0, 1],
    }
    columns.update(changes)
    return {key: np.asarray(value, np.float64 if not key.endswith("indices") else np.int64) for key, value in columns.items()}


@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
def test_a_non_finite_control_value_is_refused_by_its_place(output, value):
    output.check(SimpleNamespace(control=np.array([1.0, -2.0], np.float32), substep_pd=None))
    with pytest.raises(AdapterError, match="ctrl\\[2\\]: value 1 is not finite"):
        output.check(SimpleNamespace(control=np.array([1.0, value], np.float32), substep_pd=None))
    with pytest.raises(AdapterError, match="expected finite ctrl\\[2\\]"):
        output.check(SimpleNamespace(control=np.zeros(3, np.float32), substep_pd=None))
    with pytest.raises(AdapterError, match="expected finite ctrl\\[2\\]"):
        output.check(SimpleNamespace(control=None, substep_pd=None))


@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
@pytest.mark.parametrize("column", ["target", "kps", "kds", "effort_min", "effort_max"])
def test_every_pd_column_is_checked_once(output, column, value):
    output.check(SimpleNamespace(control=None, substep_pd=pd_payload()))
    payload = pd_payload(**{column: [1.0, value]})
    with pytest.raises(AdapterError, match=f"non-finite substepPd value in {column} at index 1"):
        output.check(SimpleNamespace(control=None, substep_pd=payload))
    # The refused action did not become the known one: a clean action is checked as a whole again.
    output.check(SimpleNamespace(control=None, substep_pd=pd_payload()))


def test_effort_bounds_indices_and_shapes_are_checked_every_step(output):
    with pytest.raises(AdapterError, match="effortMin exceeds effortMax at index 1"):
        output.check(SimpleNamespace(control=None, substep_pd=pd_payload(effort_min=[-5.0, 6.0])))
    with pytest.raises(AdapterError, match="invalid substepPd.qposIndices index at 1"):
        output.check(SimpleNamespace(control=None, substep_pd=pd_payload(qpos_indices=[0, 3])))
    with pytest.raises(AdapterError, match="invalid substepPd.ctrlIndices index at 1"):
        output.check(SimpleNamespace(control=None, substep_pd=pd_payload(ctrl_indices=[1, 2])))
    with pytest.raises(AdapterError, match="invalid substepPd.qvelIndices index at 0"):
        output.check(SimpleNamespace(control=None, substep_pd=pd_payload(qvel_indices=[2, 0])))
    with pytest.raises(AdapterError, match="duplicate substepPd actuator at index 1"):
        output.check(SimpleNamespace(control=None, substep_pd=pd_payload(ctrl_indices=[1, 1])))
    with pytest.raises(AdapterError, match="incomplete substepPd buffers"):
        output.check(SimpleNamespace(control=None, substep_pd=pd_payload(kds=[0.5])))
    with pytest.raises(AdapterError, match="incomplete substepPd buffers"):
        output.check(SimpleNamespace(control=None, substep_pd={k: v for k, v in pd_payload().items() if k != "kds"}))
    # A processor may change an index array in place: it is read again at every step, not
    # remembered from the object it was.
    good = pd_payload()
    output.check(SimpleNamespace(control=None, substep_pd=good))
    good["qvel_indices"][:] = [0, 1]
    output.check(SimpleNamespace(control=None, substep_pd=good))
    good["qvel_indices"][:] = [9, 9]
    with pytest.raises(AdapterError, match="invalid substepPd.qvelIndices index at 0"):
        output.check(SimpleNamespace(control=None, substep_pd=good))
    good["qvel_indices"][:] = [0, 1]
    good["ctrl_indices"][:] = [1, 1]
    with pytest.raises(AdapterError, match="duplicate substepPd actuator at index 1"):
        output.check(SimpleNamespace(control=None, substep_pd=good))


def test_the_frame_of_one_plan_is_checked_without_being_stacked(output):
    payload = pd_payload()
    frame = np.stack([payload[key] for key in ("target", "kps", "kds", "effort_min", "effort_max")])
    for k, key in enumerate(("target", "kps", "kds", "effort_min", "effort_max")):
        payload[key] = frame[k]
    payload["target"][1] = np.inf
    with pytest.raises(AdapterError, match="non-finite substepPd value in target at index 1"):
        output.check(SimpleNamespace(control=None, substep_pd=payload))
    payload["target"][1] = 1.0
    payload["effort_max"][0] = -6.0
    with pytest.raises(AdapterError, match="effortMin exceeds effortMax at index 0"):
        output.check(SimpleNamespace(control=None, substep_pd=payload))
    # Index columns that are lists or another integer type are read the same way.
    payload = pd_payload()
    payload["ctrl_indices"] = [0, 1]
    payload["qpos_indices"] = np.array([0, 1], dtype=np.int32)
    output.check(SimpleNamespace(control=None, substep_pd=payload))


def test_lists_from_a_custom_controller_are_checked_the_same_way(output):
    with pytest.raises(AdapterError, match="ctrl\\[2\\]: value 0 is not finite"):
        output.check(SimpleNamespace(control=[np.nan, 1.0], substep_pd=None))
    output.check(SimpleNamespace(control=[0.0, 1.0], substep_pd=None))
